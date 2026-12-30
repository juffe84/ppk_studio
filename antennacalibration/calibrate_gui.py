#!/usr/bin/env python3
"""
Standalone PyQt6 GUI for multi-day GNSS receiver antenna PCO + NOAZI PCV
calibration, wrapping antennacalibration/calibrate_antenna.py.
"""

from __future__ import annotations

import contextlib
import datetime as dt
import io
import json
import pathlib
import re
import statistics
import sys
from typing import Any, Callable, Dict, List, Optional, Tuple

from PyQt6.QtCore import QPointF, QRectF, Qt, QThread, pyqtSignal
from PyQt6.QtGui import QColor, QFont, QPainter, QPainterPath, QPaintEvent, QPen
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

HERE = pathlib.Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import ppk_studio  # noqa: E402
import calibrate_antenna as cal  # noqa: E402


APP_TITLE = "GNSS Antenna Calibration Studio"


def _norm_zero(v: float) -> float:
    return 0.0 if abs(v) < 0.005 else round(float(v), 2)


def compute_pcv_from_res_dict(
    res: Dict[str, List[float]],
    scale: float = -1.0,
) -> Tuple[List[float], List[float], List[float]]:
    """Compute smoothed NOAZI PCV curves (0..90 deg, 5 deg steps) from $SAT residual dict."""
    curves: Dict[int, List[float]] = {}
    for frq in (1, 2, 3):
        raw: List[float] = []
        for z in range(0, 95, 5):
            if z < 30:
                raw.append(0.0)
            else:
                z_q = min(z, 80)
                s1, c1 = res.get(f"G_{frq}_{z_q}", [0.0, 0])
                s2, c2 = res.get(f"E_{frq}_{z_q}", [0.0, 0])
                tot = c1 + c2
                raw.append((s1 + s2) / tot if tot else 0.0)
        sm = list(raw)
        for idx in range(6, 17):
            if idx == 16:
                sm[idx] = 0.3 * raw[idx - 1] + 0.7 * raw[idx]
            else:
                sm[idx] = 0.25 * raw[idx - 1] + 0.5 * raw[idx] + 0.25 * raw[idx + 1]
        sm[17] = sm[16]
        sm[18] = sm[16]
        curves[frq] = [_norm_zero(scale * v) for v in sm]
    return curves[1], curves[2], curves[3]


def _pick_pco(
    stats: Dict[str, Any],
    daily: List[Dict[str, Any]],
    keys: Tuple[str, ...],
) -> Tuple[float, float, float]:
    """Select PCO (N, E, U) from multi-day summary stats, falling back to first valid daily row."""
    for k in keys:
        if stats.get(k):
            v = stats[k]
            return (float(v[0]), float(v[1]), float(v[2]))
    for k in keys:
        for row in daily:
            if row.get(k) and row[k].get("pco2_minus_1_neu_mm"):
                v = row[k]["pco2_minus_1_neu_mm"]
                return (float(v[0]), float(v[1]), float(v[2]))
    return (0.0, 0.0, 0.0)


def res_agg_to_dict(res_agg: Dict[Tuple[str, int, int], List[float]]) -> Dict[str, List[float]]:
    return {f"{k[0]}_{k[1]}_{k[2]}": [float(v[0]), int(v[1])] for k, v in res_agg.items()}


def write_antex_f82(
    out_path: pathlib.Path,
    g01_neu: Tuple[float, float, float],
    g02_neu: Tuple[float, float, float],
    g05_neu: Tuple[float, float, float],
    g01_pcv: List[float],
    g02_pcv: List[float],
    g05_pcv: List[float],
    rover_ant_type: str = "ADVNULLANTENNA  NONE",
    method_label: str = "MULTI-DAY-CAL",
) -> pathlib.Path:
    """Write ANTEX 1.4 compliant (8X, 19F8.2) rover antenna block onto igs20.atx."""
    src_atx = cal.get_igs20_atx()
    if not src_atx or not pathlib.Path(src_atx).is_file():
        raise FileNotFoundError("Perus-ANTEX-tiedostoa (igs20.atx / igs14.atx) ei löytynyt.")

    base_txt = pathlib.Path(src_atx).read_text(encoding="utf-8", errors="ignore")
    parts = rover_ant_type.split()
    model = parts[0][:15] if parts else "ADVNULLANTENNA"
    radome = parts[1][:4] if len(parts) > 1 else "NONE"
    ant_key = f"{model} {radome}"
    type_field = f"{model:<16s}{radome:<4s}"

    lines_out: List[str] = []
    skip = False
    raw_lines = base_txt.splitlines(keepends=True)
    for i, ln in enumerate(raw_lines):
        lbl = ln[60:80].strip()
        if lbl == "START OF ANTENNA" and i + 1 < len(raw_lines):
            nxt = " ".join(raw_lines[i + 1][:20].split())
            if nxt == ant_key:
                skip = True
        if not skip:
            lines_out.append(ln)
        if skip and lbl == "END OF ANTENNA":
            skip = False
    base_txt = "".join(lines_out)
    if base_txt and not base_txt.endswith("\n"):
        base_txt += "\n"

    date_str = dt.datetime.now().strftime("%d-%b-%y").upper()
    meth_line = f"{method_label[:20]:<20s}{'PPK_STUDIO':<20s}{3:>6d}    {date_str:<10s}METH / BY / # / DATE"

    def _fmt_freq(code: str, neu: Tuple[float, float, float], pcv: List[float]) -> str:
        arr = [_norm_zero(v) for v in (pcv[:19] + [0.0] * max(0, 19 - len(pcv)))]
        noazi = "   NOAZI" + "".join(f"{v:8.2f}" for v in arr)
        return (
            f"   {code:3s}                                                      START OF FREQUENCY  \n"
            f"{_norm_zero(neu[0]):10.2f}{_norm_zero(neu[1]):10.2f}{_norm_zero(neu[2]):10.2f}"
            f"                              NORTH / EAST / UP   \n"
            f"{noazi}\n"
            f"   {code:3s}                                                      END OF FREQUENCY    \n"
        )

    block = (
        "                                                            START OF ANTENNA    \n"
        f"{type_field:<60s}TYPE / SERIAL NO    \n"
        f"{meth_line}\n"
        "     0.0                                                    DAZI                \n"
        "     0.0  90.0   5.0                                        ZEN1 / ZEN2 / DZEN  \n"
        "     3                                                      # OF FREQUENCIES    \n"
        + _fmt_freq("G01", g01_neu, g01_pcv)
        + _fmt_freq("G02", g02_neu, g02_pcv)
        + _fmt_freq("G05", g05_neu, g05_pcv)
        + "                                                            END OF ANTENNA      \n"
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(base_txt + block, encoding="utf-8")
    return out_path


def _scan_swepos_stations(swepos_dir: pathlib.Path) -> Dict[str, List[int]]:
    """Return {station_id: sorted list of (year*1000+doy)} found in swepos_dir."""
    stations: Dict[str, List[int]] = {}
    if not swepos_dir.is_dir():
        return stations
    pat = re.compile(r"^(\d{4})_(\d{3})_([A-Za-z0-9]+)$")
    for p in sorted(swepos_dir.iterdir()):
        if not p.is_dir():
            continue
        m = pat.match(p.name)
        if not m:
            continue
        if not list(p.glob("*_MO.rnx")):
            continue
        key = m.group(3)
        yd = int(m.group(1)) * 1000 + int(m.group(2))
        stations.setdefault(key, []).append(yd)
    for k in stations:
        stations[k].sort()
    return stations


def _scan_rtcm_days(logs_dir: pathlib.Path) -> Tuple[List[pathlib.Path], Dict[int, pathlib.Path]]:
    """Return (all .rtcm3 files, {year*1000+doy: path})."""
    if not logs_dir.is_dir():
        return [], {}
    files = sorted(logs_dir.glob("*.rtcm3"))
    by_yd: Dict[int, pathlib.Path] = {}
    for fp in files:
        parts = [p for p in fp.stem.split("_") if len(p) == 8 and p.isdigit()]
        if not parts:
            continue
        try:
            d = dt.datetime.strptime(parts[0], "%Y%m%d")
            yd = d.year * 1000 + d.timetuple().tm_yday
            by_yd[yd] = fp
        except ValueError:
            continue
    return files, by_yd


def _check_base_g05(swepos_dir: pathlib.Path, station: str) -> Tuple[str, bool, str]:
    """Check whether the base station's antenna has G05 calibrated in igs20.atx."""
    if not swepos_dir.is_dir() or not station:
        return ("", True, "")
    mos = sorted(swepos_dir.glob(f"*_{station}/*_MO.rnx"))
    if not mos:
        return ("", True, "")
    hdr = ppk_studio.parse_rinex_header(mos[0])
    ant = re.sub(r"[\s\"]+", " ", str(hdr.get("antenna") or "")).strip()
    atx = cal.get_igs20_atx()
    chk = ppk_studio.check_antenna_in_atx(ant, atx)
    return (ant, bool(chk.get("has_g05", True)), str(chk.get("matched") or ant))


class _LineEmitter(io.TextIOBase):
    def __init__(self, emit_fn: Callable[[str], None]) -> None:
        super().__init__()
        self._emit = emit_fn
        self._buf = ""

    def write(self, s: str) -> int:
        self._buf += s
        while "\n" in self._buf:
            line, self._buf = self._buf.split("\n", 1)
            if line.strip():
                self._emit(line)
        return len(s)

    def flush(self) -> None:
        if self._buf.strip():
            self._emit(self._buf)
        self._buf = ""


class _CalWorker(QThread):
    logged = pyqtSignal(str)
    succeeded = pyqtSignal(object)
    failed = pyqtSignal(str)

    def __init__(self, fn: Callable[[Callable[[str], None]], Any]) -> None:
        super().__init__()
        self._fn = fn

    def run(self) -> None:
        stream = _LineEmitter(self.logged.emit)
        try:
            with contextlib.redirect_stdout(stream):
                res = self._fn(self.logged.emit)
            stream.flush()
            self.succeeded.emit(res)
        except Exception as exc:
            stream.flush()
            self.failed.emit(str(exc))


class PcvChartWidget(QWidget):
    """Lightweight QPainter plot of NOAZI PCV curves (0..90 deg zenith angle)."""

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumHeight(240)
        self._g01: List[float] = [0.0] * 19
        self._g02: List[float] = [0.0] * 19
        self._g05: List[float] = [0.0] * 19
        self._title = "NOAZI PCV-käyrät (0°–90° zeniittikulma)"

    def set_curves(
        self,
        g01: List[float],
        g02: List[float],
        g05: List[float],
        title: Optional[str] = None,
    ) -> None:
        self._g01 = list(g01[:19] + [0.0] * max(0, 19 - len(g01)))
        self._g02 = list(g02[:19] + [0.0] * max(0, 19 - len(g02)))
        self._g05 = list(g05[:19] + [0.0] * max(0, 19 - len(g05)))
        if title:
            self._title = title
        self.update()

    def paintEvent(self, event: QPaintEvent) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()

        p.fillRect(self.rect(), QColor("#ffffff"))
        pad_l, pad_r, pad_t, pad_b = 54, 24, 36, 46
        plot = QRectF(pad_l, pad_t, max(10, w - pad_l - pad_r), max(10, h - pad_t - pad_b))

        p.setPen(QColor("#0f172a"))
        f_title = QFont(p.font())
        f_title.setBold(True)
        p.setFont(f_title)
        p.drawText(QRectF(pad_l, 8, max(80, plot.width() - 330), 22), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, self._title)

        vals = self._g01 + self._g02 + self._g05 + [-1.0, 1.0]
        vmin, vmax = min(vals), max(vals)
        margin = max(0.5, 0.15 * (vmax - vmin))
        y0, y1 = vmin - margin, vmax + margin

        def _xy(idx: int, val: float) -> QPointF:
            x = plot.left() + (idx / 18.0) * plot.width()
            y = plot.bottom() - ((val - y0) / (y1 - y0)) * plot.height()
            return QPointF(x, y)

        # Grid
        f_ax = QFont(p.font())
        f_ax.setBold(False)
        f_ax.setPointSize(max(7, f_ax.pointSize() - 1))
        p.setFont(f_ax)
        for k in range(5):
            yv = y0 + (y1 - y0) * k / 4.0
            py = plot.bottom() - (k / 4.0) * plot.height()
            p.setPen(QPen(QColor("#e2e8f0"), 1))
            p.drawLine(QPointF(plot.left(), py), QPointF(plot.right(), py))
            p.setPen(QColor("#475569"))
            p.drawText(QRectF(2, py - 9, pad_l - 8, 18), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, f"{yv:+.1f}")

        # Zero line
        if y0 < 0.0 < y1:
            zy = _xy(0, 0.0).y()
            p.setPen(QPen(QColor("#94a3b8"), 1, Qt.PenStyle.DashLine))
            p.drawLine(QPointF(plot.left(), zy), QPointF(plot.right(), zy))

        for z_deg in range(0, 95, 15):
            idx = z_deg // 5
            px = plot.left() + (idx / 18.0) * plot.width()
            p.setPen(QPen(QColor("#e2e8f0"), 1))
            p.drawLine(QPointF(px, plot.top()), QPointF(px, plot.bottom()))
            p.setPen(QColor("#475569"))
            p.drawText(QRectF(px - 18, plot.bottom() + 4, 36, 18), Qt.AlignmentFlag.AlignCenter, f"{z_deg}°")

        p.drawText(QRectF(plot.left(), plot.bottom() + 23, plot.width(), 18), Qt.AlignmentFlag.AlignCenter, "Zeniittikulma (0° = taivas, 90° = horisontti) · mm")

        # Border
        p.setPen(QPen(QColor("#cbd5e1"), 1))
        p.drawRect(plot)

        # Curves
        series = [
            ("G01 (L1/E1)", self._g01, QColor("#0284c7")),
            ("G02 (L2/E5b)", self._g02, QColor("#16a34a")),
            ("G05 (L5/E5a)", self._g05, QColor("#d97706")),
        ]
        lx = max(plot.left(), plot.right() - 324)
        for label, arr, color in series:
            path = QPainterPath()
            for i, v in enumerate(arr):
                pt = _xy(i, v)
                if i == 0:
                    path.moveTo(pt)
                else:
                    path.lineTo(pt)
            p.setPen(QPen(color, 2.2))
            p.drawPath(path)
            # Dots
            p.setBrush(color)
            for i, v in enumerate(arr):
                p.drawEllipse(_xy(i, v), 2.5, 2.5)
            p.setBrush(Qt.BrushStyle.NoBrush)
            # Legend item
            p.setPen(QPen(color, 3))
            p.drawLine(QPointF(lx, 19), QPointF(lx + 14, 19))
            p.setPen(QColor("#334155"))
            p.drawText(QRectF(lx + 18, 9, 88, 20), Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, label)
            lx += 108


class AntennaCalibrationWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle(APP_TITLE)
        self.resize(1180, 840)

        self._worker: Optional[_CalWorker] = None
        self._last_daily: List[Dict[str, Any]] = []
        self._last_stats: Dict[str, List[float]] = {}
        self._last_res: Dict[str, List[float]] = {}
        self._res_stage: str = "none"  # "none" | "pcv_zero" | "pcv_applied"
        self._g01_pcv: List[float] = [0.0] * 19
        self._g02_pcv: List[float] = [0.0] * 19
        self._g05_pcv: List[float] = [0.0] * 19
        self._updating_pcv_table = False

        self._build_ui()
        self._refresh_inputs_summary()

    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        lay = QVBoxLayout(root)
        lay.setContentsMargins(18, 16, 18, 16)
        lay.setSpacing(12)

        # Header + tool badges
        hdr = QHBoxLayout()
        title_box = QVBoxLayout()
        t_lbl = QLabel(APP_TITLE)
        t_lbl.setObjectName("PageTitle")
        sub_lbl = QLabel("Monen päivän L1/L2/L5 PCO + NOAZI PCV -antennikalibrointi (ANTEX 1.4)")
        sub_lbl.setObjectName("Muted")
        title_box.addWidget(t_lbl)
        title_box.addWidget(sub_lbl)
        hdr.addLayout(title_box, 1)

        for name in ("rnx2rtkp", "convbin"):
            ok = bool(ppk_studio.find_rtklib_binary(name))
            b = QLabel(f"{name}: {'OK' if ok else 'Puuttuu'}")
            b.setObjectName("BadgeOk" if ok else "BadgeErr")
            b.setAlignment(Qt.AlignmentFlag.AlignCenter)
            hdr.addWidget(b, 0, Qt.AlignmentFlag.AlignVCenter)
        atx_ok = bool(cal.get_igs20_atx())
        b_atx = QLabel(f"igs20.atx: {'OK' if atx_ok else 'Puuttuu'}")
        b_atx.setObjectName("BadgeOk" if atx_ok else "BadgeWarn")
        b_atx.setAlignment(Qt.AlignmentFlag.AlignCenter)
        hdr.addWidget(b_atx, 0, Qt.AlignmentFlag.AlignVCenter)
        lay.addLayout(hdr)

        # Input settings card
        cfg_card = QFrame()
        cfg_card.setObjectName("Card")
        grid = QGridLayout(cfg_card)
        grid.setContentsMargins(14, 12, 14, 12)
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(8)

        self.ed_logs = QLineEdit(str(cal.DEFAULT_LOGS_DIR))
        self.ed_logs.setCursorPosition(0)
        self.ed_logs.textChanged.connect(self._refresh_inputs_summary)
        btn_logs = QPushButton("Selaa...")
        btn_logs.setFixedWidth(96)
        btn_logs.clicked.connect(lambda: self._pick_dir(self.ed_logs))

        self.ed_swepos = QLineEdit(str(cal.DEFAULT_SWEPOS_DIR))
        self.ed_swepos.setCursorPosition(0)
        self.ed_swepos.textChanged.connect(self._refresh_swepos_stations)
        btn_swepos = QPushButton("Selaa...")
        btn_swepos.setFixedWidth(96)
        btn_swepos.clicked.connect(lambda: self._pick_dir(self.ed_swepos))

        self.cmb_station = QComboBox()
        self.cmb_station.setMinimumWidth(150)
        self.cmb_station.currentTextChanged.connect(self._refresh_inputs_summary)

        self.ed_rover_ant = QLineEdit("ADVNULLANTENNA  NONE")
        self.ed_out_atx = QLineEdit(str(cal.DEFAULT_ATX_OUT))
        self.ed_out_atx.setCursorPosition(0)
        btn_out = QPushButton("Selaa...")
        btn_out.setFixedWidth(96)
        btn_out.clicked.connect(self._pick_out_atx)

        self.chk_collect_res = QCheckBox("Kerää $SAT-residuaalit (NOAZI PCV)")
        self.chk_collect_res.setChecked(True)
        self.chk_zero_g05_pcv = QCheckBox("Pidä G05 NOAZI = 0.00 (turvallinen, jos tukiasemalla ei ole G05)")
        self.chk_zero_g05_pcv.setChecked(True)

        self.lbl_input_status = QLabel("")
        self.lbl_input_status.setWordWrap(True)
        self.lbl_input_status.setContentsMargins(2, 2, 2, 0)
        self.lbl_input_status.setStyleSheet("color: #475569; font-size: 12px;")

        grid.addWidget(QLabel("Rover .rtcm3 -lokikansio:"), 0, 0)
        grid.addWidget(self.ed_logs, 0, 1)
        grid.addWidget(btn_logs, 0, 2)

        grid.addWidget(QLabel("SWEPOS-tukiasemakansio:"), 1, 0)
        grid.addWidget(self.ed_swepos, 1, 1)
        grid.addWidget(btn_swepos, 1, 2)

        st_row = QHBoxLayout()
        st_row.setSpacing(10)
        st_row.addWidget(self.cmb_station)
        st_row.addSpacing(12)
        st_row.addWidget(QLabel("Rover-antenni (ANTEX):"))
        st_row.addWidget(self.ed_rover_ant, 1)
        grid.addWidget(QLabel("Tukiasema:"), 2, 0)
        grid.addLayout(st_row, 2, 1, 1, 2)

        grid.addWidget(QLabel("Tallennettava .atx:"), 3, 0)
        grid.addWidget(self.ed_out_atx, 3, 1)
        grid.addWidget(btn_out, 3, 2)

        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(2, 0)

        chk_row = QHBoxLayout()
        chk_row.addWidget(self.chk_collect_res)
        chk_row.addWidget(self.chk_zero_g05_pcv)
        chk_row.addStretch(1)
        grid.addLayout(chk_row, 4, 0, 1, 3)
        grid.addWidget(self.lbl_input_status, 5, 0, 1, 3)
        lay.addWidget(cfg_card)

        # PCO controls + action buttons
        act_card = QFrame()
        act_card.setObjectName("Card")
        ac_lay = QVBoxLayout(act_card)
        ac_lay.setContentsMargins(14, 10, 14, 10)
        ac_lay.setSpacing(8)

        pco_row = QHBoxLayout()
        pco_row.addWidget(QLabel("G02 (L2/E5b) PCO mm:"))
        self.sp_g02_n, self.sp_g02_e, self.sp_g02_u = self._make_pco_spins()
        for lbl, sp in (("N", self.sp_g02_n), ("E", self.sp_g02_e), ("U", self.sp_g02_u)):
            pco_row.addWidget(QLabel(lbl))
            pco_row.addWidget(sp)
        pco_row.addSpacing(18)
        pco_row.addWidget(QLabel("G05 (L5/E5a) PCO mm:"))
        self.sp_g05_n, self.sp_g05_e, self.sp_g05_u = self._make_pco_spins()
        for lbl, sp in (("N", self.sp_g05_n), ("E", self.sp_g05_e), ("U", self.sp_g05_u)):
            pco_row.addWidget(QLabel(lbl))
            pco_row.addWidget(sp)
        pco_row.addStretch(1)
        ac_lay.addLayout(pco_row)

        btn_row = QHBoxLayout()
        self.btn_auto = QPushButton("▶ Aja täysi kalibrointi (3 vaihetta)")
        self.btn_auto.setObjectName("PrimaryBtn")
        self.btn_auto.clicked.connect(self._run_full_auto)

        self.btn_p1 = QPushButton("Pass 1: Ratkaise PCO")
        self.btn_p1.clicked.connect(self._run_pass1)

        self.btn_p2 = QPushButton("Pass 2: Kerää PCV (PCO:lla)")
        self.btn_p2.clicked.connect(self._run_pass2)

        self.btn_p3 = QPushButton("Pass 3: Tarkista / Hienosäädä")
        self.btn_p3.clicked.connect(self._run_pass3)

        self.btn_save_atx = QPushButton("Tallenna .atx")
        self.btn_save_atx.setObjectName("SuccessBtn")
        self.btn_save_atx.clicked.connect(self._save_atx)

        self.btn_load_json = QPushButton("Avaa JSON...")
        self.btn_load_json.clicked.connect(self._load_json)

        self.btn_save_json = QPushButton("Tallenna JSON...")
        self.btn_save_json.clicked.connect(self._save_json)

        for b in (self.btn_auto, self.btn_p1, self.btn_p2, self.btn_p3, self.btn_save_atx, self.btn_load_json, self.btn_save_json):
            btn_row.addWidget(b)
        ac_lay.addLayout(btn_row)

        self.pbar = QProgressBar()
        self.pbar.setRange(0, 0)
        self.pbar.setVisible(False)
        ac_lay.addWidget(self.pbar)
        lay.addWidget(act_card)

        # Tabs: Summary / Chart / Log
        self.tabs = QTabWidget()

        tab_res = QWidget()
        tr_lay = QVBoxLayout(tab_res)
        self.lbl_summary = QLabel("Ei vielä kalibrointitulosta. Valitse kansiot ja käynnistä kalibrointi.")
        self.lbl_summary.setWordWrap(True)
        self.lbl_summary.setStyleSheet("color: #0f172a; font-family: monospace; font-size: 12px; padding: 6px 2px;")
        tr_lay.addWidget(self.lbl_summary)

        self.tbl = QTableWidget(0, 8)
        self.tbl.setHorizontalHeaderLabels(["Päivä", "DOY", "G12 (N/E/U)", "E12 (N/E/U)", "GE12 (N/E/U)", "G15 (N/E/U)", "E15 (N/E/U)", "FIX (L1/IF)"])
        self.tbl.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        tr_lay.addWidget(self.tbl, 1)
        self.tabs.addTab(tab_res, "Yhteenveto && Päivät")

        tab_chart = QWidget()
        tc_lay = QVBoxLayout(tab_chart)
        self.chart = PcvChartWidget()
        tc_lay.addWidget(self.chart, 1)
        self.tbl_pcv = QTableWidget(3, 19)
        self.tbl_pcv.setVerticalHeaderLabels(["G01 (mm)", "G02 (mm)", "G05 (mm)"])
        self.tbl_pcv.setHorizontalHeaderLabels([f"{z}°" for z in range(0, 95, 5)])
        self.tbl_pcv.verticalHeader().setMinimumSectionSize(28)
        self.tbl_pcv.verticalHeader().setDefaultSectionSize(32)
        self.tbl_pcv.setFixedHeight(148)
        self.tbl_pcv.setToolTip("Voit muokata NOAZI PCV -arvoja (mm) suoraan taulukosta — käyrä ja tallennettava .atx päivittyvät automaattisesti.")
        self.tbl_pcv.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.tbl_pcv.itemChanged.connect(self._on_pcv_cell_changed)
        tc_lay.addWidget(self.tbl_pcv)
        self.tabs.addTab(tab_chart, "NOAZI PCV -käyrät")

        tab_log = QWidget()
        tl_lay = QVBoxLayout(tab_log)
        self.txt_log = QTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setStyleSheet("font-family: monospace; font-size: 12px;")
        tl_lay.addWidget(self.txt_log)
        self.tabs.addTab(tab_log, "Loki")

        lay.addWidget(self.tabs, 1)

        self._refresh_swepos_stations()
        self._update_pcv_views()

    def _make_pco_spins(self) -> Tuple[QDoubleSpinBox, QDoubleSpinBox, QDoubleSpinBox]:
        spins = []
        for _ in range(3):
            sp = QDoubleSpinBox()
            sp.setRange(-500.0, 500.0)
            sp.setDecimals(2)
            sp.setSingleStep(0.5)
            sp.setMinimumWidth(82)
            spins.append(sp)
        return spins[0], spins[1], spins[2]

    def _get_pco(self) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        return (
            (self.sp_g02_n.value(), self.sp_g02_e.value(), self.sp_g02_u.value()),
            (self.sp_g05_n.value(), self.sp_g05_e.value(), self.sp_g05_u.value()),
        )

    def _set_pco(self, g02: Tuple[float, float, float], g05: Tuple[float, float, float]) -> None:
        for sp, v in zip((self.sp_g02_n, self.sp_g02_e, self.sp_g02_u), g02):
            sp.setValue(round(float(v), 2))
        for sp, v in zip((self.sp_g05_n, self.sp_g05_e, self.sp_g05_u), g05):
            sp.setValue(round(float(v), 2))

    def _pick_dir(self, target: QLineEdit) -> None:
        d = QFileDialog.getExistingDirectory(self, "Valitse kansio", target.text() or str(pathlib.Path.home()))
        if d:
            target.setText(d)

    def _pick_out_atx(self) -> None:
        p, _ = QFileDialog.getSaveFileName(self, "Tallenna ANTEX (.atx)", self.ed_out_atx.text(), "ANTEX (*.atx);;Kaikki (*)")
        if p:
            self.ed_out_atx.setText(p)

    def _refresh_swepos_stations(self) -> None:
        cur = self.cmb_station.currentText()
        st_map = _scan_swepos_stations(pathlib.Path(self.ed_swepos.text().strip()).expanduser())
        self.cmb_station.blockSignals(True)
        self.cmb_station.clear()
        for k in sorted(st_map.keys()):
            self.cmb_station.addItem(k)
        if cur and cur in st_map:
            self.cmb_station.setCurrentText(cur)
        elif "0LUL00SWE" in st_map:
            self.cmb_station.setCurrentText("0LUL00SWE")
        self.cmb_station.blockSignals(False)
        self._refresh_inputs_summary()

    def _refresh_inputs_summary(self) -> None:
        logs_dir = pathlib.Path(self.ed_logs.text().strip()).expanduser()
        swepos_dir = pathlib.Path(self.ed_swepos.text().strip()).expanduser()
        station = self.cmb_station.currentText().strip()
        files, rtcm_yd = _scan_rtcm_days(logs_dir)
        st_map = _scan_swepos_stations(swepos_dir)
        st_yds = set(st_map.get(station, []))
        matched = sorted(set(rtcm_yd.keys()) & st_yds)

        ant, has_g05, matched_ant = _check_base_g05(swepos_dir, station)
        parts = [
            f".rtcm3-lokeja: {len(files)} kpl",
            f"SWEPOS ({station or '-'}): {len(st_yds)} pv",
            f"Yhteisiä kalibrointipäiviä: {len(matched)} pv",
        ]
        if ant:
            parts.append(f"Tukiasema-antenni: {matched_ant} (G05: {'OK' if has_g05 else 'PUUTTUU!'})")
        color = "#b45309" if (ant and not has_g05) else "#475569"
        if ant and not has_g05:
            parts.append("⚠ G05-kalibrointi puuttuu tukiasemalta — pidä 'G05 NOAZI = 0.00' päällä!")
        self.lbl_input_status.setStyleSheet(f"color: {color}; font-size: 12px; font-weight: {'600' if (ant and not has_g05) else '400'};")
        self.lbl_input_status.setText("  ·  ".join(parts))

    def _append_log(self, msg: str) -> None:
        ts = dt.datetime.now().strftime("%H:%M:%S")
        self.txt_log.append(f"[{ts}] {msg}")

    def _set_busy(self, busy: bool) -> None:
        for b in (self.btn_auto, self.btn_p1, self.btn_p2, self.btn_p3, self.btn_save_atx, self.btn_load_json, self.btn_save_json):
            b.setEnabled(not busy)
        self.pbar.setVisible(busy)

    def _validate_inputs(self) -> Optional[Tuple[pathlib.Path, pathlib.Path, str, str]]:
        logs_dir = pathlib.Path(self.ed_logs.text().strip()).expanduser()
        swepos_dir = pathlib.Path(self.ed_swepos.text().strip()).expanduser()
        station = self.cmb_station.currentText().strip()
        rover_ant = self.ed_rover_ant.text().strip() or "ADVNULLANTENNA  NONE"
        if not logs_dir.is_dir():
            QMessageBox.warning(self, APP_TITLE, f"Lokikansiota ei löydy:\n{logs_dir}")
            return None
        if not swepos_dir.is_dir() or not station:
            QMessageBox.warning(self, APP_TITLE, "Valitse kelvollinen SWEPOS-kansio ja tukiasema.")
            return None
        return logs_dir, swepos_dir, station, rover_ant

    def _start_worker(self, fn: Callable[[Callable[[str], None]], Any], on_done: Callable[[Any], None]) -> None:
        if self._worker is not None and self._worker.isRunning():
            return
        self._set_busy(True)
        self.tabs.setCurrentWidget(self.tabs.widget(2))
        self._worker = _CalWorker(fn)
        self._worker.logged.connect(self._append_log)

        def _ok(res: Any) -> None:
            self._set_busy(False)
            on_done(res)

        def _err(msg: str) -> None:
            self._set_busy(False)
            self._append_log(f"VIRHE: {msg}")
            QMessageBox.critical(self, APP_TITLE, f"Kalibrointi epäonnistui:\n{msg}")

        self._worker.succeeded.connect(_ok)
        self._worker.failed.connect(_err)
        self._worker.start()

    def _update_tables_from_results(self, daily: List[Dict[str, Any]], stats: Dict[str, Any]) -> None:
        self._last_daily = daily
        self._last_stats = stats
        self.tbl.setRowCount(len(daily))
        def _fmt(item: Optional[Dict[str, Any]]) -> str:
            if not item:
                return "-"
            n, e, u = item["pco2_minus_1_neu_mm"]
            return f"{n:+.1f} / {e:+.1f} / {u:+.1f}"

        for r, d in enumerate(daily):
            ge = d.get("GE12") or d.get("G12") or {}
            fix_txt = f"{ge.get('fix_l1', '-')} / {ge.get('fix_if', '-')}" if ge else "-"
            vals = [
                d.get("date", ""),
                str(d.get("doy", "")),
                _fmt(d.get("G12")),
                _fmt(d.get("E12")),
                _fmt(d.get("GE12")),
                _fmt(d.get("G15")),
                _fmt(d.get("E15")),
                fix_txt,
            ]
            for c, val in enumerate(vals):
                it = QTableWidgetItem(val)
                it.setFlags(it.flags() & ~Qt.ItemFlag.ItemIsEditable)
                it.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                self.tbl.setItem(r, c, it)

        lines = []
        for tag in ("G12", "E12", "GE12", "G15", "E15", "GE15"):
            valid = [d[tag] for d in daily if d.get(tag) is not None]
            if not valid:
                continue
            ns = [x["pco2_minus_1_neu_mm"][0] for x in valid]
            es = [x["pco2_minus_1_neu_mm"][1] for x in valid]
            us = [x["pco2_minus_1_neu_mm"][2] for x in valid]
            if len(valid) >= 2:
                lines.append(
                    f"{tag:4s} ({len(valid)} pv):  N={statistics.mean(ns):+.2f}±{statistics.stdev(ns):.2f}  "
                    f"E={statistics.mean(es):+.2f}±{statistics.stdev(es):.2f}  "
                    f"U={statistics.mean(us):+.2f}±{statistics.stdev(us):.2f} mm"
                )
            else:
                lines.append(f"{tag:4s} (1 pv):  N={ns[0]:+.2f}  E={es[0]:+.2f}  U={us[0]:+.2f} mm")
        self.lbl_summary.setText("\n".join(lines) if lines else "Ei tuloksia.")
        self.tabs.setCurrentIndex(0)

    def _update_pcv_views(self) -> None:
        self.chart.set_curves(self._g01_pcv, self._g02_pcv, self._g05_pcv)
        self._updating_pcv_table = True
        try:
            for row_idx, arr in enumerate((self._g01_pcv, self._g02_pcv, self._g05_pcv)):
                for col_idx in range(19):
                    val = arr[col_idx] if col_idx < len(arr) else 0.0
                    it = QTableWidgetItem(f"{val:+.2f}")
                    it.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                    self.tbl_pcv.setItem(row_idx, col_idx, it)
        finally:
            self._updating_pcv_table = False

    def _on_pcv_cell_changed(self, item: QTableWidgetItem) -> None:
        if self._updating_pcv_table:
            return
        row, col = item.row(), item.column()
        if not (0 <= row <= 2 and 0 <= col < 19):
            return
        target = (self._g01_pcv, self._g02_pcv, self._g05_pcv)[row]
        try:
            val = _norm_zero(float(item.text().strip().replace(",", ".")))
        except ValueError:
            self._updating_pcv_table = True
            try:
                item.setText(f"{target[col]:+.2f}")
            finally:
                self._updating_pcv_table = False
            return
        target[col] = val
        self._res_stage = "pcv_zero"
        self._updating_pcv_table = True
        try:
            item.setText(f"{val:+.2f}")
        finally:
            self._updating_pcv_table = False
        self.chart.set_curves(self._g01_pcv, self._g02_pcv, self._g05_pcv)

    def closeEvent(self, event: Any) -> None:
        if self._worker is not None and self._worker.isRunning():
            QMessageBox.information(self, APP_TITLE, "Kalibrointi on vielä käynnissä — odota ajon valmistumista ennen sulkemista.")
            event.ignore()
            return
        event.accept()

    def _run_pass1(self) -> None:
        inp = self._validate_inputs()
        if not inp:
            return
        logs_dir, swepos_dir, station, rover_ant = inp

        def task(emit: Callable[[str], None]) -> Dict[str, Any]:
            emit("Pass 1: Ratkaistaan alustava PCO (G02/G05) nollakalibroinnilla...")
            daily, _ = cal.run_all_days(
                lambda w: write_antex_f82(
                    w / "cal.atx", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
                    [0.0] * 19, [0.0] * 19, [0.0] * 19, rover_ant_type=rover_ant,
                ),
                logs_dir=logs_dir,
                swepos_dir=swepos_dir,
                base_station=station,
                collect_residuals=False,
                rover_ant=rover_ant,
            )
            stats = cal.summarize(daily, None)
            return {"daily": daily, "stats": stats}

        def done(res: Dict[str, Any]) -> None:
            self._last_res = {}
            self._res_stage = "none"
            stats = res["stats"]
            g02 = _pick_pco(stats, res["daily"], ("GE12", "G12", "E12"))
            g05 = _pick_pco(stats, res["daily"], ("GE15", "G15", "E15"))
            self._set_pco(g02, g05)
            self._g01_pcv = [0.0] * 19
            self._g02_pcv = [0.0] * 19
            self._g05_pcv = [0.0] * 19
            self._update_pcv_views()
            self._update_tables_from_results(res["daily"], stats)
            self._append_log("Pass 1 valmis! PCO-arvot täytetty. Aja seuraavaksi Pass 2 puhtaiden $SAT-residuaalien ja PCV:n laskentaan.")

        self._start_worker(task, done)

    def _run_pass2(self) -> None:
        inp = self._validate_inputs()
        if not inp:
            return
        logs_dir, swepos_dir, station, rover_ant = inp
        g02_cur, g05_cur = self._get_pco()
        zero_g05 = self.chk_zero_g05_pcv.isChecked()
        collect_res = self.chk_collect_res.isChecked()

        def task(emit: Callable[[str], None]) -> Dict[str, Any]:
            emit("Pass 2: Kerätään puhtaat $SAT-residuaalit PCO paikallaan (PCV = 0)...")
            daily, res_agg = cal.run_all_days(
                lambda w: write_antex_f82(
                    w / "cal.atx", (0.0, 0.0, 0.0), g02_cur, g05_cur,
                    [0.0] * 19, [0.0] * 19, [0.0] * 19, rover_ant_type=rover_ant,
                ),
                logs_dir=logs_dir,
                swepos_dir=swepos_dir,
                base_station=station,
                collect_residuals=collect_res,
                rover_ant=rover_ant,
            )
            stats = cal.summarize(daily, res_agg if collect_res else None)
            rdict = res_agg_to_dict(res_agg)
            g01_p, g02_p, g05_p = compute_pcv_from_res_dict(rdict, scale=-1.0) if collect_res else ([0.0] * 19, [0.0] * 19, [0.0] * 19)
            if zero_g05:
                g05_p = [0.0] * 19
            return {"daily": daily, "stats": stats, "res": rdict, "g01_pcv": g01_p, "g02_pcv": g02_p, "g05_pcv": g05_p}

        def done(res: Dict[str, Any]) -> None:
            self._g01_pcv, self._g02_pcv, self._g05_pcv = res["g01_pcv"], res["g02_pcv"], res["g05_pcv"]
            if res["res"]:
                self._last_res = res["res"]
                self._res_stage = "pcv_zero"
            else:
                self._res_stage = "none"
            self._update_pcv_views()
            self._update_tables_from_results(res["daily"], res["stats"])
            self._append_log("Pass 2 valmis! Puhtaat NOAZI PCV -käyrät sovitettu. Aja Pass 3 tarkistukseen / hienosäätöön.")

        self._start_worker(task, done)

    def _run_pass3(self) -> None:
        inp = self._validate_inputs()
        if not inp:
            return
        logs_dir, swepos_dir, station, rover_ant = inp
        g02_cur, g05_cur = self._get_pco()
        zero_g05 = self.chk_zero_g05_pcv.isChecked()
        do_refine = self._res_stage == "pcv_applied" and bool(self._last_res)
        if do_refine:
            # Apply damped Newton update (-0.6x) using post-PCV remaining residuals
            d1, d2, d5 = compute_pcv_from_res_dict(self._last_res, scale=-0.6)
            new_g01 = [_norm_zero(a + b) for a, b in zip(self._g01_pcv, d1)]
            new_g02 = [_norm_zero(a + b) for a, b in zip(self._g02_pcv, d2)]
            new_g05 = [0.0] * 19 if zero_g05 else [_norm_zero(a + b) for a, b in zip(self._g05_pcv, d5)]
            mode_lbl = "Hienosäätö (-0.6×)"
        else:
            # First verification pass after Pass 2 (or after manual PCV edit) — do NOT double-apply Pass 2 residuals
            new_g01 = list(self._g01_pcv)
            new_g02 = list(self._g02_pcv)
            new_g05 = [0.0] * 19 if zero_g05 else list(self._g05_pcv)
            mode_lbl = "Tarkistusajo"

        def task(emit: Callable[[str], None]) -> Dict[str, Any]:
            emit(f"Pass 3 ({mode_lbl}): PCO + NOAZI PCV -kalibroinnilla...")
            daily, res_agg = cal.run_all_days(
                lambda w: write_antex_f82(
                    w / "cal.atx", (0.0, 0.0, 0.0), g02_cur, g05_cur,
                    new_g01, new_g02, new_g05, rover_ant_type=rover_ant,
                ),
                logs_dir=logs_dir,
                swepos_dir=swepos_dir,
                base_station=station,
                collect_residuals=True,
                rover_ant=rover_ant,
            )
            stats = cal.summarize(daily, res_agg)
            return {"daily": daily, "stats": stats, "res": res_agg_to_dict(res_agg)}

        def done(res: Dict[str, Any]) -> None:
            self._g01_pcv, self._g02_pcv, self._g05_pcv = new_g01, new_g02, new_g05
            self._last_res = res["res"]
            self._res_stage = "pcv_applied" if res["res"] else "none"
            self._update_pcv_views()
            self._update_tables_from_results(res["daily"], res["stats"])
            self._append_log(f"Pass 3 ({mode_lbl}) valmis! Tarkista jäännös-PCO ja tallenna lopullinen .atx.")

        self._start_worker(task, done)

    def _run_full_auto(self) -> None:
        inp = self._validate_inputs()
        if not inp:
            return
        logs_dir, swepos_dir, station, rover_ant = inp
        zero_g05 = self.chk_zero_g05_pcv.isChecked()

        def task(emit: Callable[[str], None]) -> Dict[str, Any]:
            emit("=== Täysi kalibrointi: Vaihe 1/3 (Ratkaistaan PCO nollakalibroinnilla) ===")
            d1, _ = cal.run_all_days(
                lambda w: write_antex_f82(
                    w / "cal.atx", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
                    [0.0] * 19, [0.0] * 19, [0.0] * 19, rover_ant_type=rover_ant,
                ),
                logs_dir=logs_dir,
                swepos_dir=swepos_dir,
                base_station=station,
                collect_residuals=False,
                rover_ant=rover_ant,
            )
            s1 = cal.summarize(d1, None)
            g02 = _pick_pco(s1, d1, ("GE12", "G12", "E12"))
            g05 = _pick_pco(s1, d1, ("GE15", "G15", "E15"))

            emit(f"=== Vaihe 2/3: Kerätään puhtaat $SAT-residuaalit (G02={[round(x,2) for x in g02]}, G05={[round(x,2) for x in g05]}, PCV=0) ===")
            d2, r2 = cal.run_all_days(
                lambda w: write_antex_f82(
                    w / "cal.atx", (0.0, 0.0, 0.0), g02, g05,
                    [0.0] * 19, [0.0] * 19, [0.0] * 19, rover_ant_type=rover_ant,
                ),
                logs_dir=logs_dir,
                swepos_dir=swepos_dir,
                base_station=station,
                collect_residuals=True,
                rover_ant=rover_ant,
            )
            cal.summarize(d2, r2)
            g01_pcv, g02_pcv, g05_pcv = compute_pcv_from_res_dict(res_agg_to_dict(r2), scale=-1.0)
            if zero_g05:
                g05_pcv = [0.0] * 19

            emit("=== Vaihe 3/4: PCO:n uudelleensovitus NOAZI PCV -käyrien kanssa (estää tuplalaskennan) ===")
            d3, r3 = cal.run_all_days(
                lambda w: write_antex_f82(
                    w / "cal.atx", (0.0, 0.0, 0.0), g02, g05,
                    g01_pcv, g02_pcv, g05_pcv, rover_ant_type=rover_ant,
                ),
                logs_dir=logs_dir,
                swepos_dir=swepos_dir,
                base_station=station,
                collect_residuals=True,
                rover_ant=rover_ant,
            )
            cal.summarize(d3, r3)
            _, deltas3 = cal._warn_or_format_convergence(d3, g02, None, g05, None)
            if "G02" in deltas3:
                g02 = cal._add_pco(g02, deltas3["G02"])
            if "G05" in deltas3:
                g05 = cal._add_pco(g05, deltas3["G05"])

            emit(f"=== Vaihe 4/4: Loppuvarmistus (G02={[round(x,2) for x in g02]}, G05={[round(x,2) for x in g05]} + NOAZI PCV) ===")
            d4, r4 = cal.run_all_days(
                lambda w: write_antex_f82(
                    w / "cal.atx", (0.0, 0.0, 0.0), g02, g05,
                    g01_pcv, g02_pcv, g05_pcv, rover_ant_type=rover_ant,
                ),
                logs_dir=logs_dir,
                swepos_dir=swepos_dir,
                base_station=station,
                collect_residuals=True,
                rover_ant=rover_ant,
            )
            s4 = cal.summarize(d4, r4)
            cal._warn_or_format_convergence(d4, g02, None, g05, None)
            return {
                "g02": g02,
                "g05": g05,
                "g01_pcv": g01_pcv,
                "g02_pcv": g02_pcv,
                "g05_pcv": g05_pcv,
                "daily": d4,
                "stats": s4,
                "res": res_agg_to_dict(r4),
            }

        def done(res: Dict[str, Any]) -> None:
            self._set_pco(res["g02"], res["g05"])
            self._g01_pcv = res["g01_pcv"]
            self._g02_pcv = res["g02_pcv"]
            self._g05_pcv = res["g05_pcv"]
            self._last_res = res["res"]
            self._res_stage = "pcv_applied" if res["res"] else "none"
            self._update_pcv_views()
            self._update_tables_from_results(res["daily"], res["stats"])
            self._append_log("Täysi 4-vaiheinen kalibrointi valmis (PCO uudelleensovitettu NOAZI:n kanssa)! Tarkista konvergenssi lokista ja paina 'Tallenna .atx'.")

        self._start_worker(task, done)

    def _save_atx(self) -> None:
        out_path = pathlib.Path(self.ed_out_atx.text().strip()).expanduser()
        if not out_path.name:
            return
        g02, g05 = self._get_pco()
        rover_ant = self.ed_rover_ant.text().strip() or "ADVNULLANTENNA  NONE"
        n_days = len(self._last_daily)
        method_lbl = f"CAL-{n_days}D" if n_days > 0 else "MULTI-DAY-CAL"
        try:
            write_antex_f82(
                out_path,
                (0.0, 0.0, 0.0),
                g02,
                g05,
                self._g01_pcv,
                self._g02_pcv,
                self._g05_pcv,
                rover_ant_type=rover_ant,
                method_label=method_lbl,
            )
            for k in [k for k in ppk_studio._ATX_ANTENNA_CACHE if isinstance(k, tuple) and k[0] == str(out_path)]:
                ppk_studio._ATX_ANTENNA_CACHE.pop(k, None)
            self._append_log(f"Tallennettu ANTEX 1.4 -yhteensopiva tiedosto: {out_path}")
            QMessageBox.information(self, APP_TITLE, f"Kalibroitu .atx tallennettu:\n{out_path}")
        except Exception as exc:
            QMessageBox.critical(self, APP_TITLE, f"Tallennus epäonnistui:\n{exc}")

    def _save_json(self) -> None:
        p, _ = QFileDialog.getSaveFileName(self, "Tallenna kalibrointidata JSON", str(ppk_studio.WORK_DIR / "ant_cal.json"), "JSON (*.json)")
        if not p:
            return
        g02, g05 = self._get_pco()
        payload = {
            "g02_neu_mm": list(g02),
            "g05_neu_mm": list(g05),
            "g01_pcv": self._g01_pcv,
            "g02_pcv": self._g02_pcv,
            "g05_pcv": self._g05_pcv,
            "daily": self._last_daily,
            "stats": {k: list(v) for k, v in self._last_stats.items()},
            "res": self._last_res,
            "res_stage": self._res_stage,
        }
        pathlib.Path(p).write_text(json.dumps(payload, indent=2), encoding="utf-8")
        self._append_log(f"Tallennettu JSON: {p}")

    def _load_json(self) -> None:
        p, _ = QFileDialog.getOpenFileName(self, "Avaa kalibrointidata JSON", str(ppk_studio.WORK_DIR), "JSON (*.json)")
        if not p:
            return
        try:
            data = json.loads(pathlib.Path(p).read_text(encoding="utf-8"))
            self._last_res = data.get("res") or {}
            daily_in = data.get("daily") or []
            stats_in = data.get("stats") or {}
            if "g02_neu_mm" in data and "g05_neu_mm" in data:
                self._set_pco(tuple(data["g02_neu_mm"]), tuple(data["g05_neu_mm"]))
            else:
                g02 = _pick_pco(stats_in, daily_in, ("GE12", "G12", "E12"))
                g05 = _pick_pco(stats_in, daily_in, ("GE15", "G15", "E15"))
                self._set_pco(g02, g05)
            if "g01_pcv" in data:
                self._g01_pcv = list(data["g01_pcv"])
                self._g02_pcv = list(data.get("g02_pcv") or [0.0] * 19)
                self._g05_pcv = list(data.get("g05_pcv") or [0.0] * 19)
                has_pcv = any(abs(v) > 0.0 for v in self._g01_pcv + self._g02_pcv + self._g05_pcv)
                self._res_stage = data.get("res_stage") or (("pcv_applied" if has_pcv else "pcv_zero") if self._last_res else "none")
            elif self._last_res:
                g01_p, g02_p, g05_p = compute_pcv_from_res_dict(self._last_res, scale=-1.0)
                self._g01_pcv, self._g02_pcv = g01_p, g02_p
                self._g05_pcv = [0.0] * 19 if self.chk_zero_g05_pcv.isChecked() else g05_p
                self._res_stage = "pcv_zero"
            else:
                self._res_stage = "none"
            self._update_pcv_views()
            self._update_tables_from_results(daily_in, stats_in)
            self._append_log(f"Avattu JSON: {p}")
        except Exception as exc:
            QMessageBox.critical(self, APP_TITLE, f"JSON-tiedoston lukeminen epäonnistui:\n{exc}")


def main() -> None:
    app = QApplication(sys.argv)
    app.setStyleSheet(ppk_studio.QSS)
    win = AntennaCalibrationWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
