#!/usr/bin/env python3
"""
GNSS PPK Studio — Cross-platform (Windows / Linux / macOS) modern desktop
application for GNSS static post-processing (RTKLIB), SWEPOS Open FTP,
Finnish MML RINEX .zip packages, and NTRIP stream recording (str2str).
"""

from __future__ import annotations

import argparse
import base64
import concurrent.futures
import csv
import datetime as dt
import ftplib
import gzip
import json
import math
import os
import pathlib
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.request
import zipfile
from typing import Any, Callable, Dict, List, Optional, Tuple

from PyQt6.QtCore import QObject, QPointF, QRectF, QThread, QTimer, Qt, pyqtSignal
from PyQt6.QtGui import (
    QColor,
    QDragEnterEvent,
    QDropEvent,
    QFont,
    QMouseEvent,
    QPainter,
    QPainterPath,
    QPaintEvent,
    QPen,
    QPixmap,
)
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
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
    QScrollArea,
    QStackedWidget,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QTextEdit,
    QToolTip,
    QVBoxLayout,
    QWidget,
)


APP_TITLE = "GNSS PPK Studio"
WORK_DIR = pathlib.Path.home() / "gnss_ppk_studio"
CONFIG_PATH = WORK_DIR / "config.json"


# ---------------------------------------------------------------------------
# Persistent local configuration (stored only on user's machine)
# ---------------------------------------------------------------------------
DEFAULT_CONFIG: Dict[str, Any] = {
    "ntrip_host": "",
    "ntrip_port": "2101",
    "ntrip_mount": "",
    "ntrip_user": "",
    "ntrip_pass": "",
    "ntrip_dir": str(WORK_DIR / "recordings"),
    "ntrip_file": "stream.rtcm3",
    "ntrip_daily": False,
    "ntrip_gga": False,
    "ntrip_lat": "0.0",
    "ntrip_lon": "0.0",
    "ntrip_hgt": "0.0",
    "ftp_host": "swepos-open.lantmateriet.se",
    "ftp_user": "",
    "ftp_pass": "",
    "ftp_station": "0LUL00SWE",
    "ftp_year": str(dt.datetime.now(dt.timezone.utc).year),
    "ftp_doy": "",
    "rover_path": "",
    "base_paths": [],
    "nav_paths": [],
    "ppk_systems": "G,E",
    "ppk_mask": "15",
    "ppk_tr": "",
    "ppk_delta_h": True,
    "ppk_extra_dh": "0.0",
    "ppk_atmo": "Auto",
    "ppk_atx_path": "",
    "ppk_cores": "Auto (moniydin)",
    "ppk_cycle_min": "30 min",
}


def load_config() -> Dict[str, Any]:
    cfg = dict(DEFAULT_CONFIG)
    try:
        if CONFIG_PATH.is_file():
            data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                cfg.update(data)
    except Exception:
        pass
    return cfg


def save_config(cfg: Dict[str, Any]) -> None:
    try:
        WORK_DIR.mkdir(parents=True, exist_ok=True)
        CONFIG_PATH.write_text(json.dumps(cfg, indent=2, ensure_ascii=False), encoding="utf-8")
        if os.name != "nt":
            os.chmod(CONFIG_PATH, 0o600)
    except Exception:
        pass


# ---------------------------------------------------------------------------
# Geodesy helpers (WGS84 / GRS80)
# ---------------------------------------------------------------------------
_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)


def ecef_to_llh(x: float, y: float, z: float) -> Tuple[float, float, float]:
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - _WGS84_E2))
    for _ in range(8):
        sin_lat = math.sin(lat)
        n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
        h = p / max(math.cos(lat), 1e-12) - n
        lat = math.atan2(z, p * (1.0 - _WGS84_E2 * n / max(n + h, 1e-12)))
    sin_lat = math.sin(lat)
    n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
    h = p / max(math.cos(lat), 1e-12) - n
    return math.degrees(lat), math.degrees(lon), h


def apply_enu_offset_to_ecef(
    x: float, y: float, z: float, de: float, dn: float, du: float
) -> Tuple[float, float, float]:
    lat_deg, lon_deg, _ = ecef_to_llh(x, y, z)
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sl, cl = math.sin(lat), math.cos(lat)
    so, co = math.sin(lon), math.cos(lon)
    dx = -so * de - sl * co * dn + cl * co * du
    dy = co * de - sl * so * dn + cl * so * du
    dz = cl * dn + sl * du
    return x + dx, y + dy, z + dz


def ecef_diff_to_enu(
    x_ref: float, y_ref: float, z_ref: float, x: float, y: float, z: float
) -> Tuple[float, float, float]:
    lat_deg, lon_deg, _ = ecef_to_llh(x_ref, y_ref, z_ref)
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    dx, dy, dz = x - x_ref, y - y_ref, z - z_ref
    sl, cl = math.sin(lat), math.cos(lat)
    so, co = math.sin(lon), math.cos(lon)
    e = -so * dx + co * dy
    n = -sl * co * dx - sl * so * dy + cl * dz
    u = cl * co * dx + cl * so * dy + sl * dz
    return e, n, u


def ecef_cov_to_enu_sd(
    lat_deg: float,
    lon_deg: float,
    sdx: float,
    sdy: float,
    sdz: float,
    sdxy: float = 0.0,
    sdyz: float = 0.0,
    sdzx: float = 0.0,
) -> Tuple[float, float, float]:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sl, cl = math.sin(lat), math.cos(lat)
    so, co = math.sin(lon), math.cos(lon)
    cxx = sdx * sdx
    cyy = sdy * sdy
    czz = sdz * sdz
    cxy = math.copysign(sdxy * sdxy, sdxy)
    cyz = math.copysign(sdyz * sdyz, sdyz)
    czx = math.copysign(sdzx * sdzx, sdzx)

    def _proj(vx: float, vy: float, vz: float) -> float:
        var = (
            vx * vx * cxx
            + vy * vy * cyy
            + vz * vz * czz
            + 2.0 * (vx * vy * cxy + vy * vz * cyz + vx * vz * czx)
        )
        return math.sqrt(max(0.0, var))

    sde = _proj(-so, co, 0.0)
    sdn = _proj(-sl * co, -sl * so, cl)
    sdu = _proj(cl * co, cl * so, sl)
    return sdn, sde, sdu


# ---------------------------------------------------------------------------
# RTKLIB binary discovery
# ---------------------------------------------------------------------------
def find_rtklib_binary(name: str, custom_dir: Optional[str] = None) -> Optional[str]:
    exe_names = [f"{name}.exe", name] if os.name == "nt" else [name]
    search_dirs: List[pathlib.Path] = []
    if custom_dir:
        search_dirs.append(pathlib.Path(custom_dir).expanduser())
    if getattr(sys, "frozen", False):
        exe_dir = pathlib.Path(sys.executable).resolve().parent
        search_dirs.extend([exe_dir / "bin", exe_dir])
        meipass = getattr(sys, "_MEIPASS", None)
        if meipass:
            search_dirs.extend([pathlib.Path(meipass) / "bin", pathlib.Path(meipass)])
    here = pathlib.Path(__file__).resolve().parent
    search_dirs.extend(
        [
            here / "bin",
            here.parent / "bin",
            WORK_DIR / "bin",
            pathlib.Path.home() / "Documents" / "RTKLIB" / "app" / "consapp" / name / "gcc",
            pathlib.Path.home() / "RTKLIB" / "app" / "consapp" / name / "gcc",
            pathlib.Path("/usr/local/bin"),
            pathlib.Path("/usr/bin"),
        ]
    )
    for d in search_dirs:
        for exe in exe_names:
            cand = d / exe
            if cand.is_file() and (os.name == "nt" or os.access(cand, os.X_OK)):
                return str(cand)
    for exe in exe_names:
        found = shutil.which(exe)
        if found:
            return found
    return None


def find_antenna_atx(custom_path: Optional[str] = None) -> Optional[str]:
    """Locate IGS/RTKLIB ANTEX (.atx) antenna phase center calibration file."""
    cands: List[pathlib.Path] = []
    if custom_path:
        cands.append(pathlib.Path(custom_path).expanduser())
    if getattr(sys, "frozen", False):
        exe_dir = pathlib.Path(sys.executable).resolve().parent
        cands.extend([exe_dir / "bin" / "igs14.atx", exe_dir / "igs14.atx"])
        meipass = getattr(sys, "_MEIPASS", None)
        if meipass:
            cands.extend([pathlib.Path(meipass) / "bin" / "igs14.atx", pathlib.Path(meipass) / "igs14.atx"])
    here = pathlib.Path(__file__).resolve().parent
    cands.extend(
        [
            here / "bin" / "igs14.atx",
            here / "igs14.atx",
            WORK_DIR / "igs14.atx",
            pathlib.Path.home() / "Documents" / "RTKLIB" / "data" / "ant" / "igs14.atx",
            pathlib.Path.home() / "RTKLIB" / "data" / "ant" / "igs14.atx",
        ]
    )
    for c in cands:
        if c.is_file():
            return str(c)
    return None


# ---------------------------------------------------------------------------
# Archive & CRINEX helpers
# ---------------------------------------------------------------------------
class _DiffArc:
    __slots__ = ("order", "state")

    def __init__(self) -> None:
        self.order = 0
        self.state: List[int] = []

    def reset(self, order: int, first_val: int) -> int:
        self.order = order
        self.state = [first_val]
        return first_val

    def step(self, delta: int) -> int:
        if self.order == 0 or not self.state:
            return delta
        n = len(self.state)
        if n < self.order:
            new_state = [delta]
            for prev in self.state:
                new_state.append(new_state[-1] + prev)
            self.state = new_state
            return self.state[-1]
        cur = delta
        for i in range(len(self.state)):
            cur = cur + self.state[i]
            self.state[i] = cur
        return cur


def _split_crx_tokens(line: str, n_obs: int) -> Tuple[List[str], str]:
    tokens: List[str] = []
    i = 0
    length = len(line)
    for _ in range(n_obs):
        if i >= length:
            tokens.append("")
            continue
        if line[i] == " ":
            tokens.append("")
            i += 1
            continue
        j = line.find(" ", i)
        if j == -1:
            tokens.append(line[i:])
            i = length
        else:
            tokens.append(line[i:j])
            i = j + 1
    flags = line[i:] if i < length else ""
    return tokens, flags


def _update_char_diff(prev: str, diff_line: str) -> str:
    out = list(prev)
    if len(diff_line) > len(out):
        out.extend([" "] * (len(diff_line) - len(out)))
    for idx, ch in enumerate(diff_line):
        if ch == "&":
            out[idx] = " "
        elif ch != " ":
            out[idx] = ch
    return "".join(out).rstrip()


def decompress_crx_text(crx_text: str) -> str:
    lines = crx_text.splitlines()
    if not lines or "COMPACT RINEX FORMAT" not in lines[0]:
        return crx_text

    is_crx3 = lines[0][:20].strip().startswith("3")
    out_lines: List[str] = []
    sys_obs_counts: Dict[str, int] = {}
    rinex_obs_count_v2 = 0
    idx = 0
    n_lines = len(lines)

    while idx < n_lines:
        line = lines[idx]
        idx += 1
        label = line[60:80].strip() if len(line) >= 60 else ""
        if label in ("CRINEX VERS   / TYPE", "CRINEX PROG / DATE"):
            continue
        out_lines.append(line)
        if label == "SYS / # / OBS TYPES" and line[0] != " ":
            sys_obs_counts[line[0]] = int(line[3:6].strip())
        elif label == "# / TYPES OF OBSERV" and line[:6].strip():
            rinex_obs_count_v2 = int(line[:6].strip())
        if label == "END OF HEADER":
            break

    epoch_buf = ""
    clk_arc = _DiffArc()
    obs_arcs: Dict[str, List[_DiffArc]] = {}
    flag_bufs: Dict[str, str] = {}

    while idx < n_lines:
        ep_line = lines[idx]
        idx += 1
        if not ep_line.strip():
            continue

        if is_crx3:
            if ep_line.startswith(">"):
                epoch_buf = ep_line
                obs_arcs.clear()
                flag_bufs.clear()
            else:
                epoch_buf = _update_char_diff(epoch_buf, ep_line)
            ep_flag = int(epoch_buf[31:32].strip() or "0")
            n_sats = int(epoch_buf[32:35].strip() or "0")
            sat_str = epoch_buf[41:]
            sats = [sat_str[k : k + 3] for k in range(0, min(len(sat_str), n_sats * 3), 3)]

            clk_str = ""
            if idx < n_lines:
                clk_line = lines[idx]
                idx += 1
                if clk_line.strip():
                    if "&" in clk_line:
                        ord_s, val_s = clk_line.split("&", 1)
                        c_val = clk_arc.reset(int(ord_s.strip() or "0"), int(val_s.strip()))
                    else:
                        c_val = clk_arc.step(int(clk_line.strip()))
                    clk_str = f"{c_val / 1e12:15.12f}"

            if ep_flag >= 2:
                out_lines.append(epoch_buf[:35].ljust(41) + clk_str)
                for _ in range(n_sats):
                    if idx < n_lines:
                        out_lines.append(lines[idx])
                        idx += 1
                continue

            out_ep = epoch_buf[:35]
            if clk_str:
                out_ep = out_ep.ljust(41) + clk_str
            out_lines.append(out_ep)

            for sat in sats:
                if idx >= n_lines:
                    break
                obs_line = lines[idx]
                idx += 1
                n_obs = sys_obs_counts.get(sat[0], 0)
                arcs = obs_arcs.setdefault(sat, [_DiffArc() for _ in range(n_obs)])
                tokens, raw_flags = _split_crx_tokens(obs_line, n_obs)
                prev_flags = flag_bufs.get(sat, " " * (2 * n_obs))
                cur_flags = _update_char_diff(prev_flags, raw_flags).ljust(2 * n_obs)
                flag_bufs[sat] = cur_flags

                parts = [sat]
                for k in range(n_obs):
                    tok = tokens[k] if k < len(tokens) else ""
                    if not tok:
                        parts.append(" " * 16)
                        continue
                    if "&" in tok:
                        ord_s, val_s = tok.split("&", 1)
                        val = arcs[k].reset(int(ord_s or "0"), int(val_s))
                    else:
                        val = arcs[k].step(int(tok))
                    lli = cur_flags[2 * k] if 2 * k < len(cur_flags) else " "
                    ssi = cur_flags[2 * k + 1] if 2 * k + 1 < len(cur_flags) else " "
                    parts.append(f"{val / 1000.0:14.3f}{lli}{ssi}")
                out_lines.append("".join(parts).rstrip())
        else:
            if ep_line.startswith("&"):
                epoch_buf = " " + ep_line[1:]
                obs_arcs.clear()
                flag_bufs.clear()
            else:
                epoch_buf = _update_char_diff(epoch_buf, ep_line)
            n_sats = int(epoch_buf[29:32].strip() or "0")
            sat_str = epoch_buf[32:]
            sats = [sat_str[k : k + 3] for k in range(0, min(len(sat_str), n_sats * 3), 3)]
            if idx < n_lines:
                clk_line = lines[idx]
                idx += 1
                if clk_line.strip():
                    if "&" in clk_line:
                        ord_s, val_s = clk_line.split("&", 1)
                        clk_arc.reset(int(ord_s.strip() or "0"), int(val_s.strip()))
                    else:
                        clk_arc.step(int(clk_line.strip()))
            out_lines.append(epoch_buf[:32] + "".join(sats[:12]))
            for off in range(12, len(sats), 12):
                out_lines.append(" " * 32 + "".join(sats[off : off + 12]))
            n_obs = rinex_obs_count_v2
            for sat in sats:
                if idx >= n_lines:
                    break
                obs_line = lines[idx]
                idx += 1
                arcs = obs_arcs.setdefault(sat, [_DiffArc() for _ in range(n_obs)])
                tokens, raw_flags = _split_crx_tokens(obs_line, n_obs)
                prev_flags = flag_bufs.get(sat, " " * (2 * n_obs))
                cur_flags = _update_char_diff(prev_flags, raw_flags).ljust(2 * n_obs)
                flag_bufs[sat] = cur_flags
                fields: List[str] = []
                for k in range(n_obs):
                    tok = tokens[k] if k < len(tokens) else ""
                    if not tok:
                        fields.append(" " * 16)
                    else:
                        if "&" in tok:
                            ord_s, val_s = tok.split("&", 1)
                            val = arcs[k].reset(int(ord_s or "0"), int(val_s))
                        else:
                            val = arcs[k].step(int(tok))
                        lli = cur_flags[2 * k] if 2 * k < len(cur_flags) else " "
                        ssi = cur_flags[2 * k + 1] if 2 * k + 1 < len(cur_flags) else " "
                        fields.append(f"{val / 1000.0:14.3f}{lli}{ssi}")
                for off in range(0, len(fields), 5):
                    out_lines.append("".join(fields[off : off + 5]).rstrip())

    return "\n".join(out_lines) + "\n"


def is_nav_file(path: pathlib.Path) -> bool:
    return bool(re.search(r"(\.nav$|\.rx[nglfp]$|_[gercjm]n\.rnx$|\.\d{2}[nglp]$)", path.name.lower()))


def is_ignored_file(path: pathlib.Path) -> bool:
    return path.suffix.lower() in (".lrx", ".txt", ".log", ".md", ".pdf", ".xml", ".json", ".tag")


def prepare_rinex_file(src_path: pathlib.Path, out_dir: pathlib.Path) -> List[pathlib.Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    name = src_path.name
    lower = name.lower()

    if lower.endswith(".zip"):
        extracted: List[pathlib.Path] = []
        with zipfile.ZipFile(src_path, "r") as zf:
            for member in zf.namelist():
                norm = member.replace("\\", "/")
                if norm.endswith("/") or not norm.strip("/"):
                    continue
                fname = norm.split("/")[-1]
                target = out_dir / fname
                with zf.open(member) as fin, open(target, "wb") as fout:
                    shutil.copyfileobj(fin, fout)
                if not is_ignored_file(target):
                    extracted.extend(prepare_rinex_file(target, out_dir))
        return extracted

    if lower.endswith(".gz"):
        inner_name = name[:-3]
        dest = out_dir / inner_name
        with gzip.open(src_path, "rb") as fin, open(dest, "wb") as fout:
            shutil.copyfileobj(fin, fout)
        src_path = dest
        lower = inner_name.lower()

    with open(src_path, "r", encoding="utf-8", errors="replace") as f:
        head = f.readline()
    if "COMPACT RINEX FORMAT" in head or lower.endswith(".crx"):
        text = src_path.read_text(encoding="utf-8", errors="replace")
        rnx_text = decompress_crx_text(text)
        rnx_name = re.sub(r"\.crx$", ".rnx", src_path.name, flags=re.IGNORECASE)
        if rnx_name == src_path.name:
            rnx_name = src_path.name + ".rnx"
        rnx_path = out_dir / rnx_name
        rnx_path.write_text(rnx_text, encoding="utf-8")
        return [rnx_path]

    return [src_path]


# ---------------------------------------------------------------------------
# RINEX & RTCM3 inspection
# ---------------------------------------------------------------------------
def parse_rinex_header(path: pathlib.Path) -> Dict[str, Any]:
    info: Dict[str, Any] = {
        "path": str(path),
        "marker_name": "",
        "receiver": "",
        "antenna": "",
        "approx_xyz": None,
        "approx_llh": None,
        "delta_hen": [0.0, 0.0, 0.0],
        "first_obs": None,
        "last_obs": None,
        "rinex_type": "",
    }
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for _ in range(300):
                line = f.readline()
                if not line:
                    break
                label = line[60:80].strip() if len(line) >= 60 else ""
                if label == "RINEX VERSION / TYPE":
                    info["rinex_type"] = line[20:40].strip()
                elif label == "MARKER NAME":
                    info["marker_name"] = line[:60].strip()
                elif label == "REC # / TYPE / VERS":
                    info["receiver"] = line[20:60].strip()
                elif label == "ANT # / TYPE":
                    info["antenna"] = line[20:60].strip()
                elif label == "APPROX POSITION XYZ":
                    parts = line[:60].split()
                    if len(parts) >= 3:
                        xyz = [float(parts[0]), float(parts[1]), float(parts[2])]
                        info["approx_xyz"] = xyz
                        if any(abs(v) > 1.0 for v in xyz):
                            lat, lon, h = ecef_to_llh(*xyz)
                            info["approx_llh"] = [round(lat, 9), round(lon, 9), round(h, 4)]
                elif label == "ANTENNA: DELTA H/E/N":
                    parts = line[:60].split()
                    if len(parts) >= 3:
                        info["delta_hen"] = [float(parts[0]), float(parts[1]), float(parts[2])]
                elif label == "TIME OF FIRST OBS":
                    parts = line[:43].split()
                    if len(parts) >= 6:
                        info["first_obs"] = (
                            f"{int(parts[0]):04d}-{int(parts[1]):02d}-{int(parts[2]):02d} "
                            f"{int(parts[3]):02d}:{int(parts[4]):02d}:{int(float(parts[5])):02d}"
                        )
                elif label == "TIME OF LAST OBS":
                    parts = line[:43].split()
                    if len(parts) >= 6:
                        info["last_obs"] = (
                            f"{int(parts[0]):04d}-{int(parts[1]):02d}-{int(parts[2]):02d} "
                            f"{int(parts[3]):02d}:{int(parts[4]):02d}:{int(float(parts[5])):02d}"
                        )
                elif label == "END OF HEADER":
                    break

        # If TIME OF LAST OBS wasn't in header, scan file tail for last epoch line
        if not info["last_obs"] and path.is_file():
            sz = path.stat().st_size
            with open(path, "rb") as fb:
                fb.seek(max(0, sz - 16384))
                tail = fb.read().decode("utf-8", errors="replace")
            matches = re.findall(
                r"^>\s*(\d{4})\s+(\d{1,2})\s+(\d{1,2})\s+(\d{1,2})\s+(\d{1,2})\s+([\d.]+)",
                tail,
                flags=re.MULTILINE,
            )
            if matches:
                y, mo, d, h, mi, s = matches[-1]
                info["last_obs"] = (
                    f"{int(y):04d}-{int(mo):02d}-{int(d):02d} "
                    f"{int(h):02d}:{int(mi):02d}:{int(float(s)):02d}"
                )
    except Exception as exc:
        info["error"] = str(exc)
    return info


def inspect_gnss_file(path: pathlib.Path, tr_hint: str = "") -> Dict[str, Any]:
    """Inspect a RINEX or RTCM3 file (converting RTCM3 to temp .obs via convbin)."""
    if not path.is_file():
        return {"error": "Tiedostoa ei löydy"}
    if path.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
        convbin = find_rtklib_binary("convbin")
        if not convbin:
            return {"first_obs": None, "last_obs": None, "note": "convbin puuttuu"}
        tmp_dir = WORK_DIR / "inspect_cache"
        tmp_dir.mkdir(parents=True, exist_ok=True)
        tmp_obs = tmp_dir / f"{path.stem}.obs"
        cmd = [convbin, "-r", "rtcm3", "-o", str(tmp_obs)]
        if tr_hint.strip():
            cmd.extend(["-tr", *tr_hint.strip().split()])
        cmd.append(str(path))
        subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        if tmp_obs.is_file():
            hdr = parse_rinex_header(tmp_obs)
            hdr["source_path"] = str(path)
            return hdr
        return {"first_obs": None, "last_obs": None}
    return parse_rinex_header(path)


# ---------------------------------------------------------------------------
# NTRIP Sourcetable Browser & str2str Recorder
# ---------------------------------------------------------------------------
def fetch_ntrip_sourcetable(
    host: str, port: int = 2101, user: str = "", password: str = ""
) -> List[Dict[str, str]]:
    if not host.strip():
        raise ValueError("Anna casterin osoite (host).")
    with socket.create_connection((host.strip(), int(port)), timeout=10.0) as sock:
        sock.settimeout(10.0)
        auth_hdr = ""
        if user or password:
            tok = base64.b64encode(f"{user}:{password}".encode("utf-8")).decode("ascii")
            auth_hdr = f"Authorization: Basic {tok}\r\n"
        req = (
            f"GET / HTTP/1.0\r\n"
            f"Host: {host.strip()}:{port}\r\n"
            f"User-Agent: NTRIP PPKStudio/1.0\r\n"
            f"{auth_hdr}"
            f"Accept: */*\r\n"
            f"Connection: close\r\n\r\n"
        )
        sock.sendall(req.encode("ascii"))
        buf = bytearray()
        while len(buf) < 2 * 1024 * 1024:
            try:
                data = sock.recv(4096)
            except socket.timeout:
                break
            if not data:
                break
            buf.extend(data)
            if b"endsourcetable" in buf[-8192:].lower():
                break
    raw = buf.decode("latin-1", errors="replace")
    entries: List[Dict[str, str]] = []
    for line in raw.splitlines():
        line = line.strip()
        if not line.startswith("STR;"):
            continue
        cols = line.split(";")
        if len(cols) < 4:
            continue
        entries.append(
            {
                "mount": cols[1].strip() if len(cols) > 1 else "",
                "identifier": cols[2].strip() if len(cols) > 2 else "",
                "format": cols[3].strip() if len(cols) > 3 else "",
                "nav_system": cols[6].strip() if len(cols) > 6 else "",
                "country": cols[8].strip() if len(cols) > 8 else "",
                "lat": cols[9].strip() if len(cols) > 9 else "",
                "lon": cols[10].strip() if len(cols) > 10 else "",
            }
        )
    return entries


class NtripRecorder:
    """Wrapper around RTKLIB str2str binary (with socket fallback if str2str.exe is absent)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen[str]] = None
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.state: Dict[str, Any] = {
            "running": False,
            "status": "Valmis",
            "bytes": 0,
            "started_at": None,
            "current_file": "",
        }

    def get_status(self) -> Dict[str, Any]:
        with self._lock:
            st = dict(self.state)
            proc = self._proc
        if proc is not None:
            rc = proc.poll()
            if rc is not None:
                with self._lock:
                    self.state["running"] = False
                    self.state["status"] = f"str2str pysähtyi (koodi {rc})"
                    self._proc = None
                st = dict(self.state)
        if st["current_file"]:
            p = pathlib.Path(st["current_file"])
            if p.is_file():
                st["bytes"] = p.stat().st_size
            elif "%" in st["current_file"]:
                cand = pathlib.Path(dt.datetime.now(dt.timezone.utc).strftime(st["current_file"]))
                if cand.is_file():
                    st["bytes"] = cand.stat().st_size
        st["elapsed_s"] = int(time.time() - st["started_at"]) if st["running"] and st["started_at"] else 0
        return st

    def start(self, cfg: Dict[str, Any]) -> None:
        self.stop()
        host = str(cfg.get("host", "")).strip()
        port = int(cfg.get("port", 2101))
        mount = str(cfg.get("mount", "")).strip().lstrip("/")
        user = str(cfg.get("user", "")).strip()
        passwd = str(cfg.get("password", ""))
        if not host or not mount:
            raise ValueError("Caster ja mountpoint vaaditaan.")

        out_dir = pathlib.Path(cfg.get("out_dir") or str(WORK_DIR / "recordings")).expanduser()
        out_dir.mkdir(parents=True, exist_ok=True)
        filename = str(cfg.get("filename") or f"{mount}.rtcm3").strip()
        daily = bool(cfg.get("daily_rotate", False))

        if daily and "%" not in filename:
            p = pathlib.Path(filename)
            filename = f"{p.stem}_%Y%m%d{p.suffix or '.rtcm3'}"
        out_path = out_dir / filename

        str2str = find_rtklib_binary("str2str")
        if str2str:
            out_spec = f"file://{out_path}::T" + ("::S=24" if daily else "")
            auth = f"{user}:{passwd}@" if (user or passwd) else ""
            in_spec = f"ntrip://{auth}{host}:{port}/{mount}"
            cmd = [str2str, "-in", in_spec, "-out", out_spec]
            if cfg.get("send_gga"):
                cmd.extend(
                    [
                        "-n",
                        "2000",
                        "-p",
                        str(cfg.get("lat") or "0.0"),
                        str(cfg.get("lon") or "0.0"),
                        str(cfg.get("hgt") or "0.0"),
                    ]
                )
            proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, text=True)
            with self._lock:
                self._proc = proc
                self.state.update(
                    {
                        "running": True,
                        "status": f"str2str tallentaa ({host}/{mount})",
                        "bytes": 0,
                        "started_at": time.time(),
                        "current_file": str(out_path),
                    }
                )
            return

        self._stop_evt.clear()
        with self._lock:
            self.state.update(
                {
                    "running": True,
                    "status": f"Tallennetaan ({host}/{mount})",
                    "bytes": 0,
                    "started_at": time.time(),
                    "current_file": str(out_path),
                }
            )
        self._thread = threading.Thread(
            target=self._run_socket_fallback,
            args=(host, port, mount, user, passwd, out_path, daily),
            daemon=True,
        )
        self._thread.start()

    def _run_socket_fallback(
        self, host: str, port: int, mount: str, user: str, passwd: str, out_path: pathlib.Path, daily: bool
    ) -> None:
        while not self._stop_evt.is_set():
            sock: Optional[socket.socket] = None
            fout = None
            try:
                sock = socket.create_connection((host, port), timeout=10.0)
                sock.settimeout(10.0)
                auth_hdr = ""
                if user or passwd:
                    tok = base64.b64encode(f"{user}:{passwd}".encode("utf-8")).decode("ascii")
                    auth_hdr = f"Authorization: Basic {tok}\r\n"
                req = (
                    f"GET /{mount} HTTP/1.1\r\nHost: {host}:{port}\r\n"
                    f"Ntrip-Version: Ntrip/2.0\r\nUser-Agent: NTRIP PPKStudio/1.0\r\n"
                    f"{auth_hdr}Connection: close\r\n\r\n"
                )
                sock.sendall(req.encode("ascii"))
                buf = b""
                while b"\r\n\r\n" not in buf and b"ICY 200 OK\r\n" not in buf and len(buf) < 8192:
                    c = sock.recv(1024)
                    if not c:
                        raise ConnectionError("EOF")
                    buf += c
                sep = b"\r\n\r\n" if b"\r\n\r\n" in buf else b"ICY 200 OK\r\n"
                idx = buf.find(sep)
                leftover = buf[idx + len(sep) :] if idx != -1 else b""
                cur = ""
                while not self._stop_evt.is_set():
                    target = pathlib.Path(dt.datetime.now(dt.timezone.utc).strftime(str(out_path))) if daily else out_path
                    if str(target) != cur:
                        if fout:
                            fout.close()
                        fout = open(target, "ab")
                        cur = str(target)
                    if leftover:
                        fout.write(leftover)
                        fout.flush()
                        leftover = b""
                    data = sock.recv(4096)
                    if not data:
                        raise ConnectionError("EOF")
                    fout.write(data)
                    fout.flush()
            except Exception:
                if not self._stop_evt.is_set():
                    self._stop_evt.wait(10.0)
            finally:
                if fout:
                    fout.close()
                if sock:
                    sock.close()

    def stop(self) -> Optional[str]:
        self._stop_evt.set()
        with self._lock:
            proc = self._proc
            self._proc = None
            last_file = self.state.get("current_file", "")
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                proc.kill()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        with self._lock:
            self.state["running"] = False
            if "tallentaa" in self.state["status"] or "Tallennetaan" in self.state["status"]:
                self.state["status"] = "Pysäytetty"
        if last_file and "%" in last_file:
            cand = dt.datetime.now(dt.timezone.utc).strftime(last_file)
            if pathlib.Path(cand).is_file():
                return cand
        return last_file or None


# ---------------------------------------------------------------------------
# SWEPOS FTP helpers
# ---------------------------------------------------------------------------
def swepos_list_days(host: str, user: str, passwd: str, year: int) -> List[str]:
    ftp = ftplib.FTP(host, timeout=20)
    try:
        ftp.login(user, passwd)
        ftp.cwd(f"rinex3/{year}")
        items = ftp.nlst()
        return sorted([d for d in items if re.fullmatch(r"\d{3}", d)], reverse=True)
    finally:
        try:
            ftp.quit()
        except Exception:
            pass


def swepos_list_stations(host: str, user: str, passwd: str, year: int, doy: str) -> List[str]:
    ftp = ftplib.FTP(host, timeout=20)
    try:
        ftp.login(user, passwd)
        ftp.cwd(f"rinex3/{year}/{doy}")
        items = ftp.nlst()
        return sorted(
            {
                m.group(1)
                for fn in items
                for m in [re.match(r"^([A-Z0-9]{4}\d{2}[A-Z]{3})_S_.*_MO\.crx\.gz$", fn)]
                if m
            }
        )
    finally:
        try:
            ftp.quit()
        except Exception:
            pass


def swepos_download_day(
    host: str,
    user: str,
    passwd: str,
    year: int,
    doy: str,
    station: str,
    dest_dir: pathlib.Path,
) -> Dict[str, Any]:
    dest_dir.mkdir(parents=True, exist_ok=True)
    ftp = ftplib.FTP(host, timeout=30)
    downloaded: List[str] = []
    obs_files: List[str] = []
    nav_files: List[str] = []
    try:
        ftp.login(user, passwd)
        ftp.cwd(f"rinex3/{year}/{doy}")
        prefix = f"{station}_S_{year}{doy}"
        candidates = [
            f"{prefix}0000_01D_30S_MO.crx.gz",
            f"{prefix}0000_01D_GN.rnx.gz",
            f"{prefix}0000_01D_EN.rnx.gz",
            f"{prefix}0000_01D_RN.rnx.gz",
            f"{prefix}0000_01D_CN.rnx.gz",
        ]
        avail = set(ftp.nlst())
        for fname in candidates:
            if fname not in avail:
                continue
            local_gz = dest_dir / fname
            with open(local_gz, "wb") as f:
                ftp.retrbinary(f"RETR {fname}", f.write)
            downloaded.append(str(local_gz))
            prepared = prepare_rinex_file(local_gz, dest_dir)
            for p in prepared:
                if fname.endswith("_MO.crx.gz"):
                    obs_files.append(str(p))
                else:
                    nav_files.append(str(p))
        if not obs_files:
            raise FileNotFoundError(f"Aseman {station} havaintotiedostoa ei löytynyt päivältä {year}/{doy}")
        return {
            "downloaded": downloaded,
            "obs_files": obs_files,
            "nav_files": nav_files,
            "header": parse_rinex_header(pathlib.Path(obs_files[0])),
        }
    finally:
        try:
            ftp.quit()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# PPK Solver (convbin + rnx2rtkp)
# ---------------------------------------------------------------------------
def _run_stream_proc(
    cmd: List[str],
    timeout: int,
    on_line: Optional[Callable[[str], None]] = None,
    prefix: str = "",
) -> Tuple[int, str]:
    kwargs: Dict[str, Any] = {
        "stdout": subprocess.PIPE,
        "stderr": subprocess.STDOUT,
        "bufsize": 0,
    }
    if os.name == "nt":
        kwargs["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0)

    t_start = time.monotonic()
    proc = subprocess.Popen(cmd, **kwargs)
    buf = b""
    tail_lines: List[str] = []
    last_prog_emit = 0.0
    last_prog_txt = ""

    def _handle_segment(raw_seg: str, is_cr: bool) -> None:
        nonlocal last_prog_emit, last_prog_txt
        txt = raw_seg.strip()
        if not txt:
            return
        is_progress = (
            txt.startswith("processing :")
            or bool(re.match(r"^\d{4}/\d{2}/\d{2}\s+\d{2}:\d{2}:\d{2}\s*:", txt))
        )
        if not is_progress:
            tail_lines.append(txt)
            if len(tail_lines) > 30:
                del tail_lines[0]
        if on_line is None:
            return
        if is_progress or is_cr:
            now = time.monotonic()
            if txt != last_prog_txt and (now - last_prog_emit >= 0.9):
                last_prog_emit = now
                last_prog_txt = txt
                on_line(f"{prefix}{txt}")
        else:
            on_line(f"{prefix}{txt}")

    try:
        assert proc.stdout is not None
        fd = proc.stdout.fileno()
        while True:
            if time.monotonic() - t_start > timeout:
                proc.kill()
                raise subprocess.TimeoutExpired(cmd, timeout)
            chunk = os.read(fd, 4096)
            if not chunk:
                break
            buf += chunk
            while True:
                idx_n = buf.find(b"\n")
                idx_r = buf.find(b"\r")
                if idx_n < 0 and idx_r < 0:
                    break
                if idx_n >= 0 and (idx_r < 0 or idx_n < idx_r):
                    seg = buf[:idx_n]
                    buf = buf[idx_n + 1 :]
                    _handle_segment(seg.decode("utf-8", errors="replace"), is_cr=False)
                else:
                    seg = buf[:idx_r]
                    buf = buf[idx_r + 1 :]
                    _handle_segment(seg.decode("utf-8", errors="replace"), is_cr=True)
        if buf:
            _handle_segment(buf.decode("utf-8", errors="replace"), is_cr=False)
        rc = proc.wait(timeout=max(5, int(timeout - (time.monotonic() - t_start))))
    except BaseException:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        raise
    return rc, "\n".join(tail_lines)


def _convert_rtcm3(
    src: pathlib.Path,
    out_path: pathlib.Path,
    is_nav: bool,
    convbin: str,
    tr_hint: str = "",
    log_cb: Optional[Callable[[str], None]] = None,
) -> pathlib.Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    flag = "-n" if is_nav else "-o"
    cmd = [convbin, "-r", "rtcm3", flag, str(out_path)]
    tag_file = pathlib.Path(str(src) + ".tag")
    if tr_hint.strip() and not tag_file.is_file():
        cmd.extend(["-tr", *tr_hint.strip().split()])
    cmd.append(str(src))
    sz_mb = src.stat().st_size / (1024.0 * 1024.0) if src.is_file() else 0.0
    if log_cb:
        kind = "NAV" if is_nav else "OBS"
        log_cb(f"[convbin] Muunnetaan {src.name} ({sz_mb:.1f} MB) -> {out_path.name} ({kind})...")
    t0 = time.monotonic()
    rc, tail = _run_stream_proc(cmd, timeout=1800, on_line=log_cb, prefix="[convbin] ")
    if rc != 0 or not out_path.is_file():
        raise RuntimeError(f"convbin epäonnistui ({src.name}):\n{tail}")
    if log_cb:
        out_mb = out_path.stat().st_size / (1024.0 * 1024.0)
        log_cb(f"[convbin] Valmis ({time.monotonic() - t0:.1f} s): {out_path.name} ({out_mb:.1f} MB)")
    return out_path


def _parse_xyz_pos_file(pos_path: pathlib.Path) -> Tuple[List[str], List[Dict[str, Any]]]:
    headers: List[str] = []
    rows: List[Dict[str, Any]] = []
    for line in pos_path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line:
            continue
        if line.startswith("%"):
            headers.append(line)
            continue
        cols = line.split()
        if len(cols) >= 14:
            rows.append(
                {
                    "raw": line,
                    "ts": f"{cols[0]} {cols[1][:8]}",
                    "ts_full": f"{cols[0]} {cols[1]}",
                    "x": float(cols[2]),
                    "y": float(cols[3]),
                    "z": float(cols[4]),
                    "q": int(cols[5]),
                    "ns": int(cols[6]),
                    "sdx": float(cols[7]),
                    "sdy": float(cols[8]),
                    "sdz": float(cols[9]),
                    "sdxy": float(cols[10]),
                    "sdyz": float(cols[11]),
                    "sdzx": float(cols[12]),
                    "age": float(cols[13]),
                    "ratio": float(cols[14]) if len(cols) > 14 else 0.0,
                }
            )
    return headers, rows


def _write_llh_pos_from_xyz(
    pos_llh: pathlib.Path,
    rows: List[Dict[str, Any]],
    headers: List[str],
) -> None:
    out_lines: List[str] = []
    for h in headers:
        if "x-ecef(m)" in h:
            out_lines.append("% (lat/lon/height=WGS84/ellipsoidal,Q=1:fix,2:float,3:sbas,4:dgps,5:single,6:ppp,ns=# of satellites)")
            out_lines.append("%  GPST                  latitude(deg) longitude(deg)  height(m)   Q  ns   sdn(m)   sde(m)   sdu(m)  sdne(m)  sdeu(m)  sdun(m) age(s)  ratio")
        elif "x/y/z-ecef" in h:
            continue
        else:
            out_lines.append(h)
    if not out_lines:
        out_lines.append("%  GPST                  latitude(deg) longitude(deg)  height(m)   Q  ns   sdn(m)   sde(m)   sdu(m)  sdne(m)  sdeu(m)  sdun(m) age(s)  ratio")
    for r in rows:
        lat, lon, h = ecef_to_llh(r["x"], r["y"], r["z"])
        sdn, sde, sdu = ecef_cov_to_enu_sd(
            lat, lon, r["sdx"], r["sdy"], r["sdz"], r["sdxy"], r["sdyz"], r["sdzx"]
        )
        out_lines.append(
            f"{r['ts_full']:23s}  {lat:14.9f} {lon:14.9f} {h:10.4f} {r['q']:3d} {r['ns']:3d} "
            f"{sdn:8.4f} {sde:8.4f} {sdu:8.4f}   0.0000   0.0000   0.0000 {r['age']:6.2f} {r['ratio']:6.1f}"
        )
    pos_llh.write_text("\n".join(out_lines) + "\n", encoding="utf-8")


def _prepare_ppk_inputs(
    params: Dict[str, Any],
    emit: Callable[[str], None],
    job_prefix: str = "",
) -> Dict[str, Any]:
    stamp_dir = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    dir_name = f"{job_prefix}_{stamp_dir}" if job_prefix else stamp_dir
    job_dir = WORK_DIR / "jobs" / dir_name
    job_dir.mkdir(parents=True, exist_ok=True)
    emit(f"Työkansio: {job_dir}")
    rtklib_dir = params.get("rtklib_dir") or None

    rnx2rtkp = find_rtklib_binary("rnx2rtkp", rtklib_dir)
    if not rnx2rtkp:
        raise FileNotFoundError(
            "rnx2rtkp-työkalua ei löytynyt. Laita RTKLIB-binäärit bin/-kansioon tai PATHiin."
        )

    tr_hint = str(params.get("rtcm_time") or "").strip()
    convbin = find_rtklib_binary("convbin", rtklib_dir)

    reuse = params.get("reuse_converted") or {}
    cached_rover = pathlib.Path(reuse["rover_obs"]) if reuse.get("rover_obs") else None
    cached_base = [pathlib.Path(p) for p in reuse.get("base_obs_list", [])]
    cached_nav = [pathlib.Path(p) for p in reuse.get("nav_list", [])]
    use_cached = (
        cached_rover is not None
        and cached_rover.is_file()
        and cached_base
        and all(p.is_file() for p in cached_base)
        and cached_nav
        and all(p.is_file() for p in cached_nav)
    )

    if use_cached:
        assert cached_rover is not None
        rover_obs = cached_rover
        base_obs_list = cached_base
        nav_list = cached_nav
        emit(f"Käytetään valmiiksi purettuja RINEX-tiedostoja ({rover_obs.name}).")
        rover_hdr = parse_rinex_header(rover_obs)
        base_obs = base_obs_list[0]
        base_hdr = parse_rinex_header(base_obs)
    else:
        rover_raw = pathlib.Path(str(params["rover_path"]).strip()).expanduser()
        if not rover_raw.is_file():
            raise FileNotFoundError(f"Rover-tiedostoa ei löydy: {rover_raw}")

        if rover_raw.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
            if not convbin:
                raise FileNotFoundError("convbin-työkalua tarvitaan .rtcm3 -> RINEX -muunnokseen.")
            rover_obs = _convert_rtcm3(
                rover_raw, job_dir / (rover_raw.stem + ".obs"), False, convbin, tr_hint, log_cb=emit
            )
        else:
            emit(f"Valmistellaan rover-RINEX: {rover_raw.name}")
            prepared = prepare_rinex_file(rover_raw, job_dir / "rover")
            obs_cands = [p for p in prepared if not is_nav_file(p) and not is_ignored_file(p)]
            rover_obs = obs_cands[0] if obs_cands else prepared[0]

        rover_hdr = parse_rinex_header(rover_obs)
        emit(
            f"Rover valmis: {rover_obs.name} | Väli: {rover_hdr.get('first_obs') or '?'} -> {rover_hdr.get('last_obs') or '?'}"
        )

        base_paths_raw = [pathlib.Path(p.strip()).expanduser() for p in params["base_paths"] if p.strip()]
        if not base_paths_raw:
            raise ValueError("Tukiaseman havaintotiedosto puuttuu.")
        base_prepared: List[pathlib.Path] = []
        for bp in base_paths_raw:
            if not bp.is_file():
                raise FileNotFoundError(f"Tukiasematiedostoa ei löydy: {bp}")
            if bp.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
                if not convbin:
                    raise FileNotFoundError("convbin-työkalua tarvitaan .rtcm3 -> RINEX -muunnokseen.")
                base_prepared.append(
                    _convert_rtcm3(
                        bp, job_dir / "base" / (bp.stem + ".obs"), False, convbin, tr_hint, log_cb=emit
                    )
                )
            else:
                emit(f"Puretaan tukiasematiedosto: {bp.name}")
                base_prepared.extend(prepare_rinex_file(bp, job_dir / "base"))

        base_obs_list = []
        extra_nav_list: List[pathlib.Path] = []
        for p in base_prepared:
            if is_ignored_file(p):
                continue
            if is_nav_file(p):
                extra_nav_list.append(p)
            else:
                base_obs_list.append(p)
        if not base_obs_list:
            raise ValueError("Tukiaseman havaintotiedostoa (.obs/.rnx/.rxo/.rtcm3) ei löytynyt.")

        base_obs = base_obs_list[0]
        base_hdr = parse_rinex_header(base_obs)
        emit(
            f"Tukiasema: {base_obs.name} ({base_hdr.get('marker_name') or base_hdr.get('antenna') or '-'}) | "
            f"Väli: {base_hdr.get('first_obs') or '?'} -> {base_hdr.get('last_obs') or '?'}"
        )

        nav_list = list(extra_nav_list)
        for np_str in params.get("nav_paths", []):
            if not np_str.strip():
                continue
            np_p = pathlib.Path(np_str.strip()).expanduser()
            if not np_p.is_file():
                continue
            if np_p.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
                if not convbin:
                    raise FileNotFoundError("convbin-työkalua tarvitaan .rtcm3 -> .nav -muunnokseen.")
                nav_list.append(
                    _convert_rtcm3(
                        np_p, job_dir / "nav" / (np_p.stem + ".nav"), True, convbin, tr_hint, log_cb=emit
                    )
                )
            else:
                nav_list.extend(prepare_rinex_file(np_p, job_dir / "nav"))
        if not nav_list:
            raise ValueError("Navigointi-/efemeriditiedosto (.nav / _GN.rnx / .rxn / .rtcm3) puuttuu.")
        emit(f"Navigointitiedostot ({len(nav_list)} kpl): {', '.join(n.name for n in nav_list[:6])}")

    base_xyz = base_hdr.get("approx_xyz")
    if not base_xyz or not any(abs(v) > 1.0 for v in base_xyz):
        raise ValueError("Tukiaseman RINEX-otsikosta ei löytynyt APPROX POSITION XYZ -koordinaatteja.")

    use_delta_h = bool(params.get("apply_delta_h", True))
    dh, de, dn = base_hdr.get("delta_hen", [0.0, 0.0, 0.0])
    extra_dh = float(params.get("extra_delta_h") or 0.0)
    total_dh = (dh if use_delta_h else 0.0) + extra_dh
    total_de = de if use_delta_h else 0.0
    total_dn = dn if use_delta_h else 0.0
    if abs(total_dh) > 1e-5 or abs(total_de) > 1e-5 or abs(total_dn) > 1e-5:
        ref_xyz = apply_enu_offset_to_ecef(base_xyz[0], base_xyz[1], base_xyz[2], total_de, total_dn, total_dh)
    else:
        ref_xyz = (base_xyz[0], base_xyz[1], base_xyz[2])

    baseline_km = 0.0
    if rover_hdr.get("approx_xyz") and any(abs(v) > 1.0 for v in rover_hdr["approx_xyz"]):
        rx, ry, rz = rover_hdr["approx_xyz"]
        baseline_km = math.sqrt((rx - ref_xyz[0]) ** 2 + (ry - ref_xyz[1]) ** 2 + (rz - ref_xyz[2]) ** 2) / 1000.0

    def _parse_ts(val: Optional[str]) -> Optional[dt.datetime]:
        if not val:
            return None
        try:
            return dt.datetime.strptime(val, "%Y-%m-%d %H:%M:%S")
        except Exception:
            return None

    r_t1 = _parse_ts(rover_hdr.get("first_obs"))
    r_t2 = _parse_ts(rover_hdr.get("last_obs"))
    b_t1 = _parse_ts(base_hdr.get("first_obs"))
    b_t2 = _parse_ts(base_hdr.get("last_obs"))

    ov_t1 = max(t for t in (r_t1, b_t1) if t is not None) if (r_t1 or b_t1) else None
    ov_t2 = min(t for t in (r_t2, b_t2) if t is not None) if (r_t2 or b_t2) else None
    has_valid_overlap = bool(ov_t1 and ov_t2 and ov_t2 > ov_t1)
    if r_t1 and r_t2 and b_t1 and b_t2 and not has_valid_overlap:
        raise RuntimeError(
            "PPK-laskentaa ei voi ajaa: rover- ja tukiasemahavainnot eivät mene aikaväliltään päällekkäin.\n"
            f"• Rover ({rover_obs.name}): {rover_hdr.get('first_obs')} – {rover_hdr.get('last_obs')}\n"
            f"• Tukiasema ({base_obs.name}): {base_hdr.get('first_obs')} – {base_hdr.get('last_obs')}"
        )
    dur_s = (ov_t2 - ov_t1).total_seconds() if has_valid_overlap and ov_t1 and ov_t2 else 0.0
    if dur_s <= 0 and r_t1 and r_t2:
        dur_s = max(0.0, (r_t2 - r_t1).total_seconds())

    atmo_choice = str(params.get("atmo_mode") or "Auto")
    if atmo_choice.startswith("Pitkä"):
        ionoopt, tropopt = "est-stec", "est-ztd"
    elif atmo_choice.startswith("Lyhyt"):
        ionoopt, tropopt = "brdc", "saas"
    else:
        if baseline_km >= 15.0 and dur_s >= 900.0:
            ionoopt, tropopt = "est-stec", "est-ztd"
        else:
            ionoopt, tropopt = "brdc", "saas"

    atx_path = find_antenna_atx(params.get("atx_path") or None)
    systems = str(params.get("systems") or "G,E")
    elev_mask = str(params.get("elev_mask") or "15")

    emit(
        f"Asetukset: kantaväli={baseline_km:.2f} km · kesto={dur_s/60.0:.1f} min · "
        f"sys={systems} · mask={elev_mask}° · {ionoopt}+{tropopt} · ATX={pathlib.Path(atx_path).name if atx_path else 'ei'}"
    )

    rover_ant_type = re.sub(r"[\s\"]+", " ", str(rover_hdr.get("antenna") or "")).strip()
    base_ant_type = re.sub(r"[\s\"]+", " ", str(base_hdr.get("antenna") or "")).strip()
    if rover_ant_type == "*":
        rover_ant_type = ""
    if base_ant_type == "*":
        base_ant_type = ""

    conf_path = job_dir / "ppk.conf"
    conf_lines = [
        "pos1-posmode       =static",
        "pos1-frequency     =l1+l2",
        "pos1-soltype       =combined",
        f"pos1-elmask        ={elev_mask}",
        "pos1-dynamics      =off",
        "pos1-tidecorr      =solid",
        f"pos1-ionoopt       ={ionoopt}",
        f"pos1-tropopt       ={tropopt}",
        "pos1-sateph        =brdc",
        "pos1-navsys        =9",
        "pos2-armode        =continuous",
        "pos2-gloarmode     =off",
        "pos2-bdsarmode     =off",
        "pos2-arfilter      =on",
        "pos2-arthres       =3.0",
        "pos2-arlockcnt     =5",
        f"pos2-arelmask      ={elev_mask}",
        "pos2-arminfix      =10",
        f"pos2-elmaskhold    ={elev_mask}",
        "pos2-aroutcnt      =20",
        "pos2-slipthres     =0.05",
        "pos2-maxage        =30",
        "pos2-rejphase      =2",
        "pos2-rejcode       =10",
        "pos2-niter         =1",
        "out-solformat      =llh",
        "out-outhead        =on",
        "out-outopt         =on",
        "out-timesys        =gpst",
        "out-timeform       =hms",
        "out-height         =ellipsoidal",
        "out-solstatic      =all",
        "stats-eratio1      =300",
        "stats-eratio2      =300",
        "stats-errphase     =0.005",
        "stats-errphaseel   =0.005",
        "stats-errphasebl   =0",
        "stats-errdoppler   =1",
        "stats-stdbias      =30",
        "stats-stdiono      =0.03",
        "stats-stdtrop      =0.3",
        "stats-prnaccelh    =3",
        "stats-prnaccelv    =1",
        "stats-prnbias      =0.0001",
        "stats-prniono      =0.001",
        "stats-prntrop      =0.0001",
        "stats-clkstab      =5e-12",
        "ant1-postype       =llh",
        "ant1-pos1          =0",
        "ant1-pos2          =0",
        "ant1-pos3          =0",
        f"ant1-anttype       ={rover_ant_type if atx_path else ''}",
        "ant1-antdele       =0",
        "ant1-antdeln       =0",
        "ant1-antdelu       =0",
        "ant2-postype       =xyz",
        f"ant2-pos1          ={ref_xyz[0]:.4f}",
        f"ant2-pos2          ={ref_xyz[1]:.4f}",
        f"ant2-pos3          ={ref_xyz[2]:.4f}",
        f"ant2-anttype       ={base_ant_type if atx_path else ''}",
        "ant2-antdele       =0",
        "ant2-antdeln       =0",
        "ant2-antdelu       =0",
        f"file-rcvantfile    ={atx_path or ''}",
    ]
    conf_path.write_text("\n".join(conf_lines) + "\n", encoding="utf-8")

    common_args = [
        "-k",
        str(conf_path),
        "-r",
        f"{ref_xyz[0]:.4f}",
        f"{ref_xyz[1]:.4f}",
        f"{ref_xyz[2]:.4f}",
        "-sys",
        systems,
    ]
    input_files = [str(rover_obs), str(base_obs)] + [str(n) for n in nav_list[:12]]
    return {
        "job_dir": job_dir,
        "rnx2rtkp": rnx2rtkp,
        "rover_obs": rover_obs,
        "base_obs": base_obs,
        "base_obs_list": base_obs_list,
        "nav_list": nav_list,
        "rover_hdr": rover_hdr,
        "base_hdr": base_hdr,
        "ref_xyz": ref_xyz,
        "use_delta_h": use_delta_h,
        "total_dh": total_dh,
        "baseline_km": baseline_km,
        "ov_t1": ov_t1,
        "ov_t2": ov_t2,
        "has_valid_overlap": has_valid_overlap,
        "dur_s": dur_s,
        "ionoopt": ionoopt,
        "tropopt": tropopt,
        "atx_path": atx_path,
        "common_args": common_args,
        "input_files": input_files,
    }


def _run_parallel_windows(
    rnx2rtkp: str,
    common_args: List[str],
    input_files: List[str],
    job_dir: pathlib.Path,
    windows: List[Tuple[int, Optional[dt.datetime], Optional[dt.datetime], str]],
    solver_timeout: int,
    max_workers: int,
    emit: Callable[[str], None],
    tag: str = "Osa",
    stream_first: bool = True,
) -> List[Tuple[int, str, List[str], List[Dict[str, Any]], float]]:
    total_w = len(windows)

    def _run_win(
        win: Tuple[int, Optional[dt.datetime], Optional[dt.datetime], str],
    ) -> Tuple[int, str, List[str], List[Dict[str, Any]], float]:
        w_id, ts_dt, te_dt, label = win
        w_pos = job_dir / f"{tag.lower()}_{w_id:03d}_xyz.pos"
        w_cmd = [rnx2rtkp]
        if ts_dt is not None:
            w_cmd.extend(["-ts", ts_dt.strftime("%Y/%m/%d"), ts_dt.strftime("%H:%M:%S")])
        if te_dt is not None:
            w_cmd.extend(["-te", te_dt.strftime("%Y/%m/%d"), te_dt.strftime("%H:%M:%S")])
        w_cmd.extend([*common_args, "-e", "-o", str(w_pos), *input_files])
        tc0 = time.monotonic()
        rc, tail = _run_stream_proc(
            w_cmd,
            timeout=solver_timeout,
            on_line=emit if (stream_first and w_id == 1) else None,
            prefix=f"[{tag} {w_id}/{total_w}] ",
        )
        elapsed_w = time.monotonic() - tc0
        if (rc != 0 or not w_pos.is_file()) and (
            "no obs data" in tail.lower() or "no rover obs data" in tail.lower()
        ):
            emit(f"[{tag} {w_id}/{total_w} {label} · {elapsed_w:.1f} s] Ei yhteisiä havaintoja (ohitetaan).")
            return w_id, label, [], [], elapsed_w
        if rc != 0 or not w_pos.is_file():
            raise RuntimeError(f"rnx2rtkp {tag} {w_id}/{total_w} ({label}) epäonnistui:\n{tail}")
        ch_hdrs, ch_rows = _parse_xyz_pos_file(w_pos)
        c_fix = [r for r in ch_rows if r["q"] == 1]
        c_rep = c_fix[-1] if c_fix else (ch_rows[-1] if ch_rows else None)
        fix_p = 100.0 * len(c_fix) / max(len(ch_rows), 1) if ch_rows else 0.0
        if c_rep:
            emit(
                f"[{tag} {w_id}/{total_w} {label} · {elapsed_w:.1f} s] "
                f"FIX {fix_p:.1f}% ({len(c_fix)}/{len(ch_rows)}) · "
                f"σ={c_rep['sdx']*1000:.1f}/{c_rep['sdy']*1000:.1f}/{c_rep['sdz']*1000:.1f} mm · "
                f"ratio={c_rep['ratio']:.1f}"
            )
        else:
            emit(f"[{tag} {w_id}/{total_w} {label} · {elapsed_w:.1f} s] Ei epookkeja.")
        return w_id, label, ch_hdrs, ch_rows, elapsed_w

    results: List[Tuple[int, str, List[str], List[Dict[str, Any]], float]] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, max_workers)) as pool:
        futs = [pool.submit(_run_win, w) for w in windows]
        for fut in concurrent.futures.as_completed(futs):
            results.append(fut.result())
    results.sort(key=lambda item: item[0])
    return results


def _weighted_xyz_from_items(items: List[Dict[str, Any]]) -> Tuple[List[float], Tuple[float, float, float]]:
    def _wavg(axis: str, sd_axis: str) -> Tuple[float, float]:
        weights = [1.0 / max(float(it[sd_axis]), 1e-4) ** 2 for it in items]
        w_sum = sum(weights)
        val = sum(w * float(it[axis]) for w, it in zip(weights, items)) / w_sum
        sd = math.sqrt(1.0 / w_sum)
        return val, sd

    wx, wsdx = _wavg("x", "sdx")
    wy, wsdy = _wavg("y", "sdy")
    wz, wsdz = _wavg("z", "sdz")
    return [wx, wy, wz], (wsdx, wsdy, wsdz)


def run_ppk_job(
    params: Dict[str, Any],
    log_cb: Optional[Callable[[str], None]] = None,
) -> Dict[str, Any]:
    t_job0 = time.monotonic()
    cb = log_cb or params.get("log_cb")
    log_lock = threading.Lock()
    collected_logs: List[str] = []

    def emit(msg: str) -> None:
        stamp = dt.datetime.now().strftime("%H:%M:%S")
        line = f"[{stamp}] {msg}"
        with log_lock:
            collected_logs.append(line)
            if cb:
                try:
                    cb(line)
                except Exception:
                    pass

    prep = _prepare_ppk_inputs(params, emit)
    job_dir = prep["job_dir"]
    rnx2rtkp = prep["rnx2rtkp"]
    rover_obs = prep["rover_obs"]
    base_obs = prep["base_obs"]
    rover_hdr = prep["rover_hdr"]
    base_hdr = prep["base_hdr"]
    ref_xyz = prep["ref_xyz"]
    use_delta_h = prep["use_delta_h"]
    total_dh = prep["total_dh"]
    baseline_km = prep["baseline_km"]
    ov_t1 = prep["ov_t1"]
    ov_t2 = prep["ov_t2"]
    has_valid_overlap = prep["has_valid_overlap"]
    dur_s = prep["dur_s"]
    ionoopt = prep["ionoopt"]
    tropopt = prep["tropopt"]
    atx_path = prep["atx_path"]
    common_args = prep["common_args"]
    input_files = prep["input_files"]

    pos_llh = job_dir / "solution_llh.pos"
    pos_xyz = job_dir / "solution_xyz.pos"

    res_headers: List[str] = []
    xyz_rows: List[Dict[str, Any]] = []
    chunk_summaries: List[Dict[str, Any]] = []

    cores_mode = str(params.get("cores_mode") or "Auto (moniydin)")
    cpu_n = max(1, os.cpu_count() or 2)
    n_workers = 1
    if not cores_mode.startswith("1") and has_valid_overlap and ov_t1 and ov_t2 and dur_s > 0:
        min_chunk_s = 180.0 if cores_mode.startswith("Moniydin") else 600.0
        min_total_s = 600.0 if cores_mode.startswith("Moniydin") else 1800.0
        if dur_s >= min_total_s:
            max_by_len = max(1, int(dur_s // min_chunk_s))
            n_workers = max(1, min(cpu_n, 8, max_by_len))

    solver_timeout = max(600, int(dur_s * 0.25) + 300)

    if n_workers <= 1:
        emit("Ajetaan rnx2rtkp (1 ydin, ECEF XYZ -> tarkka LLH)...")
        t_sol0 = time.monotonic()
        cmd_1c = [rnx2rtkp]
        if has_valid_overlap and ov_t1 and ov_t2:
            ts_1c = ov_t1 - dt.timedelta(seconds=30)
            te_1c = ov_t2 + dt.timedelta(seconds=30)
            cmd_1c.extend(["-ts", ts_1c.strftime("%Y/%m/%d"), ts_1c.strftime("%H:%M:%S")])
            cmd_1c.extend(["-te", te_1c.strftime("%Y/%m/%d"), te_1c.strftime("%H:%M:%S")])
        cmd_1c.extend([*common_args, "-e", "-o", str(pos_xyz), *input_files])
        rc, tail = _run_stream_proc(
            cmd_1c,
            timeout=solver_timeout,
            on_line=emit,
            prefix="[rnx2rtkp] ",
        )
        if (rc != 0 or not pos_xyz.is_file()) and (
            "no obs data" in tail.lower() or "no rover obs data" in tail.lower()
        ):
            res_headers, xyz_rows = [], []
        elif rc != 0 or not pos_xyz.is_file():
            raise RuntimeError(f"rnx2rtkp (XYZ) epäonnistui:\n{tail}")
        else:
            emit(f"rnx2rtkp valmis ({time.monotonic() - t_sol0:.1f} s).")
            res_headers, xyz_rows = _parse_xyz_pos_file(pos_xyz)
    else:
        assert ov_t1 is not None and ov_t2 is not None
        step_s = dur_s / n_workers
        windows: List[Tuple[int, Optional[dt.datetime], Optional[dt.datetime], str]] = []
        for idx in range(n_workers):
            ts_dt = (
                ov_t1 - dt.timedelta(seconds=30)
                if idx == 0
                else (ov_t1 + dt.timedelta(seconds=int(round(idx * step_s))))
            )
            te_dt = (
                ov_t2 + dt.timedelta(seconds=30)
                if idx == n_workers - 1
                else (ov_t1 + dt.timedelta(seconds=max(0, int(round((idx + 1) * step_s)) - 1)))
            )
            windows.append((idx + 1, ts_dt, te_dt, f"{ts_dt.strftime('%H:%M')}–{te_dt.strftime('%H:%M')}"))

        emit(
            f"Moniydinlaskenta: {n_workers} ydintä (CPU={cpu_n}), "
            f"yhteensä {dur_s/3600.0:.2f} h (~{step_s/60.0:.1f} min / osa)..."
        )
        t_par0 = time.monotonic()
        chunk_results = _run_parallel_windows(
            rnx2rtkp, common_args, input_files, job_dir, windows, solver_timeout, n_workers, emit, tag="Osa"
        )
        merged_raw_lines: List[str] = []
        for c_id, _lbl, ch_hdrs, ch_rows, elapsed_c in chunk_results:
            if ch_hdrs and not res_headers:
                res_headers = list(ch_hdrs)
            if not ch_rows:
                continue
            xyz_rows.extend(ch_rows)
            merged_raw_lines.extend(r["raw"] for r in ch_rows)
            c_fix = [r for r in ch_rows if r["q"] == 1]
            c_rep = c_fix[-1] if c_fix else ch_rows[-1]
            chunk_summaries.append(
                {
                    "chunk": c_id,
                    "epochs": len(ch_rows),
                    "fix_epochs": len(c_fix),
                    "fix_pct": round(100.0 * len(c_fix) / len(ch_rows), 2),
                    "x": c_rep["x"],
                    "y": c_rep["y"],
                    "z": c_rep["z"],
                    "sdx": c_rep["sdx"],
                    "sdy": c_rep["sdy"],
                    "sdz": c_rep["sdz"],
                    "sdxy": c_rep["sdxy"],
                    "sdyz": c_rep["sdyz"],
                    "sdzx": c_rep["sdzx"],
                    "q": c_rep["q"],
                    "ns": c_rep["ns"],
                    "ratio": c_rep["ratio"],
                    "elapsed_s": round(elapsed_c, 2),
                }
            )
        if res_headers or merged_raw_lines:
            pos_xyz.write_text("\n".join([*res_headers, *merged_raw_lines]) + "\n", encoding="utf-8")
        emit(f"Kaikki {n_workers} osaa valmiita ajassa {time.monotonic() - t_par0:.1f} s.")

    if not xyz_rows:
        r_span = f"{rover_hdr.get('first_obs') or '?'} – {rover_hdr.get('last_obs') or '?'}"
        b_span = f"{base_hdr.get('first_obs') or '?'} – {base_hdr.get('last_obs') or '?'}"
        raise RuntimeError(
            "PPK-laskenta ei tuottanut yhtään kelvollista epookkia.\n"
            f"Tarkista, että havaintoajat menevät päällekkäin:\n"
            f"• Rover ({rover_obs.name}): {r_span}\n"
            f"• Tukiasema ({base_obs.name}): {b_span}"
        )

    _write_llh_pos_from_xyz(pos_llh, xyz_rows, res_headers)

    q_counts: Dict[int, int] = {}
    ratios: List[float] = []
    bad_spans: List[Tuple[str, str, int]] = []
    cur_bad_start: Optional[str] = None
    cur_bad_end: Optional[str] = None
    cur_bad_q = 0

    for row in xyz_rows:
        ts = row["ts"]
        q = row["q"]
        q_counts[q] = q_counts.get(q, 0) + 1
        if q == 1:
            ratios.append(row["ratio"])
        if q != 1:
            if cur_bad_start is None:
                cur_bad_start = ts
                cur_bad_q = q
            cur_bad_end = ts
        else:
            if cur_bad_start is not None:
                bad_spans.append((cur_bad_start, cur_bad_end or cur_bad_start, cur_bad_q))
                cur_bad_start = None
    if cur_bad_start is not None:
        bad_spans.append((cur_bad_start, cur_bad_end or cur_bad_start, cur_bad_q))

    total_ep = sum(q_counts.values())
    fix_ep = q_counts.get(1, 0)
    fix_rows = [r for r in xyz_rows if r["q"] == 1]
    rep_row = fix_rows[-1] if fix_rows else xyz_rows[-1]

    chunk_spread_mm = None
    if len(chunk_summaries) > 1:
        fix_chunks = [c for c in chunk_summaries if c["q"] == 1]
        use_chunks = fix_chunks if fix_chunks else chunk_summaries
        sol_xyz, sol_sdxyz = _weighted_xyz_from_items(use_chunks)
        sol_q = 1 if fix_chunks else use_chunks[-1]["q"]
        sol_ns = round(sum(c["ns"] for c in use_chunks) / len(use_chunks))
        sol_ratio = round(sum(c["ratio"] for c in use_chunks) / len(use_chunks), 1)
        ces, cns, cus = [], [], []
        for c in use_chunks:
            de_m, dn_m, du_m = ecef_diff_to_enu(sol_xyz[0], sol_xyz[1], sol_xyz[2], c["x"], c["y"], c["z"])
            ces.append(abs(de_m) * 1000.0)
            cns.append(abs(dn_m) * 1000.0)
            cus.append(abs(du_m) * 1000.0)
        chunk_spread_mm = {
            "e_mm": round(max(ces), 2),
            "n_mm": round(max(cns), 2),
            "u_mm": round(max(cus), 2),
        }
        emit(
            f"Osien yhdistetty staattinen tulos ({len(use_chunks)} osaa): "
            f"osien max poikkeama E/N/U = {chunk_spread_mm['e_mm']}/{chunk_spread_mm['n_mm']}/{chunk_spread_mm['u_mm']} mm"
        )
    else:
        sol_xyz = [rep_row["x"], rep_row["y"], rep_row["z"]]
        sol_sdxyz = (rep_row["sdx"], rep_row["sdy"], rep_row["sdz"])
        sol_q = rep_row["q"]
        sol_ns = rep_row["ns"]
        sol_ratio = rep_row["ratio"]

    sol_lat, sol_lon, sol_h = ecef_to_llh(sol_xyz[0], sol_xyz[1], sol_xyz[2])
    if len(chunk_summaries) > 1:
        sol_sdn, sol_sde, sol_sdu = ecef_cov_to_enu_sd(
            sol_lat, sol_lon, sol_sdxyz[0], sol_sdxyz[1], sol_sdxyz[2]
        )
    else:
        sol_sdn, sol_sde, sol_sdu = ecef_cov_to_enu_sd(
            sol_lat,
            sol_lon,
            rep_row["sdx"],
            rep_row["sdy"],
            rep_row["sdz"],
            rep_row["sdxy"],
            rep_row["sdyz"],
            rep_row["sdzx"],
        )

    fix_xyz = [(r["x"], r["y"], r["z"]) for r in xyz_rows if r["q"] == 1]
    spread_mm = {"e_mm": 0.0, "n_mm": 0.0, "u_mm": 0.0}
    if len(fix_xyz) > 1:
        es, ns, us = [], [], []
        step_dec = max(1, len(fix_xyz) // 2000)
        for x, y, z in fix_xyz[::step_dec]:
            de_m, dn_m, du_m = ecef_diff_to_enu(sol_xyz[0], sol_xyz[1], sol_xyz[2], x, y, z)
            es.append(abs(de_m) * 1000.0)
            ns.append(abs(dn_m) * 1000.0)
            us.append(abs(du_m) * 1000.0)
        spread_mm = {"e_mm": round(max(es), 2), "n_mm": round(max(ns), 2), "u_mm": round(max(us), 2)}

    enu_diff_mm = None
    if rover_hdr.get("approx_xyz") and any(abs(v) > 1.0 for v in rover_hdr["approx_xyz"]):
        rx, ry, rz = rover_hdr["approx_xyz"]
        de_m, dn_m, du_m = ecef_diff_to_enu(rx, ry, rz, sol_xyz[0], sol_xyz[1], sol_xyz[2])
        enu_diff_mm = {
            "e_mm": round(de_m * 1000.0, 2),
            "n_mm": round(dn_m * 1000.0, 2),
            "u_mm": round(du_m * 1000.0, 2),
        }

    total_elapsed = round(time.monotonic() - t_job0, 2)
    emit(f"Laskenta valmis ({total_elapsed:.1f} s): FIX {100.0 * fix_ep / max(total_ep, 1):.2f}% ({fix_ep}/{total_ep})")

    return {
        "job_dir": str(job_dir),
        "pos_llh_file": str(pos_llh),
        "pos_xyz_file": str(pos_xyz),
        "prepared_cache": {
            "rover_obs": str(rover_obs),
            "base_obs_list": [str(p) for p in prep["base_obs_list"]],
            "nav_list": [str(p) for p in prep["nav_list"]],
        },
        "rover_header": rover_hdr,
        "base_header": base_hdr,
        "ref_xyz_used": [round(v, 4) for v in ref_xyz],
        "delta_h_applied": use_delta_h,
        "total_dh_m": round(total_dh, 4),
        "atx_used": atx_path or "",
        "ionoopt": ionoopt,
        "tropopt": tropopt,
        "baseline_km": round(baseline_km, 2),
        "workers_used": n_workers,
        "elapsed_s": total_elapsed,
        "chunk_summaries": chunk_summaries,
        "chunk_spread_mm": chunk_spread_mm,
        "total_epochs": total_ep,
        "fix_epochs": fix_ep,
        "fix_pct": round(100.0 * fix_ep / max(total_ep, 1), 2),
        "q_counts": q_counts,
        "quality": {
            "min_ratio": round(min(ratios), 2) if ratios else 0.0,
            "mean_ratio": round(sum(ratios) / len(ratios), 2) if ratios else 0.0,
            "max_spread_mm": spread_mm,
            "bad_spans": bad_spans[:10],
        },
        "solution": {
            "lat": sol_lat,
            "lon": sol_lon,
            "height": sol_h,
            "x": sol_xyz[0],
            "y": sol_xyz[1],
            "z": sol_xyz[2],
            "q": sol_q,
            "ns": sol_ns,
            "sdn_m": sol_sdn,
            "sde_m": sol_sde,
            "sdu_m": sol_sdu,
            "ratio": sol_ratio,
        },
        "enu_diff_vs_rover_header_mm": enu_diff_mm,
        "logs": collected_logs,
    }


def run_cycle_analysis(
    params: Dict[str, Any],
    log_cb: Optional[Callable[[str], None]] = None,
) -> Dict[str, Any]:
    t0 = time.monotonic()
    cb = log_cb or params.get("log_cb")
    log_lock = threading.Lock()
    logs: List[str] = []

    def emit(msg: str) -> None:
        stamp = dt.datetime.now().strftime("%H:%M:%S")
        line = f"[{stamp}] {msg}"
        with log_lock:
            logs.append(line)
            if cb:
                try:
                    cb(line)
                except Exception:
                    pass

    cycle_min = int(params.get("cycle_minutes") or 30)
    prep = _prepare_ppk_inputs(params, emit, job_prefix=f"cycles_{cycle_min}m")
    if not prep["has_valid_overlap"] or not prep["ov_t1"] or not prep["ov_t2"] or prep["dur_s"] <= 0:
        raise RuntimeError("Syklianalyysi vaatii yhteisen päällekkäisen havaintoikkunan.")

    ov_t1: dt.datetime = prep["ov_t1"]
    ov_t2: dt.datetime = prep["ov_t2"]
    dur_s: float = prep["dur_s"]
    step_s = max(60, cycle_min * 60)

    # Build contiguous non-overlapping cycle windows, merging any <120s trailing sliver
    raw_bounds: List[Tuple[dt.datetime, dt.datetime]] = []
    cur = ov_t1
    while cur < ov_t2:
        nxt = min(ov_t2, cur + dt.timedelta(seconds=step_s - 1))
        if raw_bounds and (nxt - cur).total_seconds() < 120:
            prev_s, _ = raw_bounds[-1]
            raw_bounds[-1] = (prev_s, nxt)
        else:
            raw_bounds.append((cur, nxt))
        cur = nxt + dt.timedelta(seconds=1)

    if not raw_bounds:
        raw_bounds = [(ov_t1, ov_t2)]

    multi_day = ov_t1.date() != ov_t2.date()
    fmt_lbl = "%m/%d %H:%M" if multi_day else "%H:%M"
    windows: List[Tuple[int, Optional[dt.datetime], Optional[dt.datetime], str]] = []
    cycle_bounds: List[Tuple[dt.datetime, dt.datetime]] = []
    for idx, (s_dt, e_dt) in enumerate(raw_bounds):
        ts_cmd = s_dt - dt.timedelta(seconds=30) if idx == 0 else s_dt
        te_cmd = e_dt + dt.timedelta(seconds=30) if idx == len(raw_bounds) - 1 else e_dt
        lbl = f"{s_dt.strftime(fmt_lbl)}–{e_dt.strftime('%H:%M')}"
        windows.append((idx + 1, ts_cmd, te_cmd, lbl))
        cycle_bounds.append((s_dt, e_dt))

    cpu_n = max(1, os.cpu_count() or 2)
    n_workers = max(1, min(cpu_n, 8, len(windows)))
    solver_timeout = max(300, int(step_s * 0.5) + 180)
    emit(f"Syklianalyysi ({cycle_min} min): {len(windows)} jaksoa ({n_workers} ydintä)...")

    raw_cycles = _run_parallel_windows(
        prep["rnx2rtkp"],
        prep["common_args"],
        prep["input_files"],
        prep["job_dir"],
        windows,
        solver_timeout,
        n_workers,
        emit,
        tag="Sykli",
        stream_first=False,
    )

    cycles: List[Dict[str, Any]] = []
    for w_id, label, _hdrs, ch_rows, elapsed_w in raw_cycles:
        if not ch_rows:
            continue
        s_dt, e_dt = cycle_bounds[w_id - 1]
        fix_rows = [r for r in ch_rows if r["q"] == 1]
        rep = fix_rows[-1] if fix_rows else ch_rows[-1]
        lat, lon, h = ecef_to_llh(rep["x"], rep["y"], rep["z"])
        sdn, sde, sdu = ecef_cov_to_enu_sd(
            lat, lon, rep["sdx"], rep["sdy"], rep["sdz"], rep["sdxy"], rep["sdyz"], rep["sdzx"]
        )
        cycles.append(
            {
                "index": w_id,
                "label": label,
                "start_iso": s_dt.strftime("%Y-%m-%d %H:%M:%S"),
                "end_iso": e_dt.strftime("%Y-%m-%d %H:%M:%S"),
                "epochs": len(ch_rows),
                "fix_epochs": len(fix_rows),
                "fix_pct": round(100.0 * len(fix_rows) / len(ch_rows), 2),
                "ns_avg": round(sum(r["ns"] for r in ch_rows) / len(ch_rows), 1),
                "ratio_min": round(min((r["ratio"] for r in fix_rows), default=0.0), 1),
                "ratio_avg": round(sum((r["ratio"] for r in fix_rows)) / max(len(fix_rows), 1), 1),
                "x": rep["x"],
                "y": rep["y"],
                "z": rep["z"],
                "sdx": rep["sdx"],
                "sdy": rep["sdy"],
                "sdz": rep["sdz"],
                "lat": lat,
                "lon": lon,
                "height": h,
                "sdn_m": sdn,
                "sde_m": sde,
                "sdu_m": sdu,
                "q": rep["q"],
                "elapsed_s": round(elapsed_w, 2),
                "iono_avg": None,
                "iono_max": None,
            }
        )

    if not cycles:
        raise RuntimeError("Syklianalyysi ei tuottanut yhtään kelvollista jaksoa.")

    # Full-dataset reference: use provided full_solution or run full PPK reusing converted RINEX files
    full_sol = params.get("full_solution")
    if not full_sol:
        emit("Lasketaan koko datan vertailuratkaisu...")
        full_params = dict(params)
        full_params["reuse_converted"] = {
            "rover_obs": str(prep["rover_obs"]),
            "base_obs_list": [str(p) for p in prep["base_obs_list"]],
            "nav_list": [str(p) for p in prep["nav_list"]],
        }
        full_res = run_ppk_job(full_params, log_cb=emit)
        full_sol = full_res["solution"]

    fix_cycles = [c for c in cycles if c["q"] == 1]
    use_cycles = fix_cycles if fix_cycles else cycles
    mean_xyz, _ = _weighted_xyz_from_items(use_cycles)
    _mlat, _mlon, mean_h = ecef_to_llh(*mean_xyz)

    fx, fy, fz = float(full_sol["x"]), float(full_sol["y"]), float(full_sol["z"])
    full_h = float(full_sol["height"])

    es_mm: List[float] = []
    ns_mm: List[float] = []
    us_mm: List[float] = []
    for c in cycles:
        de_f, dn_f, du_f = ecef_diff_to_enu(fx, fy, fz, c["x"], c["y"], c["z"])
        de_m, dn_m, du_m = ecef_diff_to_enu(mean_xyz[0], mean_xyz[1], mean_xyz[2], c["x"], c["y"], c["z"])
        c["de_full_mm"] = round(de_f * 1000.0, 2)
        c["dn_full_mm"] = round(dn_f * 1000.0, 2)
        c["du_full_mm"] = round(du_f * 1000.0, 2)
        c["de_mean_mm"] = round(de_m * 1000.0, 2)
        c["dn_mean_mm"] = round(dn_m * 1000.0, 2)
        c["du_mean_mm"] = round(du_m * 1000.0, 2)
        if c in use_cycles:
            es_mm.append(c["de_full_mm"])
            ns_mm.append(c["dn_full_mm"])
            us_mm.append(c["du_full_mm"])

    def _std(vals: List[float]) -> float:
        if len(vals) < 2:
            return 0.0
        avg = sum(vals) / len(vals)
        return math.sqrt(sum((v - avg) ** 2 for v in vals) / len(vals))

    stats = {
        "total_cycles": len(cycles),
        "fix_cycles": len(fix_cycles),
        "std_e_mm": round(_std(es_mm), 2),
        "std_n_mm": round(_std(ns_mm), 2),
        "std_u_mm": round(_std(us_mm), 2),
        "span_e_mm": round(max(es_mm) - min(es_mm), 2) if es_mm else 0.0,
        "span_n_mm": round(max(ns_mm) - min(ns_mm), 2) if ns_mm else 0.0,
        "span_u_mm": round(max(us_mm) - min(us_mm), 2) if us_mm else 0.0,
        "mean_height_m": round(mean_h, 4),
        "full_height_m": round(full_h, 4),
    }
    # Fetch official SWEPOS numeric ionosphere series & Finland/Sweden daily images
    rover_llh = prep["rover_hdr"].get("approx_llh")
    base_llh = prep["base_hdr"].get("approx_llh")
    iono_bundle = fetch_iono_bundle(rover_llh, base_llh, ov_t1, ov_t2, emit)
    iono_pts = iono_bundle.get("series") or []
    if iono_pts:
        for c in cycles:
            cs_dt = dt.datetime.strptime(c["start_iso"], "%Y-%m-%d %H:%M:%S")
            ce_dt = dt.datetime.strptime(c["end_iso"], "%Y-%m-%d %H:%M:%S")
            vals = [v for t, v in iono_pts if cs_dt <= t <= ce_dt]
            if vals:
                c["iono_avg"] = round(sum(vals) / len(vals), 1)
                c["iono_max"] = round(max(vals), 1)

    elapsed_total = round(time.monotonic() - t0, 2)
    emit(
        f"Syklianalyysi valmis ({elapsed_total:.1f} s): {len(cycles)} jaksoa · "
        f"std E/N/U = {stats['std_e_mm']}/{stats['std_n_mm']}/{stats['std_u_mm']} mm"
    )
    return {
        "job_dir": str(prep["job_dir"]),
        "cycle_minutes": cycle_min,
        "ov_start_iso": ov_t1.strftime("%Y-%m-%d %H:%M:%S"),
        "ov_end_iso": ov_t2.strftime("%Y-%m-%d %H:%M:%S"),
        "dur_s": dur_s,
        "baseline_km": round(prep["baseline_km"], 2),
        "workers_used": n_workers,
        "elapsed_s": elapsed_total,
        "prepared_cache": {
            "rover_obs": str(prep["rover_obs"]),
            "base_obs_list": [str(p) for p in prep["base_obs_list"]],
            "nav_list": [str(p) for p in prep["nav_list"]],
        },
        "full_solution": full_sol,
        "mean_height_m": mean_h,
        "stats": stats,
        "cycles": cycles,
        "iono": iono_bundle,
        "logs": logs,
    }


def _http_get_bytes(url: str, timeout: int = 10) -> Tuple[bytes, Dict[str, str]]:
    req = urllib.request.Request(url, headers={"User-Agent": "GNSS-PPK-Studio/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        hdrs = {k.lower(): v for k, v in resp.headers.items()}
        return resp.read(), hdrs


def fetch_iono_bundle(
    rover_llh: Optional[List[float]],
    base_llh: Optional[List[float]],
    ov_t1: dt.datetime,
    ov_t2: dt.datetime,
    emit: Optional[Callable[[str], None]] = None,
) -> Dict[str, Any]:
    dates: List[dt.date] = []
    d = ov_t1.date()
    while d <= ov_t2.date():
        dates.append(d)
        d += dt.timedelta(days=1)

    series: List[Tuple[dt.datetime, float]] = []
    series_source = ""
    cand_coords: List[Tuple[str, float, float]] = []
    if rover_llh and len(rover_llh) >= 2:
        cand_coords.append(("Rover", float(rover_llh[0]), float(rover_llh[1])))
    if base_llh and len(base_llh) >= 2:
        cand_coords.append(("Tukiasema", float(base_llh[0]), float(base_llh[1])))
    cand_coords.append(("Pohjois-Ruotsi (SWEPOS)", 65.55, 22.15))

    for label, lat, lon in cand_coords:
        tmp_series: List[Tuple[dt.datetime, float]] = []
        ok_any = False
        for day in dates:
            try:
                payload = json.dumps({"lat": lat, "lon": lon, "date": day.strftime("%Y-%m-%d")}).encode("utf-8")
                req = urllib.request.Request(
                    "https://swepos.lantmateriet.se/services/ionomonitorservice.asmx/GetIonoDataForPosition",
                    data=payload,
                    headers={"Content-Type": "application/json", "User-Agent": "GNSS-PPK-Studio/1.0"},
                )
                with urllib.request.urlopen(req, timeout=8) as r:
                    arr = json.loads(r.read().decode("utf-8")).get("d") or []
                for item in arr:
                    raw_t = str(item.get("GpsTime") or "")
                    m = re.search(r"(\d+)", raw_t)
                    if not m:
                        continue
                    t_utc = dt.datetime.fromtimestamp(int(m.group(1)) / 1000.0, tz=dt.timezone.utc).replace(tzinfo=None)
                    if ov_t1 <= t_utc <= ov_t2:
                        tmp_series.append((t_utc, float(item.get("Variability") or 0.0)))
                if arr:
                    ok_any = True
            except Exception:
                continue
        if ok_any and tmp_series:
            tmp_series.sort(key=lambda x: x[0])
            series = tmp_series
            series_source = f"SWEPOS ({label}: {lat:.2f}°, {lon:.2f}°)"
            if emit:
                emit(f"Ionosfääri (SWEPOS 30 s): {len(series)} pistettä ({series_source})")
            break

    # Fetch SWEPOS regional PNG (Norra Norrland) + FINPOS Finland PNG for primary day
    primary_day = ov_t1.date()
    today_utc = dt.datetime.now(dt.timezone.utc).date()
    swepos_img_bytes: Optional[bytes] = None
    swepos_img_note = f"SWEPOS Norra Norrland ({primary_day.strftime('%Y-%m-%d')} UTC)"
    try:
        ymd = primary_day.strftime("%Y%m%d")
        swepos_img_bytes, _ = _http_get_bytes(
            f"https://swepos.lantmateriet.se/services/images/iono_var_1_{ymd}.png", timeout=8
        )
    except Exception:
        swepos_img_note = "SWEPOS-aluekuvaa ei voitu ladata."

    finpos_img_bytes: Optional[bytes] = None
    finpos_img_note = ""
    doy = primary_day.timetuple().tm_yday
    try:
        if primary_day == today_utc:
            finpos_img_bytes, _ = _http_get_bytes(
                "https://finpos.nls.fi/iono/ir_ipi_ip0/PROD_seven2three_IPI.png", timeout=8
            )
            finpos_img_note = f"FINPOS Suomi IPI ({primary_day.strftime('%Y-%m-%d')}, live UTC)"
        else:
            hist_url = f"https://finpos.nls.fi/iono_hist/vanhoja_kuvia/PROD_seven2three_IPI_{doy:03d}.png"
            data, hdrs = _http_get_bytes(hist_url, timeout=8)
            lm = hdrs.get("last-modified", "")
            if str(primary_day.year) in lm:
                finpos_img_bytes = data
                finpos_img_note = f"FINPOS Suomi IPI ({primary_day.strftime('%Y-%m-%d')}, DOY {doy:03d} UTC)"
            else:
                finpos_img_bytes, _ = _http_get_bytes(
                    "https://finpos.nls.fi/iono/ir_ipi_ip0/PROD_seven2three_IPI.png", timeout=8
                )
                yr_m = re.search(r"\b(20\d{2})\b", lm)
                yr_txt = yr_m.group(1) if yr_m else "vanha"
                finpos_img_note = (
                    f"Huom: FINPOS-arkisto DOY {doy:03d} on vuodelta {yr_txt} – "
                    "näytetään tuorein live-kuva"
                )
    except Exception:
        finpos_img_note = "FINPOS Suomi -kuvaa ei voitu ladata."

    return {
        "series": series,
        "series_source": series_source,
        "swepos_png": swepos_img_bytes,
        "swepos_note": swepos_img_note,
        "finpos_png": finpos_img_bytes,
        "finpos_note": finpos_img_note,
        "ov_t1_iso": ov_t1.strftime("%Y-%m-%d %H:%M:%S"),
        "ov_t2_iso": ov_t2.strftime("%Y-%m-%d %H:%M:%S"),
    }


def solve_selected_spans(
    params: Dict[str, Any],
    spans: List[Tuple[dt.datetime, dt.datetime]],
    log_cb: Optional[Callable[[str], None]] = None,
) -> Dict[str, Any]:
    t0 = time.monotonic()
    cb = log_cb or params.get("log_cb")
    log_lock = threading.Lock()
    logs: List[str] = []

    def emit(msg: str) -> None:
        stamp = dt.datetime.now().strftime("%H:%M:%S")
        line = f"[{stamp}] {msg}"
        with log_lock:
            logs.append(line)
            if cb:
                try:
                    cb(line)
                except Exception:
                    pass

    if not spans:
        raise ValueError("Valitse vähintään yksi aikajakso lopulliseen laskentaan.")

    # Merge contiguous/touching spans cleanly (< 5s gap)
    spans_sorted = sorted(spans, key=lambda x: x[0])
    merged: List[Tuple[dt.datetime, dt.datetime]] = [spans_sorted[0]]
    for s_dt, e_dt in spans_sorted[1:]:
        ps, pe = merged[-1]
        if (s_dt - pe).total_seconds() <= 5.0:
            merged[-1] = (ps, max(pe, e_dt))
        else:
            merged.append((s_dt, e_dt))

    prep = _prepare_ppk_inputs(params, emit, job_prefix="selected")
    windows: List[Tuple[int, Optional[dt.datetime], Optional[dt.datetime], str]] = []
    for idx, (s_dt, e_dt) in enumerate(merged, 1):
        windows.append((idx, s_dt, e_dt, f"{s_dt.strftime('%H:%M')}–{e_dt.strftime('%H:%M')}"))

    dur_sum = sum((e - s).total_seconds() for s, e in merged)
    cpu_n = max(1, os.cpu_count() or 2)
    n_workers = max(1, min(cpu_n, 8, len(windows)))
    solver_timeout = max(300, int(dur_sum * 0.25) + 240)

    emit(f"Lasketaan lopullinen tulos {len(windows)} puhtaasta aikavälistä ({dur_sum/60.0:.1f} min)...")
    res_wins = _run_parallel_windows(
        prep["rnx2rtkp"],
        prep["common_args"],
        prep["input_files"],
        prep["job_dir"],
        windows,
        solver_timeout,
        n_workers,
        emit,
        tag="Puhdas",
        stream_first=(len(windows) == 1),
    )

    xyz_rows: List[Dict[str, Any]] = []
    res_headers: List[str] = []
    win_items: List[Dict[str, Any]] = []
    for _wid, _lbl, ch_hdrs, ch_rows, _el in res_wins:
        if ch_hdrs and not res_headers:
            res_headers = list(ch_hdrs)
        if not ch_rows:
            continue
        xyz_rows.extend(ch_rows)
        fix_r = [r for r in ch_rows if r["q"] == 1]
        rep = fix_r[-1] if fix_r else ch_rows[-1]
        win_items.append(rep)

    if not xyz_rows or not win_items:
        raise RuntimeError("Valituilta aikajaksoilta ei saatu yhtään kelvollista ratkaisua.")

    pos_xyz = prep["job_dir"] / "solution_selected_xyz.pos"
    pos_llh = prep["job_dir"] / "solution_selected_llh.pos"
    pos_xyz.write_text("\n".join([*res_headers, *(r["raw"] for r in xyz_rows)]) + "\n", encoding="utf-8")
    _write_llh_pos_from_xyz(pos_llh, xyz_rows, res_headers)

    fix_items = [it for it in win_items if it["q"] == 1]
    use_items = fix_items if fix_items else win_items
    sol_xyz, sol_sdxyz = _weighted_xyz_from_items(use_items)
    lat, lon, h = ecef_to_llh(*sol_xyz)
    sdn, sde, sdu = ecef_cov_to_enu_sd(lat, lon, *sol_sdxyz)
    fix_ep = sum(1 for r in xyz_rows if r["q"] == 1)
    tot_ep = len(xyz_rows)

    enu_hdr = None
    rh = prep["rover_hdr"]
    if rh.get("approx_xyz") and any(abs(v) > 1.0 for v in rh["approx_xyz"]):
        de, dn, du = ecef_diff_to_enu(*rh["approx_xyz"], *sol_xyz)
        enu_hdr = {"e_mm": round(de * 1000.0, 2), "n_mm": round(dn * 1000.0, 2), "u_mm": round(du * 1000.0, 2)}

    return {
        "job_dir": str(prep["job_dir"]),
        "pos_llh_file": str(pos_llh),
        "pos_xyz_file": str(pos_xyz),
        "spans_count": len(windows),
        "duration_min": round(dur_sum / 60.0, 1),
        "elapsed_s": round(time.monotonic() - t0, 2),
        "total_epochs": tot_ep,
        "fix_epochs": fix_ep,
        "fix_pct": round(100.0 * fix_ep / max(tot_ep, 1), 2),
        "solution": {
            "lat": lat,
            "lon": lon,
            "height": h,
            "x": sol_xyz[0],
            "y": sol_xyz[1],
            "z": sol_xyz[2],
            "q": 1 if fix_items else use_items[-1]["q"],
            "ns": round(sum(it["ns"] for it in use_items) / len(use_items)),
            "sdn_m": sdn,
            "sde_m": sde,
            "sdu_m": sdu,
            "ratio": round(sum(it["ratio"] for it in use_items) / len(use_items), 1),
        },
        "enu_diff_vs_rover_header_mm": enu_hdr,
    }


# ---------------------------------------------------------------------------
# Background Qt worker & custom widgets
# ---------------------------------------------------------------------------
class _FnThread(QThread):
    succeeded = pyqtSignal(object)
    failed = pyqtSignal(str)
    logged = pyqtSignal(str)

    def __init__(self, fn: Callable[..., Any], pass_log: bool = False) -> None:
        super().__init__()
        self._fn = fn
        self._pass_log = pass_log

    def run(self) -> None:
        try:
            res = self._fn(self.logged.emit) if self._pass_log else self._fn()
            self.succeeded.emit(res)
        except Exception as exc:
            self.failed.emit(str(exc))


class MountComboBox(QComboBox):
    clickedEmpty = pyqtSignal()

    def __init__(self) -> None:
        super().__init__()
        self.setEditable(True)
        self.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
        if self.lineEdit():
            self.lineEdit().setPlaceholderText("klikkaa valitaksesi tai kirjoita")
            self.lineEdit().installEventFilter(self)

    def eventFilter(self, obj: Any, event: Any) -> bool:
        if obj is self.lineEdit() and event.type() == event.Type.MouseButtonPress:
            if self.count() == 0:
                self.clickedEmpty.emit()
            else:
                self.showPopup()
        return super().eventFilter(obj, event)

    def showPopup(self) -> None:
        if self.count() == 0:
            self.clickedEmpty.emit()
            return
        super().showPopup()


class FileDropZone(QFrame):
    filesDropped = pyqtSignal(list)
    clicked = pyqtSignal()

    def __init__(self, title: str, subtitle: str) -> None:
        super().__init__()
        self.setObjectName("DropZone")
        self.setAcceptDrops(True)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(18, 16, 18, 16)
        lay.setSpacing(4)
        self.lbl_title = QLabel(title)
        self.lbl_title.setObjectName("DropTitle")
        self.lbl_title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_sub = QLabel(subtitle)
        self.lbl_sub.setObjectName("Muted")
        self.lbl_sub.setAlignment(Qt.AlignmentFlag.AlignCenter)
        lay.addWidget(self.lbl_title)
        lay.addWidget(self.lbl_sub)

    def mousePressEvent(self, event: Any) -> None:
        self.clicked.emit()
        super().mousePressEvent(event)

    def dragEnterEvent(self, event: QDragEnterEvent) -> None:
        if event.mimeData().hasUrls():
            event.acceptProposedAction()
            self.setProperty("drag", True)
            self.style().unpolish(self)
            self.style().polish(self)

    def dragLeaveEvent(self, event: Any) -> None:
        self.setProperty("drag", False)
        self.style().unpolish(self)
        self.style().polish(self)

    def dropEvent(self, event: QDropEvent) -> None:
        self.setProperty("drag", False)
        self.style().unpolish(self)
        self.style().polish(self)
        paths = [u.toLocalFile() for u in event.mimeData().urls() if u.isLocalFile()]
        if paths:
            self.filesDropped.emit(paths)


class CycleChartWidget(QFrame):
    """Interactive light-theme QPainter chart; click or drag to exclude/restore cycles."""

    cycleToggled = pyqtSignal(int)
    cyclesExclusionRequested = pyqtSignal(list, bool)

    def __init__(self, mode: str, title: str) -> None:
        super().__init__()
        self._mode = mode
        self._title = title
        self._cycles: List[Dict[str, Any]] = []
        self._excluded: List[bool] = []
        self._iono_pts: List[Tuple[dt.datetime, float]] = []
        self._ov_t1: Optional[dt.datetime] = None
        self._ov_t2: Optional[dt.datetime] = None
        self._full_h: Optional[float] = None
        self._mean_h: Optional[float] = None
        self._clean_mean_h: Optional[float] = None
        self._hover_idx: int = -1
        self._pts_x: List[float] = []
        self._drag_btn: Any = None
        self._drag_x0: float = 0.0
        self._drag_x1: float = 0.0
        self.setMinimumHeight(210 if mode == "iono" else 230)
        self.setMouseTracking(True)
        self.setCursor(Qt.CursorShape.CrossCursor)
        self.setStyleSheet("background-color: #ffffff; border: 1px solid #cbd5e1; border-radius: 10px;")

    def set_data(self, analysis: Optional[Dict[str, Any]], excluded: Optional[List[bool]] = None) -> None:
        if not analysis:
            self._cycles = []
            self._excluded = []
            self._iono_pts = []
            self._ov_t1 = None
            self._ov_t2 = None
            self._full_h = None
            self._mean_h = None
            self._clean_mean_h = None
        else:
            self._cycles = list(analysis.get("cycles") or [])
            self._excluded = list(excluded) if excluded and len(excluded) == len(self._cycles) else [False] * len(self._cycles)
            iono_b = analysis.get("iono") or {}
            self._iono_pts = list(iono_b.get("series") or [])
            s1, s2 = analysis.get("ov_start_iso"), analysis.get("ov_end_iso")
            self._ov_t1 = dt.datetime.strptime(s1, "%Y-%m-%d %H:%M:%S") if s1 else None
            self._ov_t2 = dt.datetime.strptime(s2, "%Y-%m-%d %H:%M:%S") if s2 else None
            full_s = analysis.get("full_solution") or {}
            self._full_h = float(full_s["height"]) if "height" in full_s else None
            self._mean_h = float(analysis["mean_height_m"]) if "mean_height_m" in analysis else None
            self._clean_mean_h = self._mean_h
        self._hover_idx = -1
        self._drag_btn = None
        self.update()

    def set_excluded(self, excluded: List[bool], clean_mean_h: Optional[float] = None) -> None:
        if len(excluded) == len(self._cycles):
            self._excluded = list(excluded)
            self._clean_mean_h = clean_mean_h
            self.update()

    def leaveEvent(self, event: Any) -> None:
        self._hover_idx = -1
        self.update()
        super().leaveEvent(event)

    def _cycle_x_positions(self) -> List[float]:
        w = self.width()
        ml, mr = 74, 22
        cw = max(40, w - ml - mr)
        n = len(self._cycles)
        if not n:
            return []
        if self._mode == "iono" and self._ov_t1 and self._ov_t2 and self._ov_t2 > self._ov_t1:
            tot_s = (self._ov_t2 - self._ov_t1).total_seconds()
            pos: List[float] = []
            for c in self._cycles:
                s_dt = dt.datetime.strptime(c["start_iso"], "%Y-%m-%d %H:%M:%S")
                e_dt = dt.datetime.strptime(c["end_iso"], "%Y-%m-%d %H:%M:%S")
                mid = s_dt + (e_dt - s_dt) * 0.5
                frac = max(0.0, min(1.0, (mid - self._ov_t1).total_seconds() / tot_s))
                pos.append(ml + cw * frac)
            return pos
        return [ml + cw * (0.5 if n == 1 else i / max(n - 1, 1)) for i in range(n)]

    def mousePressEvent(self, event: QMouseEvent) -> None:
        if self._cycles and event.button() in (Qt.MouseButton.LeftButton, Qt.MouseButton.RightButton):
            self._drag_btn = event.button()
            self._drag_x0 = event.position().x()
            self._drag_x1 = self._drag_x0
            self.update()
        super().mousePressEvent(event)

    def mouseReleaseEvent(self, event: QMouseEvent) -> None:
        if self._drag_btn is not None and event.button() == self._drag_btn and self._cycles:
            x0, x1 = min(self._drag_x0, self._drag_x1), max(self._drag_x0, self._drag_x1)
            btn = self._drag_btn
            self._drag_btn = None
            cxs = self._cycle_x_positions()
            if cxs:
                if abs(x1 - x0) >= 10.0:
                    hits = [i for i, cx in enumerate(cxs) if x0 <= cx <= x1]
                    if not hits:
                        best_i = min(range(len(cxs)), key=lambda i: abs(cxs[i] - 0.5 * (x0 + x1)))
                        hits = [best_i]
                    self.cyclesExclusionRequested.emit(hits, btn == Qt.MouseButton.LeftButton)
                else:
                    best_i = min(range(len(cxs)), key=lambda i: abs(cxs[i] - event.position().x()))
                    if abs(cxs[best_i] - event.position().x()) <= 48.0:
                        if btn == Qt.MouseButton.RightButton:
                            self.cyclesExclusionRequested.emit([best_i], False)
                        else:
                            self.cycleToggled.emit(best_i)
            self.update()
        else:
            self._drag_btn = None
        super().mouseReleaseEvent(event)

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        if self._drag_btn is not None:
            self._drag_x1 = event.position().x()
            self.update()
            super().mouseMoveEvent(event)
            return
        cxs = self._cycle_x_positions()
        if not self._cycles or not cxs:
            super().mouseMoveEvent(event)
            return
        mx = event.position().x()
        best_i = min(range(len(cxs)), key=lambda i: abs(cxs[i] - mx))
        if abs(cxs[best_i] - mx) <= 36.0:
            if self._hover_idx != best_i:
                self._hover_idx = best_i
                self.update()
            c = self._cycles[best_i]
            iono_str = (
                f"Ionosfääri (SWEPOS): ka {c['iono_avg']} / max {c['iono_max']} mm\n"
                if c.get("iono_max") is not None
                else ""
            )
            excl_str = " [OHITETTU · klikkaa palauttaaksesi]" if (best_i < len(self._excluded) and self._excluded[best_i]) else " [klikkaa tai maalaa poistaaksesi]"
            tip = (
                f"{c['label']}{excl_str}\n"
                f"Korkeus H: {c['height']:.4f} m (σU={c['sdu_m']*1000:.1f} mm)\n"
                f"Vs koko data: dE={c.get('de_full_mm', 0):+.2f}, "
                f"dN={c.get('dn_full_mm', 0):+.2f}, dU={c.get('du_full_mm', 0):+.2f} mm\n"
                f"{iono_str}"
                f"FIX: {c['fix_pct']}% ({c['fix_epochs']}/{c['epochs']}) · Ratio ka={c['ratio_avg']} · Sat ka={c['ns_avg']}"
            )
            QToolTip.showText(event.globalPosition().toPoint(), tip, self)
        else:
            if self._hover_idx != -1:
                self._hover_idx = -1
                self.update()
            QToolTip.hideText()
        super().mouseMoveEvent(event)

    def paintEvent(self, event: QPaintEvent) -> None:
        super().paintEvent(event)
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        ml, mr, mt, mb = 74, 22, 34, 34
        cw = max(40, w - ml - mr)
        ch = max(40, h - mt - mb)

        p.setPen(QColor("#0f172a"))
        f_title = QFont(self.font())
        f_title.setBold(True)
        f_title.setPointSize(10)
        p.setFont(f_title)
        p.drawText(ml, 22, self._title)

        has_data = bool(self._iono_pts) if self._mode == "iono" else bool(self._cycles)
        if not has_data:
            p.setPen(QColor("#64748b"))
            f_empty = QFont(self.font())
            f_empty.setBold(False)
            p.setFont(f_empty)
            empty_txt = (
                "SWEPOS-ionosfäärisarjaa ei ole vielä ladattu (tai yhteys puuttuu)"
                if self._mode == "iono"
                else "Aja syklianalyysi nähdäksesi graafin"
            )
            p.drawText(QRectF(ml, mt, cw, ch), Qt.AlignmentFlag.AlignCenter, empty_txt)
            return

        n = len(self._cycles)
        xs = self._cycle_x_positions()
        self._pts_x = xs

        if self._mode == "height":
            vals = [c["height"] for c in self._cycles]
            if self._full_h is not None:
                vals.append(self._full_h)
            if self._mean_h is not None:
                vals.append(self._mean_h)
            vmin, vmax = min(vals), max(vals)
            pad = max(0.004, (vmax - vmin) * 0.22)
            y0, y1 = vmin - pad, vmax + pad
        elif self._mode == "enu_diff":
            vals = [0.0]
            for c in self._cycles:
                vals.extend([c.get("de_full_mm", 0.0), c.get("dn_full_mm", 0.0), c.get("du_full_mm", 0.0)])
            abs_m = max(10.0, max(abs(v) for v in vals) * 1.18)
            y0, y1 = -abs_m, abs_m
        else:
            max_v = max([v for _t, v in self._iono_pts] + [25.0])
            y0, y1 = 0.0, min(60.0, max(25.0, max_v * 1.12))

        def _y_px(val: float) -> float:
            if abs(y1 - y0) < 1e-9:
                return mt + ch * 0.5
            return mt + ch * (1.0 - (val - y0) / (y1 - y0))

        # Iono severity zone bands
        if self._mode == "iono":
            bands = [
                (0.0, 10.0, QColor(34, 197, 94, 42)),
                (10.0, 15.0, QColor(234, 179, 8, 48)),
                (15.0, 22.0, QColor(249, 115, 22, 55)),
                (22.0, y1, QColor(239, 68, 68, 55)),
            ]
            for b0, b1, col in bands:
                c0, c1 = max(y0, b0), min(y1, b1)
                if c1 > c0:
                    yp_top, yp_bot = _y_px(c1), _y_px(c0)
                    p.fillRect(QRectF(ml, yp_top, cw, yp_bot - yp_top), col)

        # Horizontal grid & Y labels
        f_axis = QFont(self.font())
        f_axis.setBold(False)
        f_axis.setPointSize(9)
        p.setFont(f_axis)
        ticks = 5
        for ti in range(ticks):
            frac = ti / (ticks - 1)
            yv = y0 + (y1 - y0) * frac
            yp = _y_px(yv)
            p.setPen(QPen(QColor("#e2e8f0"), 1))
            p.drawLine(QPointF(ml, yp), QPointF(ml + cw, yp))
            p.setPen(QColor("#475569"))
            lbl = f"{yv:.4f}" if self._mode == "height" else f"{yv:.0f}" if self._mode == "iono" else f"{yv:+.1f}"
            p.drawText(QRectF(4, yp - 9, ml - 10, 18), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, lbl)

        # Excluded cycle shading across all charts
        if n > 0 and self._excluded:
            half_w = (cw / max(n, 1)) * 0.48 if n > 1 else cw * 0.3
            for i, ex in enumerate(self._excluded):
                if ex:
                    p.fillRect(QRectF(max(ml, xs[i] - half_w), mt, min(ml + cw, xs[i] + half_w) - max(ml, xs[i] - half_w), ch), QColor(220, 38, 38, 32))

        # Active drag-selection preview band
        if self._drag_btn is not None and abs(self._drag_x1 - self._drag_x0) >= 6.0:
            dx0 = max(float(ml), min(self._drag_x0, self._drag_x1))
            dx1 = min(float(ml + cw), max(self._drag_x0, self._drag_x1))
            if dx1 > dx0:
                bcol = QColor(220, 38, 38, 52) if self._drag_btn == Qt.MouseButton.LeftButton else QColor(22, 163, 74, 52)
                p.fillRect(QRectF(dx0, mt, dx1 - dx0, ch), bcol)

        # Reference lines & legends
        if self._mode == "height":
            if self._full_h is not None:
                yf = _y_px(self._full_h)
                p.setPen(QPen(QColor("#16a34a"), 1.8, Qt.PenStyle.DashLine))
                p.drawLine(QPointF(ml, yf), QPointF(ml + cw, yf))
            ref_ka = self._clean_mean_h if (any(self._excluded) and self._clean_mean_h is not None) else self._mean_h
            if ref_ka is not None:
                ym = _y_px(ref_ka)
                p.setPen(QPen(QColor("#d97706"), 1.6, Qt.PenStyle.DotLine))
                p.drawLine(QPointF(ml, ym), QPointF(ml + cw, ym))
            lx = ml + cw - 335
            p.setPen(QColor("#15803d"))
            p.drawText(lx, 22, f"-- Koko data ({self._full_h:.4f} m)" if self._full_h is not None else "")
            p.setPen(QColor("#b45309"))
            ka_lbl = f"·· Puhtaat ({ref_ka:.4f} m)" if any(self._excluded) else f"·· Ka ({ref_ka:.4f} m)"
            p.drawText(lx + 170, 22, ka_lbl if ref_ka is not None else "")
        elif self._mode == "enu_diff":
            y_p5, y_m5 = _y_px(5.0), _y_px(-5.0)
            p.fillRect(QRectF(ml, y_p5, cw, y_m5 - y_p5), QColor(22, 163, 74, 24))
            yz = _y_px(0.0)
            p.setPen(QPen(QColor("#64748b"), 1.5, Qt.PenStyle.DashLine))
            p.drawLine(QPointF(ml, yz), QPointF(ml + cw, yz))
            lx = ml + cw - 255
            p.setPen(QColor("#0284c7"))
            p.drawText(lx, 22, "— dE (mm)")
            p.setPen(QColor("#16a34a"))
            p.drawText(lx + 80, 22, "— dN (mm)")
            p.setPen(QColor("#dc2626"))
            p.drawText(lx + 160, 22, "— dU (mm)")
        else:
            lx = ml + cw - 240
            p.setPen(QColor("#15803d"))
            p.drawText(lx, 22, "Vihreä <10 · ")
            p.setPen(QColor("#b45309"))
            p.drawText(lx + 75, 22, "Keltainen 10–15 · ")
            p.setPen(QColor("#b91c1c"))
            p.drawText(lx + 178, 22, "Häiriö >15")

        if 0 <= self._hover_idx < n:
            hx = xs[self._hover_idx]
            p.setPen(QPen(QColor("#475569"), 1, Qt.PenStyle.DashLine))
            p.drawLine(QPointF(hx, mt), QPointF(hx, mt + ch))

        # Plot series
        if self._mode == "height":
            if n > 1:
                path = QPainterPath()
                path.moveTo(xs[0], _y_px(self._cycles[0]["height"]))
                for i in range(1, n):
                    path.lineTo(xs[i], _y_px(self._cycles[i]["height"]))
                p.setPen(QPen(QColor("#0284c7"), 2.2))
                p.drawPath(path)
            for i, c in enumerate(self._cycles):
                xp, yp = xs[i], _y_px(c["height"])
                sd = max(0.0005, c["sdu_m"])
                p.setPen(QPen(QColor("#64748b"), 1.3))
                p.drawLine(QPointF(xp, _y_px(c["height"] + sd)), QPointF(xp, _y_px(c["height"] - sd)))
                is_ex = i < len(self._excluded) and self._excluded[i]
                col = QColor("#94a3b8" if is_ex else "#0284c7" if c["fix_pct"] >= 99.0 else "#d97706" if c["fix_pct"] >= 90.0 else "#dc2626")
                r = 5.5 if i == self._hover_idx else 4.2
                p.setPen(QPen(QColor("#ffffff"), 1.3))
                p.setBrush(col)
                p.drawEllipse(QPointF(xp, yp), r, r)
        elif self._mode == "enu_diff":
            for key, color, width in [("de_full_mm", "#0284c7", 1.9), ("dn_full_mm", "#16a34a", 1.9), ("du_full_mm", "#dc2626", 2.4)]:
                qcol = QColor(color)
                if n > 1:
                    path = QPainterPath()
                    path.moveTo(xs[0], _y_px(self._cycles[0].get(key, 0.0)))
                    for i in range(1, n):
                        path.lineTo(xs[i], _y_px(self._cycles[i].get(key, 0.0)))
                    p.setPen(QPen(qcol, width))
                    p.drawPath(path)
                for i, c in enumerate(self._cycles):
                    yp = _y_px(c.get(key, 0.0))
                    is_ex = i < len(self._excluded) and self._excluded[i]
                    r = 5.0 if i == self._hover_idx else 3.4
                    p.setPen(QPen(QColor("#ffffff"), 1.1))
                    p.setBrush(QColor("#cbd5e1") if is_ex else qcol)
                    p.drawEllipse(QPointF(xs[i], yp), r, r)
        else:
            if self._ov_t1 and self._ov_t2 and self._ov_t2 > self._ov_t1:
                tot_s = (self._ov_t2 - self._ov_t1).total_seconds()
                path = QPainterPath()
                first_pt = True
                for t_pt, val in self._iono_pts:
                    frac = max(0.0, min(1.0, (t_pt - self._ov_t1).total_seconds() / tot_s))
                    x_pt = ml + cw * frac
                    y_pt = _y_px(val)
                    if first_pt:
                        path.moveTo(x_pt, y_pt)
                        first_pt = False
                    else:
                        path.lineTo(x_pt, y_pt)
                p.setPen(QPen(QColor("#0f172a"), 2.0))
                p.drawPath(path)

        # X-axis labels
        p.setPen(QColor("#475569"))
        if n > 0:
            max_lbls = max(2, cw // 82)
            step = max(1, math.ceil(n / max_lbls))
            for i in range(0, n, step):
                lbl = self._cycles[i]["label"].split("–")[0]
                p.drawText(QRectF(xs[i] - 42, mt + ch + 6, 84, 20), Qt.AlignmentFlag.AlignCenter, lbl)
            if n > 1 and (n - 1) % step != 0:
                lbl = self._cycles[-1]["label"].split("–")[0]
                p.drawText(QRectF(xs[-1] - 42, mt + ch + 6, 84, 20), Qt.AlignmentFlag.AlignCenter, lbl)
        elif self._ov_t1 and self._ov_t2:
            p.drawText(QRectF(ml - 20, mt + ch + 6, 84, 20), Qt.AlignmentFlag.AlignCenter, self._ov_t1.strftime("%H:%M"))
            p.drawText(QRectF(ml + cw - 64, mt + ch + 6, 84, 20), Qt.AlignmentFlag.AlignCenter, self._ov_t2.strftime("%H:%M"))


# ---------------------------------------------------------------------------
# Modern PyQt6 Main Window (Light Theme)
# ---------------------------------------------------------------------------
QSS = """
QMainWindow, QWidget {
    background-color: #f1f5f9;
    color: #0f172a;
    font-family: "Inter", "Segoe UI", "SF Pro Text", system-ui, sans-serif;
    font-size: 13px;
}
#Sidebar {
    background-color: #ffffff;
    border-right: 1px solid #cbd5e1;
}
#AppLogo {
    font-size: 17px;
    font-weight: 700;
    color: #0f172a;
}
#AppSub {
    font-size: 11px;
    color: #64748b;
}
QPushButton#NavBtn {
    text-align: left;
    padding: 12px 14px;
    border-radius: 10px;
    background-color: transparent;
    color: #334155;
    font-weight: 600;
    font-size: 13px;
    border: 1px solid transparent;
}
QPushButton#NavBtn:hover {
    background-color: #f1f5f9;
    color: #0f172a;
}
QPushButton#NavBtn[active="true"] {
    background-color: #e0f2fe;
    color: #0369a1;
    border: 1px solid #7dd3fc;
}
QFrame#Card {
    background-color: #ffffff;
    border: 1px solid #cbd5e1;
    border-radius: 12px;
}
QFrame#DropZone {
    background-color: #f8fafc;
    border: 2px dashed #94a3b8;
    border-radius: 12px;
}
QFrame#DropZone:hover, QFrame#DropZone[drag="true"] {
    border-color: #0284c7;
    background-color: #e0f2fe;
}
QLabel#CardTitle {
    font-size: 15px;
    font-weight: 700;
    color: #0f172a;
}
QLabel#PageTitle {
    font-size: 20px;
    font-weight: 700;
    color: #0f172a;
}
QLabel#DropTitle {
    font-size: 14px;
    font-weight: 600;
    color: #0369a1;
}
QLabel#Muted {
    color: #475569;
    font-size: 12px;
}
QLabel#FieldLabel {
    color: #475569;
    font-size: 11px;
    font-weight: 600;
}
QLabel#BadgeOk {
    background-color: #dcfce7;
    color: #166534;
    border: 1px solid #86efac;
    border-radius: 999px;
    padding: 3px 10px;
    font-size: 11px;
    font-weight: 600;
}
QLabel#BadgeWarn {
    background-color: #fef3c7;
    color: #92400e;
    border: 1px solid #fcd34d;
    border-radius: 999px;
    padding: 3px 10px;
    font-size: 11px;
    font-weight: 600;
}
QLabel#BadgeErr {
    background-color: #fee2e2;
    color: #991b1b;
    border: 1px solid #fca5a5;
    border-radius: 999px;
    padding: 3px 10px;
    font-size: 11px;
    font-weight: 600;
}
QLineEdit, QComboBox, QTextEdit {
    background-color: #ffffff;
    border: 1px solid #cbd5e1;
    border-radius: 8px;
    padding: 7px 10px;
    color: #0f172a;
    selection-background-color: #0284c7;
    selection-color: #ffffff;
}
QLineEdit:focus, QComboBox:focus, QTextEdit:focus {
    border-color: #0284c7;
}
QPushButton {
    background-color: #e2e8f0;
    color: #0f172a;
    border: 1px solid #cbd5e1;
    border-radius: 8px;
    padding: 8px 14px;
    font-weight: 600;
}
QPushButton:hover {
    background-color: #cbd5e1;
    border-color: #94a3b8;
}
QPushButton#PrimaryBtn {
    background-color: #0284c7;
    color: #ffffff;
    border: 1px solid #0369a1;
}
QPushButton#PrimaryBtn:hover {
    background-color: #0369a1;
}
QPushButton#PrimaryBtn:disabled {
    background-color: #e2e8f0;
    color: #94a3b8;
    border-color: #cbd5e1;
}
QPushButton#SuccessBtn {
    background-color: #16a34a;
    color: #ffffff;
    border: 1px solid #15803d;
}
QPushButton#SuccessBtn:hover {
    background-color: #15803d;
}
QPushButton#DangerBtn {
    background-color: #dc2626;
    color: #ffffff;
    border: 1px solid #b91c1c;
}
QTableWidget {
    background-color: #ffffff;
    border: 1px solid #cbd5e1;
    border-radius: 8px;
    gridline-color: #e2e8f0;
    alternate-background-color: #f8fafc;
    color: #0f172a;
}
QTableWidget::item:selected {
    background-color: #0284c7;
    color: #ffffff;
}
QHeaderView::section {
    background-color: #f1f5f9;
    color: #334155;
    border: 0px;
    border-bottom: 1px solid #cbd5e1;
    padding: 7px 8px;
    font-weight: 700;
    font-size: 11px;
}
QFrame#KpiBox {
    background-color: #f8fafc;
    border: 1px solid #cbd5e1;
    border-radius: 10px;
}
QProgressBar {
    background-color: #e2e8f0;
    border: 1px solid #cbd5e1;
    border-radius: 6px;
    height: 8px;
    text-align: center;
}
QProgressBar::chunk {
    background-color: #0284c7;
    border-radius: 5px;
}
QTabWidget::pane {
    border: 1px solid #cbd5e1;
    border-radius: 8px;
    background-color: #ffffff;
}
QTabBar::tab {
    background-color: #e2e8f0;
    color: #334155;
    padding: 6px 14px;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    margin-right: 4px;
    font-weight: 600;
}
QTabBar::tab:selected {
    background-color: #ffffff;
    color: #0369a1;
    border: 1px solid #cbd5e1;
    border-bottom: 0px;
}
"""


class PpkStudioWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle(APP_TITLE)
        self.resize(1080, 760)
        self.setMinimumSize(900, 640)

        self.cfg = load_config()
        self.recorder = NtripRecorder()
        self.mount_entries: List[Dict[str, str]] = []
        self._threads: List[QThread] = []
        self.last_job_dir: Optional[str] = None
        self._last_ppk_result: Optional[Dict[str, Any]] = None
        self._last_ppk_sig: Optional[Tuple[Any, ...]] = None
        self._last_cycle_result: Optional[Dict[str, Any]] = None
        self.rover_hdr: Dict[str, Any] = {}
        self.base_hdr: Dict[str, Any] = {}

        self._build_ui()
        self._load_values_into_ui()

        self._poll_timer = QTimer(self)
        self._poll_timer.timeout.connect(self._poll_recorder)
        self._poll_timer.start(1000)

    def _make_card(self, title: str = "") -> Tuple[QFrame, QVBoxLayout]:
        frame = QFrame()
        frame.setObjectName("Card")
        lay = QVBoxLayout(frame)
        lay.setContentsMargins(18, 16, 18, 16)
        lay.setSpacing(10)
        if title:
            lbl = QLabel(title)
            lbl.setObjectName("CardTitle")
            lay.addWidget(lbl)
        return frame, lay

    def _field(self, label: str, widget: QWidget) -> QVBoxLayout:
        box = QVBoxLayout()
        box.setSpacing(4)
        lbl = QLabel(label)
        lbl.setObjectName("FieldLabel")
        box.addWidget(lbl)
        box.addWidget(widget)
        return box

    def _make_pw_row(self, edit: QLineEdit) -> QWidget:
        edit.setEchoMode(QLineEdit.EchoMode.Password)
        w = QWidget()
        h = QHBoxLayout(w)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(4)
        btn = QPushButton("Näytä")
        btn.setCheckable(True)
        btn.setFixedWidth(58)
        btn.toggled.connect(
            lambda checked: (
                edit.setEchoMode(QLineEdit.EchoMode.Normal if checked else QLineEdit.EchoMode.Password),
                btn.setText("Piilota" if checked else "Näytä"),
            )
        )
        h.addWidget(edit, 1)
        h.addWidget(btn)
        return w

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root_lay = QHBoxLayout(central)
        root_lay.setContentsMargins(0, 0, 0, 0)
        root_lay.setSpacing(0)

        # Sidebar
        sidebar = QFrame()
        sidebar.setObjectName("Sidebar")
        sidebar.setFixedWidth(235)
        sb_lay = QVBoxLayout(sidebar)
        sb_lay.setContentsMargins(16, 20, 16, 16)
        sb_lay.setSpacing(8)

        logo = QLabel(APP_TITLE)
        logo.setObjectName("AppLogo")
        sub = QLabel("RTKLIB Post-Processing")
        sub.setObjectName("AppSub")
        sb_lay.addWidget(logo)
        sb_lay.addWidget(sub)
        sb_lay.addSpacing(18)

        self.nav_btns: List[QPushButton] = []
        for idx, text in enumerate(
            [
                "1 · NTRIP-tallennin",
                "2 · Tukiasema (MML / SWEPOS)",
                "3 · Jälkilaskenta (PPK)",
                "4 · Syklianalyysi & graafit",
            ]
        ):
            b = QPushButton(text)
            b.setObjectName("NavBtn")
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.clicked.connect(lambda _c=False, i=idx: self._switch_page(i))
            sb_lay.addWidget(b)
            self.nav_btns.append(b)

        sb_lay.addStretch(1)

        # RTKLIB tools badge block
        tools_card = QFrame()
        tools_card.setObjectName("Card")
        tc_lay = QVBoxLayout(tools_card)
        tc_lay.setContentsMargins(12, 10, 12, 10)
        tc_lay.setSpacing(6)
        tc_lay.addWidget(QLabel("RTKLIB-moottori"))
        for tool in ("rnx2rtkp", "convbin", "str2str"):
            ok = bool(find_rtklib_binary(tool))
            row = QHBoxLayout()
            row.addWidget(QLabel(tool))
            badge = QLabel("OK" if ok else "Fallback" if tool == "str2str" else "Puuttuu")
            badge.setObjectName("BadgeOk" if ok else "BadgeWarn" if tool == "str2str" else "BadgeErr")
            row.addWidget(badge)
            tc_lay.addLayout(row)
        sb_lay.addWidget(tools_card)

        btn_work = QPushButton("Avaa työkansio")
        btn_work.clicked.connect(lambda: self._open_folder(str(WORK_DIR)))
        sb_lay.addWidget(btn_work)

        root_lay.addWidget(sidebar)

        # Right main stack inside ScrollArea
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.stack = QStackedWidget()
        scroll.setWidget(self.stack)
        root_lay.addWidget(scroll, 1)

        self.stack.addWidget(self._build_page_ntrip())
        self.stack.addWidget(self._build_page_base())
        self.stack.addWidget(self._build_page_ppk())
        self.stack.addWidget(self._build_page_cycles())

        self._switch_page(0)

    def _switch_page(self, idx: int) -> None:
        self.stack.setCurrentIndex(idx)
        for i, btn in enumerate(self.nav_btns):
            btn.setProperty("active", "true" if i == idx else "false")
            btn.style().unpolish(btn)
            btn.style().polish(btn)
        if idx == 2:
            self._refresh_overlap_status()
        elif idx == 3:
            self._refresh_cycle_summary_info()

    # ---------------- Page 1: NTRIP Recorder ----------------
    def _build_page_ntrip(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(24, 22, 24, 24)
        lay.setSpacing(14)

        title = QLabel("1. NTRIP-tallennin & Mountpoint-selain")
        title.setObjectName("PageTitle")
        lay.addWidget(title)

        card_conn, cl = self._make_card("Caster-yhteys (tallennetaan automaattisesti)")
        grid = QGridLayout()
        grid.setSpacing(10)

        self.ed_rec_host = QLineEdit()
        self.ed_rec_host.setPlaceholderText("esim. caster.centipede.fr")
        self.ed_rec_port = QLineEdit()
        self.ed_rec_mount = MountComboBox()
        self.ed_rec_mount.clickedEmpty.connect(lambda: self._on_browse_mounts(open_popup=True))
        self.ed_rec_mount.activated.connect(self._on_mount_combo_activated)
        self.ed_rec_user = QLineEdit()
        self.ed_rec_pass = QLineEdit()

        grid.addLayout(self._field("Caster (osoite)", self.ed_rec_host), 0, 0)
        grid.addLayout(self._field("Portti", self.ed_rec_port), 0, 1)
        grid.addLayout(self._field("Mountpoint", self.ed_rec_mount), 0, 2)
        grid.addLayout(self._field("Käyttäjä", self.ed_rec_user), 0, 3)
        grid.addLayout(self._field("Salasana", self._make_pw_row(self.ed_rec_pass)), 0, 4)
        cl.addLayout(grid)

        rec_row = QHBoxLayout()
        rec_row.setSpacing(10)
        self.ed_rec_dir = QLineEdit()
        btn_dir = QPushButton("Selaa...")
        btn_dir.clicked.connect(self._pick_rec_dir)
        dir_box = QWidget()
        dh = QHBoxLayout(dir_box)
        dh.setContentsMargins(0, 0, 0, 0)
        dh.setSpacing(4)
        dh.addWidget(self.ed_rec_dir, 1)
        dh.addWidget(btn_dir)

        self.ed_rec_file = QLineEdit()
        self.chk_rec_daily = QCheckBox("Päiväjako (UTC)")
        self.chk_rec_gga = QCheckBox("Lähetä GGA (VRS)")
        self.ed_rec_lat = QLineEdit()
        self.ed_rec_lon = QLineEdit()
        self.ed_rec_hgt = QLineEdit()

        rec_row.addLayout(self._field("Tallennuskansio", dir_box), 3)
        rec_row.addLayout(self._field("Tiedostonimi", self.ed_rec_file), 2)
        cl.addLayout(rec_row)

        opts_row = QHBoxLayout()
        opts_row.addWidget(self.chk_rec_daily)
        opts_row.addWidget(self.chk_rec_gga)
        opts_row.addWidget(QLabel("Lat:"))
        self.ed_rec_lat.setFixedWidth(90)
        opts_row.addWidget(self.ed_rec_lat)
        opts_row.addWidget(QLabel("Lon:"))
        self.ed_rec_lon.setFixedWidth(90)
        opts_row.addWidget(self.ed_rec_lon)
        opts_row.addWidget(QLabel("H:"))
        self.ed_rec_hgt.setFixedWidth(65)
        opts_row.addWidget(self.ed_rec_hgt)
        opts_row.addStretch(1)
        cl.addLayout(opts_row)

        act_row = QHBoxLayout()
        btn_browse = QPushButton("Hae mountpointit (Sourcetable)")
        btn_browse.clicked.connect(self._on_browse_mounts)
        self.btn_rec_start = QPushButton("● Aloita tallennus")
        self.btn_rec_start.setObjectName("PrimaryBtn")
        self.btn_rec_start.clicked.connect(self._on_start_rec)
        self.btn_rec_stop = QPushButton("■ Pysäytä ja siirrä laskentaan →")
        self.btn_rec_stop.setObjectName("DangerBtn")
        self.btn_rec_stop.clicked.connect(self._on_stop_rec)
        self.lbl_rec_status = QLabel("Valmis")
        self.lbl_rec_status.setObjectName("Muted")
        act_row.addWidget(btn_browse)
        act_row.addWidget(self.btn_rec_start)
        act_row.addWidget(self.btn_rec_stop)
        act_row.addStretch(1)
        act_row.addWidget(self.lbl_rec_status)
        cl.addLayout(act_row)

        lay.addWidget(card_conn)

        card_tbl, tl = self._make_card("Casterin mountpointit")
        self.ed_mount_filter = QLineEdit()
        self.ed_mount_filter.setPlaceholderText("Suodata nimellä, formaatilla tai maalla...")
        self.ed_mount_filter.textChanged.connect(self._render_mount_table)
        tl.addWidget(self.ed_mount_filter)

        self.tbl_mounts = QTableWidget(0, 5)
        self.tbl_mounts.setHorizontalHeaderLabels(["Mountpoint", "Formaatti", "Järjestelmät", "Maa", "Kuvaus"])
        self.tbl_mounts.setAlternatingRowColors(True)
        self.tbl_mounts.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.tbl_mounts.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.tbl_mounts.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.tbl_mounts.setMinimumHeight(250)
        self.tbl_mounts.itemSelectionChanged.connect(self._on_mount_selected)
        tl.addWidget(self.tbl_mounts)
        lay.addWidget(card_tbl, 1)

        return page

    # ---------------- Page 2: Base Station ----------------
    def _build_page_base(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(24, 22, 24, 24)
        lay.setSpacing(14)

        title = QLabel("2. Tukiaseman data (Suomi MML / Ruotsi SWEPOS)")
        title.setObjectName("PageTitle")
        lay.addWidget(title)

        # Card A: Finnish MML .zip / local RINEX / RTCM3 folder
        card_mml, ml = self._make_card("Paikalliset tiedostot — MML .zip, RINEX tai .rtcm3-kansio")
        self.base_drop = FileDropZone(
            "Pudota MML .zip, RINEX tai .rtcm3 tähän tai klikkaa valitaksesi",
            "Purkaa automaattisesti .rxo / .obs / .crx.gz havainnot sekä nav/.rxn/.rxg/.rxl/.rxf/.rxp efemeridit",
        )
        self.base_drop.clicked.connect(self._pick_base_files)
        self.base_drop.filesDropped.connect(self._ingest_base_files)
        ml.addWidget(self.base_drop)

        btn_row = QHBoxLayout()
        b_obs = QPushButton("Valitse MML .zip / RINEX / .rtcm3...")
        b_obs.setObjectName("PrimaryBtn")
        b_obs.clicked.connect(self._pick_base_files)
        b_dir = QPushButton("Lataa RTCM3-kansio (oma + tukiasema + eph)...")
        b_dir.clicked.connect(self._pick_rtcm3_folder)
        b_nav = QPushButton("Lisää erillinen efemeridi...")
        b_nav.clicked.connect(self._pick_nav_files)
        btn_row.addWidget(b_obs)
        btn_row.addWidget(b_dir)
        btn_row.addWidget(b_nav)
        btn_row.addStretch(1)
        ml.addLayout(btn_row)
        lay.addWidget(card_mml)

        # Card B: SWEPOS FTP
        card_ftp, fl = self._make_card("Ruotsi — SWEPOS Open FTP (automaattinen CRX → RNX purku)")
        g = QGridLayout()
        g.setSpacing(10)
        self.ed_ftp_host = QLineEdit()
        self.ed_ftp_user = QLineEdit()
        self.ed_ftp_pass = QLineEdit()
        self.ed_ftp_year = QLineEdit()
        self.ed_ftp_doy = QLineEdit()
        self.ed_ftp_station = QLineEdit()

        g.addLayout(self._field("FTP-palvelin", self.ed_ftp_host), 0, 0, 1, 2)
        g.addLayout(self._field("Käyttäjä", self.ed_ftp_user), 0, 2)
        g.addLayout(self._field("Salasana", self._make_pw_row(self.ed_ftp_pass)), 0, 3, 1, 2)

        g.addLayout(self._field("Vuosi", self.ed_ftp_year), 1, 0)
        g.addLayout(self._field("Päivä (DOY)", self.ed_ftp_doy), 1, 1)
        g.addLayout(self._field("Asema", self.ed_ftp_station), 1, 2)

        ftp_btns = QHBoxLayout()
        b_auto = QPushButton("⚡ Hae tallennuksen ajalta")
        b_auto.setObjectName("PrimaryBtn")
        b_auto.clicked.connect(self._on_ftp_auto_from_rover)
        b_days = QPushButton("Hae päivät")
        b_days.clicked.connect(self._on_ftp_days)
        b_st = QPushButton("Listaa asemat")
        b_st.clicked.connect(self._on_ftp_stations)
        b_dl = QPushButton("Lataa päivä")
        b_dl.clicked.connect(self._on_ftp_download)
        ftp_btns.addWidget(b_auto)
        ftp_btns.addWidget(b_days)
        ftp_btns.addWidget(b_st)
        ftp_btns.addWidget(b_dl)
        ftp_btns.addStretch(1)
        fl.addLayout(g)
        fl.addLayout(ftp_btns)

        self.lbl_ftp_status = QLabel("Tunnukset tallennetaan paikallisesti seuraavaa käyttökertaa varten.")
        self.lbl_ftp_status.setObjectName("Muted")
        self.lbl_ftp_status.setWordWrap(True)
        fl.addWidget(self.lbl_ftp_status)
        lay.addWidget(card_ftp)

        # Card C: Selected Base summary
        card_sel, sl = self._make_card("Valitut tukiasematiedostot")
        self.lbl_base_summary = QLabel("Ei vielä valittua tukiasematiedostoa.")
        self.lbl_base_summary.setObjectName("Muted")
        self.lbl_base_summary.setWordWrap(True)
        sl.addWidget(self.lbl_base_summary)

        paths_row = QHBoxLayout()
        self.txt_base_paths = QTextEdit()
        self.txt_base_paths.setFixedHeight(68)
        self.txt_nav_paths = QTextEdit()
        self.txt_nav_paths.setFixedHeight(68)
        paths_row.addLayout(self._field("Havainnot (.obs / .rnx / .rxo)", self.txt_base_paths))
        paths_row.addLayout(self._field("Efemeridit (.nav / .rxn / _GN.rnx)", self.txt_nav_paths))
        sl.addLayout(paths_row)
        lay.addWidget(card_sel)

        return page

    # ---------------- Page 3: PPK Solver ----------------
    def _build_page_ppk(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(24, 22, 24, 24)
        lay.setSpacing(14)

        title = QLabel("3. Staattinen PPK-laskenta (RTKLIB)")
        title.setObjectName("PageTitle")
        lay.addWidget(title)

        card_in, il = self._make_card("Oman tukiaseman / Roverin tiedosto & asetukset")
        self.rover_drop = FileDropZone(
            "Pudota .rtcm3 / .obs / .rnx / .crx.gz tähän tai klikkaa valitaksesi",
            "Tukee sekä raakoja str2str-tallenteita (.rtcm3) että RINEX-tiedostoja",
        )
        self.rover_drop.clicked.connect(self._pick_rover_file)
        self.rover_drop.filesDropped.connect(lambda p: self._set_rover_file(p[0]))
        il.addWidget(self.rover_drop)

        r_row = QHBoxLayout()
        self.ed_rover_path = QLineEdit()
        self.ed_rover_path.editingFinished.connect(self._refresh_rover_header)
        b_pick_r = QPushButton("Selaa...")
        b_pick_r.clicked.connect(self._pick_rover_file)
        r_row.addWidget(self.ed_rover_path, 1)
        r_row.addWidget(b_pick_r)
        il.addLayout(self._field("Rover-tiedosto", self._wrap_widget(r_row)))

        self.lbl_overlap = QLabel("Valitse rover- ja tukiasematiedosto nähdäksesi aikavälin yhteensopivuuden.")
        self.lbl_overlap.setObjectName("Muted")
        self.lbl_overlap.setWordWrap(True)
        il.addWidget(self.lbl_overlap)

        opt_row = QHBoxLayout()
        opt_row.setSpacing(10)
        self.cmb_sys = QComboBox()
        self.cmb_sys.addItems(["G,E", "G,E,C", "G,R,E,C"])
        self.cmb_atmo = QComboBox()
        self.cmb_atmo.addItems(["Auto", "Lyhyt (brdc + saas)", "Pitkä (est-stec + est-ztd)"])
        self.cmb_cores = QComboBox()
        self.cmb_cores.addItems(["Auto (moniydin)", "Moniydin", "1 ydin"])
        self.ed_mask = QLineEdit()
        self.ed_extra_dh = QLineEdit()
        self.ed_extra_dh.setPlaceholderText("0.000")
        self.ed_tr = QLineEdit()
        self.ed_tr.setPlaceholderText("valinnainen: YYYY/MM/DD HH:MM:SS")
        self.chk_delta_h = QCheckBox("Lisää tukiaseman RINEX ANTENNA: DELTA H (SWEPOS / MML)")
        opt_row.addLayout(self._field("Konstellaatiot", self.cmb_sys))
        opt_row.addLayout(self._field("Atmosfäärimalli", self.cmb_atmo))
        opt_row.addLayout(self._field("Laskenta (ytimet)", self.cmb_cores))
        opt_row.addLayout(self._field("Elevaatiomaski (°)", self.ed_mask))
        opt_row.addLayout(self._field("Lisä-antennikorkeus (m)", self.ed_extra_dh))
        opt_row.addLayout(self._field("RTCM3-aika", self.ed_tr))
        il.addLayout(opt_row)

        atx_row = QHBoxLayout()
        atx_found = find_antenna_atx(self.cfg.get("ppk_atx_path"))
        self.lbl_atx = QLabel(
            f"Antennikalibrointi (.atx): {pathlib.Path(atx_found).name}"
            if atx_found
            else "Antennikalibrointi (.atx): ei löydy"
        )
        self.lbl_atx.setObjectName("BadgeOk" if atx_found else "BadgeWarn")
        atx_row.addWidget(self.chk_delta_h)
        atx_row.addStretch(1)
        atx_row.addWidget(self.lbl_atx)
        il.addLayout(atx_row)

        act_row = QHBoxLayout()
        self.btn_solve = QPushButton("▶ Laske tarkat koordinaatit (RTKLIB)")
        self.btn_solve.setObjectName("PrimaryBtn")
        self.btn_solve.setMinimumHeight(38)
        self.btn_solve.clicked.connect(self._on_solve_ppk)
        self.btn_open_job = QPushButton("Avaa tuloskansio")
        self.btn_open_job.clicked.connect(lambda: self._open_folder(self.last_job_dir or str(WORK_DIR / "jobs")))
        self.btn_go_cycles = QPushButton("📊 Syklianalyysi (15/30/60 min)")
        self.btn_go_cycles.clicked.connect(lambda: self._switch_page(3))
        act_row.addWidget(self.btn_solve)
        act_row.addWidget(self.btn_go_cycles)
        act_row.addWidget(self.btn_open_job)
        act_row.addStretch(1)
        il.addLayout(act_row)

        self.pbar = QProgressBar()
        self.pbar.setRange(0, 0)
        self.pbar.setVisible(False)
        il.addWidget(self.pbar)
        lay.addWidget(card_in)

        # Result Hero Card
        card_res, rl = self._make_card("Laskentatulos & kopioitavat koordinaatit")
        kpi_row = QHBoxLayout()
        kpi_row.setSpacing(10)
        self.kpi_fix = self._make_kpi("FIX-aste", "-")
        self.kpi_std = self._make_kpi("Keskihajonta N/E/U", "-")
        self.kpi_ratio = self._make_kpi("Ratio / Satelliitit", "-")
        self.kpi_enu = self._make_kpi("Ero nykyiseen (E/N/U)", "-")
        self.kpi_baseline = self._make_kpi("Kantaväli", "-")
        for k in (self.kpi_fix[0], self.kpi_std[0], self.kpi_ratio[0], self.kpi_enu[0], self.kpi_baseline[0]):
            kpi_row.addWidget(k)
        rl.addLayout(kpi_row)

        self.ed_copy_xyz = QLineEdit()
        self.ed_copy_xyz.setReadOnly(True)
        self.ed_copy_xyz.setFont(QFont("Monospace", 11))
        self.btn_copy_xyz = QPushButton("Kopioi XYZ")
        self.btn_copy_xyz.clicked.connect(lambda: self._copy_with_feedback(self.ed_copy_xyz.text(), self.btn_copy_xyz, "Kopioi XYZ"))

        self.ed_copy_llh = QLineEdit()
        self.ed_copy_llh.setReadOnly(True)
        self.ed_copy_llh.setFont(QFont("Monospace", 11))
        self.btn_copy_llh = QPushButton("Kopioi GPS Dec")
        self.btn_copy_llh.clicked.connect(lambda: self._copy_with_feedback(self.ed_copy_llh.text(), self.btn_copy_llh, "Kopioi GPS Dec"))

        self.ed_copy_dms = QLineEdit()
        self.ed_copy_dms.setReadOnly(True)
        self.ed_copy_dms.setFont(QFont("Monospace", 11))
        self.btn_copy_dms = QPushButton("Kopioi DMS")
        self.btn_copy_dms.clicked.connect(lambda: self._copy_with_feedback(self.ed_copy_dms.text(), self.btn_copy_dms, "Kopioi DMS"))

        cgrid = QGridLayout()
        cgrid.setSpacing(8)
        cgrid.addWidget(QLabel("ECEF XYZ (m):"), 0, 0)
        cgrid.addWidget(self.ed_copy_xyz, 0, 1)
        cgrid.addWidget(self.btn_copy_xyz, 0, 2)
        cgrid.addWidget(QLabel("GPS Dec (Lat, Lon, H):"), 1, 0)
        cgrid.addWidget(self.ed_copy_llh, 1, 1)
        cgrid.addWidget(self.btn_copy_llh, 1, 2)
        cgrid.addWidget(QLabel("GPS DMS (D° M' S\"):"), 2, 0)
        cgrid.addWidget(self.ed_copy_dms, 2, 1)
        cgrid.addWidget(self.btn_copy_dms, 2, 2)
        rl.addLayout(cgrid)

        self.txt_ppk_log = QTextEdit()
        self.txt_ppk_log.setReadOnly(True)
        self.txt_ppk_log.setMinimumHeight(130)
        rl.addWidget(self.txt_ppk_log)
        lay.addWidget(card_res, 1)

        return page

    # ---------------- Page 4: Cycle Analysis & Charts ----------------
    def _build_page_cycles(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(24, 22, 24, 24)
        lay.setSpacing(14)

        title = QLabel("4. Aikajaksoanalyysi (15 / 30 / 60 min), ionosfääri & datan rajaus")
        title.setObjectName("PageTitle")
        lay.addWidget(title)

        card_ctrl, cl = self._make_card("Analyysin asetukset (käyttää sivujen 2–3 tiedostoja ja antennikorkoa)")
        self.lbl_cycle_info = QLabel("Valitse rover- ja tukiasematiedosto sivuilla 2–3.")
        self.lbl_cycle_info.setObjectName("Muted")
        self.lbl_cycle_info.setWordWrap(True)
        cl.addWidget(self.lbl_cycle_info)

        crow = QHBoxLayout()
        crow.setSpacing(10)
        self.cmb_cycle_min = QComboBox()
        self.cmb_cycle_min.addItems(["15 min", "30 min", "60 min (1 h)"])
        self.btn_run_cycles = QPushButton("▶ Aja syklianalyysi + hae ionosfääri")
        self.btn_run_cycles.setObjectName("PrimaryBtn")
        self.btn_run_cycles.setMinimumHeight(38)
        self.btn_run_cycles.clicked.connect(self._on_run_cycles)
        self.btn_export_cycles = QPushButton("Vie CSV...")
        self.btn_export_cycles.clicked.connect(self._on_export_cycles_csv)
        self.btn_export_cycles.setEnabled(False)
        crow.addLayout(self._field("Syklin pituus", self.cmb_cycle_min))
        crow.addWidget(self.btn_run_cycles)
        crow.addWidget(self.btn_export_cycles)
        crow.addStretch(1)
        cl.addLayout(crow)

        self.pbar_cycles = QProgressBar()
        self.pbar_cycles.setRange(0, 0)
        self.pbar_cycles.setVisible(False)
        cl.addWidget(self.pbar_cycles)
        self.lbl_cycle_log = QLabel("")
        self.lbl_cycle_log.setObjectName("Muted")
        cl.addWidget(self.lbl_cycle_log)
        lay.addWidget(card_ctrl)

        # KPI summary row
        kpi_row = QHBoxLayout()
        kpi_row.setSpacing(10)
        self.kpi_cyc_cnt = self._make_kpi("Syklien määrä (FIX)", "-")
        self.kpi_cyc_fullh = self._make_kpi("Koko datan korkeus H", "-")
        self.kpi_cyc_hstd = self._make_kpi("Korkeuden hajonta (std / väli)", "-")
        self.kpi_cyc_en = self._make_kpi("Vaakahajonta E / N (std)", "-")
        for k in (self.kpi_cyc_cnt[0], self.kpi_cyc_fullh[0], self.kpi_cyc_hstd[0], self.kpi_cyc_en[0]):
            kpi_row.addWidget(k)
        lay.addLayout(kpi_row)

        # 3 synchronized interactive Charts
        hint_lbl = QLabel("Vinkki: klikkaa pistettä tai maalaa hiirellä alue poistaaksesi huonot jaksot (oikea hiiren nappi = palauta).")
        hint_lbl.setObjectName("Muted")
        lay.addWidget(hint_lbl)

        card_g1, gl1 = self._make_card("Korkeusgraafi H (m) sykleittäin")
        self.chart_height = CycleChartWidget("height", "Ellipsoidikorkeus H (m) ±1σ · vihreä katkoviiva = koko data (klikkaa/maalaa = ohita)")
        gl1.addWidget(self.chart_height)
        lay.addWidget(card_g1)

        card_g2, gl2 = self._make_card("Vertailugraafi koko dataan nähden (mm)")
        self.chart_enu = CycleChartWidget("enu_diff", "Poikkeama koko datan ratkaisusta (0 mm = koko data)")
        gl2.addWidget(self.chart_enu)
        lay.addWidget(card_g2)

        card_g3, gl3 = self._make_card("Ionosfäärin paikallinen aktiivisuus (SWEPOS 30 s, sama aika-akseli)")
        self.chart_iono = CycleChartWidget("iono", "Ionosfäärivariaatio (SWEPOS Variability)")
        gl3.addWidget(self.chart_iono)
        lay.addWidget(card_g3)

        for ch_w in (self.chart_height, self.chart_enu, self.chart_iono):
            ch_w.cycleToggled.connect(self._on_chart_cycle_toggled)
            ch_w.cyclesExclusionRequested.connect(self._on_chart_cycles_exclusion)

        # Official Finland (FINPOS) & Sweden (SWEPOS) images card
        card_img, iml = self._make_card("Viralliset ionosfäärigraafit: Suomi (FINPOS) & Ruotsi (SWEPOS)")
        self.iono_tabs = QTabWidget()

        tab_swe = QWidget()
        tsl = QVBoxLayout(tab_swe)
        self.lbl_swepos_note = QLabel("Ladataan syklianalyysin yhteydessä (SWEPOS Norra Norrland).")
        self.lbl_swepos_note.setObjectName("Muted")
        self.lbl_swepos_img = QLabel("-")
        self.lbl_swepos_img.setAlignment(Qt.AlignmentFlag.AlignCenter)
        tsl.addWidget(self.lbl_swepos_note)
        tsl.addWidget(self.lbl_swepos_img)

        tab_fin = QWidget()
        tfl = QVBoxLayout(tab_fin)
        self.lbl_finpos_note = QLabel("Ladataan syklianalyysin yhteydessä (Maanmittauslaitos FINPOS IPI).")
        self.lbl_finpos_note.setObjectName("Muted")
        self.lbl_finpos_img = QLabel("-")
        self.lbl_finpos_img.setAlignment(Qt.AlignmentFlag.AlignCenter)
        tfl.addWidget(self.lbl_finpos_note)
        tfl.addWidget(self.lbl_finpos_img)

        self.iono_tabs.addTab(tab_swe, "Ruotsi · SWEPOS (Norra Norrland)")
        self.iono_tabs.addTab(tab_fin, "Suomi · FINPOS (Pohjoinen / Keski / Etelä)")
        iml.addWidget(self.iono_tabs)
        lay.addWidget(card_img)

        # Cycle checklist + clean selection solve
        card_tbl, tl = self._make_card("Syklikohtaiset arvot & datan rajaus lopulliseen laskentaan")
        sel_bar = QHBoxLayout()
        sel_bar.setSpacing(8)
        self.btn_sel_all = QPushButton("Valitse kaikki")
        self.btn_sel_all.clicked.connect(self._on_cycles_select_all)
        self.btn_drop_bad = QPushButton("Hylkää häiriöjaksot")
        self.btn_drop_bad.clicked.connect(self._on_cycles_drop_noisy)
        self.ed_sel_start = QLineEdit()
        self.ed_sel_start.setPlaceholderText("YYYY-MM-DD HH:MM:SS")
        self.ed_sel_end = QLineEdit()
        self.ed_sel_end.setPlaceholderText("YYYY-MM-DD HH:MM:SS")
        self.btn_solve_selected = QPushButton("▶ Laske lopullinen tulos valituista")
        self.btn_solve_selected.setObjectName("SuccessBtn")
        self.btn_solve_selected.setMinimumHeight(34)
        self.btn_solve_selected.setEnabled(False)
        self.btn_solve_selected.clicked.connect(self._on_solve_selected_cycles)
        sel_bar.addWidget(self.btn_sel_all)
        sel_bar.addWidget(self.btn_drop_bad)
        sel_bar.addLayout(self._field("Alku (GPST)", self.ed_sel_start))
        sel_bar.addLayout(self._field("Loppu (GPST)", self.ed_sel_end))
        sel_bar.addWidget(self.btn_solve_selected)
        tl.addLayout(sel_bar)

        self.lbl_sel_result = QLabel("Voit poistaa rastin häiriösyklistä (myös suoraan graafeista) tai rajata alku/loppuajan ja laskea lopullisen koordinaatin.")
        self.lbl_sel_result.setObjectName("Muted")
        self.lbl_sel_result.setWordWrap(True)
        tl.addWidget(self.lbl_sel_result)

        cyc_copy_grid = QGridLayout()
        cyc_copy_grid.setSpacing(8)
        self.ed_cyc_copy_llh = QLineEdit()
        self.ed_cyc_copy_llh.setReadOnly(True)
        self.ed_cyc_copy_llh.setFont(QFont("Monospace", 11))
        self.btn_cyc_copy_llh = QPushButton("Kopioi GPS Dec")
        self.btn_cyc_copy_llh.clicked.connect(
            lambda: self._copy_with_feedback(self.ed_cyc_copy_llh.text(), self.btn_cyc_copy_llh, "Kopioi GPS Dec")
        )
        self.ed_cyc_copy_xyz = QLineEdit()
        self.ed_cyc_copy_xyz.setReadOnly(True)
        self.ed_cyc_copy_xyz.setFont(QFont("Monospace", 11))
        self.btn_cyc_copy_xyz = QPushButton("Kopioi XYZ")
        self.btn_cyc_copy_xyz.clicked.connect(
            lambda: self._copy_with_feedback(self.ed_cyc_copy_xyz.text(), self.btn_cyc_copy_xyz, "Kopioi XYZ")
        )
        cyc_copy_grid.addWidget(QLabel("GPS Dec (Lat, Lon, H):"), 0, 0)
        cyc_copy_grid.addWidget(self.ed_cyc_copy_llh, 0, 1)
        cyc_copy_grid.addWidget(self.btn_cyc_copy_llh, 0, 2)
        cyc_copy_grid.addWidget(QLabel("ECEF XYZ (m):"), 1, 0)
        cyc_copy_grid.addWidget(self.ed_cyc_copy_xyz, 1, 1)
        cyc_copy_grid.addWidget(self.btn_cyc_copy_xyz, 1, 2)
        tl.addLayout(cyc_copy_grid)

        self.tbl_cycles = QTableWidget(0, 11)
        self.tbl_cycles.setHorizontalHeaderLabels(
            ["Käytä", "Jakso (GPST)", "Epookit", "FIX-%", "Sat (ka)", "Ratio (ka)", "Iono (ka/max)", "Korkeus H (m)", "dE (mm)", "dN (mm)", "dU (mm)"]
        )
        self.tbl_cycles.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.tbl_cycles.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_cycles.setAlternatingRowColors(True)
        self.tbl_cycles.setMinimumHeight(210)
        self.tbl_cycles.itemChanged.connect(self._on_cycle_table_item_changed)
        tl.addWidget(self.tbl_cycles)
        lay.addWidget(card_tbl, 1)

        return page

    def _wrap_widget(self, lay: QHBoxLayout) -> QWidget:
        w = QWidget()
        w.setLayout(lay)
        return w

    def _make_kpi(self, title: str, initial: str) -> Tuple[QFrame, QLabel]:
        box = QFrame()
        box.setObjectName("KpiBox")
        v = QVBoxLayout(box)
        v.setContentsMargins(12, 10, 12, 10)
        v.setSpacing(2)
        lt = QLabel(title)
        lt.setObjectName("FieldLabel")
        lv = QLabel(initial)
        lv.setStyleSheet("font-size: 15px; font-weight: 700; color: #0f172a;")
        v.addWidget(lt)
        v.addWidget(lv)
        return box, lv

    # ---------------- Config Load / Save ----------------
    def _load_values_into_ui(self) -> None:
        c = self.cfg
        self.ed_rec_host.setText(c.get("ntrip_host", ""))
        self.ed_rec_port.setText(str(c.get("ntrip_port", "2101")))
        self.ed_rec_mount.setEditText(c.get("ntrip_mount", ""))
        self.ed_rec_user.setText(c.get("ntrip_user", ""))
        self.ed_rec_pass.setText(c.get("ntrip_pass", ""))
        self.ed_rec_dir.setText(c.get("ntrip_dir", str(WORK_DIR / "recordings")))
        self.ed_rec_file.setText(c.get("ntrip_file", "stream.rtcm3"))
        self.chk_rec_daily.setChecked(bool(c.get("ntrip_daily", False)))
        self.chk_rec_gga.setChecked(bool(c.get("ntrip_gga", False)))
        self.ed_rec_lat.setText(str(c.get("ntrip_lat", "0.0")))
        self.ed_rec_lon.setText(str(c.get("ntrip_lon", "0.0")))
        self.ed_rec_hgt.setText(str(c.get("ntrip_hgt", "0.0")))

        self.ed_ftp_host.setText(c.get("ftp_host", "swepos-open.lantmateriet.se"))
        self.ed_ftp_user.setText(c.get("ftp_user", ""))
        self.ed_ftp_pass.setText(c.get("ftp_pass", ""))
        self.ed_ftp_station.setText(c.get("ftp_station", "0LUL00SWE"))
        self.ed_ftp_year.setText(str(c.get("ftp_year", dt.datetime.now(dt.timezone.utc).year)))
        self.ed_ftp_doy.setText(str(c.get("ftp_doy", "")))

        self.ed_rover_path.setText(c.get("rover_path", ""))
        self.txt_base_paths.setPlainText("\n".join(c.get("base_paths", [])))
        self.txt_nav_paths.setPlainText("\n".join(c.get("nav_paths", [])))
        idx = self.cmb_sys.findText(c.get("ppk_systems", "G,E"))
        if idx >= 0:
            self.cmb_sys.setCurrentIndex(idx)
        idx_atmo = self.cmb_atmo.findText(c.get("ppk_atmo", "Auto"))
        if idx_atmo >= 0:
            self.cmb_atmo.setCurrentIndex(idx_atmo)
        idx_cores = self.cmb_cores.findText(c.get("ppk_cores", "Auto (moniydin)"))
        if idx_cores >= 0:
            self.cmb_cores.setCurrentIndex(idx_cores)
        idx_cyc = self.cmb_cycle_min.findText(c.get("ppk_cycle_min", "30 min"))
        if idx_cyc >= 0:
            self.cmb_cycle_min.setCurrentIndex(idx_cyc)
        self.ed_mask.setText(str(c.get("ppk_mask", "15")))
        self.ed_extra_dh.setText(str(c.get("ppk_extra_dh", "0.0")))
        self.ed_tr.setText(c.get("ppk_tr", ""))
        self.chk_delta_h.setChecked(bool(c.get("ppk_delta_h", True)))

        if c.get("base_paths"):
            bp = pathlib.Path(c["base_paths"][0])
            if bp.is_file():
                self.base_hdr = parse_rinex_header(bp)
                self._update_base_summary()
        if c.get("rover_path") and pathlib.Path(c["rover_path"]).is_file():
            self._refresh_rover_header()

    def _save_ui_to_config(self) -> None:
        self.cfg.update(
            {
                "ntrip_host": self.ed_rec_host.text().strip(),
                "ntrip_port": self.ed_rec_port.text().strip(),
                "ntrip_mount": self.ed_rec_mount.currentText().strip(),
                "ntrip_user": self.ed_rec_user.text().strip(),
                "ntrip_pass": self.ed_rec_pass.text(),
                "ntrip_dir": self.ed_rec_dir.text().strip(),
                "ntrip_file": self.ed_rec_file.text().strip(),
                "ntrip_daily": self.chk_rec_daily.isChecked(),
                "ntrip_gga": self.chk_rec_gga.isChecked(),
                "ntrip_lat": self.ed_rec_lat.text().strip(),
                "ntrip_lon": self.ed_rec_lon.text().strip(),
                "ntrip_hgt": self.ed_rec_hgt.text().strip(),
                "ftp_host": self.ed_ftp_host.text().strip(),
                "ftp_user": self.ed_ftp_user.text().strip(),
                "ftp_pass": self.ed_ftp_pass.text(),
                "ftp_station": self.ed_ftp_station.text().strip(),
                "ftp_year": self.ed_ftp_year.text().strip(),
                "ftp_doy": self.ed_ftp_doy.text().strip(),
                "rover_path": self.ed_rover_path.text().strip(),
                "base_paths": [l.strip() for l in self.txt_base_paths.toPlainText().splitlines() if l.strip()],
                "nav_paths": [l.strip() for l in self.txt_nav_paths.toPlainText().splitlines() if l.strip()],
                "ppk_systems": self.cmb_sys.currentText(),
                "ppk_atmo": self.cmb_atmo.currentText(),
                "ppk_cores": self.cmb_cores.currentText(),
                "ppk_cycle_min": self.cmb_cycle_min.currentText(),
                "ppk_mask": self.ed_mask.text().strip(),
                "ppk_extra_dh": self.ed_extra_dh.text().strip(),
                "ppk_tr": self.ed_tr.text().strip(),
                "ppk_delta_h": self.chk_delta_h.isChecked(),
            }
        )
        save_config(self.cfg)

    # ---------------- Background Thread Runner ----------------
    def _run_bg(
        self,
        fn: Callable[..., Any],
        on_ok: Callable[[Any], None],
        on_err: Callable[[str], None],
        on_log: Optional[Callable[[str], None]] = None,
    ) -> None:
        thread = _FnThread(fn, pass_log=on_log is not None)

        def cleanup() -> None:
            if thread in self._threads:
                self._threads.remove(thread)
            thread.deleteLater()

        if on_log is not None:
            thread.logged.connect(on_log)
        thread.succeeded.connect(lambda res: (cleanup(), on_ok(res)))
        thread.failed.connect(lambda err: (cleanup(), on_err(err)))
        self._threads.append(thread)
        thread.start()

    # ---------------- Page 1 Actions ----------------
    def _pick_rec_dir(self) -> None:
        d = QFileDialog.getExistingDirectory(self, "Valitse tallennuskansio", self.ed_rec_dir.text() or str(WORK_DIR))
        if d:
            self.ed_rec_dir.setText(d)
            self._save_ui_to_config()

    def _on_browse_mounts(self, open_popup: bool = False) -> None:
        self._save_ui_to_config()
        host = self.ed_rec_host.text().strip()
        port = int(self.ed_rec_port.text().strip() or 2101)
        user = self.ed_rec_user.text().strip()
        passwd = self.ed_rec_pass.text()
        if not host:
            self.lbl_rec_status.setText("Syötä ensin casterin osoite.")
            return
        self.lbl_rec_status.setText(f"Haetaan mountpointeja ({host}:{port})...")

        def ok(entries: List[Dict[str, str]]) -> None:
            self.mount_entries = entries
            self._render_mount_table()
            cur_mp = self.ed_rec_mount.currentText().strip()
            self.ed_rec_mount.blockSignals(True)
            self.ed_rec_mount.clear()
            for e in entries:
                desc = " · ".join(p for p in (e["format"], e["nav_system"], e["country"]) if p)
                label = f"{e['mount']}  ({desc})" if desc else e["mount"]
                self.ed_rec_mount.addItem(label, e["mount"])
            self.ed_rec_mount.setEditText(cur_mp)
            self.ed_rec_mount.blockSignals(False)
            self.lbl_rec_status.setText(f"Löytyi {len(entries)} mountpointia.")
            if open_popup and entries:
                self.ed_rec_mount.showPopup()

        self._run_bg(
            lambda: fetch_ntrip_sourcetable(host, port, user, passwd),
            ok,
            lambda err: self.lbl_rec_status.setText(f"Sourcetable-virhe: {err}"),
        )

    def _on_mount_combo_activated(self, idx: int) -> None:
        mp = self.ed_rec_mount.itemData(idx)
        if not mp:
            mp = self.ed_rec_mount.currentText().split("  (", 1)[0].strip()
        self._apply_selected_mount(str(mp))

    def _apply_selected_mount(self, mp: str) -> None:
        self.ed_rec_mount.setEditText(mp)
        cur_fn = self.ed_rec_file.text().strip()
        if not cur_fn or cur_fn == "stream.rtcm3" or cur_fn.endswith(".rtcm3"):
            self.ed_rec_file.setText(f"{mp.lower()}.rtcm3")
        self._save_ui_to_config()

    def _render_mount_table(self) -> None:
        q = self.ed_mount_filter.text().strip().lower()
        filtered = [
            e
            for e in self.mount_entries
            if not q
            or q in e["mount"].lower()
            or q in e["format"].lower()
            or q in e["country"].lower()
            or q in e["identifier"].lower()
            or q in e["nav_system"].lower()
        ]
        self.tbl_mounts.setRowCount(len(filtered))
        for r, e in enumerate(filtered):
            for c, key in enumerate(("mount", "format", "nav_system", "country", "identifier")):
                self.tbl_mounts.setItem(r, c, QTableWidgetItem(e[key]))

    def _on_mount_selected(self) -> None:
        row = self.tbl_mounts.currentRow()
        if row < 0:
            return
        item = self.tbl_mounts.item(row, 0)
        if not item:
            return
        self._apply_selected_mount(item.text().strip())

    def _on_start_rec(self) -> None:
        self._save_ui_to_config()
        try:
            self.recorder.start(
                {
                    "host": self.ed_rec_host.text(),
                    "port": int(self.ed_rec_port.text() or 2101),
                    "mount": self.ed_rec_mount.currentText().split("  (", 1)[0].strip(),
                    "user": self.ed_rec_user.text(),
                    "password": self.ed_rec_pass.text(),
                    "out_dir": self.ed_rec_dir.text(),
                    "filename": self.ed_rec_file.text(),
                    "daily_rotate": self.chk_rec_daily.isChecked(),
                    "send_gga": self.chk_rec_gga.isChecked(),
                    "lat": float(self.ed_rec_lat.text() or 0.0),
                    "lon": float(self.ed_rec_lon.text() or 0.0),
                    "hgt": float(self.ed_rec_hgt.text() or 0.0),
                }
            )
        except Exception as exc:
            QMessageBox.critical(self, APP_TITLE, str(exc))

    def _on_stop_rec(self) -> None:
        recorded = self.recorder.stop()
        if recorded and pathlib.Path(recorded).is_file():
            self._set_rover_file(recorded)
            self.lbl_rec_status.setText(f"Tallennettu: {pathlib.Path(recorded).name}")
            self._switch_page(1)

    def _poll_recorder(self) -> None:
        st = self.recorder.get_status()
        if st["running"]:
            mb = st["bytes"] / 1048576.0
            self.lbl_rec_status.setText(
                f"{st['status']} · {mb:.2f} MB · {st['elapsed_s']} s"
            )

    # ---------------- Page 2 Actions ----------------
    def _pick_base_files(self) -> None:
        paths, _ = QFileDialog.getOpenFileNames(
            self,
            "Valitse MML .zip, tukiaseman RINEX tai .rtcm3",
            str(pathlib.Path.home() / "Downloads"),
            "GNSS / MML (*.zip *.obs *.rnx *.rxo *.crx *.gz *.rtcm3 *.rtcm);;Kaikki tiedostot (*)",
        )
        if paths:
            self._ingest_base_files(paths)

    def _pick_rtcm3_folder(self) -> None:
        folder = QFileDialog.getExistingDirectory(
            self,
            "Valitse RTCM3-kansio (esim. testi2)",
            str(pathlib.Path.home() / "gnss_logs"),
        )
        if not folder:
            return
        d = pathlib.Path(folder)
        rtcms = sorted(d.glob("*.rtcm3"))
        rover_p: Optional[pathlib.Path] = None
        base_p: Optional[pathlib.Path] = None
        nav_p: Optional[pathlib.Path] = None
        for f in rtcms:
            low = f.name.lower()
            if "eph" in low or "taun" in low or "nav" in low:
                nav_p = f
            elif "oma" in low or "rover" in low:
                rover_p = f
            elif "kaup" in low or "base" in low or "ref" in low:
                base_p = f
        if rover_p:
            self._set_rover_file(str(rover_p))
        if base_p:
            self.txt_base_paths.setPlainText(str(base_p))
            self.chk_delta_h.setChecked(False)
            self._run_bg(
                lambda bp=base_p: inspect_gnss_file(bp, self.ed_tr.text().strip()),
                lambda hdr: (setattr(self, "base_hdr", hdr), self._update_base_summary(), self._refresh_overlap_status()),
                lambda _e: None,
            )
        if nav_p:
            self.txt_nav_paths.setPlainText(str(nav_p))
        self._save_ui_to_config()
        if rover_p and base_p and nav_p:
            self._switch_page(2)

    def _ingest_base_files(self, paths: List[str]) -> None:
        obs_list: List[str] = []
        nav_list: List[str] = []
        has_rtcm_base = False
        for raw_p in paths:
            p = pathlib.Path(raw_p)
            if p.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
                low = p.name.lower()
                if "eph" in low or "taun" in low or "nav" in low:
                    nav_list.append(str(p))
                else:
                    obs_list.append(str(p))
                    has_rtcm_base = True
            elif p.suffix.lower() in (".zip", ".gz", ".crx"):
                dest = WORK_DIR / "mml_unpacked" / p.stem
                prepared = prepare_rinex_file(p, dest)
                for item in prepared:
                    if is_ignored_file(item):
                        continue
                    if is_nav_file(item):
                        nav_list.append(str(item))
                    else:
                        obs_list.append(str(item))
            elif is_nav_file(p):
                nav_list.append(str(p))
            elif not is_ignored_file(p):
                obs_list.append(str(p))

        if obs_list:
            self.txt_base_paths.setPlainText("\n".join(obs_list))
            first_p = pathlib.Path(obs_list[0])
            if first_p.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
                self.chk_delta_h.setChecked(False)
                self._run_bg(
                    lambda bp=first_p: inspect_gnss_file(bp, self.ed_tr.text().strip()),
                    lambda hdr: (setattr(self, "base_hdr", hdr), self._update_base_summary(), self._refresh_overlap_status()),
                    lambda _e: None,
                )
            else:
                self.chk_delta_h.setChecked(True)
                self.base_hdr = parse_rinex_header(first_p)
                self._update_base_summary()
        if nav_list:
            self.txt_nav_paths.setPlainText("\n".join(nav_list))
        self._save_ui_to_config()
        self._refresh_overlap_status()

    def _pick_nav_files(self) -> None:
        paths, _ = QFileDialog.getOpenFileNames(
            self,
            "Valitse navigointitiedosto(t)",
            str(pathlib.Path.home() / "Downloads"),
            "Navigointi (*.nav *.rxn *.rxg *.rxl *.rxf *.rxp *.rnx *.gz *.rtcm3 *.rtcm);;Kaikki (*)",
        )
        if paths:
            self.txt_nav_paths.setPlainText("\n".join(paths))
            self._save_ui_to_config()

    def _update_base_summary(self) -> None:
        h = self.base_hdr
        if not h or not h.get("path"):
            return
        span = f"{h.get('first_obs') or '?'} – {h.get('last_obs') or '?'}"
        self.lbl_base_summary.setText(
            f"Asema: {h.get('marker_name') or '-'}  ·  Aikaväli: {span}  ·  "
            f"Antenni: {h.get('antenna') or '-'}  ·  DELTA H: {(h.get('delta_hen') or [0.0])[0]} m"
        )

    def _on_ftp_days(self) -> None:
        self._save_ui_to_config()
        self.lbl_ftp_status.setText("Haetaan päiviä SWEPOS FTP:stä...")
        self._run_bg(
            lambda: swepos_list_days(
                self.ed_ftp_host.text().strip(),
                self.ed_ftp_user.text().strip(),
                self.ed_ftp_pass.text(),
                int(self.ed_ftp_year.text()),
            ),
            lambda days: (
                self.ed_ftp_doy.setText(days[0] if days else ""),
                self.lbl_ftp_status.setText(f"Tuoreimmat päivät (DOY): {', '.join(days[:15])}"),
                self._save_ui_to_config(),
            ),
            lambda err: self.lbl_ftp_status.setText(f"FTP-virhe: {err}"),
        )

    def _on_ftp_stations(self) -> None:
        self._save_ui_to_config()
        doy = self.ed_ftp_doy.text().strip()
        if not doy:
            QMessageBox.warning(self, APP_TITLE, "Anna päivä (DOY), esim. 348.")
            return
        self.lbl_ftp_status.setText("Listataan asemia...")
        self._run_bg(
            lambda: swepos_list_stations(
                self.ed_ftp_host.text().strip(),
                self.ed_ftp_user.text().strip(),
                self.ed_ftp_pass.text(),
                int(self.ed_ftp_year.text()),
                doy,
            ),
            lambda st: self.lbl_ftp_status.setText(f"Asemat ({len(st)}): {', '.join(st[:30])}..."),
            lambda err: self.lbl_ftp_status.setText(f"FTP-virhe: {err}"),
        )

    def _on_ftp_auto_from_rover(self) -> None:
        target_dt = dt.datetime.now(dt.timezone.utc)
        if self.rover_hdr.get("first_obs"):
            try:
                target_dt = dt.datetime.strptime(self.rover_hdr["first_obs"], "%Y-%m-%d %H:%M:%S")
            except Exception:
                pass
        elif self.ed_rover_path.text().strip():
            rp = pathlib.Path(self.ed_rover_path.text().strip())
            if rp.is_file():
                target_dt = dt.datetime.fromtimestamp(rp.stat().st_mtime, tz=dt.timezone.utc)
        self.ed_ftp_year.setText(str(target_dt.year))
        self.ed_ftp_doy.setText(f"{target_dt.timetuple().tm_yday:03d}")
        self._on_ftp_download()

    def _on_ftp_download(self) -> None:
        self._save_ui_to_config()
        doy = self.ed_ftp_doy.text().strip()
        station = self.ed_ftp_station.text().strip()
        year = int(self.ed_ftp_year.text())
        if not doy or not station:
            QMessageBox.warning(self, APP_TITLE, "Anna päivä (DOY) ja asema.")
            return
        self.lbl_ftp_status.setText(f"Ladataan & puretaan {station} ({year}/{doy})...")
        dest = WORK_DIR / "swepos" / f"{year}_{doy}_{station}"

        def ok(res: Dict[str, Any]) -> None:
            self.txt_base_paths.setPlainText("\n".join(res["obs_files"]))
            self.txt_nav_paths.setPlainText("\n".join(res["nav_files"]))
            self.base_hdr = res.get("header") or {}
            self._update_base_summary()
            self.lbl_ftp_status.setText("SWEPOS-lataus ja CRX → RNX purku valmis!")
            self._save_ui_to_config()
            self._refresh_overlap_status()

        self._run_bg(
            lambda: swepos_download_day(
                self.ed_ftp_host.text().strip(),
                self.ed_ftp_user.text().strip(),
                self.ed_ftp_pass.text(),
                year,
                doy,
                station,
                dest,
            ),
            ok,
            lambda err: self.lbl_ftp_status.setText(f"Latausvirhe: {err}"),
        )

    # ---------------- Page 3 Actions ----------------
    def _pick_rover_file(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "Valitse Rover-tiedosto",
            self.ed_rec_dir.text() or str(WORK_DIR),
            "GNSS (*.rtcm3 *.rtcm *.obs *.rnx *.rxo *.crx *.gz);;Kaikki (*)",
        )
        if path:
            self._set_rover_file(path)

    def _set_rover_file(self, path: str) -> None:
        self.ed_rover_path.setText(path)
        self._save_ui_to_config()
        self._refresh_rover_header()

    def _refresh_rover_header(self) -> None:
        rp = pathlib.Path(self.ed_rover_path.text().strip())
        if not rp.is_file():
            self.rover_hdr = {}
            self._refresh_overlap_status()
            return
        self.lbl_overlap.setText("Tarkistetaan Rover-tiedoston aikaväliä...")
        self._run_bg(
            lambda: inspect_gnss_file(rp, self.ed_tr.text().strip()),
            lambda hdr: (setattr(self, "rover_hdr", hdr), self._refresh_overlap_status()),
            lambda _err: self._refresh_overlap_status(),
        )

    def _header_baseline_km(self) -> Optional[float]:
        rx_y_z = self.rover_hdr.get("approx_xyz")
        bx_y_z = self.base_hdr.get("approx_xyz")
        if (
            rx_y_z
            and bx_y_z
            and any(abs(v) > 1.0 for v in rx_y_z)
            and any(abs(v) > 1.0 for v in bx_y_z)
        ):
            d_m = math.sqrt(sum((rx_y_z[i] - bx_y_z[i]) ** 2 for i in range(3)))
            return d_m / 1000.0
        return None

    @staticmethod
    def _fmt_baseline(km: Optional[float]) -> str:
        if km is None:
            return "-"
        return f"{km * 1000.0:.0f} m" if km < 1.0 else f"{km:.2f} km"

    def _refresh_overlap_status(self) -> None:
        r_first, r_last = self.rover_hdr.get("first_obs"), self.rover_hdr.get("last_obs")
        b_first, b_last = self.base_hdr.get("first_obs"), self.base_hdr.get("last_obs")
        bl_km = self._header_baseline_km()
        bl_str = f"   |   Kantaväli: {self._fmt_baseline(bl_km)}" if bl_km is not None else ""
        if bl_km is not None and self.btn_solve.isEnabled():
            self.kpi_baseline[1].setText(self._fmt_baseline(bl_km))
        if not r_first or not b_first:
            parts = []
            if r_first:
                parts.append(f"Rover: {r_first} – {r_last or '?'}")
            if b_first:
                parts.append(f"Tukiasema: {b_first} – {b_last or '?'}")
            if bl_km is not None:
                parts.append(f"Kantaväli: {self._fmt_baseline(bl_km)}")
            self.lbl_overlap.setText("  |  ".join(parts) if parts else "Valitse rover- ja tukiasematiedosto.")
            self.lbl_overlap.setStyleSheet("color: #475569;")
            return
        try:
            rf = dt.datetime.strptime(r_first, "%Y-%m-%d %H:%M:%S")
            rl = dt.datetime.strptime(r_last or r_first, "%Y-%m-%d %H:%M:%S")
            bf = dt.datetime.strptime(b_first, "%Y-%m-%d %H:%M:%S")
            bl = dt.datetime.strptime(b_last or b_first, "%Y-%m-%d %H:%M:%S")
            overlap = min(rl, bl) >= max(rf, bf)
            msg = f"Rover: {r_first} – {r_last or '?'}   |   Tukiasema: {b_first} – {b_last or '?'}{bl_str}"
            if overlap:
                self.lbl_overlap.setText(f"✓ Ajat osuvat päällekkäin!   {msg}")
                self.lbl_overlap.setStyleSheet("color: #15803d; font-weight: 600;")
            else:
                self.lbl_overlap.setText(f"⚠ Ajat eivät osu päällekkäin!   {msg}")
                self.lbl_overlap.setStyleSheet("color: #b45309; font-weight: 600;")
        except Exception:
            pass

    def _collect_ppk_params(self) -> Dict[str, Any]:
        return {
            "rover_path": self.ed_rover_path.text().strip(),
            "base_paths": self.txt_base_paths.toPlainText().splitlines(),
            "nav_paths": self.txt_nav_paths.toPlainText().splitlines(),
            "systems": self.cmb_sys.currentText(),
            "atmo_mode": self.cmb_atmo.currentText(),
            "cores_mode": self.cmb_cores.currentText(),
            "elev_mask": self.ed_mask.text().strip(),
            "extra_delta_h": float(self.ed_extra_dh.text().strip() or 0.0),
            "rtcm_time": self.ed_tr.text().strip(),
            "apply_delta_h": self.chk_delta_h.isChecked(),
            "atx_path": self.cfg.get("ppk_atx_path") or "",
        }

    def _params_sig(self, p: Dict[str, Any]) -> Tuple[Any, ...]:
        return (
            p["rover_path"],
            tuple(x.strip() for x in p["base_paths"] if x.strip()),
            tuple(x.strip() for x in p["nav_paths"] if x.strip()),
            p["systems"],
            p["atmo_mode"],
            p["elev_mask"],
            p["extra_delta_h"],
            p["rtcm_time"],
            p["apply_delta_h"],
            p["atx_path"],
        )

    def _on_solve_ppk(self) -> None:
        self._save_ui_to_config()
        params = self._collect_ppk_params()
        sig = self._params_sig(params)
        self.btn_solve.setEnabled(False)
        self.pbar.setVisible(True)
        self.txt_ppk_log.setPlainText("Käynnistetään staattinen PPK-laskenta (RTKLIB)...")

        def _append_log(txt: str) -> None:
            tc = self.txt_ppk_log.textCursor()
            tc.movePosition(tc.MoveOperation.End)
            tc.insertText(txt + "\n")
            self.txt_ppk_log.setTextCursor(tc)
            sb = self.txt_ppk_log.verticalScrollBar()
            if sb:
                sb.setValue(sb.maximum())

        def on_log(line: str) -> None:
            _append_log(line)

        def ok(res: Dict[str, Any]) -> None:
            self.btn_solve.setEnabled(True)
            self.pbar.setVisible(False)
            self.last_job_dir = res["job_dir"]
            self._last_ppk_result = res
            self._last_ppk_sig = sig
            s = res["solution"]
            enu = res["enu_diff_vs_rover_header_mm"]

            self.kpi_fix[1].setText(f"{res['fix_pct']}% ({res['fix_epochs']}/{res['total_epochs']})")
            self.kpi_std[1].setText(f"{s['sdn_m']*1000:.1f} / {s['sde_m']*1000:.1f} / {s['sdu_m']*1000:.1f} mm")
            self.kpi_ratio[1].setText(f"{s['ratio']:.1f} / {s['ns']}")
            self.kpi_enu[1].setText(
                f"{enu['e_mm']} / {enu['n_mm']} / {enu['u_mm']} mm" if enu else "-"
            )
            self.kpi_baseline[1].setText(self._fmt_baseline(res.get("baseline_km")))

            def _to_dms(deg_val: float, pos_ch: str, neg_ch: str) -> str:
                hemi = pos_ch if deg_val >= 0 else neg_ch
                v = abs(deg_val)
                d = int(v)
                m_f = (v - d) * 60.0
                m = int(m_f)
                sec = (m_f - m) * 60.0
                return f"{d}° {m:02d}' {sec:08.5f}\" {hemi}"

            def _to_ddm(deg_val: float, pos_ch: str, neg_ch: str) -> str:
                hemi = pos_ch if deg_val >= 0 else neg_ch
                v = abs(deg_val)
                d = int(v)
                m_f = (v - d) * 60.0
                return f"{d}° {m_f:010.7f}' {hemi}"

            dms_str = f"{_to_dms(s['lat'], 'N', 'S')}, {_to_dms(s['lon'], 'E', 'W')}, {s['height']:.4f} m"
            ddm_str = f"{_to_ddm(s['lat'], 'N', 'S')}, {_to_ddm(s['lon'], 'E', 'W')}, {s['height']:.4f} m"

            self.ed_cyc_copy_xyz.setText(f"{s['x']:.4f} {s['y']:.4f} {s['z']:.4f}")
            self.ed_cyc_copy_llh.setText(f"{s['lat']:.9f}, {s['lon']:.9f}, {s['height']:.4f}")
            self.ed_copy_xyz.setText(f"{s['x']:.4f} {s['y']:.4f} {s['z']:.4f}")
            self.ed_copy_llh.setText(f"{s['lat']:.9f}, {s['lon']:.9f}, {s['height']:.4f}")
            self.ed_copy_dms.setText(dms_str)

            q_map = res.get("q_counts", {})
            qual = res.get("quality", {})
            sp = qual.get("max_spread_mm", {})
            atx_name = pathlib.Path(res["atx_used"]).name if res.get("atx_used") else "ei käytössä"
            lines = [
                f"GPS Dec (Lat, Lon, H): {s['lat']:.9f}, {s['lon']:.9f}, {s['height']:.4f} m",
                f"GPS DDM (Deg Min)    : {ddm_str}",
                f"GPS DMS (Deg Min Sec): {dms_str}",
                f"ECEF XYZ             : {s['x']:.4f}, {s['y']:.4f}, {s['z']:.4f} m",
                f"Suorituskyky / Malli : {res.get('workers_used', 1)} ydintä · {res.get('elapsed_s', 0.0)} s · {res.get('baseline_km', 0.0)} km · {res.get('ionoopt')} + {res.get('tropopt')} · solid tide · ATX: {atx_name}",
                f"Tukiasema ARP        : {res['ref_xyz_used']} (DELTA H + lisä = {res.get('total_dh_m', 0.0)} m)",
                f"Laaturaportti        : Q1(FIX)={q_map.get(1,0)}, Q2(Float)={q_map.get(2,0)}, Q5(Single)={q_map.get(5,0)} | Min/Ka ratio={qual.get('min_ratio')}/{qual.get('mean_ratio')} | Max heilahdus E/N/U={sp.get('e_mm',0)}/{sp.get('n_mm',0)}/{sp.get('u_mm',0)} mm",
            ]
            if res.get("chunk_spread_mm"):
                csp = res["chunk_spread_mm"]
                lines.append(
                    f"Osien välinen hajonta : E={csp.get('e_mm', 0)} mm, N={csp.get('n_mm', 0)} mm, U={csp.get('u_mm', 0)} mm ({len(res.get('chunk_summaries', []))} osaa)"
                )
            if qual.get("bad_spans"):
                spans_txt = "; ".join(f"Q={q} ({a} – {b})" for a, b, q in qual["bad_spans"])
                lines.append(f"Heikommat välit      : {spans_txt}")
            else:
                lines.append("Heikommat välit      : Ei yhtään (koko jakso Q=1 FIX)")
            lines.extend(
                [
                    f"LLH-tiedosto         : {res['pos_llh_file']}",
                    f"XYZ-tiedosto         : {res['pos_xyz_file']}",
                    "",
                    "--- Laskentaloki (RTKLIB) ---",
                    *(res.get("logs") or []),
                ]
            )
            self.txt_ppk_log.setPlainText("\n".join(lines))

        def err(msg: str) -> None:
            self.btn_solve.setEnabled(True)
            self.pbar.setVisible(False)
            _append_log(f"\nVIRHE:\n{msg}")
            QMessageBox.warning(self, APP_TITLE, msg)

        self._run_bg(lambda log_fn: run_ppk_job(params, log_cb=log_fn), ok, err, on_log=on_log)

    def _refresh_cycle_summary_info(self) -> None:
        rp = self.ed_rover_path.text().strip()
        bp = [l.strip() for l in self.txt_base_paths.toPlainText().splitlines() if l.strip()]
        r_name = pathlib.Path(rp).name if rp else "-"
        b_name = pathlib.Path(bp[0]).name if bp else "-"
        r_span = f"{self.rover_hdr.get('first_obs') or '?'} -> {self.rover_hdr.get('last_obs') or '?'}" if self.rover_hdr else "-"
        bl_str = self._fmt_baseline(self._header_baseline_km())
        self.lbl_cycle_info.setText(
            f"Rover: {r_name} ({r_span})  ·  Tukiasema: {b_name}  ·  Kantaväli: {bl_str}  ·  "
            f"{self.cmb_sys.currentText()} · {self.cmb_atmo.currentText()} · DELTA H={'päällä' if self.chk_delta_h.isChecked() else 'pois'}"
        )

    def _on_run_cycles(self) -> None:
        self._save_ui_to_config()
        params = self._collect_ppk_params()
        sig = self._params_sig(params)
        cyc_txt = self.cmb_cycle_min.currentText()
        cycle_min = 15 if cyc_txt.startswith("15") else 60 if cyc_txt.startswith("60") else 30
        params["cycle_minutes"] = cycle_min

        if self._last_ppk_result and self._last_ppk_sig == sig:
            params["full_solution"] = self._last_ppk_result["solution"]
            params["reuse_converted"] = self._last_ppk_result.get("prepared_cache")
        elif self._last_cycle_result and self._params_sig(self._last_cycle_result.get("_params", params)) == sig:
            params["full_solution"] = self._last_cycle_result.get("full_solution")
            params["reuse_converted"] = self._last_cycle_result.get("prepared_cache")

        self.btn_run_cycles.setEnabled(False)
        self.btn_export_cycles.setEnabled(False)
        self.pbar_cycles.setVisible(True)
        self.lbl_cycle_log.setText(f"Käynnistetään {cycle_min} min syklianalyysi...")

        def ok(res: Dict[str, Any]) -> None:
            self.btn_run_cycles.setEnabled(True)
            self.pbar_cycles.setVisible(False)
            res["_params"] = params
            self._last_cycle_result = res
            self._last_ppk_sig = sig
            if not self._last_ppk_result:
                self._last_ppk_result = {
                    "solution": res["full_solution"],
                    "prepared_cache": res.get("prepared_cache"),
                }

            st = res["stats"]
            self.kpi_cyc_cnt[1].setText(f"{st['total_cycles']} kpl ({st['fix_cycles']} FIX)")
            self.kpi_cyc_fullh[1].setText(f"{st['full_height_m']:.4f} m")
            self.kpi_cyc_hstd[1].setText(f"{st['std_u_mm']:.1f} / {st['span_u_mm']:.1f} mm")
            self.kpi_cyc_en[1].setText(f"{st['std_e_mm']:.1f} / {st['std_n_mm']:.1f} mm")
            self.lbl_cycle_log.setText(
                f"Valmis ({res['elapsed_s']} s, {res['workers_used']} ydintä, kantaväli {self._fmt_baseline(res.get('baseline_km'))}): "
                f"{st['total_cycles']} × {res['cycle_minutes']} min jaksoa · Koko datan korkeus {st['full_height_m']:.4f} m"
            )

            self.ed_sel_start.setText(res.get("ov_start_iso", ""))
            self.ed_sel_end.setText(res.get("ov_end_iso", ""))

            iono_b = res.get("iono") or {}
            src_txt = iono_b.get("series_source") or "ei yhteyttä"
            self.chart_iono._title = f"Ionosfäärivariaatio (30 s · {src_txt})"
            self.chart_height.set_data(res)
            self.chart_enu.set_data(res)
            self.chart_iono.set_data(res)

            self._set_iono_pixmap(self.lbl_swepos_img, self.lbl_swepos_note, iono_b.get("swepos_png"), iono_b.get("swepos_note", ""))
            self._set_iono_pixmap(self.lbl_finpos_img, self.lbl_finpos_note, iono_b.get("finpos_png"), iono_b.get("finpos_note", ""))

            cycles = res["cycles"]
            self.tbl_cycles.blockSignals(True)
            self.tbl_cycles.setRowCount(len(cycles))
            for r_i, c in enumerate(cycles):
                chk_item = QTableWidgetItem()
                chk_item.setFlags(Qt.ItemFlag.ItemIsUserCheckable | Qt.ItemFlag.ItemIsEnabled | Qt.ItemFlag.ItemIsSelectable)
                chk_item.setCheckState(Qt.CheckState.Checked)
                self.tbl_cycles.setItem(r_i, 0, chk_item)

                iono_cell = f"{c['iono_avg']} / {c['iono_max']}" if c.get("iono_max") is not None else "-"
                vals = [
                    c["label"],
                    f"{c['fix_epochs']}/{c['epochs']}",
                    f"{c['fix_pct']:.2f}%",
                    f"{c['ns_avg']:.1f}",
                    f"{c['ratio_avg']:.1f}",
                    iono_cell,
                    f"{c['height']:.4f}",
                    f"{c['de_full_mm']:+.2f}",
                    f"{c['dn_full_mm']:+.2f}",
                    f"{c['du_full_mm']:+.2f}",
                ]
                for idx_v, txt in enumerate(vals, start=1):
                    item = QTableWidgetItem(txt)
                    item.setFlags(Qt.ItemFlag.ItemIsEnabled | Qt.ItemFlag.ItemIsSelectable)
                    item.setTextAlignment(Qt.AlignmentFlag.AlignCenter if idx_v > 1 else Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
                    self.tbl_cycles.setItem(r_i, idx_v, item)
            self.tbl_cycles.blockSignals(False)
            self.btn_export_cycles.setEnabled(True)
            self.btn_solve_selected.setEnabled(True)
            self._sync_excluded_to_charts()

        def err(msg: str) -> None:
            self.btn_run_cycles.setEnabled(True)
            self.pbar_cycles.setVisible(False)
            self.lbl_cycle_log.setText(f"VIRHE: {msg.splitlines()[0]}")
            QMessageBox.warning(self, APP_TITLE, msg)

        self._run_bg(
            lambda log_fn: run_cycle_analysis(params, log_cb=log_fn),
            ok,
            err,
            on_log=self.lbl_cycle_log.setText,
        )

    def _set_iono_pixmap(self, lbl_img: QLabel, lbl_note: QLabel, raw_bytes: Optional[bytes], note: str) -> None:
        lbl_note.setText(note)
        if not raw_bytes:
            lbl_img.setText("Kuvaa ei saatavilla")
            return
        pm = QPixmap()
        if pm.loadFromData(raw_bytes):
            scaled = pm.scaledToWidth(min(760, pm.width()), Qt.TransformationMode.SmoothTransformation)
            lbl_img.setPixmap(scaled)
        else:
            lbl_img.setText("Kuvan dekoodaus epäonnistui")

    def _sync_excluded_to_charts(self) -> List[bool]:
        excl: List[bool] = []
        for r_i in range(self.tbl_cycles.rowCount()):
            it = self.tbl_cycles.item(r_i, 0)
            excl.append(it is None or it.checkState() != Qt.CheckState.Checked)

        clean_mean_h: Optional[float] = None
        if self._last_cycle_result:
            cycles = self._last_cycle_result.get("cycles") or []
            kept = [c for i, c in enumerate(cycles) if i < len(excl) and not excl[i]]
            fix_kept = [c for c in kept if c["q"] == 1]
            use_kept = fix_kept if fix_kept else kept
            if use_kept:
                wxyz, _ = _weighted_xyz_from_items(use_kept)
                wlat, wlon, clean_mean_h = ecef_to_llh(*wxyz)
                self.ed_cyc_copy_llh.setText(f"{wlat:.9f}, {wlon:.9f}, {clean_mean_h:.4f}")
                self.ed_cyc_copy_xyz.setText(f"{wxyz[0]:.4f} {wxyz[1]:.4f} {wxyz[2]:.4f}")
                full_s = self._last_cycle_result.get("full_solution") or {}
                if "x" in full_s:
                    de, dn, du = ecef_diff_to_enu(full_s["x"], full_s["y"], full_s["z"], *wxyz)
                    self.lbl_sel_result.setText(
                        f"Valittuna {len(kept)}/{len(cycles)} sykliä · Painotettu tulos: {wlat:.9f}, {wlon:.9f}, {clean_mean_h:.4f} m "
                        f"(ero koko dataan E={de*1000:+.2f}, N={dn*1000:+.2f}, U={du*1000:+.2f} mm) — "
                        "paina vihreää nappia laskeaksesi virallisen RTKLIB-tuloksen."
                    )
            else:
                self.ed_cyc_copy_llh.clear()
                self.ed_cyc_copy_xyz.clear()
                self.lbl_sel_result.setText("Ei valittuja syklejä — klikkaa oikeaa hiirenpainiketta tai 'Valitse kaikki'.")

        self.chart_height.set_excluded(excl, clean_mean_h=clean_mean_h)
        self.chart_enu.set_excluded(excl, clean_mean_h=clean_mean_h)
        self.chart_iono.set_excluded(excl, clean_mean_h=clean_mean_h)
        return excl

    def _on_chart_cycle_toggled(self, idx: int) -> None:
        if 0 <= idx < self.tbl_cycles.rowCount():
            it = self.tbl_cycles.item(idx, 0)
            if it:
                self.tbl_cycles.blockSignals(True)
                it.setCheckState(Qt.CheckState.Unchecked if it.checkState() == Qt.CheckState.Checked else Qt.CheckState.Checked)
                self.tbl_cycles.blockSignals(False)
                self._sync_excluded_to_charts()

    def _on_chart_cycles_exclusion(self, indices: List[int], exclude: bool) -> None:
        state = Qt.CheckState.Unchecked if exclude else Qt.CheckState.Checked
        self.tbl_cycles.blockSignals(True)
        for idx in indices:
            if 0 <= idx < self.tbl_cycles.rowCount():
                it = self.tbl_cycles.item(idx, 0)
                if it:
                    it.setCheckState(state)
        self.tbl_cycles.blockSignals(False)
        self._sync_excluded_to_charts()

    def _on_cycle_table_item_changed(self, item: QTableWidgetItem) -> None:
        if item.column() == 0:
            self._sync_excluded_to_charts()

    def _on_cycles_select_all(self) -> None:
        self.tbl_cycles.blockSignals(True)
        for r_i in range(self.tbl_cycles.rowCount()):
            it = self.tbl_cycles.item(r_i, 0)
            if it:
                it.setCheckState(Qt.CheckState.Checked)
        self.tbl_cycles.blockSignals(False)
        self._sync_excluded_to_charts()

    def _on_cycles_drop_noisy(self) -> None:
        if not self._last_cycle_result:
            return
        cycles = self._last_cycle_result.get("cycles") or []
        self.tbl_cycles.blockSignals(True)
        dropped = 0
        for r_i, c in enumerate(cycles):
            it = self.tbl_cycles.item(r_i, 0)
            if not it:
                continue
            noisy = (
                c["fix_pct"] < 98.0
                or abs(c.get("du_full_mm", 0.0)) > 10.0
                or (c.get("iono_max") is not None and float(c["iono_max"]) >= 15.0)
            )
            it.setCheckState(Qt.CheckState.Unchecked if noisy else Qt.CheckState.Checked)
            if noisy:
                dropped += 1
        self.tbl_cycles.blockSignals(False)
        self._sync_excluded_to_charts()
        self.lbl_sel_result.setText(
            f"Suodatus: merkitty {dropped}/{len(cycles)} häiriöjaksoa ohitettavaksi (FIX<98% tai |dU|>10 mm tai SWEPOS iono ≥ 15). Paina vihreää nappia laskeaksesi."
        )

    def _on_solve_selected_cycles(self) -> None:
        if not self._last_cycle_result:
            return
        cycles = self._last_cycle_result.get("cycles") or []
        try:
            lim_s = dt.datetime.strptime(self.ed_sel_start.text().strip(), "%Y-%m-%d %H:%M:%S")
            lim_e = dt.datetime.strptime(self.ed_sel_end.text().strip(), "%Y-%m-%d %H:%M:%S")
        except Exception:
            QMessageBox.warning(self, APP_TITLE, "Tarkista alku- ja loppuajan muoto: YYYY-MM-DD HH:MM:SS")
            return

        spans: List[Tuple[dt.datetime, dt.datetime]] = []
        for r_i, c in enumerate(cycles):
            it = self.tbl_cycles.item(r_i, 0)
            if it and it.checkState() == Qt.CheckState.Checked:
                cs = max(lim_s, dt.datetime.strptime(c["start_iso"], "%Y-%m-%d %H:%M:%S"))
                ce = min(lim_e, dt.datetime.strptime(c["end_iso"], "%Y-%m-%d %H:%M:%S"))
                if ce > cs:
                    spans.append((cs, ce))

        if not spans:
            QMessageBox.warning(self, APP_TITLE, "Valitse vähintään yksi jakso ja kelvollinen aikaväli.")
            return

        params = self._collect_ppk_params()
        params["reuse_converted"] = self._last_cycle_result.get("prepared_cache")
        self.btn_solve_selected.setEnabled(False)
        self.pbar_cycles.setVisible(True)
        self.lbl_sel_result.setText("Lasketaan lopullista PPK-tulosta valituista puhtaista jaksoista...")

        def ok(res: Dict[str, Any]) -> None:
            self.btn_solve_selected.setEnabled(True)
            self.pbar_cycles.setVisible(False)
            self.last_job_dir = res["job_dir"]
            s = res["solution"]
            full_s = self._last_cycle_result["full_solution"] if self._last_cycle_result else s
            de, dn, du = ecef_diff_to_enu(full_s["x"], full_s["y"], full_s["z"], s["x"], s["y"], s["z"])
            self.lbl_sel_result.setText(
                f"✓ Valitun datan tulos ({res['duration_min']} min, FIX {res['fix_pct']}%):  "
                f"{s['lat']:.9f}, {s['lon']:.9f}, {s['height']:.4f} m  |  "
                f"XYZ: {s['x']:.4f}, {s['y']:.4f}, {s['z']:.4f}  |  "
                f"Ero koko dataan: E={de*1000:+.2f}, N={dn*1000:+.2f}, U={du*1000:+.2f} mm"
            )
            self.ed_cyc_copy_xyz.setText(f"{s['x']:.4f} {s['y']:.4f} {s['z']:.4f}")
            self.ed_cyc_copy_llh.setText(f"{s['lat']:.9f}, {s['lon']:.9f}, {s['height']:.4f}")
            self.ed_copy_xyz.setText(f"{s['x']:.4f} {s['y']:.4f} {s['z']:.4f}")
            self.ed_copy_llh.setText(f"{s['lat']:.9f}, {s['lon']:.9f}, {s['height']:.4f}")
            self.kpi_fix[1].setText(f"{res['fix_pct']}% ({res['fix_epochs']}/{res['total_epochs']})")
            self.kpi_std[1].setText(f"{s['sdn_m']*1000:.1f} / {s['sde_m']*1000:.1f} / {s['sdu_m']*1000:.1f} mm")

        def err(msg: str) -> None:
            self.btn_solve_selected.setEnabled(True)
            self.pbar_cycles.setVisible(False)
            self.lbl_sel_result.setText(f"VIRHE: {msg.splitlines()[0]}")
            QMessageBox.warning(self, APP_TITLE, msg)

        self._run_bg(
            lambda log_fn: solve_selected_spans(params, spans, log_cb=log_fn),
            ok,
            err,
            on_log=self.lbl_cycle_log.setText,
        )

    def _on_export_cycles_csv(self) -> None:
        if not self._last_cycle_result or not self._last_cycle_result.get("cycles"):
            return
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Tallenna syklianalyysi CSV",
            str(WORK_DIR / f"syklianalyysi_{self._last_cycle_result['cycle_minutes']}min.csv"),
            "CSV-tiedostot (*.csv)",
        )
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["Valittu", "Jakso", "Epookit", "FIX", "FIX_pct", "Sat_ka", "Ratio_ka", "Iono_ka", "Iono_max", "Lat", "Lon", "Height_m", "dE_full_mm", "dN_full_mm", "dU_full_mm"])
            for r_i, c in enumerate(self._last_cycle_result["cycles"]):
                it = self.tbl_cycles.item(r_i, 0)
                sel = 1 if (it and it.checkState() == Qt.CheckState.Checked) else 0
                w.writerow([
                    sel, c["label"], c["epochs"], c["fix_epochs"], c["fix_pct"], c["ns_avg"], c["ratio_avg"],
                    c.get("iono_avg") if c.get("iono_avg") is not None else "",
                    c.get("iono_max") if c.get("iono_max") is not None else "",
                    f"{c['lat']:.9f}", f"{c['lon']:.9f}", f"{c['height']:.4f}",
                    c["de_full_mm"], c["dn_full_mm"], c["du_full_mm"],
                ])

    def _copy_with_feedback(self, text: str, btn: QPushButton, orig_label: str) -> None:
        if not text:
            return
        cb = QApplication.clipboard()
        if cb:
            cb.setText(text)
        btn.setText("Kopioitu ✓")
        btn.setObjectName("SuccessBtn")
        btn.style().unpolish(btn)
        btn.style().polish(btn)
        QTimer.singleShot(
            1400,
            lambda: (
                btn.setText(orig_label),
                btn.setObjectName(""),
                btn.style().unpolish(btn),
                btn.style().polish(btn),
            ),
        )

    def _open_folder(self, target: str) -> None:
        pathlib.Path(target).mkdir(parents=True, exist_ok=True)
        if os.name == "nt":
            os.startfile(target)  # type: ignore[attr-defined]
        elif sys.platform == "darwin":
            subprocess.Popen(["open", target])
        else:
            subprocess.Popen(["xdg-open", target])

    def closeEvent(self, event: Any) -> None:
        self._save_ui_to_config()
        self.recorder.stop()
        super().closeEvent(event)


def main() -> None:
    parser = argparse.ArgumentParser(description="GNSS PPK Studio (Desktop)")
    parser.parse_args()
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    app = QApplication(sys.argv)
    app.setStyleSheet(QSS)
    win = PpkStudioWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
