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
import zlib
from typing import Any, Callable, Dict, List, Optional, Tuple

# In frozen Linux builds (PyInstaller --onefile), host GTK3/GVFS/dconf/IBus
# modules can resolve against the bundled libglib/libgio and trigger
# undefined-symbol errors (e.g. g_variant_builder_init_static) or segfaults on
# newer distros (e.g. Linux Mint 27). Keep original env for external xdg-open.
_ORIG_LINUX_ENV: Optional[Dict[str, str]] = None
if getattr(sys, "frozen", False) and sys.platform.startswith("linux"):
    _ORIG_LINUX_ENV = os.environ.copy()
    os.environ["GTK_MODULES"] = ""
    os.environ["GIO_USE_VFS"] = "local"
    os.environ["GIO_MODULE_DIR"] = "/nonexistent"
    os.environ["GSETTINGS_BACKEND"] = "memory"
    os.environ["QT_QPA_PLATFORMTHEME"] = "generic"
    os.environ["QT_IM_MODULE"] = "xim"
    os.environ["QT_IM_MODULES"] = "xim"
    for _k in ("XDG_CURRENT_DESKTOP", "DESKTOP_SESSION", "GNOME_DESKTOP_SESSION_ID"):
        os.environ.pop(_k, None)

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
    QListWidget,
    QListWidgetItem,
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
SWEPOS_CACHE_PATH = WORK_DIR / "swepos_stations_cache.json"
BKG_CACHE_PATH = WORK_DIR / "bkg_stations_cache.json"
BKG_BASE_URL = "https://igs.bkg.bund.de/root_ftp"
BEV_BASE_URL = "https://gnss.bev.gv.at/at.gv.bev.dc/data"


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
    "ppk_auto_frame": True,
    "ppk_use_vmf3": True,
    "ppk_trop_model": "VMF3 (TU Wien)",
    "ppk_use_otl": False,
    "ppk_use_spole": False,
    "ppk_use_iono2": False,
    "ppk_use_phw": False,
    "ppk_use_l1l2_avg": False,
    "ppk_thin_30s": False,
    "ppp_thin_30s": True,
    "ppk_extra_dh": "0.0",
    "ppk_atmo": "Auto",
    "ppk_products": "Broadcast (vakio)",
    "ppk_freq": "l1+l2",
    "ppk_posmode": "static",
    "ppk_use_atx": True,
    "ppk_atx_path": "",
    "ppk_cores": "Auto (moniydin)",
    "ppk_cycle_min": "30 min",
    "mb_rover_path": "",
    "mb_base_zips": [],
    "mb_station_configs": [],
    "mb_swepos_min_km": "40",
    "mb_swepos_max_km": "100",
    "mb_ftp_year": str(dt.datetime.now(dt.timezone.utc).year),
    "mb_ftp_doy": "",
    "mb_weight_mode": "FIX% / (d² · σ²) (Suositeltu)",
    "mb_atmo": "Auto-vertailu (valitse paras per asema)",
    "mb_products": "Broadcast (vakio)",
    "mb_freq": "l1+l2",
    "mb_sys": "G,E",
    "mb_posmode": "static",
    "mb_min_fix": "30",
    "mb_out_frame": "Auto (roverin/lähin kehys)",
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


def llh_to_ecef(lat_deg: float, lon_deg: float, h: float) -> Tuple[float, float, float]:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * sin_lat * sin_lat)
    x = (n + h) * cos_lat * math.cos(lon)
    y = (n + h) * cos_lat * math.sin(lon)
    z = (n * (1.0 - _WGS84_E2) + h) * sin_lat
    return x, y, z


_ATX_ANTENNA_CACHE: Dict[Tuple[str, int], Dict[str, set[str]]] = {}


def _atx_antennas_freqs(atx_path: Optional[str]) -> Dict[str, set[str]]:
    """Return mapping of normalized antenna name -> set of calibrated ANTEX frequency codes (e.g. G01, G02, G05)."""
    if not atx_path:
        return {}
    p = pathlib.Path(atx_path)
    if not p.is_file():
        return {}
    try:
        key = (str(p), p.stat().st_mtime_ns)
    except OSError:
        key = (str(p), 0)
    if key not in _ATX_ANTENNA_CACHE:
        ants: Dict[str, set[str]] = {}
        cur_ant: Optional[str] = None
        try:
            for line in p.read_text(encoding="utf-8", errors="replace").splitlines():
                if "TYPE / SERIAL NO" in line:
                    cur_ant = " ".join(line[:20].split())
                    ants.setdefault(cur_ant, set())
                elif cur_ant and "START OF FREQUENCY" in line:
                    fcode = line[:10].strip().upper()
                    if fcode:
                        ants[cur_ant].add(fcode)
                elif "END OF ANTENNA" in line:
                    cur_ant = None
        except Exception:
            pass
        _ATX_ANTENNA_CACHE[key] = ants
    return _ATX_ANTENNA_CACHE[key]


def _atx_antennas_set(atx_path: Optional[str]) -> set[str]:
    return set(_atx_antennas_freqs(atx_path).keys())


_ATX_PCO_CACHE: Dict[Tuple[str, int], Dict[str, Dict[str, Tuple[float, float, float]]]] = {}


def get_antenna_pco_neu_m(ant_type: str, atx_path: Optional[str]) -> Dict[str, Tuple[float, float, float]]:
    """Return calibrated ANTEX PCO (North, East, Up) in meters per frequency code (e.g. G01, G02)."""
    norm = " ".join((ant_type or "").split())
    if not norm or norm == "*" or not atx_path:
        return {}
    p = pathlib.Path(atx_path)
    if not p.is_file():
        return {}
    try:
        key = (str(p), p.stat().st_mtime_ns)
    except OSError:
        key = (str(p), 0)
    if key not in _ATX_PCO_CACHE:
        pcos: Dict[str, Dict[str, Tuple[float, float, float]]] = {}
        cur_ant: Optional[str] = None
        cur_freq: Optional[str] = None
        try:
            with p.open("r", encoding="utf-8", errors="replace") as f:
                for line in f:
                    lbl = line[60:80] if len(line) >= 60 else ""
                    if "TYPE / SERIAL NO" in lbl:
                        cur_ant = " ".join(line[:20].split())
                        pcos.setdefault(cur_ant, {})
                        cur_freq = None
                    elif cur_ant and "START OF FREQUENCY" in lbl:
                        cur_freq = line[:10].strip().upper() or None
                    elif cur_ant and cur_freq and "NORTH / EAST / UP" in lbl:
                        parts = line[:30].split()
                        if len(parts) >= 3:
                            try:
                                n_mm, e_mm, u_mm = float(parts[0]), float(parts[1]), float(parts[2])
                                pcos[cur_ant][cur_freq] = (n_mm / 1000.0, e_mm / 1000.0, u_mm / 1000.0)
                            except ValueError:
                                pass
                    elif "END OF FREQUENCY" in lbl:
                        cur_freq = None
                    elif "END OF ANTENNA" in lbl:
                        cur_ant = None
                        cur_freq = None
        except Exception:
            pass
        _ATX_PCO_CACHE[key] = pcos
    pcos_map = _ATX_PCO_CACHE[key]
    if norm in pcos_map:
        return pcos_map[norm]
    model = norm.split()[0]
    radome_none = f"{model} NONE"
    if radome_none in pcos_map:
        return pcos_map[radome_none]
    for a, fmap in pcos_map.items():
        if a.startswith(model + " ") or a == model:
            return fmap
    return {}


def check_antenna_in_atx(ant_type: str, atx_path: Optional[str]) -> Dict[str, Any]:
    """Check whether an antenna (model + radome) exists in the loaded ANTEX (.atx) file and list its frequencies."""
    norm = " ".join((ant_type or "").split())
    if not norm or norm.upper() in ("*", "NONE", "NONE NONE", "ADVNULLANTENNA"):
        return {"status": "uncalibrated", "ant": norm or "NONE", "matched": "", "has_g05": True, "has_e05": True, "missing_l5": []}
    if not atx_path or not pathlib.Path(atx_path).is_file():
        return {"status": "no_atx", "ant": norm, "matched": "", "has_g05": True, "has_e05": True, "missing_l5": []}
    ant_freqs = _atx_antennas_freqs(atx_path)
    def _res(status: str, matched: str, freqs: set[str]) -> Dict[str, Any]:
        missing_l5 = [f for f in ("G05", "E05") if f not in freqs]
        return {
            "status": status,
            "ant": norm,
            "matched": matched,
            "has_g05": "G05" in freqs,
            "has_e05": "E05" in freqs,
            "missing_l5": missing_l5,
        }
    if norm in ant_freqs:
        return _res("exact", norm, ant_freqs[norm])
    parts = norm.split()
    model = parts[0]
    radome_none = f"{model} NONE"
    if radome_none in ant_freqs:
        return _res("radome_fallback", radome_none, ant_freqs[radome_none])
    for a, freqs in ant_freqs.items():
        if a.startswith(model + " ") or a == model:
            return _res("radome_fallback", a, freqs)
    return {"status": "missing", "ant": norm, "matched": "", "has_g05": True, "has_e05": True, "missing_l5": []}


def _parse_sys_set(systems: str) -> set[str]:
    return {s.strip().upper() for s in str(systems or "").split(",") if s.strip()}


def _compute_navsys_bitmask(systems: str) -> int:
    """Map comma-separated GNSS codes (G,S,R,E,J,C,I) to RTKLIB pos1-navsys bitmask."""
    bits = {"G": 1, "S": 2, "R": 4, "E": 8, "J": 16, "C": 32, "I": 64}
    mask = 0
    for code in _parse_sys_set(systems):
        mask |= bits.get(code, 0)
    return mask or 9


def _detect_sp3_constellations(sp3_path: pathlib.Path) -> set[str]:
    """Read constellation letters (e.g. {'G','R','E','C'}) from SP3 header '+ ' lines."""
    sats: set[str] = set()
    try:
        with pathlib.Path(sp3_path).open("r", encoding="utf-8", errors="ignore") as f:
            for ln in f:
                if ln.startswith("+ "):
                    chunk = ln[9:60]
                    for i in range(0, len(chunk), 3):
                        tok = chunk[i : i + 3]
                        if len(tok) == 3 and tok[0].isalpha() and tok[1:].strip().isdigit():
                            sats.add(tok[0].upper())
                elif ln.startswith("*"):
                    break
    except Exception:
        return set()
    return sats


def _detect_rinex_band_rnxopt(
    obs_path: Optional[pathlib.Path],
    sys_ch: str,
    band_ch: str,
    rtklib_pri: str,
    prefer_code: str = "",
    max_epochs: int = 40,
) -> str:
    """
    Detect when a RINEX 3.x OBS file lists a higher-priority signal code (e.g. G C2P or C C7I)
    that is empty or sparse while another code in the same band (e.g. C2W or C7D) is populated.
    Returns '-<sys>L<band><code>' (e.g. '-GL2W' or '-CL7D') or ''.
    """
    if not obs_path or not pathlib.Path(obs_path).is_file():
        return ""
    try:
        with pathlib.Path(obs_path).open("r", encoding="utf-8", errors="ignore") as f:
            ver = 3.0
            sys_types: List[str] = []
            cur_sys = ""
            n_expected = 0
            in_body = False
            epochs = 0
            counts: Dict[str, int] = {}
            c_idx: Dict[str, int] = {}
            l_idx: Dict[str, int] = {}
            codes: List[str] = []
            c_pfx = f"C{band_ch}"
            l_pfx = f"L{band_ch}"

            for line in f:
                if not in_body:
                    lbl = line[60:80]
                    if "RINEX VERSION / TYPE" in lbl:
                        try:
                            ver = float(line[:9].strip())
                        except ValueError:
                            ver = 3.0
                    elif "SYS / # / OBS TYPES" in lbl:
                        s_ch = line[0]
                        if s_ch != " ":
                            cur_sys = s_ch
                            try:
                                n_expected = int(line[3:6].strip())
                            except ValueError:
                                n_expected = 0
                        if cur_sys == sys_ch:
                            sys_types.extend(line[7:60].split())
                            if len(sys_types) >= n_expected:
                                cur_sys = ""
                    elif "END OF HEADER" in lbl:
                        if ver < 3.0 or not sys_types:
                            return ""
                        c_idx = {t[2]: i for i, t in enumerate(sys_types) if len(t) == 3 and t[:2] == c_pfx}
                        l_idx = {t[2]: i for i, t in enumerate(sys_types) if len(t) == 3 and t[:2] == l_pfx}
                        codes = [ch for ch in rtklib_pri if ch in c_idx and ch in l_idx]
                        if len(codes) < 2:
                            return ""
                        counts = {ch: 0 for ch in codes}
                        in_body = True
                    continue

                if line.startswith(">"):
                    epochs += 1
                    if epochs > max_epochs:
                        break
                    continue
                if not line.startswith(sys_ch):
                    continue
                for ch in codes:
                    ic, il = c_idx[ch], l_idx[ch]
                    sc = line[3 + ic * 16 : 3 + ic * 16 + 14].strip()
                    sl = line[3 + il * 16 : 3 + il * 16 + 14].strip()
                    if sc and sl:
                        counts[ch] += 1

            if not codes:
                return ""
            top_hdr = codes[0]  # highest RTKLIB priority in header
            top_cnt = counts.get(top_hdr, 0)
            best_code = max(codes, key=lambda ch: (counts.get(ch, 0), bool(prefer_code and ch == prefer_code)))
            best_cnt = counts.get(best_code, 0)
            if best_code != top_hdr and best_cnt > 0 and (top_cnt == 0 or top_cnt < 0.5 * best_cnt):
                return f"-{sys_ch}L{band_ch}{best_code}"
    except Exception:
        return ""
    return ""


def _detect_gps_l2_rnxopt(obs_path: Optional[pathlib.Path]) -> str:
    """Detect sparse primary GPS L2 code and return '-GL2<code>' (e.g. '-GL2W')."""
    return _detect_rinex_band_rnxopt(obs_path, "G", "2", "CPYWMNDLSX", prefer_code="W", max_epochs=15)


def _detect_bds_b2_rnxopt(obs_path: Optional[pathlib.Path]) -> str:
    """Detect BDS-3 B2b (7D) dominating over BDS-2 B2I (7I) and return '-CL7D'."""
    return _detect_rinex_band_rnxopt(obs_path, "C", "7", "IQXDPZ", prefer_code="D", max_epochs=40)


def _detect_local_frame(base_obs: pathlib.Path, base_hdr: Dict[str, Any]) -> Optional[str]:
    name_u = base_obs.name.upper()
    mk = (base_hdr.get("marker_name") or "").strip().upper()
    agency_u = (base_hdr.get("agency") or "").strip().upper()
    comments_u = " ".join(base_hdr.get("frame_comments") or []).upper()
    meta_u = f"{name_u} {mk} {agency_u} {comments_u}"

    xyz = base_hdr.get("approx_xyz")
    lat: Optional[float] = None
    lon: Optional[float] = None
    if xyz and any(abs(v) > 1.0 for v in xyz):
        lat, lon, _ = ecef_to_llh(*xyz)

    # Explicit global ITRF/IGB coordinates or non-Nordic country codes / global agencies must not be shifted
    if (
        any(k in comments_u for k in ("ITRF", "IGB14", "IGB20", "IGS14", "IGS20"))
        and not any(k in comments_u for k in ("SWEREF", "EUREF", "ETRS"))
    ):
        return None
    if re.search(r"\b[A-Z0-9]{4}\d{2}(?!SWE|FIN|NOR|DNK)[A-Z]{3}\b", name_u) or re.search(
        r"00(?!SWE|FIN|NOR|DNK)[A-Z]{3}", name_u
    ):
        return None
    if (
        any(k in agency_u for k in ("ESA", "ESOC", "JPL", "GFZ", "IAA", "NASA", "CDDIS"))
        and not any(k in meta_u for k in ("SWEREF", "SWEPOS", "EUREF-FIN", "EUREF FIN", "EUREF89", "ETRS89-DNK"))
    ):
        return None

    # Explicit national frame / agency / station-ID matches first (avoids border ambiguity)
    if (
        "SWEREF" in comments_u
        or "SWEREF" in agency_u
        or "SWEPOS" in meta_u
        or "00SWE" in name_u
        or "00SWE" in mk
        or re.match(r"^[A-Z0-9]{4}\.[01]$", mk)
    ):
        return "SWEREF99"
    if (
        "EUREF89" in meta_u
        or "ETRS89-NOR" in meta_u
        or "ETRS 89-NOR" in meta_u
        or "CPOS" in meta_u
        or "SATREF" in meta_u
        or "KARTVERKET" in meta_u
        or "00NOR" in name_u
        or "00NOR" in mk
    ):
        # Mainland Norway only; Svalbard (lat > 72) is outside no_kv_NKGETRF14_EPSG7922_2000.tif
        if lat is not None and lat > 72.0:
            return None
        return "EUREF89"
    if (
        "EUREF-FIN" in meta_u
        or "EUREF FIN" in meta_u
        or "FINPOS" in meta_u
        or "FINNREF" in meta_u
        or "00FIN" in name_u
        or "00FIN" in mk
        or "MML" in agency_u
        or "NLS" in agency_u
        or re.search(r"\bFGI\b", agency_u)
    ):
        return "EUREF-FIN"
    if (
        "ETRS89-DNK" in meta_u
        or "TAPAS" in meta_u
        or "00DNK" in name_u
        or "00DNK" in mk
    ):
        return "ETRS89-DNK"

    # Geographic fallback for renamed files without country/agency metadata
    if lat is not None and lon is not None:
        ext = base_obs.suffix.lower()
        if ext == ".rxo" and 59.5 <= lat <= 70.2 and 19.2 <= lon <= 31.7:
            return "EUREF-FIN"
        if ext in (".rnx", ".obs"):
            if (
                (60.0 <= lat < 65.5 and 21.5 <= lon <= 31.6)
                or (65.5 <= lat <= 68.5 and 24.2 <= lon <= 30.2)
                or (68.5 < lat <= 69.95 and 26.2 <= lon <= 29.2)
                or (59.7 <= lat < 60.5 and 19.2 <= lon <= 26.5)
            ):
                return "EUREF-FIN"
    return None


_PROJ_BASE_GRID = "eur_nkg_nkgrf17vel.tif"
_NKG_FRAME_CRS: Dict[str, Tuple[str, str, Tuple[str, ...]]] = {
    "SWEREF99": ("EPSG:4976", "EPSG:9988", ("eur_nkg_nkgrf17vel.tif",)),
    "EUREF-FIN": ("EPSG:10688", "EPSG:9988", ("eur_nkg_nkgrf17vel.tif",)),
    "EUREF89": (
        "EPSG:10873",
        "EPSG:9988",
        ("eur_nkg_nkgrf17vel.tif", "no_kv_NKGETRF14_EPSG7922_2000.tif"),
    ),
    "ETRS89-DNK": ("EPSG:10890", "EPSG:9988", ("eur_nkg_nkgrf17vel.tif",)),
}
_SP3_FRAME_BY_SUFFIX: Dict[str, Tuple[str, str]] = {
    "20": ("ITRF2020", "EPSG:9988"),
    "23": ("ITRF2020-u2023", "EPSG:10779"),
    "14": ("ITRF2014", "EPSG:7789"),
    "08": ("ITRF2008", "EPSG:5332"),
    "05": ("ITRF2005", "EPSG:4896"),
    "00": ("ITRF2000", "EPSG:4919"),
}


def _parse_sp3_header_frame(path: pathlib.Path) -> Optional[str]:
    """Read coordinate-system token (SP3-a/b/c/d line 1, cols 47-51) from an SP3/EPH file."""
    try:
        with path.open("r", encoding="utf-8", errors="ignore") as f:
            line1 = f.readline()
        if not line1.startswith("#") or len(line1) < 51:
            return None
        tok = line1[46:51].strip().upper()
        return tok or None
    except Exception:
        return None


def _map_sp3_frame_token(token: Optional[str]) -> Tuple[str, str, bool]:
    """Map an SP3 frame token (e.g. IGc20, IGb14, ITR20) to (name, EPSG, is_known)."""
    if not token:
        return ("ITRF2020", "EPSG:9988", False)
    m = re.match(r"^(?:IG[A-Z]|ITR|I)(\d{2})$", token)
    if m and m.group(1) in _SP3_FRAME_BY_SUFFIX:
        name, epsg = _SP3_FRAME_BY_SUFFIX[m.group(1)]
        return (name, epsg, True)
    if token.startswith("WGS"):
        return ("ITRF2020", "EPSG:9988", True)
    return ("ITRF2020", "EPSG:9988", False)


def _detect_sp3_frame(
    sp3_paths: List[pathlib.Path],
    log_cb: Optional[Callable[[str], None]] = None,
) -> Tuple[str, str, str]:
    """Inspect .sp3/.eph header(s) and return (sp3_frame_name, target_epsg, raw_token)."""
    found: List[Tuple[str, str, str, bool, str]] = []
    for p in sp3_paths:
        if p.suffix.lower() not in (".sp3", ".eph"):
            continue
        tok = _parse_sp3_header_frame(p)
        name, epsg, known = _map_sp3_frame_token(tok)
        found.append((p.name, name, epsg, known, tok or "?"))
    if not found:
        return ("ITRF2020", "EPSG:9988", "?")
    unique_frames = {(name, epsg) for _, name, epsg, _, _ in found}
    if len(unique_frames) > 1 and log_cb:
        summary = ", ".join(f"{fn}:{tok}->{nm}" for fn, nm, _, _, tok in found)
        log_cb(f"⚠ [Kehys] SP3-tiedostoilla on eri kehykset ({summary}); käytetään ensimmäistä.")
    fn0, name0, epsg0, known0, tok0 = found[0]
    if not known0 and log_cb:
        log_cb(
            f"⚠ [Kehys] Tuntematon SP3-kehysmerkintä '{tok0}' ({fn0}) — oletetaan {name0} ({epsg0}). Tarkista manuaalisesti!"
        )
    elif tok0.startswith("WGS") and log_cb:
        log_cb(f"[Kehys] SP3 käyttää kehystä '{tok0}' ({fn0}) — kohdistetaan {name0} ({epsg0}) -kehykseen.")
    return (name0, epsg0, tok0)
_PROJ_CDN_BASE = "https://cdn.proj.org/"
_PROJ_LOCK = threading.Lock()
_PROJ_DATA_DIRS_ADDED: set = set()


def _proj_search_dirs() -> List[pathlib.Path]:
    dirs: List[pathlib.Path] = []
    if getattr(sys, "frozen", False):
        exe_dir = pathlib.Path(sys.executable).resolve().parent
        dirs.extend([exe_dir / "bin", exe_dir])
        meipass = getattr(sys, "_MEIPASS", None)
        if meipass:
            dirs.extend([pathlib.Path(meipass) / "bin", pathlib.Path(meipass)])
    here = pathlib.Path(__file__).resolve().parent
    dirs.extend(
        [
            here / "bin",
            here.parent / "bin",
            here,
            WORK_DIR / "bin",
            WORK_DIR / "products" / "proj",
        ]
    )
    try:
        import pyproj  # type: ignore[import-untyped]
        dirs.append(pathlib.Path(pyproj.datadir.get_data_dir()))
        dirs.append(pathlib.Path(pyproj.datadir.get_user_data_dir()))
    except Exception:
        pass
    return dirs


def find_proj_grid(grid_name: str = _PROJ_BASE_GRID) -> Optional[str]:
    """Locate a PROJ GeoTIFF grid file in bundled bin/, cache, or pyproj data dirs."""
    for d in _proj_search_dirs():
        cand = d / grid_name
        if cand.is_file() and cand.stat().st_size > 10000:
            return str(cand)
    return None


def _is_valid_tiff(path: pathlib.Path) -> bool:
    try:
        if not path.is_file() or path.stat().st_size < 10000:
            return False
        magic = path.read_bytes()[:4]
        return magic in (b"II*\x00", b"MM\x00*", b"II+\x00", b"MM\x00+")
    except Exception:
        return False


def _register_pyproj_dirs(dirs: List[str]) -> None:
    try:
        import pyproj  # type: ignore[import-untyped]
        for d in dirs:
            if d and d not in _PROJ_DATA_DIRS_ADDED:
                pyproj.datadir.append_data_dir(d)
                _PROJ_DATA_DIRS_ADDED.add(d)
    except Exception:
        pass


def ensure_proj_grids(
    frame: str,
    target_epsg: str = "EPSG:9988",
    log_cb: Optional[Callable[[str], None]] = None,
) -> List[str]:
    """Ensure all PROJ GeoTIFF grids required for frame <-> target_epsg are present locally, downloading from cdn.proj.org if needed."""
    spec = _NKG_FRAME_CRS.get(frame)
    if not spec:
        return []
    src, default_dst, static_grids = spec
    dst = target_epsg or default_dst
    needed: Dict[str, str] = {g: f"{_PROJ_CDN_BASE}{g}" for g in static_grids}

    found_dirs: List[str] = []
    with _PROJ_LOCK:
        # Register any already-present dirs first so PROJ can see existing grids
        for gname in list(needed.keys()):
            existing = find_proj_grid(gname)
            if existing:
                gd = str(pathlib.Path(existing).parent)
                if gd not in found_dirs:
                    found_dirs.append(gd)
        _register_pyproj_dirs(found_dirs)

        # Also inspect PROJ's own TransformerGroup for any additional open-license grids
        # on a fresh thread-local PROJ_CONTEXT so newly registered dirs are always visible.
        try:
            def _scan_tg() -> List[Tuple[str, str]]:
                import pyproj  # type: ignore[import-untyped]
                tg = pyproj.transformer.TransformerGroup(src, dst)
                found: List[Tuple[str, str]] = []
                for op in tg.unavailable_operations:
                    for gr in op.grids:
                        if gr.short_name and gr.url and getattr(gr, "open_license", True):
                            found.append((gr.short_name, gr.url))
                return found

            tg_box: List[List[Tuple[str, str]]] = []
            def _tg_worker() -> None:
                try:
                    tg_box.append(_scan_tg())
                except Exception:
                    pass
            t = threading.Thread(target=_tg_worker, daemon=True)
            t.start()
            t.join()
            for gname, gurl in (tg_box[0] if tg_box else []):
                needed.setdefault(gname, gurl)
        except Exception:
            pass

        cache_dir = WORK_DIR / "products" / "proj"
        for gname, url in needed.items():
            existing = find_proj_grid(gname)
            if existing:
                gd = str(pathlib.Path(existing).parent)
                if gd not in found_dirs:
                    found_dirs.append(gd)
                continue
            if not url.startswith("https://"):
                raise RuntimeError(f"Turvaton PROJ-gridi-URL hylätty ({gname}): {url}")
            cache_dir.mkdir(parents=True, exist_ok=True)
            dest = cache_dir / gname
            tmp = cache_dir / f".{gname}.tmp"
            if log_cb:
                log_cb(f"[Kehys] Ladataan PROJ-gridiä ({frame}): {gname}...")
            try:
                ok = _try_http_download(url, tmp, timeout=60)
                if not ok or not _is_valid_tiff(tmp):
                    raise RuntimeError(f"Ladattu tiedosto {gname} ei ole kelvollinen GeoTIFF.")
                os.replace(str(tmp), str(dest))
            except Exception as exc:
                tmp.unlink(missing_ok=True)
                raise RuntimeError(
                    f"PROJ-gridin ({gname}) lataus epäonnistui ({exc})."
                ) from exc
            if log_cb:
                sz_kb = dest.stat().st_size / 1024.0
                log_cb(f"[Kehys] Ladattu {gname} ({sz_kb:.0f} KB) -> {dest}")
            gd = str(cache_dir)
            if gd not in found_dirs:
                found_dirs.append(gd)

        _register_pyproj_dirs(found_dirs)
    return found_dirs


def find_proj_status() -> Dict[str, Any]:
    """Detect bundled pyproj engine and NKG2020 velocity grid."""
    grid = find_proj_grid(_PROJ_BASE_GRID)
    extra_grids = [
        g for g in ("no_kv_NKGETRF14_EPSG7922_2000.tif",)
        if find_proj_grid(g)
    ]
    engine: Optional[str] = None
    try:
        import pyproj  # type: ignore[import-untyped]
        _ = pyproj.__version__
        engine = "pyproj"
    except Exception:
        pass
    return {
        "ok": bool(engine and grid),
        "engine": engine,
        "grid": grid,
        "extra_grids": extra_grids,
    }


def _transform_xyz_points_nkg(
    pts: List[Tuple[float, float, float]],
    frame: str,
    to_itrf: bool,
    epoch: float,
    target_epsg: str = "EPSG:9988",
    log_cb: Optional[Callable[[str], None]] = None,
) -> List[Tuple[float, float, float]]:
    """Batch-transform ECEF XYZ coordinates between Nordic frames (SWEREF99 / EUREF-FIN / EUREF89 / ETRS89-DNK) and SP3 ITRF frame @ epoch via pyproj."""
    if not pts:
        return []
    spec = _NKG_FRAME_CRS.get(frame)
    if not spec:
        return pts
    import pyproj  # type: ignore[import-untyped]  # raises ImportError cleanly if absent

    grid_dirs = ensure_proj_grids(frame, target_epsg=target_epsg, log_cb=log_cb)
    src_local, default_itrf, _ = spec
    dst_itrf = target_epsg or default_itrf
    src, dst = (src_local, dst_itrf) if to_itrf else (dst_itrf, src_local)

    def _run_transform() -> List[Tuple[float, float, float]]:
        tr = pyproj.Transformer.from_crs(src, dst, allow_ballpark=False)
        res: List[Tuple[float, float, float]] = []
        for x, y, z in pts:
            nx, ny, nz, _ = tr.transform(x, y, z, epoch)
            if not (math.isfinite(nx) and math.isfinite(ny) and math.isfinite(nz)):
                raise RuntimeError(
                    f"PROJ-muunnos ({frame} <-> {dst_itrf} @ {epoch:.3f}) palautti virheellisen koordinaatin "
                    "(asema voi olla gridin kattavuusalueen ulkopuolella)."
                )
            res.append((float(nx), float(ny), float(nz)))
        return res

    # Always run on a fresh thread-local PROJ_CONTEXT so it sees all directories
    # registered via pyproj.datadir.append_data_dir(), even on worker threads that
    # touched pyproj earlier or right after a new GeoTIFF grid was downloaded.
    with _PROJ_LOCK:
        _register_pyproj_dirs(grid_dirs)
        result_box: List[List[Tuple[float, float, float]]] = []
        err_box: List[BaseException] = []

        def _worker() -> None:
            try:
                result_box.append(_run_transform())
            except BaseException as exc:  # pragma: no cover - propagated below
                err_box.append(exc)

        t = threading.Thread(target=_worker, daemon=True)
        t.start()
        t.join()
        if err_box:
            raise err_box[0]
        return result_box[0]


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


IGS20_ATX_URL = "https://files.igs.org/pub/station/general/igs20.atx"


def ensure_igs20_atx(
    log_cb: Optional[Callable[[str], None]] = None,
    download: bool = True,
    err_out: Optional[List[str]] = None,
) -> Optional[str]:
    """Locate or download official IGS20 ANTEX calibration file matching CODE IGS20 orbits."""
    ant_dir = WORK_DIR / "ant"
    local_cands = [
        ant_dir / "igs20.atx",
        WORK_DIR / "igs20.atx",
        pathlib.Path(__file__).resolve().parent / "bin" / "igs20.atx",
        pathlib.Path.home() / "Documents" / "RTKLIB" / "data" / "ant" / "igs20.atx",
    ]
    for c in local_cands:
        if c.is_file() and c.stat().st_size > 100_000:
            return str(c)
    if not download:
        return None
    target = ant_dir / "igs20.atx"
    tmp = ant_dir / "igs20.atx.tmp"
    try:
        ant_dir.mkdir(parents=True, exist_ok=True)
        if log_cb:
            log_cb("[Antenni] Ladataan virallinen igs20.atx (IGS20) kertaluonteisesti välimuistiin...")
        req = urllib.request.Request(IGS20_ATX_URL, headers={"User-Agent": "PPKStudio/1.0"})
        with urllib.request.urlopen(req, timeout=60) as resp, tmp.open("wb") as out:
            shutil.copyfileobj(resp, out, length=1024 * 256)
        head = tmp.read_bytes()[:256]
        if b"ANTEX" not in head:
            raise ValueError("Ladattu tiedosto ei ole kelvollinen ANTEX-tiedosto.")
        tmp.replace(target)
        return str(target)
    except Exception as exc:
        if err_out is not None:
            err_out.append(str(exc))
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError:
                pass
        if log_cb:
            log_cb(f"⚠ [Antenni] igs20.atx-lataus epäonnistui ({exc}); käytetään varatiedostoa (igs14.atx).")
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
                ev_flag_str = ep_line[31:32].strip()
                if ev_flag_str.isdigit() and int(ev_flag_str) >= 2:
                    n_ev = int(ep_line[32:35].strip() or "0")
                    out_lines.append(ep_line)
                    for _ in range(n_ev):
                        if idx < n_lines:
                            out_lines.append(lines[idx])
                            idx += 1
                    continue
                epoch_buf = ep_line
                obs_arcs.clear()
                flag_bufs.clear()
            else:
                epoch_buf = _update_char_diff(epoch_buf, ep_line)
            ep_flag = int(epoch_buf[31:32].strip() or "0")
            n_sats = int(epoch_buf[32:35].strip() or "0")
            sat_str = epoch_buf[41:]
            sats = [sat_str[k : k + 3] for k in range(0, min(len(sat_str), n_sats * 3), 3)]

            if ep_flag >= 2:
                out_lines.append(epoch_buf[:35])
                for _ in range(n_sats):
                    if idx < n_lines:
                        out_lines.append(lines[idx])
                        idx += 1
                continue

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


def is_precise_orbit_file(path: pathlib.Path) -> bool:
    return path.suffix.lower() in (".sp3", ".eph", ".clk")


def is_orbex_file(path: pathlib.Path) -> bool:
    return path.suffix.lower() == ".obx"


def is_ionex_file(path: pathlib.Path) -> bool:
    low = path.name.lower()
    return path.suffix.lower() == ".inx" or bool(re.search(r"\.\d{2}i$", low))


def is_nav_file(path: pathlib.Path) -> bool:
    return (
        bool(re.search(r"(\.nav$|\.rx[nglfp]$|_[gercjm]n\.rnx$|\.\d{2}[nglp]$)", path.name.lower()))
        or is_precise_orbit_file(path)
        or is_ionex_file(path)
        or is_orbex_file(path)
    )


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


def _parse_rinex3_header_details(path: pathlib.Path) -> Dict[str, Any]:
    """Read raw RINEX 3.x header metadata, obs type lists, phase shifts, and GLONASS slots."""
    version = ""
    raw_lines: List[str] = []
    obs_types: Dict[str, List[str]] = {}
    phase_shifts: Dict[Tuple[str, str], List[str]] = {}
    glo_slots: Dict[str, int] = {}
    time_sys = "GPS"
    cur_obs_sys = ""
    cur_ps_key: Optional[Tuple[str, str]] = None
    in_header = True
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        while in_header:
            line = f.readline()
            if not line:
                break
            line = line.rstrip("\r\n")
            label = line[60:80].strip() if len(line) >= 60 else ""
            if label == "END OF HEADER":
                in_header = False
                break
            if label == "RINEX VERSION / TYPE":
                version = line[:9].strip()
                raw_lines.append(line)
            elif label == "SYS / # / OBS TYPES":
                if line[:1].strip():
                    cur_obs_sys = line[0]
                    obs_types.setdefault(cur_obs_sys, [])
                if cur_obs_sys:
                    obs_types[cur_obs_sys].extend(line[6:60].split())
            elif label == "SYS / PHASE SHIFT":
                if line[:1].strip():
                    key = (line[0], line[2:5].strip())
                    cur_ps_key = key
                    phase_shifts.setdefault(key, [line])
                elif cur_ps_key is not None:
                    phase_shifts[cur_ps_key].append(line)
            elif label == "GLONASS SLOT / FRQ #":
                for slot, frq in re.findall(r"(R\d{2})\s+(-?\d+)", line[:60]):
                    glo_slots.setdefault(slot, int(frq))
            elif label == "TIME OF FIRST OBS":
                ts = line[48:51].strip()
                if ts:
                    time_sys = ts
            elif label == "TIME OF LAST OBS":
                continue
            else:
                raw_lines.append(line)
    return {
        "version": version,
        "raw_lines": raw_lines,
        "obs_types": obs_types,
        "phase_shifts": phase_shifts,
        "glo_slots": glo_slots,
        "time_sys": time_sys,
    }


def _iter_rinex3_epochs(path: pathlib.Path, out_events: List[List[str]]):
    """Stream normal epochs from a RINEX 3.x obs file as (key_tuple, hdr_line, sat_lines)."""
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        while True:
            line = f.readline()
            if not line:
                return
            if line[60:80].strip() == "END OF HEADER":
                break
        while True:
            line = f.readline()
            if not line:
                return
            line = line.rstrip("\r\n")
            if not line.startswith(">"):
                continue
            try:
                flag = int(line[31:32].strip())
                n_sat = int(line[32:35].strip())
            except ValueError:
                parts = line[1:].split()
                if len(parts) < 2:
                    continue
                flag = int(parts[-2])
                n_sat = int(parts[-1])
            body = [f.readline().rstrip("\r\n") for _ in range(n_sat)]
            if flag in (0, 1):
                parts = line[1:].split()
                if len(parts) < 6:
                    continue
                key = (
                    int(parts[0]),
                    int(parts[1]),
                    int(parts[2]),
                    int(parts[3]),
                    int(parts[4]),
                    round(float(parts[5]), 6),
                )
                yield key, line, body
            else:
                out_events.append([line, *body])


def _remap_rinex3_sat_line(line: str, src_idx: List[Optional[int]]) -> str:
    """Align a RINEX 3.x satellite observation line to the merged observation type order."""
    sat_id = line[:3]
    payload = line[3:]
    n_avail = (len(payload) + 15) // 16
    chunks: List[str] = []
    for idx in src_idx:
        if idx is None or idx >= n_avail:
            chunks.append("                ")
        else:
            seg = payload[idx * 16 : (idx + 1) * 16]
            chunks.append(seg if len(seg) == 16 else seg.ljust(16))
    return (sat_id + "".join(chunks)).rstrip()


def merge_rinex_obs_files(
    obs_paths: List[pathlib.Path],
    out_path: pathlib.Path,
    log_cb: Optional[Callable[[str], None]] = None,
) -> pathlib.Path:
    """Merge multiple RINEX 3.x observation files of the same station in O(1) memory."""
    emit = log_cb or (lambda _m: None)
    uniq_paths = list(dict.fromkeys(pathlib.Path(p) for p in obs_paths))
    if len(uniq_paths) <= 1:
        return uniq_paths[0]

    def _sort_key(p: pathlib.Path) -> Tuple[str, str]:
        h = parse_rinex_header(p)
        return (str(h.get("first_obs") or "9999-99-99 99:99:99"), p.name)

    uniq_paths.sort(key=_sort_key)
    meta_list = [_parse_rinex3_header_details(p) for p in uniq_paths]
    if any(not m["version"].startswith("3.") for m in meta_list):
        emit(
            f"  [VAROITUS] Automaattinen RINEX-yhdistäminen tukee vain RINEX 3.x -muotoa; "
            f"käytetään tiedostoa {uniq_paths[0].name}."
        )
        return uniq_paths[0]

    base_hdr = parse_rinex_header(uniq_paths[0])
    dh0 = base_hdr.get("delta_hen", [0.0, 0.0, 0.0])
    for p in uniq_paths[1:]:
        hp = parse_rinex_header(p)
        dhp = hp.get("delta_hen", [0.0, 0.0, 0.0])
        if any(abs(a - b) > 0.001 for a, b in zip(dh0, dhp)):
            emit(
                f"  ⚠ [VAROITUS] ANTENNA: DELTA H/E/N eroaa tiedostojen {uniq_paths[0].name} ({dh0}) "
                f"ja {p.name} ({dhp}) välillä — käytetään ensimmäisen arvoa."
            )

    union_obs: Dict[str, List[str]] = {}
    union_ps: Dict[Tuple[str, str], List[str]] = {}
    union_glo: Dict[str, int] = {}
    for m in meta_list:
        for sys_ch, codes in m["obs_types"].items():
            dst = union_obs.setdefault(sys_ch, [])
            for code in codes:
                if code not in dst:
                    dst.append(code)
        for key, lines in m["phase_shifts"].items():
            union_ps.setdefault(key, lines)
        for slot, frq in m["glo_slots"].items():
            union_glo.setdefault(slot, frq)

    remap_tables: List[Dict[str, Optional[List[Optional[int]]]]] = []
    for m in meta_list:
        tbl: Dict[str, Optional[List[Optional[int]]]] = {}
        for sys_ch, src_codes in m["obs_types"].items():
            dst_codes = union_obs[sys_ch]
            if src_codes == dst_codes:
                tbl[sys_ch] = None
            else:
                pos_map = {c: i for i, c in enumerate(src_codes)}
                tbl[sys_ch] = [pos_map.get(c) for c in dst_codes]
        remap_tables.append(tbl)

    def _fmt_hdr(content: str, label: str) -> str:
        return f"{content:<60s}{label:<20s}\n"

    def _fmt_time_line(key: Tuple[int, int, int, int, int, float], tsys: str, label: str) -> str:
        y, mo, d, h, mi, sec = key
        return _fmt_hdr(f"{y:6d}{mo:6d}{d:6d}{h:6d}{mi:6d}{sec:13.7f}     {tsys:<3s}", label)

    time_sys = meta_list[0]["time_sys"] or "GPS"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    header_lines: List[str] = []
    for ln in meta_list[0]["raw_lines"]:
        header_lines.append(ln.ljust(80) + "\n" if len(ln) < 80 else ln + "\n")
    note = f"Merged {len(uniq_paths)} files by GNSS PPK Studio"
    header_lines.append(_fmt_hdr(note[:60], "COMMENT"))
    for sys_ch, codes in union_obs.items():
        for i in range(0, len(codes), 13):
            chunk = codes[i : i + 13]
            prefix = f"{sys_ch}  {len(codes):3d}" if i == 0 else "      "
            header_lines.append(_fmt_hdr(prefix + "".join(f" {c:<3s}" for c in chunk), "SYS / # / OBS TYPES"))
    if union_glo:
        items = list(union_glo.items())
        for i in range(0, len(items), 8):
            chunk = items[i : i + 8]
            prefix = f"{len(items):3d}" if i == 0 else "   "
            header_lines.append(
                _fmt_hdr(prefix + "".join(f" {sl} {fr:2d}" for sl, fr in chunk), "GLONASS SLOT / FRQ #")
            )
    for lines in union_ps.values():
        for ln in lines:
            header_lines.append(ln.ljust(80) + "\n" if len(ln) < 80 else ln + "\n")

    placeholder_first = _fmt_time_line((2000, 1, 1, 0, 0, 0.0), time_sys, "TIME OF FIRST OBS")
    placeholder_last = _fmt_time_line((2000, 1, 1, 0, 0, 0.0), time_sys, "TIME OF LAST OBS")

    events: List[List[str]] = [[] for _ in uniq_paths]
    iters = [_iter_rinex3_epochs(p, events[i]) for i, p in enumerate(uniq_paths)]
    cur: List[Optional[Tuple[Tuple[int, int, int, int, int, float], str, List[str]]]] = []
    for it in iters:
        cur.append(next(it, None))

    first_key: Optional[Tuple[int, int, int, int, int, float]] = None
    last_key: Optional[Tuple[int, int, int, int, int, float]] = None
    n_epochs = 0
    n_dups = 0
    first_off = 0
    last_off = 0

    try:
        with open(out_path, "w+b") as fout:
            for ln in header_lines:
                fout.write(ln.encode("ascii", errors="replace"))
            first_off = fout.tell()
            fout.write(placeholder_first.encode("ascii"))
            last_off = fout.tell()
            fout.write(placeholder_last.encode("ascii"))
            fout.write(_fmt_hdr("", "END OF HEADER").encode("ascii"))

            def _flush_events(idx: int) -> None:
                if events[idx]:
                    for ev in events[idx]:
                        for el in ev:
                            fout.write((el + "\n").encode("ascii", errors="replace"))
                    events[idx].clear()

            while True:
                best_key: Optional[Tuple[int, int, int, int, int, float]] = None
                for item in cur:
                    if item is not None and (best_key is None or item[0] < best_key):
                        best_key = item[0]
                if best_key is None:
                    break
                matches = [i for i, item in enumerate(cur) if item is not None and item[0] == best_key]
                best_idx = max(matches, key=lambda i: len(cur[i][2]))  # type: ignore[index]
                if len(matches) > 1:
                    n_dups += len(matches) - 1
                chosen_key, chosen_hdr, chosen_sats = cur[best_idx]  # type: ignore[misc]
                rmap = remap_tables[best_idx]

                fout.write((chosen_hdr + "\n").encode("ascii", errors="replace"))
                for sline in chosen_sats:
                    if not sline:
                        continue
                    idx_map = rmap.get(sline[0])
                    if idx_map is not None:
                        sline = _remap_rinex3_sat_line(sline, idx_map)
                    fout.write((sline + "\n").encode("ascii", errors="replace"))

                if first_key is None:
                    first_key = chosen_key
                last_key = chosen_key
                n_epochs += 1

                for i in matches:
                    _flush_events(i)
                    cur[i] = next(iters[i], None)

            if first_key is not None and last_key is not None:
                fout.seek(first_off)
                fout.write(_fmt_time_line(first_key, time_sys, "TIME OF FIRST OBS").encode("ascii"))
                fout.seek(last_off)
                fout.write(_fmt_time_line(last_key, time_sys, "TIME OF LAST OBS").encode("ascii"))
    except Exception:
        out_path.unlink(missing_ok=True)
        raise

    if n_epochs == 0:
        out_path.unlink(missing_ok=True)
        raise RuntimeError(f"RINEX-yhdistäminen epäonnistui: ei epookkeja ({', '.join(p.name for p in uniq_paths)}).")

    dup_txt = f", {n_dups} tuplaepookkia ohitettu" if n_dups else ""
    emit(
        f"  [Yhdistetty] {out_path.name}: {len(uniq_paths)} tiedostoa -> {n_epochs} epookkia"
        f"{dup_txt} ({first_key[0]:04d}-{first_key[1]:02d}-{first_key[2]:02d} "
        f"{first_key[3]:02d}:{first_key[4]:02d}:{int(first_key[5]):02d} -> "
        f"{last_key[0]:04d}-{last_key[1]:02d}-{last_key[2]:02d} "
        f"{last_key[3]:02d}:{last_key[4]:02d}:{int(last_key[5]):02d})"
    )
    return out_path


# ---------------------------------------------------------------------------
# RINEX & RTCM3 inspection
# ---------------------------------------------------------------------------
def parse_rinex_header(path: pathlib.Path) -> Dict[str, Any]:
    info: Dict[str, Any] = {
        "path": str(path),
        "marker_name": "",
        "agency": "",
        "frame_comments": [],
        "receiver": "",
        "antenna": "",
        "approx_xyz": None,
        "approx_llh": None,
        "delta_hen": [0.0, 0.0, 0.0],
        "first_obs": None,
        "last_obs": None,
        "rinex_type": "",
        "rinex_version": None,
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
                    try:
                        info["rinex_version"] = float(line[:9].strip())
                    except ValueError:
                        pass
                elif label == "MARKER NAME":
                    info["marker_name"] = line[:60].strip()
                elif label == "OBSERVER / AGENCY":
                    info["agency"] = line[:60].strip()
                elif label == "COMMENT":
                    cm = line[:60].strip()
                    cu = cm.upper()
                    if any(
                        k in cu
                        for k in (
                            "SWEREF",
                            "EUREF",
                            "ETRS",
                            "ETRF",
                            "ITRF",
                            "IGB14",
                            "IGB20",
                            "IGS14",
                            "IGS20",
                            "SWEPOS",
                            "FINPOS",
                            "CPOS",
                            "SATREF",
                            "KARTVERKET",
                            "TAPAS",
                            "NKG",
                        )
                    ):
                        info["frame_comments"].append(cm)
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
        if tr_hint.strip() and not pathlib.Path(str(path) + ".tag").is_file():
            cmd.extend(["-tr", *tr_hint.strip().split()])
        cmd.append(str(path))
        run_kw: Dict[str, Any] = {"capture_output": True, "text": True, "timeout": 60}
        if os.name == "nt":
            run_kw["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        subprocess.run(cmd, **run_kw)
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
            pop_kw: Dict[str, Any] = {"stdout": subprocess.DEVNULL, "stderr": subprocess.DEVNULL, "text": True}
            if os.name == "nt":
                pop_kw["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            proc = subprocess.Popen(cmd, **pop_kw)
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


def swepos_list_stations_sorted(
    host: str,
    user: str,
    passwd: str,
    year: int,
    doy: str,
    rover_xyz: Optional[List[float]] = None,
    log_cb: Optional[Callable[[str], None]] = None,
) -> List[Dict[str, Any]]:
    """List available SWEPOS stations for (year, doy), fetch missing coordinates via 2KB CRX header peek, and sort by distance."""
    ftp = ftplib.FTP(host, timeout=20)
    try:
        ftp.login(user, passwd)
        ftp.cwd(f"rinex3/{year}/{doy}")
        items = ftp.nlst()
    finally:
        try:
            ftp.quit()
        except Exception:
            pass

    station_files: Dict[str, str] = {}
    for fn in items:
        m = re.match(r"^([A-Z0-9]{4}\d{2}[A-Z]{3})_S_.*_MO\.crx\.gz$", fn)
        if m:
            station_files[m.group(1)] = fn

    cache: Dict[str, Dict[str, Any]] = {}
    try:
        if SWEPOS_CACHE_PATH.is_file():
            data = json.loads(SWEPOS_CACHE_PATH.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                cache = data
    except Exception:
        cache = {}

    missing = [st for st in sorted(station_files) if st not in cache or not cache[st].get("xyz")]
    if missing:
        if log_cb:
            log_cb(f"Haetaan {len(missing)} SWEPOS-aseman sijaintitiedot FTP:ltä (tallennetaan välimuistiin)...")

        def _fetch_batch(batch: List[str]) -> List[Tuple[str, str, Optional[List[float]]]]:
            out: List[Tuple[str, str, Optional[List[float]]]] = []
            f: Optional[ftplib.FTP] = None
            try:
                f = ftplib.FTP(host, timeout=15)
                f.login(user, passwd)
                f.cwd(f"rinex3/{year}/{doy}")
                f.voidcmd("TYPE I")
                for st in batch:
                    fn = station_files[st]
                    buf = bytearray()
                    try:
                        with f.transfercmd(f"RETR {fn}") as conn:
                            while len(buf) < 2048:
                                ch = conn.recv(2048)
                                if not ch:
                                    break
                                buf.extend(ch)
                    finally:
                        try:
                            f.voidresp()
                        except Exception:
                            pass
                    try:
                        decomp = gzip.zlib.decompressobj(16 + gzip.zlib.MAX_WBITS)
                        txt = decomp.decompress(bytes(buf)).decode("utf-8", errors="replace")
                    except Exception:
                        txt = ""
                    xyz: Optional[List[float]] = None
                    mk = st
                    for ln in txt.splitlines():
                        if "APPROX POSITION XYZ" in ln:
                            parts = ln[:60].split()
                            if len(parts) >= 3:
                                xyz = [float(parts[0]), float(parts[1]), float(parts[2])]
                        elif "MARKER NAME" in ln:
                            mk = ln[:60].strip() or mk
                    out.append((st, mk, xyz))
            except Exception:
                pass
            finally:
                if f is not None:
                    try:
                        f.quit()
                    except Exception:
                        pass
            return out

        n_thr = min(8, max(1, len(missing)))
        batches = [missing[i::n_thr] for i in range(n_thr)]
        with concurrent.futures.ThreadPoolExecutor(max_workers=n_thr) as ex:
            for sub in ex.map(_fetch_batch, batches):
                for st, mk, xyz in sub:
                    if xyz:
                        cache[st] = {"marker": mk, "xyz": xyz}
        try:
            WORK_DIR.mkdir(parents=True, exist_ok=True)
            SWEPOS_CACHE_PATH.write_text(json.dumps(cache, indent=2), encoding="utf-8")
        except Exception:
            pass

    has_rov = bool(rover_xyz and any(abs(v) > 1.0 for v in rover_xyz))
    results: List[Dict[str, Any]] = []
    for st in sorted(station_files):
        info = cache.get(st) or {}
        xyz = info.get("xyz")
        mk = info.get("marker") or st
        dist_km: Optional[float] = None
        if has_rov and xyz and any(abs(v) > 1.0 for v in xyz):
            assert rover_xyz is not None
            dist_km = math.sqrt(sum((rover_xyz[i] - xyz[i]) ** 2 for i in range(3))) / 1000.0
        results.append({"station": st, "marker": mk, "xyz": xyz, "dist_km": dist_km})

    if has_rov:
        results.sort(key=lambda r: (r["dist_km"] is None, r["dist_km"] if r["dist_km"] is not None else 1e9, r["station"]))
    return results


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


def swepos_download_many(
    host: str,
    user: str,
    passwd: str,
    year: int,
    doy: str,
    stations: List[str],
    base_dest: Optional[pathlib.Path] = None,
    log_cb: Optional[Callable[[str], None]] = None,
) -> List[str]:
    """Download multiple SWEPOS stations for (year, doy) in parallel, reusing local cache."""
    root = base_dest or (WORK_DIR / "swepos")
    results: Dict[str, str] = {}
    to_fetch: List[Tuple[str, pathlib.Path]] = []

    for st in stations:
        st_clean = st.strip()
        if not st_clean:
            continue
        dest_dir = root / f"{year}_{doy}_{st_clean}"
        if dest_dir.is_dir():
            has_obs = any(dest_dir.glob(f"{st_clean}*_MO.rnx")) or any(
                p.suffix.lower() in (".rnx", ".obs", ".rxo") and not is_nav_file(p)
                for p in dest_dir.iterdir()
            )
            has_nav = any(p.is_file() and is_nav_file(p) and not p.name.endswith(".gz") for p in dest_dir.iterdir())
            if has_obs and has_nav:
                results[st_clean] = str(dest_dir)
                if log_cb:
                    log_cb(f"Välimuistista: {st_clean} ({dest_dir.name})")
                continue
        to_fetch.append((st_clean, dest_dir))

    if to_fetch:
        if log_cb:
            log_cb(f"Ladataan {len(to_fetch)} SWEPOS-asemaa ({year}/{doy})...")

        def _one(item: Tuple[str, pathlib.Path]) -> Tuple[str, str]:
            st_code, ddir = item
            swepos_download_day(host, user, passwd, year, doy, st_code, ddir)
            return st_code, str(ddir)

        with concurrent.futures.ThreadPoolExecutor(max_workers=min(4, len(to_fetch))) as ex:
            futs = [ex.submit(_one, item) for item in to_fetch]
            for fut in concurrent.futures.as_completed(futs):
                st_code, ddir_str = fut.result()
                results[st_code] = ddir_str
                if log_cb:
                    log_cb(f"Ladattu: {st_code} -> {ddir_str}")

    return [results[st.strip()] for st in stations if st.strip() in results]


# ---------------------------------------------------------------------------
# BKG (EUREF / IGS) anonymous HTTPS helpers
# ---------------------------------------------------------------------------
def _bkg_parse_country_filter(country_filter: str) -> set[str]:
    tokens = [t.strip().upper() for t in re.split(r"[,;\s]+", country_filter or "") if t.strip()]
    return {t[:3] for t in tokens if len(t) >= 3 and t not in ("ALL", "KAIKKI", "*")}


def _bkg_list_dir_files(
    network: str,
    year: int,
    doy: str,
    log_cb: Optional[Callable[[str], None]] = None,
) -> Tuple[str, List[str]]:
    net_u = (network or "EUREF").strip().upper()
    if net_u not in ("EUREF", "IGS", "MGEX"):
        net_u = "EUREF"
    doy_s = f"{int(doy):03d}" if str(doy).strip().isdigit() else str(doy).strip()
    candidates = [f"{BKG_BASE_URL}/{net_u}/obs/{year}/{doy_s}/"]
    if net_u == "EUREF":
        candidates.append(f"{BEV_BASE_URL}/obs/{year}/{doy_s}/")
    last_err: Optional[Exception] = None
    for idx, url in enumerate(candidates):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "PPK_STUDIO/1.0"})
            tout = 10 if idx < len(candidates) - 1 else 25
            with urllib.request.urlopen(req, timeout=tout) as resp:
                html = resp.read().decode("utf-8", errors="ignore")
            files = sorted(set(re.findall(r'href="([^"]+\.(?:rnx|crx)\.gz)"', html)))
            if idx > 0 and log_cb:
                log_cb(f"BKG ei vastannut — käytetään virallista BEV-varapeiliä (gnss.bev.gv.at, {len(files)} tiedostoa).")
            return url, files
        except Exception as exc:
            last_err = exc
            if idx < len(candidates) - 1 and log_cb:
                log_cb(f"BKG-yhteys epäonnistui ({exc}), kokeillaan BEV-varapeiliä...")
            continue
    assert last_err is not None
    raise last_err


def _bkg_peek_header_xyz(url: str) -> Tuple[str, Optional[List[float]]]:
    req = urllib.request.Request(
        url,
        headers={"User-Agent": "PPK_STUDIO/1.0", "Range": "bytes=0-16383"},
    )
    with urllib.request.urlopen(req, timeout=15) as resp:
        raw = resp.read()
    dec = zlib.decompressobj(16 + zlib.MAX_WBITS)
    txt = dec.decompress(raw).decode("utf-8", errors="ignore")
    marker = ""
    xyz: Optional[List[float]] = None
    for ln in txt.splitlines():
        lbl = ln[60:80]
        if "MARKER NAME" in lbl:
            marker = ln[:60].strip()
        elif "APPROX POSITION XYZ" in lbl:
            parts = ln[:60].split()
            if len(parts) >= 3:
                try:
                    xyz = [float(parts[0]), float(parts[1]), float(parts[2])]
                except ValueError:
                    xyz = None
        elif "END OF HEADER" in lbl:
            break
    return marker, xyz


def bkg_list_stations_sorted(
    network: str,
    year: int,
    doy: str,
    rover_xyz: Optional[List[float]] = None,
    country_filter: str = "",
    log_cb: Optional[Callable[[str], None]] = None,
) -> List[Dict[str, Any]]:
    """List BKG EUREF/IGS stations for (year, doy), peek missing XYZ via HTTP Range, and sort by distance."""
    doy_s = f"{int(doy):03d}" if str(doy).strip().isdigit() else str(doy).strip()
    base_url, files = _bkg_list_dir_files(network, year, doy_s, log_cb=log_cb)
    allow_cc = _bkg_parse_country_filter(country_filter)

    by_station: Dict[str, Dict[str, Any]] = {}
    for fname in files:
        m = re.match(r"^([A-Z0-9]{9})_[RS]_\d{11}_01D_(?:30S_MO\.(?:crx|rnx)\.gz|(MN|GN|EN|RN|CN)\.rnx\.gz)$", fname)
        if not m:
            continue
        st_code = m.group(1)
        cc = st_code[6:9]
        if allow_cc and cc not in allow_cc:
            continue
        entry = by_station.setdefault(
            st_code,
            {"station": st_code, "country": cc, "obs_file": "", "nav_files": [], "base_url": base_url, "network": network.upper()},
        )
        if "_MO." in fname:
            if not entry["obs_file"] or (entry["obs_file"].endswith(".crx.gz") and fname.endswith(".rnx.gz")):
                entry["obs_file"] = fname
        else:
            entry["nav_files"].append(fname)

    entries = {k: v for k, v in by_station.items() if v["obs_file"]}
    if not entries:
        return []

    cache: Dict[str, Any] = {}
    try:
        if BKG_CACHE_PATH.is_file():
            loaded = json.loads(BKG_CACHE_PATH.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                cache = loaded
    except Exception:
        cache = {}

    missing = [st for st in sorted(entries.keys()) if not (cache.get(st) or {}).get("xyz")]
    if missing:
        if log_cb:
            log_cb(f"Haetaan {len(missing)} BKG-aseman sijaintia (16 KB header-kurkistus)...")

        def _peek_one(st_code: str) -> Tuple[str, str, Optional[List[float]]]:
            try:
                mk, xyz = _bkg_peek_header_xyz(base_url + entries[st_code]["obs_file"])
                return st_code, mk or st_code[:4], xyz
            except Exception:
                return st_code, st_code[:4], None

        updated = False
        with concurrent.futures.ThreadPoolExecutor(max_workers=min(8, len(missing))) as ex:
            for st_code, mk, xyz in ex.map(_peek_one, missing):
                if xyz and any(abs(v) > 1.0 for v in xyz):
                    cache[st_code] = {"marker": mk, "xyz": xyz}
                    updated = True
        if updated:
            try:
                WORK_DIR.mkdir(parents=True, exist_ok=True)
                BKG_CACHE_PATH.write_text(json.dumps(cache, indent=2), encoding="utf-8")
            except Exception:
                pass

    has_rov = bool(rover_xyz and any(abs(v) > 1.0 for v in rover_xyz))
    results: List[Dict[str, Any]] = []
    for st_code, ent in entries.items():
        info = cache.get(st_code) or {}
        xyz = info.get("xyz")
        mk = info.get("marker") or st_code[:4]
        dist_km: Optional[float] = None
        if has_rov and xyz and any(abs(v) > 1.0 for v in xyz):
            assert rover_xyz is not None
            dist_km = math.sqrt(sum((rover_xyz[i] - xyz[i]) ** 2 for i in range(3))) / 1000.0
        results.append(
            {
                "station": st_code,
                "marker": mk,
                "country": ent["country"],
                "network": ent["network"],
                "obs_file": ent["obs_file"],
                "nav_files": sorted(ent["nav_files"]),
                "base_url": ent["base_url"],
                "xyz": xyz,
                "dist_km": dist_km,
            }
        )

    if has_rov:
        results.sort(key=lambda r: (r["dist_km"] is None, r["dist_km"] if r["dist_km"] is not None else 1e9, r["station"]))
    else:
        results.sort(key=lambda r: (r["country"], r["station"]))
    return results


def bkg_download_day(entry: Dict[str, Any], dest_dir: pathlib.Path) -> Dict[str, Any]:
    dest_dir.mkdir(parents=True, exist_ok=True)
    base_url = str(entry["base_url"])
    obs_fname = str(entry["obs_file"])
    nav_fnames = list(entry.get("nav_files") or [])
    mn_navs = [f for f in nav_fnames if "_MN." in f]
    chosen_navs = mn_navs[:1] if mn_navs else nav_fnames
    to_get = [obs_fname, *chosen_navs]

    downloaded: List[str] = []
    obs_files: List[str] = []
    nav_files: List[str] = []
    for fname in to_get:
        local_gz = dest_dir / fname
        tmp_gz = dest_dir / f".{fname}.tmp"
        urls = [base_url + fname]
        if str(entry.get("network") or "").upper() == "EUREF" and BEV_BASE_URL not in base_url:
            m_yd = re.search(r"/obs/(\d{4})/(\d{3})/?$", base_url)
            if m_yd:
                urls.append(f"{BEV_BASE_URL}/obs/{m_yd.group(1)}/{m_yd.group(2)}/{fname}")
        ok = False
        for idx, url in enumerate(urls):
            tout = 25 if idx < len(urls) - 1 else 60
            if _try_http_download(url, tmp_gz, timeout=tout):
                ok = True
                break
            tmp_gz.unlink(missing_ok=True)
        if not ok:
            tmp_gz.unlink(missing_ok=True)
            if fname == obs_fname:
                raise FileNotFoundError(f"BKG/BEV-lataus epäonnistui: {urls[0]}")
            continue
        os.replace(str(tmp_gz), str(local_gz))
        downloaded.append(str(local_gz))
        prepared = prepare_rinex_file(local_gz, dest_dir)
        for p in prepared:
            if fname == obs_fname:
                obs_files.append(str(p))
            else:
                nav_files.append(str(p))
    if not obs_files:
        raise FileNotFoundError(f"Aseman {entry.get('station')} havaintotiedoston purku epäonnistui.")
    return {
        "downloaded": downloaded,
        "obs_files": obs_files,
        "nav_files": nav_files,
        "header": parse_rinex_header(pathlib.Path(obs_files[0])),
    }


def bkg_download_many(
    year: int,
    doy: str,
    entries: List[Dict[str, Any]],
    base_dest: Optional[pathlib.Path] = None,
    log_cb: Optional[Callable[[str], None]] = None,
) -> List[str]:
    """Download multiple BKG EUREF/IGS stations for (year, doy) in parallel, reusing local cache."""
    doy_s = f"{int(doy):03d}" if str(doy).strip().isdigit() else str(doy).strip()
    root = base_dest or (WORK_DIR / "bkg")
    results: Dict[str, str] = {}
    to_fetch: List[Tuple[Dict[str, Any], pathlib.Path]] = []

    for ent in entries:
        st_code = str(ent.get("station") or "").strip()
        if not st_code:
            continue
        dest_dir = root / f"{year}_{doy_s}_{st_code}"
        if dest_dir.is_dir():
            has_obs = any(dest_dir.glob(f"{st_code}*_MO.rnx")) or any(
                p.suffix.lower() in (".rnx", ".obs", ".rxo") and not is_nav_file(p)
                for p in dest_dir.iterdir()
            )
            has_nav = any(p.is_file() and is_nav_file(p) and not p.name.endswith(".gz") for p in dest_dir.iterdir())
            if has_obs and has_nav:
                results[st_code] = str(dest_dir)
                if log_cb:
                    log_cb(f"Välimuistista: {st_code} ({dest_dir.name})")
                continue
        to_fetch.append((ent, dest_dir))

    if to_fetch:
        if log_cb:
            log_cb(f"Ladataan {len(to_fetch)} BKG-asemaa ({year}/{doy_s})...")

        def _one(item: Tuple[Dict[str, Any], pathlib.Path]) -> Tuple[str, str]:
            ent, ddir = item
            bkg_download_day(ent, ddir)
            return str(ent["station"]), str(ddir)

        with concurrent.futures.ThreadPoolExecutor(max_workers=min(4, len(to_fetch))) as ex:
            futs = [ex.submit(_one, item) for item in to_fetch]
            for fut in concurrent.futures.as_completed(futs):
                st_code, ddir_str = fut.result()
                results[st_code] = ddir_str
                if log_cb:
                    log_cb(f"Ladattu: {st_code} -> {ddir_str}")
    return [results[str(e["station"]).strip()] for e in entries if str(e.get("station") or "").strip() in results]


_BKG_SNX_LOCK = threading.Lock()


def _gps_week_from_date(year: int, doy: int) -> int:
    d_obj = dt.date(year, 1, 1) + dt.timedelta(days=doy - 1)
    gps_epoch = dt.date(1980, 1, 6)
    return (d_obj - gps_epoch).days // 7


def bkg_fetch_epn_snx_coords(
    year: int,
    doy: int,
    log_cb: Optional[Callable[[str], None]] = None,
) -> Dict[str, Tuple[float, float, float]]:
    """Download and cache official daily EPN combined SINEX (ITRF2020 @ obs day) coordinates from BKG."""
    doy_s = f"{int(doy):03d}"
    cache_dir = WORK_DIR / "products" / "bkg_snx"
    cache_dir.mkdir(parents=True, exist_ok=True)
    cache_json = cache_dir / f"{year}_{doy_s}_epn_coords.json"

    with _BKG_SNX_LOCK:
        if cache_json.is_file():
            try:
                raw_c = json.loads(cache_json.read_text(encoding="utf-8"))
                if isinstance(raw_c, dict) and raw_c:
                    return {k: (float(v[0]), float(v[1]), float(v[2])) for k, v in raw_c.items()}
            except Exception:
                pass

        gps_wk = _gps_week_from_date(year, int(doy))
        yd = f"{year}{doy_s}"
        candidates = [
            f"{BKG_BASE_URL}/EUREF/products/{gps_wk}/EUR0OPSFIN_{yd}0000_01D_01D_SOL.SNX.gz",
            f"{BKG_BASE_URL}/EUREF/products/{gps_wk}/EUR0OPSRAP_{yd}0000_01D_01D_SOL.SNX.gz",
            f"{BEV_BASE_URL}/products/{gps_wk}/EUR0OPSFIN_{yd}0000_01D_01D_SOL.SNX.gz",
            f"{BEV_BASE_URL}/products/{gps_wk}/EUR0OPSRAP_{yd}0000_01D_01D_SOL.SNX.gz",
        ]
        snx_bytes: Optional[bytes] = None
        used_name = ""
        for url in candidates:
            try:
                req = urllib.request.Request(url, headers={"User-Agent": "PPK_STUDIO/1.0"})
                tout = 12 if BKG_BASE_URL in url else 30
                with urllib.request.urlopen(req, timeout=tout) as resp:
                    snx_bytes = resp.read()
                src_tag = "BEV" if BEV_BASE_URL in url else "BKG"
                used_name = f"{url.rsplit('/', 1)[-1]} ({src_tag})"
                break
            except Exception:
                continue

        if not snx_bytes:
            return {}

        if log_cb:
            log_cb(f"[Kehys] Ladattu virallinen EPN-koordinaattitiedosto: {used_name} ({len(snx_bytes)/1024:.0f} KB)")

        txt = gzip.decompress(snx_bytes).decode("utf-8", errors="ignore")
        in_est = False
        parsed: Dict[str, Dict[str, float]] = {}
        for ln in txt.splitlines():
            if ln.startswith("+SOLUTION/ESTIMATE"):
                in_est = True
                continue
            if ln.startswith("-SOLUTION/ESTIMATE"):
                break
            if not in_est or ln.startswith("*"):
                continue
            parts = ln.split()
            if len(parts) >= 9 and parts[1] in ("STAX", "STAY", "STAZ"):
                st4 = parts[2].upper()
                try:
                    parsed.setdefault(st4, {})[parts[1]] = float(parts[8])
                except ValueError:
                    continue

        coords: Dict[str, List[float]] = {
            st: [d["STAX"], d["STAY"], d["STAZ"]]
            for st, d in parsed.items()
            if "STAX" in d and "STAY" in d and "STAZ" in d
        }
        if coords:
            try:
                tmp_json = cache_dir / f".{year}_{doy_s}_epn_coords.tmp"
                tmp_json.write_text(json.dumps(coords), encoding="utf-8")
                os.replace(str(tmp_json), str(cache_json))
            except Exception:
                pass
        return {k: (v[0], v[1], v[2]) for k, v in coords.items()}


def _detect_nordic_frame_from_xyz(xyz: Optional[List[float]]) -> Optional[str]:
    """Best-effort Nordic national frame guess from approximate ECEF XYZ (used only when no base station supplies one)."""
    if not xyz or not any(abs(v) > 1.0 for v in xyz):
        return None
    lat, lon, _ = ecef_to_llh(*xyz)
    if (
        (60.0 <= lat < 65.5 and 21.5 <= lon <= 31.6)
        or (65.5 <= lat <= 68.5 and 24.2 <= lon <= 30.2)
        or (68.5 < lat <= 69.95 and 26.2 <= lon <= 29.2)
        or (59.7 <= lat < 60.5 and 19.2 <= lon <= 26.5)
    ):
        return "EUREF-FIN"
    if 55.3 <= lat <= 69.1 and 11.1 <= lon <= 24.15:
        if lat < 58.9 and lon < 11.5:
            return None
        return "SWEREF99"
    if 57.9 <= lat <= 71.2 and 4.5 <= lon <= 31.2:
        if lat <= 72.0:
            return "EUREF89"
    if 54.5 <= lat <= 57.8 and 8.0 <= lon <= 15.2:
        return "ETRS89-DNK"
    return None


_NGL_IGS20_LOCK = threading.Lock()


def ngl_fetch_igs20_coord(
    st4: str,
    obs_epoch: float,
    log_cb: Optional[Callable[[str], None]] = None,
) -> Optional[Tuple[float, float, float]]:
    """Fetch recent IGS20 (ITRF2020) daily time-series tail from Nevada Geodetic Lab and linearly fit to obs_epoch."""
    st4_u = (st4 or "").strip().upper()[:4]
    if len(st4_u) != 4:
        return None
    cache_dir = WORK_DIR / "products" / "ngl_igs20"
    cache_dir.mkdir(parents=True, exist_ok=True)
    cache_json = cache_dir / f"{st4_u}.json"

    rows: List[List[float]] = []
    with _NGL_IGS20_LOCK:
        if cache_json.is_file():
            try:
                cached = json.loads(cache_json.read_text(encoding="utf-8"))
                if isinstance(cached, list) and len(cached) >= 10:
                    t_max_c = max(float(r[0]) for r in cached)
                    if abs(obs_epoch - t_max_c) <= 2.0:
                        rows = cached
            except Exception:
                rows = []

        if not rows:
            url = f"https://geodesy.unr.edu/gps_timeseries/IGS20/txyz/{st4_u}.txyz2"
            req = urllib.request.Request(
                url,
                headers={"User-Agent": "PPK_STUDIO/1.0", "Range": "bytes=-65536"},
            )
            with urllib.request.urlopen(req, timeout=20) as resp:
                body = resp.read().decode("utf-8", errors="ignore")
            parsed: List[List[float]] = []
            for ln in body.splitlines():
                ps = ln.split()
                if len(ps) >= 6 and ps[0].upper() == st4_u:
                    try:
                        parsed.append([float(ps[2]), float(ps[3]), float(ps[4]), float(ps[5])])
                    except ValueError:
                        continue
            if len(parsed) < 10:
                return None
            rows = parsed
            try:
                tmp_json = cache_dir / f".{st4_u}.tmp"
                tmp_json.write_text(json.dumps(rows), encoding="utf-8")
                os.replace(str(tmp_json), str(cache_json))
            except Exception:
                pass

    t_last = max(r[0] for r in rows)
    # Reject dead/stale stations whose time series ends more than 2 years away from obs_epoch
    if abs(obs_epoch - t_last) > 2.0:
        if log_cb:
            log_cb(f"⚠ [Kehys] NGL IGS20 ({st4_u}) päättyy {t_last:.2f} (> 2 v päässä {obs_epoch:.2f}) — ohitetaan.")
        return None

    recent = [r for r in rows if t_last - 1.5 <= r[0] <= t_last]
    if len(recent) < 10:
        recent = rows[-min(len(rows), 200):]

    def _fit_axis(idx: int) -> float:
        vals = sorted(r[idx] for r in recent)
        med = vals[len(vals) // 2]
        inliers = [r for r in recent if abs(r[idx] - med) <= 0.05]
        use = inliers if len(inliers) >= 10 else recent
        n = len(use)
        tm = sum(r[0] for r in use) / n
        ym = sum(r[idx] for r in use) / n
        den = sum((r[0] - tm) ** 2 for r in use)
        if den < 1e-6:
            return ym
        slope = sum((r[0] - tm) * (r[idx] - ym) for r in use) / den
        return ym + slope * (obs_epoch - tm)

    return (_fit_axis(1), _fit_axis(2), _fit_axis(3))


def _unpack_product_file(local_path: pathlib.Path, dest_dir: pathlib.Path) -> pathlib.Path:
    """Decompress .gz product files (.SP3.gz / .INX.gz) and return the plain file path."""
    if local_path.suffix.lower() == ".gz":
        out_path = dest_dir / local_path.name[:-3]
        with gzip.open(local_path, "rb") as fin, open(out_path, "wb") as fout:
            shutil.copyfileobj(fin, fout)
        return out_path
    return local_path


def _try_http_download(url: str, dest: pathlib.Path, timeout: int = 20) -> bool:
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "GNSS-PPK-Studio/1.0"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            if resp.status != 200:
                return False
            data = resp.read()
            if not data:
                return False
            dest.write_bytes(data)
            return True
    except Exception:
        return False


def _try_ftp_download(
    host: str, remote_dir: str, candidates: List[str], dest_dir: pathlib.Path, timeout: int = 20
) -> Optional[pathlib.Path]:
    ftp: Optional[ftplib.FTP] = None
    try:
        ftp = ftplib.FTP(host, timeout=timeout)
        ftp.login()
        ftp.cwd(remote_dir)
        avail = set(ftp.nlst())
        for fname in candidates:
            if fname in avail:
                local_p = dest_dir / fname
                with open(local_p, "wb") as f:
                    ftp.retrbinary(f"RETR {fname}", f.write)
                return local_p
    except Exception:
        return None
    finally:
        if ftp is not None:
            try:
                ftp.quit()
            except Exception:
                pass
    return None


def download_precise_products(
    target_date: dt.date,
    mode: str,
    log_cb: Optional[Callable[[str], None]] = None,
    need_bds: bool = False,
) -> Dict[str, List[str]]:
    """
    Download and cache SP3 precise orbits, IONEX GIM maps, and ORBEX attitudes for target_date.
    mode: 'Rapid' or 'Final'. When need_bds=True, prefers MGEX products carrying BeiDou (C).
    """
    is_final = mode.strip().lower().startswith("final")
    tag = "final" if is_final else "rapid"
    tag_lbl = f"{tag.upper()} MGEX" if need_bds else tag.upper()
    yyyyddd = f"{target_date.year}{target_date.timetuple().tm_yday:03d}"
    gps_week = (target_date - dt.date(1980, 1, 6)).days // 7
    dir_name = f"{yyyyddd}_{tag}_mgex" if need_bds else f"{yyyyddd}_{tag}"
    dest_dir = WORK_DIR / "products" / dir_name
    dest_dir.mkdir(parents=True, exist_ok=True)

    cached_sp3 = sorted(
        p for p in dest_dir.iterdir()
        if p.is_file()
        and is_precise_orbit_file(p)
        and p.stat().st_size > 1000
        and (not need_bds or "C" in _detect_sp3_constellations(p))
    )
    cached_inx = sorted(p for p in dest_dir.iterdir() if p.is_file() and is_ionex_file(p) and p.stat().st_size > 1000)
    cached_obx_all = sorted(p for p in dest_dir.iterdir() if p.is_file() and is_orbex_file(p) and p.stat().st_size > 1000)
    cached_obx = (
        [p for p in cached_obx_all if p.name[:10] == cached_sp3[0].name[:10]]
        if (need_bds and cached_sp3)
        else cached_obx_all
    )
    if cached_sp3 and cached_inx and cached_obx:
        if log_cb:
            log_cb(
                f"[Tuotteet] Käytetään välimuistia ({tag_lbl}): "
                f"{cached_sp3[0].name}, {cached_inx[0].name}, {cached_obx[0].name}"
            )
        return {
            "sp3_files": [str(p) for p in cached_sp3],
            "inx_files": [str(p) for p in cached_inx],
            "obx_files": [str(p) for p in cached_obx],
        }

    if log_cb:
        log_cb(f"[Tuotteet] Ladataan {tag_lbl} .sp3 + IONEX + ORBEX päivälle {target_date.isoformat()} (DOY {yyyyddd}, W{gps_week})...")

    sp3_out: Optional[pathlib.Path] = cached_sp3[0] if cached_sp3 else None
    inx_out: Optional[pathlib.Path] = cached_inx[0] if cached_inx else None
    obx_out: Optional[pathlib.Path] = cached_obx[0] if cached_obx else None

    if not sp3_out:
        if need_bds:
            mgex_sp3_cands = (
                [
                    f"COD0MGXFIN_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                    f"WUM0MGXFIN_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                    f"HUS0MGXFIN_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                    f"GRG0MGXFIN_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                    f"GFZ0MGXFIN_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                ]
                if is_final
                else [
                    # SHA0MGXRAP has full GPS(32)+GAL(30)+BDS(30)+GLO(22) in IGS20 frame.
                    f"SHA0MGXRAP_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                    f"HUS0MGXRAP_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                    f"WUM0MGXRAP_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                    f"GFZ0MGXRAP_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                ]
            )
            got_mgx = _try_ftp_download("igs.ign.fr", f"/pub/igs/products/{gps_week}", mgex_sp3_cands, dest_dir)
            if not got_mgx and is_final:
                for fname in mgex_sp3_cands:
                    cand_p = dest_dir / fname
                    if _try_http_download(f"https://igs.bkg.bund.de/root_ftp/IGS/products/{gps_week}/{fname}", cand_p):
                        got_mgx = cand_p
                        break
            if got_mgx:
                sp3_out = _unpack_product_file(got_mgx, dest_dir)
        elif is_final:
            sp3_ftp_cands = [
                f"COD0MGXFIN_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                f"COD0OPSFIN_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                f"IGS0OPSFIN_{yyyyddd}0000_01D_15M_ORB.SP3.gz",
            ]
            got = _try_ftp_download("igs.ign.fr", f"/pub/igs/products/{gps_week}", sp3_ftp_cands, dest_dir)
            if not got:
                for fname in sp3_ftp_cands:
                    cand_p = dest_dir / fname
                    if _try_http_download(f"https://igs.bkg.bund.de/root_ftp/IGS/products/{gps_week}/{fname}", cand_p):
                        got = cand_p
                        break
            if got:
                sp3_out = _unpack_product_file(got, dest_dir)
        else:
            rapid_http = [
                (f"COD0OPSRAP_{yyyyddd}0000_01D_05M_ORB.SP3", f"https://www.aiub.unibe.ch/download/CODE/COD0OPSRAP_{yyyyddd}0000_01D_05M_ORB.SP3"),
                (f"COD0OPSRAP_{yyyyddd}0000_01D_05M_ORB.SP3.gz", f"https://www.aiub.unibe.ch/download/CODE/COD0OPSRAP_{yyyyddd}0000_01D_05M_ORB.SP3.gz"),
                (f"IGS0OPSRAP_{yyyyddd}0000_01D_15M_ORB.SP3.gz", f"https://igs.bkg.bund.de/root_ftp/IGS/products/{gps_week}/IGS0OPSRAP_{yyyyddd}0000_01D_15M_ORB.SP3.gz"),
            ]
            got: Optional[pathlib.Path] = None
            for fname, url in rapid_http:
                cand_p = dest_dir / fname
                if _try_http_download(url, cand_p):
                    got = cand_p
                    break
            if not got:
                got = _try_ftp_download(
                    "igs.ign.fr",
                    f"/pub/igs/products/{gps_week}",
                    [
                        f"COD0OPSRAP_{yyyyddd}0000_01D_05M_ORB.SP3.gz",
                        f"IGS0OPSRAP_{yyyyddd}0000_01D_15M_ORB.SP3.gz",
                    ],
                    dest_dir,
                )
            if got:
                sp3_out = _unpack_product_file(got, dest_dir)

    if not inx_out:
        if is_final:
            inx_cands = [
                f"COD0OPSFIN_{yyyyddd}0000_01D_01H_GIM.INX.gz",
                f"IGS0OPSFIN_{yyyyddd}0000_01D_02H_GIM.INX.gz",
            ]
            got_inx: Optional[pathlib.Path] = None
            for fname in inx_cands:
                cand_p = dest_dir / fname
                if _try_http_download(f"https://www.aiub.unibe.ch/download/CODE/{target_date.year}/{fname}", cand_p):
                    got_inx = cand_p
                    break
            if not got_inx:
                got_inx = _try_ftp_download("igs.ign.fr", f"/pub/igs/products/{gps_week}", inx_cands, dest_dir)
            if got_inx:
                inx_out = _unpack_product_file(got_inx, dest_dir)
        else:
            inx_http = [
                (f"COD0OPSRAP_{yyyyddd}0000_01D_01H_GIM.INX.gz", f"https://www.aiub.unibe.ch/download/CODE/COD0OPSRAP_{yyyyddd}0000_01D_01H_GIM.INX.gz"),
                (f"COD0OPSFIN_{yyyyddd}0000_01D_01H_GIM.INX.gz", f"https://www.aiub.unibe.ch/download/CODE/{target_date.year}/COD0OPSFIN_{yyyyddd}0000_01D_01H_GIM.INX.gz"),
                (f"COD0OPSRAP_{yyyyddd}0000_01D_01H_GIM.INX.gz", f"https://www.aiub.unibe.ch/download/CODE/{target_date.year}/COD0OPSRAP_{yyyyddd}0000_01D_01H_GIM.INX.gz"),
                (f"COD0OPSP1D_{yyyyddd}0000_01D_01H_GIM.INX.gz", f"https://www.aiub.unibe.ch/download/CODE/COD0OPSP1D_{yyyyddd}0000_01D_01H_GIM.INX.gz"),
            ]
            got_inx = None
            for fname, url in inx_http:
                cand_p = dest_dir / fname
                if _try_http_download(url, cand_p):
                    got_inx = cand_p
                    break
            if not got_inx:
                got_inx = _try_ftp_download(
                    "igs.ign.fr",
                    f"/pub/igs/products/{gps_week}",
                    [
                        f"COD0OPSRAP_{yyyyddd}0000_01D_01H_GIM.INX.gz",
                        f"IGS0OPSRAP_{yyyyddd}0000_01D_02H_GIM.INX.gz",
                    ],
                    dest_dir,
                )
            if got_inx:
                inx_out = _unpack_product_file(got_inx, dest_dir)

    # Optional ORBEX satellite attitude file matching the SP3 agency in MGEX mode,
    # or CODE ORBEX otherwise (Rapid is uncompressed .OBX; Final is .OBX.gz).
    if not obx_out:
        got_obx: Optional[pathlib.Path] = None
        if need_bds and sp3_out:
            pfx = sp3_out.name[:10]
            mgx_obx_cands = [
                f"{pfx}_{yyyyddd}0000_01D_05M_ATT.OBX.gz",
                f"{pfx}_{yyyyddd}0000_01D_30S_ATT.OBX.gz",
            ]
            got_obx = _try_ftp_download("igs.ign.fr", f"/pub/igs/products/{gps_week}", mgx_obx_cands, dest_dir, timeout=30)
        else:
            obx_cands = (
                [
                    (f"COD0OPSFIN_{yyyyddd}0000_01D_30S_ATT.OBX.gz", f"https://www.aiub.unibe.ch/download/CODE/{target_date.year}/COD0OPSFIN_{yyyyddd}0000_01D_30S_ATT.OBX.gz"),
                    (f"COD0OPSRAP_{yyyyddd}0000_01D_30S_ATT.OBX", f"https://www.aiub.unibe.ch/download/CODE/COD0OPSRAP_{yyyyddd}0000_01D_30S_ATT.OBX"),
                ]
                if is_final
                else [
                    (f"COD0OPSRAP_{yyyyddd}0000_01D_30S_ATT.OBX", f"https://www.aiub.unibe.ch/download/CODE/COD0OPSRAP_{yyyyddd}0000_01D_30S_ATT.OBX"),
                    (f"COD0OPSFIN_{yyyyddd}0000_01D_30S_ATT.OBX.gz", f"https://www.aiub.unibe.ch/download/CODE/{target_date.year}/COD0OPSFIN_{yyyyddd}0000_01D_30S_ATT.OBX.gz"),
                ]
            )
            for fname, url in obx_cands:
                cand_p = dest_dir / fname
                if _try_http_download(url, cand_p, timeout=25):
                    got_obx = cand_p
                    break
        if got_obx:
            obx_out = _unpack_product_file(got_obx, dest_dir) if got_obx.suffix.lower() == ".gz" else got_obx

    if not sp3_out or not sp3_out.is_file():
        hint = " (Final-tuotteiden viive on ~1–2 viikkoa; kokeile Rapid-tilaa.)" if is_final else ""
        raise FileNotFoundError(f"{tag_lbl} .sp3-ratatiedostoa ei löytynyt päivälle {target_date.isoformat()}.{hint}")

    sp3_res = [str(sp3_out)]
    inx_res = [str(inx_out)] if inx_out and inx_out.is_file() else []
    obx_res = [str(obx_out)] if obx_out and obx_out.is_file() else []
    if log_cb:
        msg = f"[Tuotteet] Valmis ({tag_lbl}): SP3={sp3_out.name}"
        if need_bds:
            const_s = ",".join(sorted(_detect_sp3_constellations(sp3_out))) or "?"
            msg += f" [{const_s}]"
        if inx_res:
            msg += f", IONEX={inx_out.name}"
        else:
            msg += " (IONEX ei vielä saatavilla tälle päivälle)"
        if obx_res:
            msg += f", ORBEX={obx_out.name}"
        log_cb(msg)
    return {"sp3_files": sp3_res, "inx_files": inx_res, "obx_files": obx_res}


_VMF3_LOCK = threading.Lock()
_VMF3_OROG_CACHE: Optional[List[float]] = None
_VMF3_GRID_CACHE: Dict[str, List[Tuple[float, float, float, float, float, float, float, float]]] = {}


def _vmf3_orography_1x1(log_cb: Optional[Callable[[str], None]] = None) -> List[float]:
    """Download and cache TU Wien 1x1 ellipsoidal orography heights (64800 points)."""
    global _VMF3_OROG_CACHE
    with _VMF3_LOCK:
        if _VMF3_OROG_CACHE is not None:
            return _VMF3_OROG_CACHE
        vmf_root = WORK_DIR / "products" / "vmf3"
        vmf_root.mkdir(parents=True, exist_ok=True)
        orog_path = vmf_root / "orography_ell_1x1"
        if not orog_path.is_file() or orog_path.stat().st_size < 100000:
            if log_cb:
                log_cb("[VMF3] Ladataan TU Wien 1x1 orography_ell_1x1 (kertaluontoinen 570 KB)...")
            ok = _try_http_download(
                "https://vmf.geo.tuwien.ac.at/station_coord_files/orography_ell_1x1",
                orog_path,
                timeout=30,
            )
            if not ok:
                raise RuntimeError("TU Wien orography_ell_1x1 -lataus epäonnistui.")
        vals = [float(tok) for tok in orog_path.read_text(encoding="utf-8", errors="replace").split()]
        if len(vals) != 180 * 360:
            raise RuntimeError(f"Odottamaton orography_ell_1x1 koko: {len(vals)} (pitäisi olla 64800).")
        _VMF3_OROG_CACHE = vals
        return vals


def _vmf3_epoch_grid(
    ep_dt: dt.datetime,
    log_cb: Optional[Callable[[str], None]] = None,
) -> Tuple[float, List[Tuple[float, float, float, float, float, float, float, float]]]:
    """Download and parse a single 6h V3GR (or VMF3) 1x1 weather grid epoch."""
    key = ep_dt.strftime("%Y%m%d.H%H")
    ymd = ep_dt.strftime("%Y%m%d")
    hh = ep_dt.strftime("%H")
    yyyy = ep_dt.strftime("%Y")
    mjd = 51544.5 + (ep_dt.replace(tzinfo=None) - dt.datetime(2000, 1, 1, 12, 0, 0)).total_seconds() / 86400.0

    with _VMF3_LOCK:
        cached = _VMF3_GRID_CACHE.get(key)
        if cached is not None:
            return mjd, cached

        ep_dir = WORK_DIR / "products" / "vmf3" / yyyy
        ep_dir.mkdir(parents=True, exist_ok=True)
        local_file: Optional[pathlib.Path] = None
        for prefix in ("V3GR", "VMF3"):
            cand = ep_dir / f"{prefix}_{ymd}.H{hh}"
            if cand.is_file() and cand.stat().st_size > 1000000:
                local_file = cand
                break

        if local_file is None:
            urls = [
                (f"V3GR_{ymd}.H{hh}", f"https://vmf.geo.tuwien.ac.at/trop_products/GRID/1x1/V3GR/V3GR_OP/{yyyy}/V3GR_{ymd}.H{hh}"),
                (f"V3GR_{ymd}.H{hh}", f"https://vmf.geo.tuwien.ac.at/trop_products/GRID/1x1/V3GR/V3GR_FC/{yyyy}/V3GR_{ymd}.H{hh}"),
                (f"VMF3_{ymd}.H{hh}", f"https://vmf.geo.tuwien.ac.at/trop_products/GRID/1x1/VMF3/VMF3_OP/{yyyy}/VMF3_{ymd}.H{hh}"),
                (f"VMF3_{ymd}.H{hh}", f"https://vmf.geo.tuwien.ac.at/trop_products/GRID/1x1/VMF3/VMF3_FC/{yyyy}/VMF3_{ymd}.H{hh}"),
            ]
            for fname, url in urls:
                cand = ep_dir / fname
                if _try_http_download(url, cand, timeout=30) and cand.stat().st_size > 1000000:
                    local_file = cand
                    break
                elif cand.exists():
                    cand.unlink(missing_ok=True)
            if local_file is None:
                raise FileNotFoundError(f"TU Wien V3GR/VMF3-sääruudukkoa ei löytynyt epookille {ymd} {hh}:00 UTC.")
            if log_cb:
                log_cb(f"[VMF3] Ladattu sääruudukko: {local_file.name}")

        grid: List[Tuple[float, float, float, float, float, float, float, float]] = []
        with open(local_file, "r", encoding="utf-8", errors="replace") as f:
            for ln in f:
                if not ln or ln[0] in ("!", "#", "%"):
                    continue
                parts = ln.split()
                if len(parts) < 6:
                    continue
                ah = float(parts[2])
                aw = float(parts[3])
                zhd = float(parts[4])
                zwd = float(parts[5])
                if len(parts) >= 10:
                    gnh, geh, gnw, gew = float(parts[6]), float(parts[7]), float(parts[8]), float(parts[9])
                else:
                    gnh = geh = gnw = gew = 0.0
                grid.append((ah, aw, zhd, zwd, gnh, geh, gnw, gew))

        if len(grid) != 180 * 360:
            raise RuntimeError(f"Odottamaton {local_file.name} rivimäärä: {len(grid)}")
        _VMF3_GRID_CACHE[key] = grid
        return mjd, grid


def download_vmf3_for_span(
    t_start: dt.datetime,
    t_end: dt.datetime,
    log_cb: Optional[Callable[[str], None]] = None,
) -> Tuple[List[float], List[Tuple[float, List[Tuple[float, float, float, float, float, float, float, float]]]]]:
    """Ensure TU Wien orography + 6-hourly V3GR weather grids covering [t_start, t_end] are cached."""
    # Public callers may supply naive UTC or aware timestamps. Normalize once.
    def utc_naive(value: dt.datetime) -> dt.datetime:
        return value.astimezone(dt.timezone.utc).replace(tzinfo=None) if value.tzinfo is not None else value

    t_start, t_end = utc_naive(t_start), utc_naive(t_end)
    if t_end < t_start:
        raise ValueError("VMF3-aikavälin loppu on ennen alkua.")
    orog = _vmf3_orography_1x1(log_cb=log_cb)
    t0 = t_start - dt.timedelta(minutes=5)
    t1 = t_end + dt.timedelta(minutes=5)
    cur = dt.datetime(t0.year, t0.month, t0.day, (t0.hour // 6) * 6, 0, 0)
    end_bound = dt.datetime(t1.year, t1.month, t1.day, (t1.hour // 6) * 6, 0, 0)
    if t1 > end_bound or end_bound == cur:
        end_bound += dt.timedelta(hours=6)

    epochs: List[Tuple[float, List[Tuple[float, float, float, float, float, float, float, float]]]] = []
    while cur <= end_bound:
        try:
            epochs.append(_vmf3_epoch_grid(cur, log_cb=log_cb))
        except Exception as exc:
            raise RuntimeError(
                f"VMF3-epookki {cur.strftime('%Y-%m-%d %H:00')} UTC puuttuu; säätaulukon on katettava koko havaintoväli."
            ) from exc
        cur += dt.timedelta(hours=6)
    if not epochs:
        raise RuntimeError("Yhtään V3GR/VMF3-sääruudukkoepookkia ei saatu haettua tälle aikavälille.")
    return orog, epochs


def _interp_vmf3_station(
    orog: List[float],
    grid: List[Tuple[float, float, float, float, float, float, float, float]],
    lat_deg: float,
    lon_deg: float,
    h_ell: float,
) -> Tuple[float, float, float, float, float, float, float, float]:
    """Bilinearly interpolate V3GR parameters with Kouba (2008) vertical reduction to h_ell."""
    fy = max(0.0, min(178.9999, 89.5 - lat_deg))
    r0 = min(178, int(math.floor(fy)))
    r1 = r0 + 1
    wy = max(0.0, min(1.0, fy - r0))

    lon_pos = lon_deg % 360.0
    fx = (lon_pos - 0.5) % 360.0
    c0 = int(math.floor(fx)) % 360
    c1 = (c0 + 1) % 360
    wx = fx - math.floor(fx)

    corners = (
        (r0, c0, (1.0 - wy) * (1.0 - wx)),
        (r0, c1, (1.0 - wy) * wx),
        (r1, c0, wy * (1.0 - wx)),
        (r1, c1, wy * wx),
    )

    acc = [0.0] * 8  # zhd, zwd, ah, aw, gnh, geh, gnw, gew
    lat_r = math.radians(lat_deg)
    cos2lat = math.cos(2.0 * lat_r)
    denom_s = 1.0 - 0.00266 * cos2lat - 2.8e-7 * h_ell
    for r, c, w in corners:
        idx = r * 360 + c
        ah, aw, zhd_g, zwd_g, gnh, geh, gnw, gew = grid[idx]
        h_grid = orog[idx]
        denom_g = 1.0 - 0.00266 * cos2lat - 2.8e-7 * h_grid
        p0 = (zhd_g / 0.0022768) * denom_g
        dh = h_ell - h_grid
        base_lift = max(0.1, 1.0 - 2.26e-5 * dh)
        p_s = p0 * (base_lift ** 5.225)
        zhd_s = 0.0022768 * p_s / denom_s
        zwd_s = zwd_g * math.exp(-dh / 2000.0)
        vals = (zhd_s, zwd_s, ah, aw, gnh, geh, gnw, gew)
        for k, v in enumerate(vals):
            acc[k] += w * v
    return tuple(acc)  # type: ignore[return-value]


def write_vmf3_station_file(
    out_path: pathlib.Path,
    t_start: dt.datetime,
    t_end: dt.datetime,
    rover_xyz: Tuple[float, float, float],
    base_xyz: Tuple[float, float, float],
    log_cb: Optional[Callable[[str], None]] = None,
    err_out: Optional[List[str]] = None,
) -> Optional[str]:
    """Generate station-specific V3GR table (vmf_trop.dat) for RTKLIB rnx2rtkp."""
    try:
        for xyz in (rover_xyz, base_xyz):
            if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz) or math.sqrt(sum(v*v for v in xyz)) < 3.0e6:
                raise ValueError("VMF3 tarvitsee molempien asemien kelvolliset likimääräiset ECEF-koordinaatit.")
        orog, epochs = download_vmf3_for_span(t_start, t_end, log_cb=log_cb)
        r_lat, r_lon, r_h = ecef_to_llh(*rover_xyz)
        b_lat, b_lon, b_h = ecef_to_llh(*base_xyz)
        lines = ["# TU Wien V3GR/VMF3 (MJD zhd_m zwd_m ah aw Gn_h_mm Ge_h_mm Gn_w_mm Ge_w_mm)"]
        for sta_idx, (lat_d, lon_d, h_m) in ((0, (r_lat, r_lon, r_h)), (1, (b_lat, b_lon, b_h))):
            lines.append(f"STA {sta_idx} {lat_d:.6f} {lon_d:.6f} {h_m:.3f}")
            for mjd, grid in epochs:
                zhd, zwd, ah, aw, gnh, geh, gnw, gew = _interp_vmf3_station(orog, grid, lat_d, lon_d, h_m)
                lines.append(
                    f"{mjd:.6f} {zhd:.6f} {zwd:.6f} {ah:.8f} {aw:.8f} "
                    f"{gnh:.4f} {geh:.4f} {gnw:.4f} {gew:.4f}"
                )
        out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        if log_cb:
            log_cb(
                f"[VMF3] Valmis ({len(epochs)} x 6h V3GR-sääepookkia): "
                f"Rover ZHD={lines[2].split()[1]} ZWD={lines[2].split()[2]} m | "
                f"Base ZHD={lines[3 + len(epochs)].split()[1]} ZWD={lines[3 + len(epochs)].split()[2]} m"
            )
        return str(out_path)
    except Exception as exc:
        if err_out is not None:
            err_out.append(str(exc))
        if log_cb:
            log_cb(f"⚠ [VMF3] Säämallia ei voitu käyttää ({exc}) -> käytetään Saastamoista.")
        return None


# ---------------------------------------------------------------------------
# MET Norway MEPS 2.5 km weather model (pure Python OPeNDAP .ascii)
# ---------------------------------------------------------------------------
_MEPS_OPENDAP_BASE = "https://thredds.met.no/thredds/dodsC/meps25epsarchive"
_MEPS_X0 = -1060084.0
_MEPS_Y0 = -1332517.9
_MEPS_DX = 2500.0
_MEPS_DY = 2500.0
_MEPS_NX = 949
_MEPS_NY = 1069
_MEPS_R = 6371000.0
_MEPS_LAT0 = math.radians(63.3)
_MEPS_LON0 = math.radians(15.0)
_MEPS_LOCK = threading.Lock()


def _meps_latlon_to_idx(lat_deg: float, lon_deg: float) -> Tuple[int, int]:
    """Convert WGS84 lat/lon to nearest MEPS 2.5 km grid index (yi, xi)."""
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    n = math.sin(_MEPS_LAT0)
    f = (math.cos(_MEPS_LAT0) * (math.tan(math.pi / 4.0 + _MEPS_LAT0 / 2.0) ** n)) / n
    rho0 = _MEPS_R * f / (math.tan(math.pi / 4.0 + _MEPS_LAT0 / 2.0) ** n)
    rho = _MEPS_R * f / (math.tan(math.pi / 4.0 + lat / 2.0) ** n)
    theta = n * (lon - _MEPS_LON0)
    xm = rho * math.sin(theta)
    ym = rho0 - rho * math.cos(theta)
    xi = int(round((xm - _MEPS_X0) / _MEPS_DX))
    yi = int(round((ym - _MEPS_Y0) / _MEPS_DY))
    if not (0 <= xi < _MEPS_NX and 0 <= yi < _MEPS_NY):
        raise ValueError(f"Koordinaatti ({lat_deg:.3f}, {lon_deg:.3f}) on MEPS 2.5 km -alueen ulkopuolella.")
    return yi, xi


def _parse_opendap_ascii_scalars(text: str) -> Dict[str, float]:
    """Parse single-point OPeNDAP .ascii response into {var_name: float}."""
    out: Dict[str, float] = {}
    lines = text.splitlines()
    i = 0
    while i < len(lines):
        ln = lines[i].strip()
        m = re.match(r"^(?:[A-Za-z0-9_]+\.)?([A-Za-z0-9_]+)(?:\[.*\])$", ln)
        if m and i + 1 < len(lines):
            key = m.group(1)
            if key in (
                "surface_air_pressure",
                "surface_geopotential",
                "air_temperature_2m",
                "lwe_thickness_of_atmosphere_mass_content_of_water_vapor",
            ):
                nxt = lines[i + 1].strip()
                nums = re.findall(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?", nxt)
                if nums:
                    out[key] = float(nums[-1])
                    i += 2
                    continue
        i += 1
    return out


def _fetch_meps_point_epoch(
    ep_dt: dt.datetime,
    yi: int,
    xi: int,
    log_cb: Optional[Callable[[str], None]] = None,
) -> Dict[str, float]:
    """Fetch one 3-hourly MEPS analysis point via OPeNDAP .ascii with local JSON cache."""
    ymd = ep_dt.strftime("%Y%m%d")
    hh = f"{ep_dt.hour:02d}"
    cache_dir = WORK_DIR / "products" / "meps" / ep_dt.strftime("%Y") / ymd
    cache_file = cache_dir / f"meps_{ymd}T{hh}Z_y{yi}_x{xi}.json"
    with _MEPS_LOCK:
        if cache_file.is_file():
            try:
                return json.loads(cache_file.read_text(encoding="utf-8"))
            except Exception:
                pass
        cache_dir.mkdir(parents=True, exist_ok=True)
        fname = f"meps_det_2_5km_{ymd}T{hh}Z.nc"
        q_vars = (
            f"surface_air_pressure%5B0:1:0%5D%5B0:1:0%5D%5B{yi}:1:{yi}%5D%5B{xi}:1:{xi}%5D,"
            f"surface_geopotential%5B0:1:0%5D%5B0:1:0%5D%5B{yi}:1:{yi}%5D%5B{xi}:1:{xi}%5D,"
            f"air_temperature_2m%5B0:1:0%5D%5B0:1:0%5D%5B{yi}:1:{yi}%5D%5B{xi}:1:{xi}%5D,"
            f"lwe_thickness_of_atmosphere_mass_content_of_water_vapor%5B0:1:0%5D%5B0:1:0%5D%5B{yi}:1:{yi}%5D%5B{xi}:1:{xi}%5D"
        )
        url = f"{_MEPS_OPENDAP_BASE}/{ep_dt:%Y}/{ep_dt:%m}/{ep_dt:%d}/{fname}.ascii?{q_vars}"
        req = urllib.request.Request(url, headers={"User-Agent": "GNSS-PPK-Studio/1.0"})
        with urllib.request.urlopen(req, timeout=30) as resp:
            body = resp.read().decode("utf-8", errors="replace")
        vals = _parse_opendap_ascii_scalars(body)
        for req_k in (
            "surface_air_pressure",
            "surface_geopotential",
            "air_temperature_2m",
            "lwe_thickness_of_atmosphere_mass_content_of_water_vapor",
        ):
            if req_k not in vals or not math.isfinite(vals[req_k]) or abs(vals[req_k]) > 1e20:
                raise RuntimeError(f"MEPS-muuttuja {req_k} puuttuu tai on virheellinen ({ymd} {hh}Z).")
        cache_file.write_text(json.dumps(vals), encoding="utf-8")
        return vals


_EGM96_GRID = "us_nga_egm96_15.tif"
_EGM96_TRANSFORMER: Any = None
_EGM96_FAILED = False


def _egm96_geoid_undulation(
    lat_deg: float,
    lon_deg: float,
    log_cb: Optional[Callable[[str], None]] = None,
) -> float:
    """Return EGM96 geoid undulation N (m) such that H_orthometric = h_ell - N."""
    global _EGM96_TRANSFORMER, _EGM96_FAILED
    try:
        with _PROJ_LOCK:
            if _EGM96_FAILED:
                return 0.0
            if _EGM96_TRANSFORMER is None:
                existing = find_proj_grid(_EGM96_GRID)
                if existing:
                    _register_pyproj_dirs([str(pathlib.Path(existing).parent)])
                else:
                    cache_dir = WORK_DIR / "products" / "proj"
                    cache_dir.mkdir(parents=True, exist_ok=True)
                    dest = cache_dir / _EGM96_GRID
                    tmp = cache_dir / f".{_EGM96_GRID}.tmp"
                    if log_cb:
                        log_cb(f"[MEPS] Ladataan geoidimalli ({_EGM96_GRID}, kertaluontoinen 2.6 MB)...")
                    ok = _try_http_download(f"{_PROJ_CDN_BASE}{_EGM96_GRID}", tmp, timeout=20)
                    if not ok or not _is_valid_tiff(tmp):
                        tmp.unlink(missing_ok=True)
                        raise RuntimeError(f"Geoidimallin ({_EGM96_GRID}) lataus epäonnistui.")
                    os.replace(str(tmp), str(dest))
                    _register_pyproj_dirs([str(cache_dir)])
                import pyproj  # type: ignore[import-untyped]
                _EGM96_TRANSFORMER = pyproj.Transformer.from_crs(
                    "EPSG:4979", "EPSG:4326+5773", always_xy=True
                )
            _, _, h_ortho = _EGM96_TRANSFORMER.transform(lon_deg, lat_deg, 0.0)
            n_val = -float(h_ortho)
            if not math.isfinite(n_val) or abs(n_val) > 150.0:
                raise RuntimeError(f"Epäkelpo geoidikorkeus N={n_val}")
            return n_val
    except Exception as exc:
        if not _EGM96_FAILED:
            _EGM96_FAILED = True
            if log_cb:
                log_cb(f"⚠ [MEPS] Geoidimallia ({_EGM96_GRID}) ei saatu ({exc}) -> käytetään N=0 m.")
        return 0.0


def _meps_to_zhd_zwd(
    vals: Dict[str, float],
    lat_deg: float,
    h_ell: float,
    geoid_n_m: float = 0.0,
) -> Tuple[float, float]:
    """Compute station ZHD and ZWD (meters) from MEPS surface variables + IWV."""
    p_pa = vals["surface_air_pressure"]
    h_mod = vals["surface_geopotential"] / 9.80665  # orthometric/MSL height
    t_k = vals["air_temperature_2m"]
    iwv = vals["lwe_thickness_of_atmosphere_mass_content_of_water_vapor"]  # kg/m^2 == mm
    # Barometric pressure reduction from model orography h_mod (MSL) to station orthometric height (h_ell - N)
    h_ortho = h_ell - geoid_n_m
    dh = h_ortho - h_mod
    t_use = max(200.0, t_k - 0.0065 * dh)
    p_hpa = (p_pa / 100.0) * math.exp(-9.80665 * dh / (287.05 * 0.5 * (t_k + t_use)))
    # Saastamoinen hydrostatic delay (ZHD)
    lat_r = math.radians(lat_deg)
    zhd = 0.0022768 * p_hpa / (1.0 - 0.00266 * math.cos(2.0 * lat_r) - 0.00028 * (h_ell / 1000.0))
    # Bevis weighted mean temperature & Askne-Nordius formula (SI units: k2'=0.221 K/Pa, k3=3739 K^2/Pa):
    # ZWD [m] = 1e-6 * Rv * (k2' + k3 / Tm) * IWV [kg/m^2]
    tm = 70.2 + 0.72 * t_use
    zwd = max(0.0, 1e-6 * 461.5 * (0.221 + 3739.0 / tm) * iwv)
    return zhd, zwd


def write_meps_station_file(
    out_path: pathlib.Path,
    t_start: dt.datetime,
    t_end: dt.datetime,
    rover_xyz: Tuple[float, float, float],
    base_xyz: Tuple[float, float, float],
    log_cb: Optional[Callable[[str], None]] = None,
    err_out: Optional[List[str]] = None,
) -> Optional[str]:
    """Generate station-specific 3-hourly MEPS 2.5 km table (vmf_trop.dat) for RTKLIB rnx2rtkp."""
    try:
        for xyz in (rover_xyz, base_xyz):
            if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz) or math.sqrt(sum(v * v for v in xyz)) < 3.0e6:
                raise ValueError("MEPS tarvitsee molempien asemien kelvolliset likimääräiset ECEF-koordinaatit.")
        if t_start.tzinfo is not None:
            t_start = t_start.astimezone(dt.timezone.utc).replace(tzinfo=None)
        if t_end.tzinfo is not None:
            t_end = t_end.astimezone(dt.timezone.utc).replace(tzinfo=None)
        t0 = t_start - dt.timedelta(minutes=5)
        t1 = t_end + dt.timedelta(minutes=5)
        cur = dt.datetime(t0.year, t0.month, t0.day, (t0.hour // 3) * 3, 0, 0)
        end_bound = dt.datetime(t1.year, t1.month, t1.day, (t1.hour // 3) * 3, 0, 0)
        if t1 > end_bound or end_bound == cur:
            end_bound += dt.timedelta(hours=3)
        ep_list: List[dt.datetime] = []
        while cur <= end_bound:
            ep_list.append(cur)
            cur += dt.timedelta(hours=3)
        if not ep_list:
            raise RuntimeError("MEPS-aikavälille ei löytynyt yhtään 3 h -epookkia.")

        r_lat, r_lon, r_h = ecef_to_llh(*rover_xyz)
        b_lat, b_lon, b_h = ecef_to_llh(*base_xyz)
        r_yi, r_xi = _meps_latlon_to_idx(r_lat, r_lon)
        b_yi, b_xi = _meps_latlon_to_idx(b_lat, b_lon)
        r_geoid_n = _egm96_geoid_undulation(r_lat, r_lon, log_cb=log_cb)
        b_geoid_n = _egm96_geoid_undulation(b_lat, b_lon, log_cb=log_cb)
        if log_cb:
            log_cb(f"[MEPS] Haetaan {len(ep_list)} x 3 h sääanalyysia MET Norwaylta...")

        # Standard Nordic winter/summer VMF-like mapping coefficients (no horizontal gradients)
        ah_def, aw_def = 0.00120, 0.00055
        lines = ["# MET Norway MEPS 2.5km 3h (MJD zhd_m zwd_m ah aw Gn_h_mm Ge_h_mm Gn_w_mm Ge_w_mm)"]
        for sta_idx, (lat_d, lon_d, h_m, n_m, yi, xi) in (
            (0, (r_lat, r_lon, r_h, r_geoid_n, r_yi, r_xi)),
            (1, (b_lat, b_lon, b_h, b_geoid_n, b_yi, b_xi)),
        ):
            lines.append(f"STA {sta_idx} {lat_d:.6f} {lon_d:.6f} {h_m:.3f}")
            for ep_dt in ep_list:
                vals = _fetch_meps_point_epoch(ep_dt, yi, xi, log_cb=log_cb)
                zhd, zwd = _meps_to_zhd_zwd(vals, lat_d, h_m, geoid_n_m=n_m)
                mjd = (ep_dt - dt.datetime(1858, 11, 17)).total_seconds() / 86400.0
                lines.append(f"{mjd:.6f} {zhd:.6f} {zwd:.6f} {ah_def:.8f} {aw_def:.8f} 0.0000 0.0000 0.0000 0.0000")
        out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        if log_cb:
            log_cb(
                f"[MEPS] Valmis ({len(ep_list)} x 3 h, geoidi N={r_geoid_n:+.1f}/{b_geoid_n:+.1f} m): "
                f"Rover ZHD={lines[2].split()[1]} ZWD={lines[2].split()[2]} m | "
                f"Base ZHD={lines[3 + len(ep_list)].split()[1]} ZWD={lines[3 + len(ep_list)].split()[2]} m"
            )
        return str(out_path)
    except Exception as exc:
        if err_out is not None:
            err_out.append(str(exc))
        if log_cb:
            log_cb(f"⚠ [MEPS] Säämallia ei voitu käyttää ({exc}) -> käytetään Saastamoista.")
        return None


# ---------------------------------------------------------------------------
# Ocean Tide Loading (OTL / FES2014b via EPNCB BLQ)
# ---------------------------------------------------------------------------
_OTL_BLQ_URL = "https://epncb.oma.be/pub/station/general/EPN_FES2014b.BLQ"
_OTL_LOCK = threading.Lock()
_OTL_CACHE: Optional[Dict[str, Tuple[float, float, List[str], List[List[float]]]]] = None


def _ensure_epn_blq(
    log_cb: Optional[Callable[[str], None]] = None,
) -> Dict[str, Tuple[float, float, List[str], List[List[float]]]]:
    """Download/cache EPNCB EPN_FES2014b.BLQ and parse station harmonic blocks."""
    global _OTL_CACHE
    with _OTL_LOCK:
        if _OTL_CACHE is not None:
            return _OTL_CACHE
        otl_dir = WORK_DIR / "products" / "otl"
        otl_dir.mkdir(parents=True, exist_ok=True)
        blq_path = otl_dir / "EPN_FES2014b.BLQ"
        need_dl = not blq_path.is_file() or blq_path.stat().st_size < 10000
        if not need_dl:
            age_days = (dt.datetime.now().timestamp() - blq_path.stat().st_mtime) / 86400.0
            need_dl = age_days > 90.0
        if need_dl:
            try:
                if log_cb:
                    log_cb("[OTL] Ladataan EPNCB EPN_FES2014b.BLQ...")
                req = urllib.request.Request(_OTL_BLQ_URL, headers={"User-Agent": "GNSS-PPK-Studio/1.0"})
                with urllib.request.urlopen(req, timeout=20) as resp:
                    raw = resp.read()
                if len(raw) < 10000:
                    raise RuntimeError("Ladattu BLQ-tiedosto on odottamattoman pieni.")
                blq_path.write_bytes(raw)
            except Exception as exc:
                if not blq_path.is_file():
                    raise RuntimeError(f"EPN_FES2014b.BLQ-lataus epäonnistui: {exc}") from exc
                if log_cb:
                    log_cb(f"⚠ [OTL] Päivitys epäonnistui ({exc}), käytetään välimuistin BLQ-tiedostoa.")

        text = blq_path.read_text(encoding="ascii", errors="ignore")
        lines = text.splitlines()
        db: Dict[str, Tuple[float, float, List[str], List[List[float]]]] = {}
        i = 0
        while i < len(lines):
            s = lines[i].strip()
            if s and not s.startswith("$$") and len(s) <= 16 and re.match(r"^[A-Z0-9]{4}", s):
                st_code = s[:4].upper()
                j = i + 1
                ll: Optional[Tuple[float, float]] = None
                num_lines: List[str] = []
                while j < len(lines) and len(num_lines) < 6:
                    ls = lines[j].strip()
                    if ls.startswith("$$"):
                        m = re.search(r"lon/lat:\s*([-\d.]+)\s+([-\d.]+)", ls)
                        if m:
                            ll = (float(m.group(2)), float(m.group(1)))
                    elif ls and not ls.startswith("$$"):
                        num_lines.append(lines[j])
                    j += 1
                if len(num_lines) == 6 and ll is not None:
                    try:
                        mat = [[float(v) for v in nl.split()] for nl in num_lines]
                        if all(len(row) == 11 for row in mat):
                            db.setdefault(st_code, (ll[0], ll[1], num_lines, mat))
                    except ValueError:
                        pass
                i = j
            else:
                i += 1
        if not db:
            raise RuntimeError("EPN_FES2014b.BLQ ei sisältänyt yhtään kelvollista asemalohkoa.")
        _OTL_CACHE = db
        return db


def _haversine_km(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


def _build_otl_station_block(
    sta_name: str,
    lat_d: float,
    lon_d: float,
    db: Dict[str, Tuple[float, float, List[str], List[List[float]]]],
) -> Tuple[Optional[List[str]], str]:
    """Return (6 BLQ numeric lines, description) for exact or IDW-interpolated FES2014b OTL."""
    dists = sorted(
        ((_haversine_km(lat_d, lon_d, v[0], v[1]), code, v) for code, v in db.items()),
        key=lambda x: x[0],
    )
    d0, code0, (_, _, raw0, _) = dists[0]
    if d0 <= 5.0:
        return list(raw0), f"{code0} (tarkka, {d0:.1f} km, M2={float(raw0[0].split()[0])*1000:.2f} mm)"
    near = [item for item in dists[:4] if item[0] <= 500.0]
    if not near:
        return None, f"ei EPN-asemaa 500 km sisällä (lähin {code0} {d0:.0f} km)"

    # Complex phasor IDW interpolation (avoids +-180 deg phase wrap artifacts)
    weights = [1.0 / (max(item[0], 0.5) ** 2) for item in near]
    w_sum = sum(weights)
    amp_rows: List[List[float]] = []
    ph_rows: List[List[float]] = []
    for comp in range(3):
        a_row: List[float] = []
        p_row: List[float] = []
        for col in range(11):
            re_v = 0.0
            im_v = 0.0
            for w, (_, _, (_, _, _, mat)) in zip(weights, near):
                amp = mat[comp][col]
                rad = math.radians(mat[comp + 3][col])
                re_v += w * amp * math.cos(rad)
                im_v += w * amp * math.sin(rad)
            re_v /= w_sum
            im_v /= w_sum
            a_row.append(math.hypot(re_v, im_v))
            p_row.append(math.degrees(math.atan2(im_v, re_v)))
        amp_rows.append(a_row)
        ph_rows.append(p_row)

    def _fmt_amp(a: float) -> str:
        if a < 1.0:
            return f" {f'{a:.5f}'[1:]:>6s}"
        return f"{a:7.5f}"

    out_lines = ["".join(_fmt_amp(a) for a in row) for row in amp_rows]
    out_lines += ["".join(f"{ph:7.1f}" for ph in row) for row in ph_rows]
    used_names = ",".join(item[1] for item in near)
    return out_lines, f"interp({used_names}, lähin {d0:.1f} km, M2={amp_rows[0][0]*1000:.2f} mm)"


def write_otl_blq_file(
    out_path: pathlib.Path,
    rover_name: str,
    rover_xyz: Tuple[float, float, float],
    base_name: str,
    base_xyz: Tuple[float, float, float],
    log_cb: Optional[Callable[[str], None]] = None,
    dl_err_out: Optional[List[str]] = None,
) -> Optional[str]:
    """Generate a 2-station RTKLIB BLQ file from EPNCB EPN_FES2014b.BLQ."""
    try:
        try:
            db = _ensure_epn_blq(log_cb=log_cb)
        except Exception as exc:
            if dl_err_out is not None:
                dl_err_out.append(str(exc))
            raise
        entries: List[Tuple[str, str, List[str], str]] = []
        seen: set[str] = set()
        for role, name, xyz in (("Rover", rover_name, rover_xyz), ("Base", base_name, base_xyz)):
            st_lbl = (name or "").strip()[:16]
            if not st_lbl:
                if log_cb:
                    log_cb(f"⚠ [OTL] {role}-aseman MARKER NAME puuttuu -> OTL ohitetaan tälle asemalle.")
                continue
            if st_lbl.upper() in seen:
                continue
            if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz) or math.sqrt(sum(v * v for v in xyz)) < 3.0e6:
                continue
            lat_d, lon_d, _ = ecef_to_llh(*xyz)
            num_lines, desc = _build_otl_station_block(st_lbl, lat_d, lon_d, db)
            if num_lines is None:
                if log_cb:
                    log_cb(f"⚠ [OTL] {role} '{st_lbl}': {desc} (OTL=0).")
                continue
            entries.append((role, st_lbl, num_lines, desc))
            seen.add(st_lbl.upper())

        if len(entries) < 2 and rover_name.strip().upper() != base_name.strip().upper():
            if log_cb:
                got = entries[0][0] if entries else "ei kumpikaan"
                log_cb(
                    f"⚠ [OTL] Toispuoleinen OTL ohitettu (BLQ löytyi vain: {got}) — "
                    f"toisen pään ollessa > 500 km EPN-verkosta toispuoleinen OTL voi lisätä ~10 mm virhettä -> käytetään solid-vuorovettä."
                )
            return None

        if not entries:
            if log_cb:
                log_cb("⚠ [OTL] Yhdellekään asemalle ei saatu BLQ-parametreja -> käytetään pelkkää solid-vuorovettä.")
            return None

        lines = [
            "$$ Ocean loading displacement (FES2014b via EPNCB)",
            "$$ COLUMN ORDER:  M2  S2  N2  K2  K1  O1  P1  Q1  MF  MM SSA",
            "$$ END HEADER",
            "$$",
        ]
        summary_parts: List[str] = []
        for role, st_lbl, num_lines, desc in entries:
            lines.append(f"  {st_lbl}")
            lines.extend(num_lines)
            lines.append("$$")
            summary_parts.append(f"{role} {st_lbl}={desc}")
        out_path.write_text("\n".join(lines) + "\n", encoding="ascii")
        if log_cb:
            log_cb(f"[OTL] FES2014b BLQ valmis: {' | '.join(summary_parts)}")
        return str(out_path)
    except Exception as exc:
        if log_cb:
            log_cb(f"⚠ [OTL] Merivuorovesikorjausta ei voitu käyttää ({exc}) -> käytetään pelkkää solid-vuorovettä.")
        return None


_ERP_LOCK = threading.Lock()
_C_LIGHT = 299792458.0
_RE_GEOMAG = 6371200.0
_IONO_K2 = 1.1283266849404272e12  # e^3 / (16 * pi^3 * m_e^2 * eps_0) [m^3 / (T * s^3)]
# IGRF-14 epoch 2025.0 dipole Gauss coefficients (nT)
_IGRF_G10_NT = -29350.0
_IGRF_G11_NT = -1410.3
_IGRF_H11_NT = 4545.5
_EPOCH_2000 = dt.datetime(2000, 1, 1, 0, 0, 0)
_GPST_UTC_LEAP_S = 18.0


def download_erp_file(
    target_date: dt.date,
    mode: str = "Rapid",
    log_cb: Optional[Callable[[str], None]] = None,
    err_out: Optional[List[str]] = None,
) -> Optional[str]:
    """Download and cache IGS Rapid/Final ERP file (Earth Rotation Parameters) for pole tide."""
    is_final = mode.strip().lower().startswith("final")
    tag = "final" if is_final else "rapid"
    yyyyddd = f"{target_date.year}{target_date.timetuple().tm_yday:03d}"
    gps_week = (target_date - dt.date(1980, 1, 6)).days // 7

    with _ERP_LOCK:
        for check_tag in ([tag, "rapid"] if is_final else [tag, "final"]):
            d_chk = WORK_DIR / "products" / f"{yyyyddd}_{check_tag}"
            if d_chk.is_dir():
                cached = sorted(
                    p for p in d_chk.iterdir()
                    if p.is_file() and p.name.upper().endswith(".ERP") and p.stat().st_size > 150
                )
                if cached:
                    if log_cb:
                        log_cb(f"[ERP] Käytetään välimuistia: {cached[0].name}")
                    return str(cached[0])

        dest_dir = WORK_DIR / "products" / f"{yyyyddd}_{tag}"
        dest_dir.mkdir(parents=True, exist_ok=True)
        # Note: CODE/GFZ Rapid ERPs are not always published on BKG; IGS0OPSRAP is reliable.
        cands = (
            [
                f"IGS0OPSFIN_{yyyyddd}0000_07D_01D_ERP.ERP.gz",
                f"COD0OPSFIN_{yyyyddd}0000_01D_01D_ERP.ERP.gz",
                f"IGS0OPSRAP_{yyyyddd}0000_01D_01D_ERP.ERP.gz",
            ]
            if is_final
            else [
                f"IGS0OPSRAP_{yyyyddd}0000_01D_01D_ERP.ERP.gz",
                f"IGS0OPSFIN_{yyyyddd}0000_07D_01D_ERP.ERP.gz",
            ]
        )
        got: Optional[pathlib.Path] = None
        for fname in cands:
            cand_p = dest_dir / fname
            if _try_http_download(f"https://igs.bkg.bund.de/root_ftp/IGS/products/{gps_week}/{fname}", cand_p, timeout=20):
                got = cand_p
                break
        if not got:
            got = _try_ftp_download("igs.ign.fr", f"/pub/igs/products/{gps_week}", cands, dest_dir, timeout=20)
        if not got:
            msg_e = f"ERP-tiedostoa ei löytynyt päivälle {target_date.isoformat()}."
            if err_out is not None:
                err_out.append(msg_e)
            if log_cb:
                log_cb(f"⚠ [ERP] {msg_e[:-1]} -> pole tide (spole) ohitetaan.")
            return None
        erp_out = _unpack_product_file(got, dest_dir)
        if erp_out.is_file() and erp_out.stat().st_size > 150:
            if log_cb:
                log_cb(f"[ERP] Ladattu napavuorovesiparametrit: {erp_out.name}")
            return str(erp_out)
        if err_out is not None:
            err_out.append(f"Purettu ERP-tiedosto ({erp_out.name}) puuttuu tai on liian pieni.")
        return None


def _dt_to_s2000(t: dt.datetime) -> float:
    return (t.replace(tzinfo=None) - _EPOCH_2000).total_seconds()


def _parse_sp3_orbits(sp3_paths: List[pathlib.Path]) -> Dict[str, Any]:
    """Parse SP3 satellite coordinates (meters, ECEF) into time-sorted arrays per PRN."""
    raw: Dict[str, Dict[float, Tuple[float, float, float]]] = {}
    for sp in sp3_paths:
        if not sp.is_file():
            continue
        cur_t: Optional[float] = None
        with open(sp, "r", encoding="ascii", errors="ignore") as f:
            for line in f:
                if line.startswith("*"):
                    parts = line[1:].split()
                    if len(parts) >= 6:
                        try:
                            yy, mo, dd, hh, mi = int(parts[0]), int(parts[1]), int(parts[2]), int(parts[3]), int(parts[4])
                            sec = float(parts[5])
                            cur_t = _dt_to_s2000(dt.datetime(yy, mo, dd, hh, mi) + dt.timedelta(seconds=sec))
                        except ValueError:
                            cur_t = None
                elif line.startswith("P") and cur_t is not None and len(line) >= 46:
                    sat = line[1:4].strip().upper()
                    if len(sat) == 3 and sat[0] in ("G", "E", "C", "R", "J"):
                        try:
                            x_km = float(line[4:18])
                            y_km = float(line[18:32])
                            z_km = float(line[32:46])
                        except ValueError:
                            continue
                        if abs(x_km) < 900000.0 and abs(y_km) < 900000.0 and abs(z_km) < 900000.0:
                            raw.setdefault(sat, {})[cur_t] = (x_km * 1000.0, y_km * 1000.0, z_km * 1000.0)
    orbits: Dict[str, Tuple[List[float], List[Tuple[float, float, float]]]] = {}
    for sat, mp in raw.items():
        ts = sorted(mp.keys())
        orbits[sat] = (ts, [mp[t] for t in ts])
    return orbits


def _sp3_interp_pos(
    orbits: Dict[str, Tuple[List[float], List[Tuple[float, float, float]]]],
    sat: str,
    t_s: float,
) -> Optional[Tuple[float, float, float]]:
    """Order-5 Lagrange interpolation of SP3 satellite ECEF position (meters)."""
    entry = orbits.get(sat)
    if not entry:
        return None
    ts, pts = entry
    n = len(ts)
    if n < 2 or t_s < ts[0] - 900.0 or t_s > ts[-1] + 900.0:
        return None
    # Binary search closest index
    lo, hi = 0, n - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if ts[mid] < t_s:
            lo = mid + 1
        else:
            hi = mid
    k = min(6, n)
    start = max(0, min(lo - k // 2, n - k))
    tx = ts[start : start + k]
    px = pts[start : start + k]
    if tx[-1] - tx[0] > 3600.0 * k:
        return None
    rx = ry = rz = 0.0
    for i in range(k):
        ti = tx[i]
        li = 1.0
        for j in range(k):
            if i != j:
                denom = ti - tx[j]
                if denom == 0.0:
                    return None
                li *= (t_s - tx[j]) / denom
        xi, yi, zi = px[i]
        rx += li * xi
        ry += li * yi
        rz += li * zi
    return (rx, ry, rz)


def _parse_ionex_gim(inx_paths: List[pathlib.Path]) -> Optional[Dict[str, Any]]:
    """Parse IONEX VTEC maps into a fast bilinear/linear interpolator."""
    maps_by_t: Dict[float, List[List[Optional[float]]]] = {}
    h_ion_m = 450000.0
    lat1 = lat2 = dlat = lon1 = lon2 = dlon = 0.0
    exp_val = -1
    have_grid = False

    for ip in inx_paths:
        if not ip.is_file():
            continue
        with open(ip, "r", encoding="ascii", errors="ignore") as f:
            in_hdr = True
            in_tec = False
            cur_t: Optional[float] = None
            cur_rows: Dict[float, List[Optional[float]]] = {}
            cur_lat: Optional[float] = None
            row_vals: List[Optional[float]] = []
            scale = 10.0 ** exp_val
            n_lon = 0
            for line in f:
                lbl = line[60:80].strip() if len(line) >= 60 else ""
                if in_hdr:
                    if lbl == "EXPONENT":
                        try:
                            exp_val = int(line[:6].strip())
                            scale = 10.0 ** exp_val
                        except ValueError:
                            pass
                    elif lbl == "HGT1 / HGT2 / DHGT":
                        try:
                            h_ion_m = float(line[2:8].strip()) * 1000.0
                        except ValueError:
                            pass
                    elif lbl == "LAT1 / LAT2 / DLAT":
                        try:
                            lat1 = float(line[2:8].strip())
                            lat2 = float(line[8:14].strip())
                            dlat = float(line[14:20].strip())
                            have_grid = True
                        except ValueError:
                            pass
                    elif lbl == "LON1 / LON2 / DLON":
                        try:
                            lon1 = float(line[2:8].strip())
                            lon2 = float(line[8:14].strip())
                            dlon = float(line[14:20].strip())
                            n_lon = int(round((lon2 - lon1) / dlon)) + 1 if dlon != 0.0 else 0
                        except ValueError:
                            pass
                    elif lbl == "END OF HEADER":
                        in_hdr = False
                else:
                    if lbl == "START OF TEC MAP":
                        in_tec = True
                        cur_t = None
                        cur_rows = {}
                        cur_lat = None
                        row_vals = []
                    elif lbl == "END OF TEC MAP":
                        if in_tec and cur_t is not None and cur_rows and have_grid and dlat != 0.0:
                            n_lat = int(round((lat2 - lat1) / dlat)) + 1
                            grid: List[List[Optional[float]]] = []
                            ok_map = True
                            for idx in range(n_lat):
                                key_lat = round(lat1 + idx * dlat, 3)
                                rv = cur_rows.get(key_lat)
                                if rv is None or len(rv) < n_lon:
                                    ok_map = False
                                    break
                                grid.append(rv[:n_lon])
                            if ok_map:
                                maps_by_t[cur_t] = grid
                        in_tec = False
                    elif in_tec and lbl == "EPOCH OF CURRENT MAP":
                        toks = line[:60].split()
                        if len(toks) >= 6:
                            try:
                                cur_t = _dt_to_s2000(
                                    dt.datetime(
                                        int(toks[0]), int(toks[1]), int(toks[2]),
                                        int(toks[3]), int(toks[4]), int(float(toks[5])),
                                    )
                                )
                            except ValueError:
                                cur_t = None
                    elif in_tec and lbl == "LAT/LON1/LON2/DLON/H":
                        if cur_lat is not None and row_vals:
                            cur_rows[cur_lat] = row_vals
                        try:
                            cur_lat = round(float(line[2:8].strip()), 3)
                            row_vals = []
                        except ValueError:
                            cur_lat = None
                            row_vals = []
                    elif in_tec and cur_lat is not None:
                        s = line.rstrip("\r\n")
                        for pos in range(0, min(len(s), 80), 5):
                            tok = s[pos : pos + 5].strip()
                            if not tok:
                                continue
                            try:
                                iv = int(tok)
                                row_vals.append(None if iv == 9999 else iv * scale)
                            except ValueError:
                                pass
                        if n_lon > 0 and len(row_vals) >= n_lon:
                            cur_rows[cur_lat] = row_vals[:n_lon]
                            cur_lat = None
                            row_vals = []
    if not maps_by_t or not have_grid or dlat == 0.0 or dlon == 0.0:
        return None
    times = sorted(maps_by_t.keys())
    return {
        "h_ion_m": h_ion_m,
        "lat1": lat1,
        "lat2": lat2,
        "dlat": dlat,
        "lon1": lon1,
        "lon2": lon2,
        "dlon": dlon,
        "times": times,
        "maps": [maps_by_t[t] for t in times],
    }


def _ionex_vtec(gim: Dict[str, Any], t_s: float, lat_deg: float, lon_deg: float) -> Optional[float]:
    """Interpolate VTEC (in TECU) bilinearly in space and linearly in time."""
    times = gim["times"]
    if t_s < times[0] - 3600.0 or t_s > times[-1] + 3600.0:
        return None
    lon = lon_deg
    while lon < gim["lon1"]:
        lon += 360.0
    while lon > gim["lon2"]:
        lon -= 360.0

    def _bilerp(grid: List[List[Optional[float]]]) -> Optional[float]:
        n_lat = len(grid)
        n_lon = len(grid[0])
        fi = (lat_deg - gim["lat1"]) / gim["dlat"]
        fj = (lon - gim["lon1"]) / gim["dlon"]
        fi = max(0.0, min(float(n_lat - 1), fi))
        fj = max(0.0, min(float(n_lon - 1), fj))
        i0 = min(int(math.floor(fi)), n_lat - 2)
        j0 = min(int(math.floor(fj)), n_lon - 2)
        di = fi - i0
        dj = fj - j0
        v00 = grid[i0][j0]
        v01 = grid[i0][j0 + 1]
        v10 = grid[i0 + 1][j0]
        v11 = grid[i0 + 1][j0 + 1]
        if None in (v00, v01, v10, v11):
            return None
        v0 = v00 * (1.0 - dj) + v01 * dj
        v1 = v10 * (1.0 - dj) + v11 * dj
        return max(0.0, v0 * (1.0 - di) + v1 * di)

    if len(times) == 1 or t_s <= times[0]:
        return _bilerp(gim["maps"][0])
    if t_s >= times[-1]:
        return _bilerp(gim["maps"][-1])
    lo, hi = 0, len(times) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if times[mid] <= t_s:
            lo = mid
        else:
            hi = mid
    va = _bilerp(gim["maps"][lo])
    vb = _bilerp(gim["maps"][hi])
    if va is None or vb is None:
        return va if va is not None else vb
    wt = (t_s - times[lo]) / (times[hi] - times[lo])
    return va * (1.0 - wt) + vb * wt


def _igrf14_dipole_ecef_t(lat_deg: float, lon_deg: float, r_m: float) -> Tuple[float, float, float]:
    """Return geomagnetic induction B (Tesla) in ECEF using IGRF-14 (2025.0) tilted dipole."""
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    theta = math.pi * 0.5 - lat  # colatitude
    st, ct = math.sin(theta), math.cos(theta)
    sl, cl = math.sin(lon), math.cos(lon)
    fac = (_RE_GEOMAG / r_m) ** 3 * 1e-9  # nT -> T
    gl = _IGRF_G11_NT * cl + _IGRF_H11_NT * sl
    b_r = 2.0 * fac * (_IGRF_G10_NT * ct + gl * st)      # Up
    b_th = fac * (_IGRF_G10_NT * st - gl * ct)           # South
    b_n = -b_th                                          # North
    b_e = fac * (_IGRF_G11_NT * sl - _IGRF_H11_NT * cl)  # East
    # ENU -> ECEF at (lat, lon)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    bx = -sl * b_e - sin_lat * cl * b_n + cos_lat * cl * b_r
    by = cl * b_e - sin_lat * sl * b_n + cos_lat * sl * b_r
    bz = cos_lat * b_n + sin_lat * b_r
    return bx, by, bz


def _sun_ecef_unit(t_gpst_s2000: float) -> Tuple[float, float, float]:
    """Low-precision solar ECEF unit vector (~0.01 deg accuracy, Meeus + GMST)."""
    t_utc_s = t_gpst_s2000 - _GPST_UTC_LEAP_S
    jd = 2451544.5 + t_utc_s / 86400.0
    d = jd - 2451545.0
    g = math.radians((357.529 + 0.98560028 * d) % 360.0)
    q = (280.459 + 0.98564736 * d) % 360.0
    lon_ecl = math.radians((q + 1.915 * math.sin(g) + 0.020 * math.sin(2.0 * g)) % 360.0)
    eps = math.radians(23.439 - 0.00000036 * d)
    sx_eci = math.cos(lon_ecl)
    sy_eci = math.cos(eps) * math.sin(lon_ecl)
    sz_eci = math.sin(eps) * math.sin(lon_ecl)
    gmst = math.radians((280.46061837 + 360.98564736629 * d) % 360.0)
    cg, sg = math.cos(gmst), math.sin(gmst)
    sx = cg * sx_eci + sg * sy_eci
    sy = -sg * sx_eci + cg * sy_eci
    sz = sz_eci
    n = math.sqrt(sx * sx + sy * sy + sz * sz) or 1.0
    return sx / n, sy / n, sz / n


def _rinex_obs_freq_hz(sys_ch: str, obs_code: str, glo_slots: Dict[str, int]) -> Optional[float]:
    """Return carrier frequency (Hz) for a RINEX 3.x L/C/P observation code."""
    if len(obs_code) < 2:
        return None
    band = obs_code[1]
    if sys_ch in ("G", "J"):
        return {"1": 1575.42e6, "2": 1227.60e6, "5": 1176.45e6, "6": 1278.75e6}.get(band)
    if sys_ch == "E":
        return {"1": 1575.42e6, "5": 1176.45e6, "7": 1207.14e6, "8": 1191.795e6, "6": 1278.75e6}.get(band)
    if sys_ch == "C":
        return {
            "2": 1561.098e6,
            "1": 1575.42e6,
            "5": 1176.45e6,
            "7": 1207.14e6,
            "8": 1191.795e6,
            "6": 1268.52e6,
        }.get(band)
    if sys_ch == "R":
        if band == "3":
            return 1202.025e6
        if band == "1":
            slot = glo_slots.get(sys_ch)
            return None if slot is None else (1602.0 + slot * 0.5625) * 1e6
        if band == "2":
            slot = glo_slots.get(sys_ch)
            return None if slot is None else (1246.0 + slot * 0.4375) * 1e6
    return None


def _vdot(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _vcross(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _vnorm(a: Tuple[float, float, float]) -> Optional[Tuple[float, float, float]]:
    n = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    if n < 1e-12:
        return None
    return (a[0] / n, a[1] / n, a[2] / n)


def apply_rinex3_ho_corrections(
    obs_in: pathlib.Path,
    obs_out: pathlib.Path,
    rx_xyz: Tuple[float, float, float],
    sp3_orbits: Dict[str, Tuple[List[float], List[Tuple[float, float, float]]]],
    gim: Optional[Dict[str, Any]],
    use_iono2: bool = False,
    use_phw: bool = False,
    log_cb: Optional[Callable[[str], None]] = None,
    label: str = "",
) -> Dict[str, Any]:
    """Stream-apply 2nd-order ionospheric (I2) and/or Wu et al. (1993) phase windup corrections to RINEX 3.x obs.

    Physics (verified from Appleton-Hartree for IEEE RHCP and Wu et al. 1993):
      - I2: I2_m(f) = K2 * (B_IPP . k_sat_to_rx) * STEC / f^3
        Phase L_f has -I2_m(f) -> corrected L_f = L_f + I2_m(f) * f / c [cycles]
        Code  C_f has +2*I2_m(f) -> corrected C_f = C_f - 2 * I2_m(f) [m]
      - Phase windup (cycles, identical on all carrier bands):
        L_f_corr = L_f - phw_cyc (continuous tracking across epochs, reset on >300s gap).
    """
    res = {
        "applied_iono2": False,
        "applied_phw": False,
        "epochs": 0,
        "max_i2_l1_mm": 0.0,
        "mean_i2_l1_mm": 0.0,
        "max_abs_phw_cyc": 0.0,
    }
    do_i2 = bool(use_iono2 and sp3_orbits and gim is not None)
    do_phw = bool(use_phw and sp3_orbits)
    if not (do_i2 or do_phw):
        return res

    rx_x, rx_y, rx_z = rx_xyz
    rx_r = math.sqrt(rx_x * rx_x + rx_y * rx_y + rx_z * rx_z)
    if rx_r < 3.0e6:
        if log_cb:
            log_cb(f"⚠ [HO {label}] Aseman koordinaatti puuttuu -> korjaukset ohitetaan.")
        return res
    lat_deg, lon_deg, _ = ecef_to_llh(rx_x, rx_y, rx_z)
    lat_r, lon_r = math.radians(lat_deg), math.radians(lon_deg)
    slat, clat = math.sin(lat_r), math.cos(lat_r)
    slon, clon = math.sin(lon_r), math.cos(lon_r)
    u_east = (-slon, clon, 0.0)
    u_north = (-slat * clon, -slat * slon, clat)
    u_up = (clat * clon, clat * slon, slat)
    xr_vec = u_north
    yr_vec = (-u_east[0], -u_east[1], -u_east[2])
    h_ion_m = gim["h_ion_m"] if gim else 450000.0
    r_ion = _RE_GEOMAG + h_ion_m

    # Parse RINEX 3.x header first (version, SYS / # / OBS TYPES, GLONASS slots)
    obs_types: Dict[str, List[str]] = {}
    glo_slots: Dict[str, int] = {}
    rnx_ver = 0.0
    with open(obs_in, "r", encoding="ascii", errors="replace") as fin:
        cur_sys = ""
        rem_obs = 0
        for line in fin:
            lbl = line[60:80].strip() if len(line) >= 60 else ""
            if lbl == "RINEX VERSION / TYPE":
                try:
                    rnx_ver = float(line[:9].strip())
                except ValueError:
                    rnx_ver = 0.0
            elif lbl == "SYS / # / OBS TYPES":
                if line[0] != " ":
                    cur_sys = line[0].upper()
                    try:
                        rem_obs = int(line[3:6].strip())
                    except ValueError:
                        rem_obs = 0
                    obs_types[cur_sys] = []
                toks = line[6:60].split()
                for tk in toks:
                    if rem_obs > 0:
                        obs_types[cur_sys].append(tk.upper())
                        rem_obs -= 1
            elif lbl == "GLONASS SLOT / FRQ #":
                s_part = line[4:60]
                for p in range(0, len(s_part), 7):
                    chunk = s_part[p : p + 7].strip()
                    m = re.match(r"^(R\d{2})\s+([+-]?\d+)$", chunk)
                    if m:
                        glo_slots[m.group(1)] = int(m.group(2))
            elif lbl == "END OF HEADER":
                break

    if rnx_ver < 3.0 or not obs_types:
        if log_cb:
            log_cb(f"⚠ [HO {label}] Tiedosto ei ole RINEX 3.x (ver={rnx_ver}) -> korjaukset ohitetaan.")
        return res

    # Precompute column metadata per (sys, sat_override_for_R)
    col_meta_cache: Dict[str, List[Tuple[int, bool, Optional[float]]]] = {}

    def _get_cols(sat_id: str) -> List[Tuple[int, bool, Optional[float]]]:
        sys_ch = sat_id[0]
        key = sat_id if sys_ch == "R" else sys_ch
        cm = col_meta_cache.get(key)
        if cm is not None:
            return cm
        types = obs_types.get(sys_ch) or []
        out_c: List[Tuple[int, bool, Optional[float]]] = []
        for idx, code in enumerate(types):
            if code[0] in ("L", "C", "P"):
                if sys_ch == "R":
                    band = code[1] if len(code) >= 2 else ""
                    if band == "3":
                        fq: Optional[float] = 1202.025e6
                    elif band in ("1", "2") and sat_id in glo_slots:
                        sl = glo_slots[sat_id]
                        fq = (1602.0 + sl * 0.5625) * 1e6 if band == "1" else (1246.0 + sl * 0.4375) * 1e6
                    else:
                        fq = None
                else:
                    fq = _rinex_obs_freq_hz(sys_ch, code, {})
                if fq:
                    out_c.append((idx, code[0] == "L", fq))
        col_meta_cache[key] = out_c
        return out_c

    obs_out.parent.mkdir(parents=True, exist_ok=True)
    i2_bucket_cache: Dict[Tuple[str, int], Optional[float]] = {}  # K2 * B_k_prop * sTEC [m*Hz^3]
    sat_pos_cache: Dict[Tuple[str, int], Tuple[Optional[Tuple[float, float, float]], Optional[Tuple[float, float, float]]]] = {}
    sun_cache: Dict[int, Tuple[float, float, float]] = {}
    phw_state: Dict[str, Tuple[float, float]] = {}  # sat -> (last_t_s, prev_phw_cyc)

    i2_l1_sum = 0.0
    i2_l1_cnt = 0
    max_i2_l1_mm = 0.0
    max_abs_phw = 0.0
    ep_cnt = 0

    def _sat_pos_fast(sat: str, t_s: float) -> Optional[Tuple[float, float, float]]:
        b = int(math.floor(t_s / 30.0))
        ck = (sat, b)
        pv = sat_pos_cache.get(ck)
        if pv is None:
            t0 = b * 30.0
            p0 = _sp3_interp_pos(sp3_orbits, sat, t0)
            p1 = _sp3_interp_pos(sp3_orbits, sat, t0 + 30.0)
            if p0 is None or p1 is None:
                pv = (None, None)
            else:
                v0 = ((p1[0] - p0[0]) / 30.0, (p1[1] - p0[1]) / 30.0, (p1[2] - p0[2]) / 30.0)
                pv = (p0, v0)
            sat_pos_cache[ck] = pv
        p0, v0 = pv
        if p0 is None or v0 is None:
            return None
        dt_b = t_s - b * 30.0
        return (p0[0] + v0[0] * dt_b, p0[1] + v0[1] * dt_b, p0[2] + v0[2] * dt_b)

    def _i2_factor(sat: str, t_s: float, rs: Tuple[float, float, float]) -> Optional[float]:
        b = int(math.floor(t_s / 30.0))
        ck = (sat, b)
        if ck in i2_bucket_cache:
            return i2_bucket_cache[ck]
        dx, dy, dz = rs[0] - rx_x, rs[1] - rx_y, rs[2] - rx_z
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist < 1e6:
            i2_bucket_cache[ck] = None
            return None
        k_sr = (dx / dist, dy / dist, dz / dist)  # rx -> sat
        sin_el = _vdot(k_sr, u_up)
        if sin_el < math.sin(math.radians(5.0)):
            i2_bucket_cache[ck] = None
            return None
        el = math.asin(max(-1.0, min(1.0, sin_el)))
        cos_el = math.cos(el)
        # Single-layer IPP geometry (spherical Earth R_E + h_ion)
        sin_z = (_RE_GEOMAG / r_ion) * cos_el
        if abs(sin_z) >= 1.0:
            i2_bucket_cache[ck] = None
            return None
        cos_z = math.sqrt(1.0 - sin_z * sin_z)
        psi = (math.pi * 0.5 - el) - math.asin(sin_z)
        az = math.atan2(_vdot(k_sr, u_east), _vdot(k_sr, u_north))
        lat_ipp = math.asin(max(-1.0, min(1.0, slat * math.cos(psi) + clat * math.sin(psi) * math.cos(az))))
        lon_ipp = lon_r + math.asin(max(-1.0, min(1.0, math.sin(psi) * math.sin(az) / max(math.cos(lat_ipp), 1e-9))))
        vtec = _ionex_vtec(gim, t_s, math.degrees(lat_ipp), math.degrees(lon_ipp))  # type: ignore[arg-type]
        if vtec is None or vtec <= 0.0:
            i2_bucket_cache[ck] = 0.0
            return 0.0
        stec_m2 = (vtec / cos_z) * 1e16
        b_ecef = _igrf14_dipole_ecef_t(math.degrees(lat_ipp), math.degrees(lon_ipp), r_ion)
        k_prop = (-k_sr[0], -k_sr[1], -k_sr[2])  # sat -> rx
        fac = _IONO_K2 * _vdot(b_ecef, k_prop) * stec_m2
        i2_bucket_cache[ck] = fac
        return fac

    def _phw_cyc(sat: str, t_s: float, rs: Tuple[float, float, float]) -> Optional[float]:
        # Matches RTKLIB ppp.c model_phw() + corrmeas() (ek = rr - rs, L_corr = L - phw) line-for-line.
        dx, dy, dz = rx_x - rs[0], rx_y - rs[1], rx_z - rs[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist < 1e6:
            return None
        ek = (dx / dist, dy / dist, dz / dist)  # sat -> rx
        ez = _vnorm((-rs[0], -rs[1], -rs[2]))
        if ez is None:
            return None
        sb = int(math.floor(t_s / 60.0))
        sun_u = sun_cache.get(sb)
        if sun_u is None:
            sun_u = _sun_ecef_unit(sb * 60.0)
            sun_cache[sb] = sun_u
        ey = _vnorm(_vcross(ez, sun_u))
        if ey is None:
            return None
        ex = _vcross(ey, ez)
        ek_dot_ex = _vdot(ek, ex)
        ek_cross_ey = _vcross(ek, ey)
        ds = (
            ex[0] - ek[0] * ek_dot_ex - ek_cross_ey[0],
            ex[1] - ek[1] * ek_dot_ex - ek_cross_ey[1],
            ex[2] - ek[2] * ek_dot_ex - ek_cross_ey[2],
        )
        ek_dot_xr = _vdot(ek, xr_vec)
        ek_cross_yr = _vcross(ek, yr_vec)
        dr = (
            xr_vec[0] - ek[0] * ek_dot_xr + ek_cross_yr[0],
            xr_vec[1] - ek[1] * ek_dot_xr + ek_cross_yr[1],
            xr_vec[2] - ek[2] * ek_dot_xr + ek_cross_yr[2],
        )
        ds_u = _vnorm(ds)
        dr_u = _vnorm(dr)
        if ds_u is None or dr_u is None:
            return None
        cang = max(-1.0, min(1.0, _vdot(ds_u, dr_u)))
        sgn = 1.0 if _vdot(ek, _vcross(ds_u, dr_u)) >= 0.0 else -1.0
        raw_cyc = sgn * math.acos(cang) / (2.0 * math.pi)
        prev = phw_state.get(sat)
        if prev is not None and 0.0 <= (t_s - prev[0]) <= 300.0:
            phw = raw_cyc + round(prev[1] - raw_cyc)
        else:
            phw = raw_cyc
        phw_state[sat] = (t_s, phw)
        return phw

    with open(obs_in, "r", encoding="ascii", errors="replace") as fin, open(obs_out, "w", encoding="ascii", errors="replace") as fout:
        in_hdr = True
        cur_t: Optional[float] = None
        skip_lines = 0
        for line in fin:
            if in_hdr:
                if len(line) >= 60 and line[60:80].strip() == "END OF HEADER":
                    tags = []
                    if do_i2:
                        tags.append("I2(IONEX+IGRF14)")
                    if do_phw:
                        tags.append("PHW(Wu1993)")
                    fout.write(f"PPK Studio HO pre-corrected: {' + '.join(tags):<31s}COMMENT\n")
                    fout.write(line)
                    in_hdr = False
                else:
                    fout.write(line)
                continue
            if skip_lines > 0:
                fout.write(line)
                skip_lines -= 1
                continue
            if line.startswith(">"):
                toks = line[1:].split()
                cur_t = None
                try:
                    ep_flag = int(toks[6]) if len(toks) > 6 else 0
                    ep_nsat = int(toks[7]) if len(toks) > 7 else 0
                    if ep_flag >= 2:
                        skip_lines = max(0, ep_nsat)
                    elif len(toks) >= 6:
                        cur_t = _dt_to_s2000(
                            dt.datetime(int(toks[0]), int(toks[1]), int(toks[2]), int(toks[3]), int(toks[4]))
                            + dt.timedelta(seconds=float(toks[5]))
                        )
                        ep_cnt += 1
                except ValueError:
                    cur_t = None
                fout.write(line)
                continue
            if cur_t is None or len(line) < 4:
                fout.write(line)
                continue
            sat_id = line[:3].upper()
            if sat_id[0] not in ("G", "E", "C", "R", "J"):
                fout.write(line)
                continue
            cols = _get_cols(sat_id)
            if not cols:
                fout.write(line)
                continue
            rs = _sat_pos_fast(sat_id, cur_t)
            if rs is None:
                fout.write(line)
                continue
            i2_fac = _i2_factor(sat_id, cur_t, rs) if do_i2 else None
            phw_val = _phw_cyc(sat_id, cur_t, rs) if do_phw else None
            if (i2_fac is None or i2_fac == 0.0) and phw_val is None:
                fout.write(line)
                continue
            if i2_fac is not None and i2_fac != 0.0 and sat_id[0] in ("G", "E"):
                i2_l1_mm = abs(i2_fac / (1575.42e6 ** 3)) * 1000.0
                i2_l1_sum += i2_l1_mm
                i2_l1_cnt += 1
                if i2_l1_mm > max_i2_l1_mm:
                    max_i2_l1_mm = i2_l1_mm
            if phw_val is not None and abs(phw_val) > max_abs_phw:
                max_abs_phw = abs(phw_val)

            nl = "\n" if line.endswith("\n") else ""
            body = line.rstrip("\r\n")
            chars = list(body)
            body_len = len(body)
            modified = False
            for idx, is_phase, fq in cols:
                pos = 3 + idx * 16
                if pos >= body_len:
                    break
                fld_end = min(pos + 16, body_len)
                val_str = body[pos : min(pos + 14, body_len)]
                if not val_str.strip():
                    continue
                try:
                    val = float(val_str)
                except ValueError:
                    continue
                if val == 0.0:
                    continue
                delta = 0.0
                if i2_fac is not None and i2_fac != 0.0:
                    i2_m = i2_fac / (fq * fq * fq)
                    delta += (i2_m * fq / _C_LIGHT) if is_phase else (-2.0 * i2_m)
                if is_phase and phw_val is not None:
                    delta -= phw_val
                if delta == 0.0:
                    continue
                new_val = val + delta
                formatted = f"{new_val:14.3f}"
                if len(formatted) != 14:
                    continue
                # Pad field to preserve LLI/SSI slots if present
                if fld_end < pos + 16:
                    while len(chars) < fld_end:
                        chars.append(" ")
                chars[pos : pos + 14] = list(formatted)
                modified = True
            fout.write(("".join(chars) + nl) if modified else line)

    res["applied_iono2"] = do_i2
    res["applied_phw"] = do_phw
    res["epochs"] = ep_cnt
    res["max_i2_l1_mm"] = round(max_i2_l1_mm, 3)
    res["mean_i2_l1_mm"] = round(i2_l1_sum / i2_l1_cnt, 3) if i2_l1_cnt else 0.0
    res["max_abs_phw_cyc"] = round(max_abs_phw, 4)
    if log_cb:
        parts = []
        if do_i2:
            parts.append(f"I2(L1) ka={res['mean_i2_l1_mm']:.2f}/max={res['max_i2_l1_mm']:.2f} mm")
        if do_phw:
            parts.append(f"PHW max|φ|={res['max_abs_phw_cyc']:.3f} cyc")
        log_cb(f"[HO {label}] {ep_cnt} epookkia esikorjattu: {', '.join(parts)}")
    return res


# ---------------------------------------------------------------------------
# PPK Solver (convbin + rnx2rtkp)
# ---------------------------------------------------------------------------
def _run_stream_proc(
    cmd: List[str],
    timeout: int,
    on_line: Optional[Callable[[str], None]] = None,
    prefix: str = "",
    cancel_token: Optional["_CancelToken"] = None,
    cwd: Optional[str] = None,
) -> Tuple[int, str]:
    if cancel_token is not None:
        cancel_token.check()
    kwargs: Dict[str, Any] = {
        "stdout": subprocess.PIPE,
        "stderr": subprocess.STDOUT,
        "bufsize": 0,
    }
    if cwd:
        kwargs["cwd"] = cwd
    if os.name == "nt":
        kwargs["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0)

    t_start = time.monotonic()
    proc = subprocess.Popen(cmd, **kwargs)
    if cancel_token is not None:
        cancel_token.register_proc(proc)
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
            if cancel_token is not None:
                cancel_token.check()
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
        if cancel_token is not None:
            cancel_token.check()
        rc = proc.wait(timeout=max(5, int(timeout - (time.monotonic() - t_start))))
        if cancel_token is not None:
            cancel_token.check()
    except BaseException:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        raise
    finally:
        if cancel_token is not None:
            cancel_token.unregister_proc(proc)
    return rc, "\n".join(tail_lines)


def _convert_rtcm3(
    src: pathlib.Path,
    out_path: pathlib.Path,
    is_nav: bool,
    convbin: str,
    tr_hint: str = "",
    log_cb: Optional[Callable[[str], None]] = None,
    cancel_token: Optional["_CancelToken"] = None,
    interval_s: Optional[int] = None,
) -> pathlib.Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    flag = "-n" if is_nav else "-o"
    cmd = [convbin, "-r", "rtcm3", flag, str(out_path)]
    if not is_nav and interval_s and interval_s > 0:
        cmd.extend(["-ti", str(int(interval_s))])
    tag_file = pathlib.Path(str(src) + ".tag")
    if tr_hint.strip() and not tag_file.is_file():
        cmd.extend(["-tr", *tr_hint.strip().split()])
    cmd.append(str(src))
    sz_mb = src.stat().st_size / (1024.0 * 1024.0) if src.is_file() else 0.0
    if log_cb:
        kind = "NAV" if is_nav else "OBS"
        ti_txt = f", {int(interval_s)} s harvennus" if (not is_nav and interval_s and interval_s > 0) else ""
        log_cb(f"[convbin] Muunnetaan {src.name} ({sz_mb:.1f} MB) -> {out_path.name} ({kind}{ti_txt})...")
    t0 = time.monotonic()
    rc, tail = _run_stream_proc(cmd, timeout=1800, on_line=log_cb, prefix="[convbin] ", cancel_token=cancel_token)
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


class _UserCancelledError(RuntimeError):
    """Raised when the user cancels a run from a confirmation dialog or Stop button."""


class _CancelToken:
    """Thread-safe cancellation flag with subprocess tracking and safe job-dir cleanup."""

    def __init__(self) -> None:
        self._event = threading.Event()
        self._lock = threading.Lock()
        self._procs: set[subprocess.Popen[Any]] = set()
        self._job_dirs: List[pathlib.Path] = []
        self._cleaned = False

    def is_cancelled(self) -> bool:
        return self._event.is_set()

    def check(self) -> None:
        if self._event.is_set():
            raise _UserCancelledError("Laskenta pysäytettiin käyttäjän toimesta.")

    def register_job_dir(self, path: pathlib.Path) -> None:
        with self._lock:
            if path not in self._job_dirs:
                self._job_dirs.append(path)

    def register_proc(self, proc: subprocess.Popen[Any]) -> None:
        kill_now = False
        with self._lock:
            if self._event.is_set():
                kill_now = True
            else:
                self._procs.add(proc)
        if kill_now:
            self._terminate_proc(proc)

    def unregister_proc(self, proc: subprocess.Popen[Any]) -> None:
        with self._lock:
            self._procs.discard(proc)

    @staticmethod
    def _terminate_proc(proc: subprocess.Popen[Any]) -> None:
        try:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=1.5)
                except Exception:
                    proc.kill()
        except Exception:
            pass

    def cancel(self) -> None:
        self._event.set()
        with self._lock:
            procs = list(self._procs)
        for p in procs:
            self._terminate_proc(p)

    def cleanup_job_dirs(self) -> List[str]:
        jobs_root = (WORK_DIR / "jobs").resolve()
        removed: List[str] = []
        with self._lock:
            if self._cleaned:
                return removed
            self._cleaned = True
            dirs = list(self._job_dirs)
        for d in dirs:
            try:
                rp = d.resolve()
                if rp != jobs_root and jobs_root in rp.parents and d.exists():
                    shutil.rmtree(d, ignore_errors=False)
                    removed.append(str(d))
            except Exception:
                shutil.rmtree(d, ignore_errors=True)
                if not d.exists():
                    removed.append(str(d))
        return removed


class _ConfirmGate:
    """Thread-safe per-job confirmation cache so each warning prompts only once."""

    def __init__(
        self,
        callback: Callable[[str, str], bool],
        choice_callback: Optional[Callable[[str, str, List[str]], int]] = None,
    ) -> None:
        self._cb = callback
        self._choice_cb = choice_callback
        self._lock = threading.Lock()
        self._cache: Dict[str, bool] = {}
        self._choice_cache: Dict[str, int] = {}

    def ask(self, key: str, title: str, message: str) -> bool:
        with self._lock:
            if key in self._cache:
                return self._cache[key]
            ans = bool(self._cb(title, message))
            self._cache[key] = ans
            return ans

    def ask_choice(self, key: str, title: str, message: str, options: List[str]) -> int:
        with self._lock:
            if key in self._choice_cache:
                return self._choice_cache[key]
            if self._choice_cb is None:
                return -1
            ans = int(self._choice_cb(title, message, options))
            self._choice_cache[key] = ans
            return ans


def _download_precise_with_confirm(
    prod_date: dt.date,
    req_tag: str,
    gate: Optional[_ConfirmGate],
    emit: Callable[[str], None],
    *,
    allow_prompt: bool = True,
    raise_without_gate: bool = True,
    has_inx_already: bool = False,
    for_ho_only: bool = False,
    need_bds: bool = False,
) -> Tuple[Optional[Dict[str, List[str]]], bool]:
    """Download Rapid/Final (or MGEX when need_bds=True) products with optional GUI confirmation on missing SP3/IONEX.

    Returns (dl_res_or_none, ionex_missing_confirmed).
    Raises _UserCancelledError if the user cancels, or the original exception when gate is None
    and raise_without_gate is True.
    """
    tag_lbl = f"{req_tag} MGEX" if need_bds else req_tag
    tag_key = "ho_products" if for_ho_only else f"products_{req_tag.lower()}"
    inx_key = "ionex_ho" if for_ho_only else f"ionex_{req_tag.lower()}"
    try:
        dl_res = download_precise_products(prod_date, req_tag, log_cb=emit, need_bds=need_bds)
    except Exception as exc:
        emit(f"⚠ [Tuotteet] {tag_lbl}-tuotteiden lataus epäonnistui ({exc})")
        if not allow_prompt:
            return None, False
        if gate is None:
            if raise_without_gate:
                raise
            return None, False
        if for_ho_only:
            title = "SP3/IONEX-tuotteet (I2/PHW) puuttuvat"
            msg = (
                f"SP3/IONEX-tuotteita (I2/PHW-korjauksille) ei voitu ladata päivälle {prod_date.isoformat()}:\n"
                f"{exc}\n\n"
                "Haluatko jatkaa ilman I2/PHW-esikorjauksia?"
            )
            cancel_msg = "Laskenta peruutettu: I2/PHW-tuotteet puuttuivat."
            cont_msg = "-> Jatketaan käyttäjän valinnan mukaan ilman I2/PHW-esikorjauksia."
        else:
            title = f"{tag_lbl}-tuotteet puuttuvat"
            msg = (
                f"{tag_lbl}-ratatietoja (SP3/IONEX) ei voitu ladata päivälle {prod_date.isoformat()}:\n"
                f"{exc}\n\n"
                f"Haluatko jatkaa ilman {tag_lbl}-tuotteita (käytetään Broadcast-efemeridejä)?"
            )
            cancel_msg = f"Laskenta peruutettu: {tag_lbl}-tuotteet puuttuivat."
            cont_msg = f"-> Jatketaan käyttäjän valinnan mukaan ilman {tag_lbl}-tuotteita (Broadcast)."
        ok = gate.ask(tag_key, title, msg)
        if not ok:
            raise _UserCancelledError(cancel_msg)
        emit(cont_msg)
        return None, False

    if allow_prompt and not dl_res["inx_files"] and not has_inx_already and gate is not None:
        if for_ho_only:
            title = "IONEX-tiedosto (I2) puuttuu"
            msg = (
                f"SP3-ratatiedosto löytyi, mutta IONEX-ionosfäärimallia (2. kertaluvun I2-korjaukselle) "
                f"ei vielä ole saatavilla päivälle {prod_date.isoformat()}.\n\n"
                "Haluatko jatkaa ilman I2-korjausta?"
            )
            cancel_msg = "Laskenta peruutettu: I2 IONEX puuttui."
            cont_msg = "-> Jatketaan käyttäjän valinnan mukaan ilman I2-korjausta."
        else:
            title = f"{req_tag} IONEX puuttuu"
            msg = (
                f"{req_tag}-SP3-ratatiedosto löytyi, mutta IONEX-ionosfäärimallia ei vielä ole saatavilla päivälle {prod_date.isoformat()}.\n\n"
                "Haluatko jatkaa ilman IONEX-tiedostoa?"
            )
            cancel_msg = f"Laskenta peruutettu: {req_tag} IONEX puuttui."
            cont_msg = f"-> Jatketaan käyttäjän valinnan mukaan ilman {req_tag} IONEX-tiedostoa."
        ok = gate.ask(inx_key, title, msg)
        if not ok:
            raise _UserCancelledError(cancel_msg)
        emit(cont_msg)
        return dl_res, True
    return dl_res, False


def _copy_clean_rinex_obs(
    src: pathlib.Path,
    dst: pathlib.Path,
    strip_ant_quotes: bool = False,
    thin_interval_s: Optional[int] = None,
    log_cb: Optional[Callable[[str], None]] = None,
) -> Tuple[int, int]:
    """Copy a RINEX 3 observation file, optionally stripping ANT quotes and thinning epochs to thin_interval_s."""
    dst.parent.mkdir(parents=True, exist_ok=True)
    kept = 0
    dropped = 0
    step = int(thin_interval_s) if (thin_interval_s and thin_interval_s > 0) else 0
    with open(src, "r", encoding="utf-8", errors="replace") as fin, open(dst, "w", encoding="utf-8") as fout:
        in_hdr = True
        keep_epoch = True
        saw_interval = False
        for line in fin:
            if in_hdr:
                if len(line) >= 60:
                    lbl = line[60:].strip()
                    if lbl == "RINEX VERSION / TYPE" and step > 0:
                        try:
                            rnx_ver = float(line[:9].strip())
                            if rnx_ver < 3.0:
                                if log_cb:
                                    log_cb(
                                        f"⚠ [Harvennus] {src.name} on RINEX {rnx_ver:.2f} (< 3.0) "
                                        "— automaattinen harvennus tuetaan vain RINEX 3.x:lle; kopioidaan sellaisenaan."
                                    )
                                step = 0
                        except ValueError:
                            pass
                    elif strip_ant_quotes and lbl == "ANT # / TYPE" and '"' in line[:60]:
                        ser_part = line[:20].replace('"', "").strip()[:20].ljust(20)
                        type_part = line[20:60].replace('"', "").strip()[:20].ljust(20)
                        line = ser_part + type_part + (" " * 20) + line[60:]
                    elif step > 0 and lbl == "INTERVAL":
                        line = f"{step:10.3f}".ljust(60) + line[60:]
                        saw_interval = True
                    elif lbl == "END OF HEADER":
                        if step > 0 and not saw_interval:
                            fout.write(f"{step:10.3f}".ljust(60) + "INTERVAL            \n")
                        in_hdr = False
                fout.write(line)
                continue
            if line.startswith(">"):
                if step > 0:
                    ps_ = line[1:].split()
                    if len(ps_) >= 6:
                        try:
                            sec_day = int(ps_[3]) * 3600.0 + int(ps_[4]) * 60.0 + float(ps_[5])
                            keep_epoch = abs(sec_day - round(sec_day / step) * step) < 0.15
                        except ValueError:
                            keep_epoch = True
                    else:
                        keep_epoch = True
                else:
                    keep_epoch = True
                if keep_epoch:
                    kept += 1
                else:
                    dropped += 1
            if keep_epoch:
                fout.write(line)
    if log_cb and step > 0:
        log_cb(f"[Harvennus] {src.name} -> {dst.name} ({step} s): säilytetty {kept}, ohitettu {dropped} epookkia.")
    return kept, dropped


def _prepare_ppk_inputs(
    params: Dict[str, Any],
    emit: Callable[[str], None],
    job_prefix: str = "",
) -> Dict[str, Any]:
    cancel_token: Optional[_CancelToken] = params.get("_cancel_token")
    if cancel_token is not None:
        cancel_token.check()
    explicit_dir = str(params.get("job_dir") or "").strip()
    if explicit_dir:
        job_dir = pathlib.Path(explicit_dir)
    else:
        stamp_dir = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        dir_name = f"{job_prefix}_{stamp_dir}" if job_prefix else stamp_dir
        job_dir = WORK_DIR / "jobs" / dir_name
    job_dir.mkdir(parents=True, exist_ok=True)
    if not explicit_dir and cancel_token is not None:
        cancel_token.register_job_dir(job_dir)
    emit(f"Työkansio: {job_dir}")
    rtklib_dir = params.get("rtklib_dir") or None

    rnx2rtkp = find_rtklib_binary("rnx2rtkp", rtklib_dir)
    if not rnx2rtkp:
        raise FileNotFoundError(
            "rnx2rtkp-työkalua ei löytynyt. Laita RTKLIB-binäärit bin/-kansioon tai PATHiin."
        )

    tr_hint = str(params.get("rtcm_time") or "").strip()
    if not tr_hint and params.get("rover_path"):
        rp_stem = pathlib.Path(str(params["rover_path"])).stem
        m_d = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", rp_stem)
        if m_d:
            tr_hint = f"{m_d.group(1)}/{m_d.group(2)}/{m_d.group(3)} 12:00:00"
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
        if len(base_obs_list) > 1:
            hdrs_b = [parse_rinex_header(p) for p in base_obs_list]
            mks_b = {(h.get("marker_name") or "").strip().upper() for h in hdrs_b}
            xyz0 = hdrs_b[0].get("approx_xyz")
            same_pos = all(
                xyz0 is not None
                and h.get("approx_xyz") is not None
                and math.dist(xyz0, h["approx_xyz"]) < 100.0
                for h in hdrs_b[1:]
            )
            if len(mks_b) == 1 and "" not in mks_b and same_pos:
                safe_mk = re.sub(r"[^A-Za-z0-9._-]+", "_", hdrs_b[0]["marker_name"]).strip("_") or "base"
                m_tag = re.search(r"([A-Z0-9]{4}\d{2}(?:SWE|FIN|NOR|DNK))", base_obs_list[0].name.upper())
                m_stem = m_tag.group(1) if m_tag else safe_mk
                m_ext = base_obs_list[0].suffix.lower()
                if m_ext not in (".rxo", ".rnx", ".obs"):
                    m_ext = ".rnx"
                merged_b = merge_rinex_obs_files(base_obs_list, job_dir / "base" / f"{m_stem}_merged{m_ext}", log_cb=emit)
                base_obs_list = [merged_b]
        base_obs = base_obs_list[0]
        base_hdr = parse_rinex_header(base_obs)
    else:
        rover_raw = pathlib.Path(str(params["rover_path"]).strip()).expanduser()
        if not rover_raw.is_file():
            raise FileNotFoundError(f"Rover-tiedostoa ei löydy: {rover_raw}")

        thin_30s = bool(params.get("thin_30s", False))
        if rover_raw.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
            if not convbin:
                raise FileNotFoundError("convbin-työkalua tarvitaan .rtcm3 -> RINEX -muunnokseen.")
            rover_obs = _convert_rtcm3(
                rover_raw, job_dir / (rover_raw.stem + ".obs"), False, convbin, tr_hint, log_cb=emit,
                cancel_token=cancel_token, interval_s=(30 if thin_30s else None),
            )
        else:
            emit(f"Valmistellaan rover-RINEX: {rover_raw.name}")
            prepared = prepare_rinex_file(rover_raw, job_dir / "rover")
            obs_cands = [p for p in prepared if not is_nav_file(p) and not is_ignored_file(p)]
            rover_obs = obs_cands[0] if obs_cands else prepared[0]
            if thin_30s and _detect_rinex_interval(rover_obs) < 29.5:
                thinned_p = job_dir / "rover" / f"{rover_obs.stem}_30s.obs"
                _copy_clean_rinex_obs(rover_obs, thinned_p, thin_interval_s=30, log_cb=emit)
                rover_obs = thinned_p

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
                        bp, job_dir / "base" / (bp.stem + ".obs"), False, convbin, tr_hint, log_cb=emit,
                        cancel_token=cancel_token,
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

        if len(base_obs_list) > 1:
            hdrs_b = [parse_rinex_header(p) for p in base_obs_list]
            mks_b = {(h.get("marker_name") or "").strip().upper() for h in hdrs_b}
            xyz0 = hdrs_b[0].get("approx_xyz")
            same_pos = all(
                xyz0 is not None
                and h.get("approx_xyz") is not None
                and math.dist(xyz0, h["approx_xyz"]) < 100.0
                for h in hdrs_b[1:]
            )
            if len(mks_b) == 1 and "" not in mks_b and same_pos:
                safe_mk = re.sub(r"[^A-Za-z0-9._-]+", "_", hdrs_b[0]["marker_name"]).strip("_") or "base"
                m_tag = re.search(r"([A-Z0-9]{4}\d{2}(?:SWE|FIN|NOR|DNK))", base_obs_list[0].name.upper())
                m_stem = m_tag.group(1) if m_tag else safe_mk
                m_ext = base_obs_list[0].suffix.lower()
                if m_ext not in (".rxo", ".rnx", ".obs"):
                    m_ext = ".rnx"
                merged_b = merge_rinex_obs_files(base_obs_list, job_dir / "base" / f"{m_stem}_merged{m_ext}", log_cb=emit)
                base_obs_list = [merged_b]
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
                        np_p, job_dir / "nav" / (np_p.stem + ".nav"), True, convbin, tr_hint, log_cb=emit,
                        cancel_token=cancel_token,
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

    confirm_gate: Optional[_ConfirmGate] = params.get("_confirm_gate")
    skip_prod_dl_tags = {str(t).lower() for t in (params.get("_skip_prod_dl_tags") or ())}
    failed_prod_tags: set[str] = set(skip_prod_dl_tags)
    sys_set_req = _parse_sys_set(str(params.get("systems") or "G,E"))
    need_bds = "C" in sys_set_req
    products_mode = str(params.get("products_mode") or "Broadcast (vakio)")
    if products_mode.startswith("Rapid") or products_mode.startswith("Final"):
        req_tag = "Final" if products_mode.startswith("Final") else "Rapid"
        if ov_t1 and ov_t2 and ov_t2 >= ov_t1:
            prod_dt = (ov_t1 + (ov_t2 - ov_t1) / 2).date()
        elif r_t1 and r_t2 and r_t2 >= r_t1:
            prod_dt = (r_t1 + (r_t2 - r_t1) / 2).date()
        else:
            prod_dt = (ov_t1 or r_t1 or dt.datetime.now(dt.timezone.utc)).date()
        has_sp3_already = any(
            is_precise_orbit_file(p) and (not need_bds or "C" in _detect_sp3_constellations(p))
            for p in nav_list
        )
        has_inx_already = any(is_ionex_file(p) for p in nav_list)
        if not (has_sp3_already and has_inx_already) and req_tag.lower() not in skip_prod_dl_tags:
            dl_res, inx_missing_ok = _download_precise_with_confirm(
                prod_dt,
                req_tag,
                confirm_gate,
                emit,
                allow_prompt=True,
                has_inx_already=has_inx_already,
                need_bds=need_bds,
            )
            if dl_res is None:
                failed_prod_tags.add(req_tag.lower())
            else:
                if inx_missing_ok:
                    failed_prod_tags.add(f"ionex_{req_tag.lower()}")
                existing_set = {str(p) for p in nav_list}
                for fp in dl_res["sp3_files"] + dl_res["inx_files"] + dl_res.get("obx_files", []):
                    if fp not in existing_set:
                        nav_list.append(pathlib.Path(fp))
                        existing_set.add(fp)

    has_sp3 = any(is_precise_orbit_file(p) for p in nav_list)
    has_inx = any(is_ionex_file(p) for p in nav_list)
    sateph_opt = "precise" if has_sp3 else "brdc"

    atmo_choice = str(params.get("atmo_mode") or "Auto")
    if atmo_choice.startswith("IONEX"):
        if has_inx:
            ionoopt, tropopt = "ionex-tec", "saas"
        else:
            emit("[VAROITUS] IONEX-tiedostoa ei ollut saatavilla; käytetään brdc + saas.")
            ionoopt, tropopt = "brdc", "saas"
    elif atmo_choice.startswith("Pitkä"):
        ionoopt, tropopt = "est-stec", "est-ztd"
    elif atmo_choice.startswith("Iono-free + ZTD + Grad"):
        ionoopt, tropopt = "dual-freq", "est-ztdgrad"
    elif atmo_choice.startswith("Iono-free + ZTD"):
        ionoopt, tropopt = "dual-freq", "est-ztd"
    elif atmo_choice.startswith("Iono-free"):
        ionoopt, tropopt = "dual-freq", "saas"
    elif atmo_choice.startswith("Lyhyt"):
        ionoopt, tropopt = "brdc", "saas"
    else:
        if has_inx and baseline_km < 60.0:
            ionoopt, tropopt = "ionex-tec", "saas"
        elif baseline_km >= 60.0 and dur_s >= 900.0:
            ionoopt, tropopt = "dual-freq", "saas"
        elif baseline_km >= 25.0 and dur_s >= 900.0 and not has_inx:
            ionoopt, tropopt = "dual-freq", "saas"
        else:
            ionoopt, tropopt = "brdc", "saas"

    freq_raw = str(params.get("frequency") or "l1+l2").strip().lower()
    freq_opt = freq_raw if freq_raw in ("l1", "l1+l2", "l1+l2+l5", "l1+l2+l5+l6") else "l1+l2"
    if need_bds and freq_opt == "l1+l2+l5":
        freq_opt = "l1+l2+l5+l6"
        emit("[RINEX] BeiDou (C): käytetään taajuusvalintaa l1+l2+l5+l6 (B1I/B3I + B2a/B2b/B2I kaikille tukiasemille).")
    pos_raw = str(params.get("posmode") or "static").strip().lower()
    pos_opt = pos_raw if pos_raw in ("static", "kinematic") else "static"

    use_atx = bool(params.get("use_atx", True))
    custom_atx_raw = str(params.get("atx_path") or "").strip()
    custom_atx_missing = False
    igs20_errs: List[str] = []
    igs20_path = ensure_igs20_atx(
        log_cb=emit if (use_atx or sateph_opt == "precise") else None,
        download=(sateph_opt == "precise"),
        err_out=igs20_errs,
    )
    fallback_atx = igs20_path or find_antenna_atx(None)
    if sateph_opt == "precise" and igs20_path is None and confirm_gate is not None:
        igs_reason = igs20_errs[0] if igs20_errs else "Tiedostoa ei löytynyt eikä lataus onnistunut."
        fb_name = pathlib.Path(fallback_atx).name if fallback_atx else "ei antennikalibrointia"
        ok = confirm_gate.ask(
            "igs20_atx",
            "igs20.atx-kalibrointi puuttuu",
            f"Virallista igs20.atx-tiedostoa ei voitu ladata:\n{igs_reason}\n\n"
            f"Haluatko jatkaa varatiedostolla ({fb_name})?",
        )
        if not ok:
            raise _UserCancelledError("Laskenta peruutettu: igs20.atx puuttui.")
        emit(f"-> Jatketaan käyttäjän valinnan mukaan ilman igs20.atx-tiedostoa ({fb_name}).")
    sat_atx_path = fallback_atx if (use_atx or sateph_opt == "precise") else None

    if not use_atx:
        atx_path = None
    elif custom_atx_raw:
        custom_atx_file = pathlib.Path(custom_atx_raw).expanduser()
        if custom_atx_file.is_file():
            atx_path = str(custom_atx_file)
        else:
            custom_atx_missing = True
            atx_path = fallback_atx
    else:
        atx_path = fallback_atx

    systems = str(params.get("systems") or "G,E")
    elev_mask = str(params.get("elev_mask") or "15")
    use_vmf3 = bool(params.get("use_vmf3", False))
    use_otl = bool(params.get("use_otl", False))
    use_spole = bool(params.get("use_spole", False))
    use_iono2 = bool(params.get("use_iono2", False))
    use_phw = bool(params.get("use_phw", False))
    use_l1l2_avg = bool(params.get("use_l1l2_avg", False))

    atx_log_label = "pois (valinnainen)" if not use_atx else (pathlib.Path(atx_path).name if atx_path else "ei")
    sat_atx_label = pathlib.Path(sat_atx_path).name if sat_atx_path else "ei"
    trop_model_req = str(params.get("trop_model") or "VMF3 (TU Wien)")
    vmf_log_label = f"+MEPS(2.5km)" if (use_vmf3 and trop_model_req.startswith("MEPS")) else ("+VMF3(V3GR)" if use_vmf3 else "")
    otl_log_label = "+OTL(FES2014b)" if use_otl else ""
    spole_log_label = "+spole(ERP)" if use_spole else ""
    ho_log_label = ("+I2" if use_iono2 else "") + ("+PHW" if use_phw else "")
    emit(
        f"Asetukset: kantaväli={baseline_km:.2f} km · kesto={dur_s/60.0:.1f} min · "
        f"mode={pos_opt} · sys={systems} · freq={freq_opt} · sateph={sateph_opt} · "
        f"{ionoopt}+{tropopt}{vmf_log_label}{otl_log_label}{spole_log_label}{ho_log_label} · "
        f"mask={elev_mask}° · ATX={atx_log_label} (PCV={'on' if use_atx else 'off'}, SAT={sat_atx_label})"
    )

    if custom_atx_missing:
        emit(
            f"⚠ VAROITUS: Valittua antennikalibrointitiedostoa '{custom_atx_raw}' ei löydy! "
            f"Käytetään oletusta: {pathlib.Path(atx_path).name if atx_path else 'ei mitään'}."
        )

    rover_ant_type = re.sub(r"[\s\"]+", " ", str(rover_hdr.get("antenna") or "")).strip()
    base_ant_type = re.sub(r"[\s\"]+", " ", str(base_hdr.get("antenna") or "")).strip()
    if rover_ant_type == "*":
        rover_ant_type = ""
    if base_ant_type == "*":
        base_ant_type = ""

    if not use_atx:
        emit("Antennikalibrointi (.atx): pois käytöstä (valinnainen) — PCO/PCV-korjauksia ei käytetä.")
    else:
        base_ant_chk = check_antenna_in_atx(base_ant_type, atx_path)
        if base_ant_chk["status"] == "missing":
            emit(
                f"⚠ VAROITUS: Tukiaseman antennia '{base_ant_chk['ant']}' EI LÖYDY tiedostosta "
                f"{pathlib.Path(atx_path).name if atx_path else 'ATX'}! PCO/PCV jää pois (voi aiheuttaa 5–20 cm korkeusvirheen)."
            )
        elif base_ant_chk["status"] == "radome_fallback":
            emit(
                f"⚠ HUOM: Tukiaseman antennikupua '{base_ant_chk['ant']}' ei löydy .atx-tiedostosta -> "
                f"RTKLIB käyttää mallia ilman kupua ('{base_ant_chk['matched']}')."
            )
        elif base_ant_chk["status"] == "no_atx":
            emit("⚠ VAROITUS: Antennikalibrointitiedostoa (.atx) ei löydy! Tukiaseman PCO/PCV jää pois.")
        l5_missing_items: List[str] = []
        l5_missing_keys: List[str] = []
        if "l5" in freq_opt.lower() and base_ant_chk["status"] in ("exact", "radome_fallback"):
            miss_b = base_ant_chk.get("missing_l5") or ([] if base_ant_chk.get("has_g05", True) else ["G05"])
            if miss_b:
                m_str = "/".join(miss_b)
                emit(
                    f"⚠ VAROITUS: Tukiaseman antennilta '{base_ant_chk['matched']}' puuttuu {m_str} (L5/E5a) -kalibrointi "
                    f"tiedostosta {pathlib.Path(atx_path).name}! IF_125-vaihe kytketään automaattisesti pois tälle kaistalle "
                    f"(turvallinen palautus IF_12 + 3f MW -tilaan tai vaihto l1+l2)."
                )
                l5_missing_items.append(f"• Tukiasema ({base_obs.name}): {base_ant_chk['matched']} — puuttuu {m_str}")
                l5_missing_keys.append(f"B:{base_ant_chk['matched']}:{m_str}")

        rov_ant_chk = check_antenna_in_atx(rover_ant_type, atx_path)
        if rov_ant_chk["status"] == "missing":
            emit(
                f"⚠ VAROITUS: Roverin antennia '{rov_ant_chk['ant']}' EI LÖYDY .atx-tiedostosta (PCO/PCV = 0)."
            )
        elif rov_ant_chk["status"] == "radome_fallback":
            emit(
                f"⚠ HUOM: Roverin antennikupua '{rov_ant_chk['ant']}' ei löydy .atx-tiedostosta -> "
                f"käytetään mallia '{rov_ant_chk['matched']}'."
            )
        if "l5" in freq_opt.lower() and rov_ant_chk["status"] in ("exact", "radome_fallback"):
            miss_r = rov_ant_chk.get("missing_l5") or ([] if rov_ant_chk.get("has_g05", True) else ["G05"])
            if miss_r:
                m_str = "/".join(miss_r)
                emit(
                    f"⚠ VAROITUS: Roverin antennilta '{rov_ant_chk['matched']}' puuttuu {m_str} (L5/E5a) -kalibrointi! "
                    f"IF_125-vaihe kytketään automaattisesti pois tälle kaistalle."
                )
                l5_missing_items.append(f"• Rover ({rover_obs.name}): {rov_ant_chk['matched']} — puuttuu {m_str}")
                l5_missing_keys.append(f"R:{rov_ant_chk['matched']}:{m_str}")

        if l5_missing_items and confirm_gate is not None and not params.get("_suppress_l5_prompt"):
            atx_lbl = pathlib.Path(atx_path).name if atx_path else ".atx"
            dlg_msg = (
                f"Valittu taajuustila on {freq_opt}, mutta L5/E5a-antennikalibrointia ei löytynyt "
                f"tiedostosta {atx_lbl}:\n\n"
                + "\n".join(l5_missing_items)
                + "\n\nIlman G05/E05-kalibrointia suora L5-vaiheratkaisu (IF_125/IF_15) voi aiheuttaa "
                "10–16 cm korkeusvirheen.\n\nMiten haluat toimia?"
            )
            choice = confirm_gate.ask_choice(
                "missing_l5:" + "|".join(sorted(l5_missing_keys)),
                "L5/E5a-antennikalibrointi puuttuu",
                dlg_msg,
                [
                    "Vaihda tilaan l1+l2 (suositus)",
                    "Jatka ilman IF_125 (IF_12 + 3f MW)",
                    "Peruuta",
                ],
            )
            if choice == 0:
                freq_opt = "l1+l2"
                emit("→ Käyttäjän valinta: vaihdettiin turvallisesti tilaan l1+l2.")
            elif choice == 1:
                emit("→ Käyttäjän valinta: jatketaan tilassa l1+l2+l5 ilman IF_125-vaihetta (IF_12 + 3f MW/EWL/GFIF).")
            else:
                raise _UserCancelledError("Laskenta peruutettiin: L5/E5a-antennikalibrointi puuttuu.")

    frame_transform: Optional[Dict[str, Any]] = None
    auto_frame = bool(params.get("auto_frame", True))
    if sateph_opt == "precise" and auto_frame:
        sp3_frame, sp3_epsg, sp3_tok = _detect_sp3_frame(nav_list, log_cb=emit)
        obs_dt = ov_t1 or r_t1 or dt.datetime.now(dt.timezone.utc)
        obs_epoch = obs_dt.year + (obs_dt.timetuple().tm_yday - 0.5) / 365.25

        # Prefer official daily EPN combined SINEX (ITRF2020 @ obs day) for BKG stations
        # instead of RINEX APPROX POSITION XYZ (which can be decades stale across Europe).
        used_epn_snx = False
        in_bkg_dir = any(p.name.lower() == "bkg" for p in base_obs.parents)
        in_swepos_dir = any(p.name.lower() == "swepos" for p in base_obs.parents)
        is_swepos_hdr = (not in_bkg_dir) and (
            "SWEPOS" in str(base_hdr.get("agency") or "").upper()
            or "SWEREF" in " ".join(base_hdr.get("frame_comments") or []).upper()
        )
        is_bkg_obs = in_bkg_dir or (
            not in_swepos_dir
            and not is_swepos_hdr
            and bool(re.match(r"^[A-Z0-9]{9}_[RS]_\d{11}_01D_", base_obs.name.upper()))
        )
        if is_bkg_obs and sp3_epsg == "EPSG:9988":
            st4 = (base_obs.name[:4] or str(base_hdr.get("marker_name") or "")[:4]).strip().upper()
            snx_ok = False
            ngl_err = ""
            coord_fail_reason = ""
            try:
                snx_map = bkg_fetch_epn_snx_coords(obs_dt.year, obs_dt.timetuple().tm_yday, log_cb=emit)
                snx_ok = bool(snx_map)
                snx_xyz = snx_map.get(st4)
                coord_src = "EPN_SNX"
                coord_label = f"EPN SINEX ({st4} -> {sp3_frame} @ {obs_dt.strftime('%Y-%m-%d')})"
                if not snx_xyz:
                    try:
                        ngl_xyz = ngl_fetch_igs20_coord(st4, obs_epoch, log_cb=emit)
                    except Exception as ngl_exc:
                        ngl_err = str(ngl_exc)
                        ngl_xyz = None
                    if ngl_xyz:
                        snx_xyz = ngl_xyz
                        coord_src = "NGL_IGS20"
                        coord_label = f"NGL IGS20 ({st4} -> {sp3_frame} @ {obs_epoch:.3f})"
                    elif not snx_ok:
                        coord_fail_reason = (
                            f"EPN SINEX ({obs_dt.strftime('%Y-%m-%d')}) ei ollut saatavilla"
                            + (f" eikä NGL IGS20 ({st4}): {ngl_err}" if ngl_err else f" eikä NGL IGS20 ({st4}) palauttanut koordinaattia.")
                        )
                    else:
                        coord_fail_reason = (
                            f"Asemaa {st4} ei löytynyt EPN SINEX-tiedostosta"
                            + (f" eikä NGL IGS20 -haku onnistunut: {ngl_err}" if ngl_err else " eikä NGL IGS20 -aikasarjasta.")
                        )
                if snx_xyz:
                    de_h = float(base_hdr["delta_hen"][1]) if use_delta_h else 0.0
                    dn_h = float(base_hdr["delta_hen"][2]) if use_delta_h else 0.0
                    new_ref = apply_enu_offset_to_ecef(snx_xyz[0], snx_xyz[1], snx_xyz[2], de_h, dn_h, total_dh)
                    de_s, dn_s, du_s = ecef_diff_to_enu(ref_xyz[0], ref_xyz[1], ref_xyz[2], *new_ref)
                    ref_xyz = new_ref
                    frame_transform = {
                        "frame": sp3_frame,
                        "target_frame": sp3_frame,
                        "target_epsg": sp3_epsg,
                        "sp3_token": sp3_tok,
                        "epoch": obs_epoch,
                        "source": coord_src,
                    }
                    used_epn_snx = True
                    emit(
                        f"[Kehys] {coord_label}: "
                        f"tarkka koordinaatti haettu (korjaus RINEX-otsikosta dE={de_s:+.3f} m, dN={dn_s:+.3f} m, dU={du_s:+.3f} m)."
                    )
            except Exception as exc:
                coord_fail_reason = str(exc)
                emit(f"⚠ [Kehys] Tarkka koordinaattihaku epäonnistui ({exc}); jatketaan normaalilla kehystunnistuksella.")
            if not used_epn_snx and confirm_gate is not None:
                c_key = "bkg_coord_net" if (not snx_ok and ngl_err) else f"bkg_coord_{st4}"
                c_reason = coord_fail_reason or f"Tarkkaa koordinaattia ei saatu asemalle {st4}."
                emit(f"⚠ [Kehys] {c_reason}")
                ok = confirm_gate.ask(
                    c_key,
                    "Tarkka tukiasemakoordinaatti puuttuu",
                    f"EPN SINEX / NGL IGS20 -koordinaattia ei voitu hakea:\n{c_reason}\n\n"
                    "Haluatko jatkaa RINEX-otsikon APPROX POSITION XYZ -koordinaatilla "
                    "(voi olla vanhentunut ja aiheuttaa useiden senttien virheen)?",
                )
                if not ok:
                    raise _UserCancelledError(f"Laskenta peruutettu: tarkka koordinaatti puuttui ({st4}).")
                emit(f"-> Jatketaan käyttäjän valinnan mukaan RINEX-otsikon koordinaatilla ({st4}).")

        local_frame = None if used_epn_snx else _detect_local_frame(base_obs, base_hdr)
        if local_frame:
            proj_st = find_proj_status()
            if not proj_st["engine"]:
                emit(
                    f"⚠ [Kehys] pyproj puuttuu — {local_frame} -> SP3-kehysmuunnos ohitettiin! "
                    f"(Pitkillä kantaväleillä tämä voi aiheuttaa useiden senttien virheen.)"
                )
            else:
                try:
                    itrf_xyz = _transform_xyz_points_nkg(
                        [ref_xyz],
                        local_frame,
                        to_itrf=True,
                        epoch=obs_epoch,
                        target_epsg=sp3_epsg,
                        log_cb=emit,
                    )[0]
                    de_f, dn_f, du_f = ecef_diff_to_enu(ref_xyz[0], ref_xyz[1], ref_xyz[2], *itrf_xyz)
                    ref_xyz = itrf_xyz
                    frame_transform = {
                        "frame": local_frame,
                        "target_frame": sp3_frame,
                        "target_epsg": sp3_epsg,
                        "sp3_token": sp3_tok,
                        "epoch": obs_epoch,
                    }
                    emit(
                        f"[Kehys] NKG2020 ({local_frame} -> {sp3_frame} [{sp3_tok}] @ {obs_epoch:.4f}, pyproj): "
                        f"tukiasema muunnettu .sp3-kehykseen (dE={de_f:+.3f} m, dN={dn_f:+.3f} m, dU={du_f:+.3f} m)."
                    )
                except Exception as exc:
                    emit(f"⚠ [Kehys] Automaattinen NKG2020-muunnos epäonnistui ({exc}); jatketaan otsikkokehyksessä.")
                    if confirm_gate is not None:
                        ok = confirm_gate.ask(
                            "proj_grids",
                            "NKG2020 / PROJ-gridi puuttuu",
                            f"NKG2020-kehysmuunnosta ({local_frame} -> {sp3_frame}) ei voitu tehdä:\n{exc}\n\n"
                            "Haluatko jatkaa otsikkokehyksessä (pitkillä kantaväleillä tämä voi aiheuttaa useiden senttien virheen)?",
                        )
                        if not ok:
                            raise _UserCancelledError("Laskenta peruutettu: NKG2020 / PROJ-gridi puuttui.")
                        emit("-> Jatketaan käyttäjän valinnan mukaan otsikkokehyksessä.")

    vmf_file: Optional[str] = None
    if use_vmf3:
        trop_model = str(params.get("trop_model") or "VMF3 (TU Wien)")
        t1_cands = [t for t in (ov_t1, r_t1, b_t1) if t is not None]
        t2_cands = [t for t in (ov_t2, r_t2, b_t2) if t is not None]
        vmf_t1 = min(t1_cands) if t1_cands else None
        vmf_t2 = max(t2_cands) if t2_cands else None
        r_xyz_v = rover_hdr.get("approx_xyz")
        xyz_ok = (r_xyz_v is not None and len(r_xyz_v) == 3
                  and all(math.isfinite(v) for v in r_xyz_v)
                  and math.sqrt(sum(v*v for v in r_xyz_v)) >= 3.0e6)
        vmf_reason = ""
        if vmf_t1 is None or vmf_t2 is None:
            vmf_reason = "Havaintoaikaväli puuttuu."
            emit("⚠ [Säämalli] Havaintoaikaväli puuttuu -> käytetään Saastamoista.")
        elif not xyz_ok:
            vmf_reason = "Roverin likimääräiset koordinaatit puuttuvat."
            emit("⚠ [Säämalli] Roverin likimääräiset koordinaatit puuttuvat -> käytetään Saastamoista.")
        else:
            r_xyz_t = (float(r_xyz_v[0]), float(r_xyz_v[1]), float(r_xyz_v[2]))
            vmf_errs: List[str] = []
            if trop_model.startswith("MEPS"):
                vmf_file = write_meps_station_file(
                    job_dir / "vmf_trop.dat", vmf_t1, vmf_t2,
                    r_xyz_t, ref_xyz, log_cb=emit, err_out=vmf_errs,
                )
            elif trop_model.startswith("Auto"):
                vmf_file = write_vmf3_station_file(
                    job_dir / "vmf_trop.dat", vmf_t1, vmf_t2,
                    r_xyz_t, ref_xyz, log_cb=emit, err_out=vmf_errs,
                )
                if vmf_file is None:
                    emit("-> [Auto] VMF3 ei saatavilla, kokeillaan MEPS 2.5 km (MET Norway)...")
                    vmf_errs_m: List[str] = []
                    vmf_file = write_meps_station_file(
                        job_dir / "vmf_trop.dat", vmf_t1, vmf_t2,
                        r_xyz_t, ref_xyz, log_cb=emit, err_out=vmf_errs_m,
                    )
                    if vmf_file is None and vmf_errs_m:
                        vmf_errs.extend(vmf_errs_m)
            else:
                vmf_file = write_vmf3_station_file(
                    job_dir / "vmf_trop.dat", vmf_t1, vmf_t2,
                    r_xyz_t, ref_xyz, log_cb=emit, err_out=vmf_errs,
                )
            if vmf_file is None:
                vmf_reason = "; ".join(vmf_errs) if vmf_errs else "Säätaulukon luonti epäonnistui."
        if vmf_file is None and confirm_gate is not None:
            ok = confirm_gate.ask(
                "vmf3",
                "Säämalli puuttuu",
                f"Valittua säämallia ({trop_model}) ei voitu käyttää:\n{vmf_reason}\n\n"
                "Haluatko jatkaa ilman säämallia (käytetään Saastamoista)?",
            )
            if not ok:
                raise _UserCancelledError("Laskenta peruutettu: säämalli puuttui.")
            emit("-> Jatketaan käyttäjän valinnan mukaan ilman säämallia (Saastamoinen).")

    blq_file: Optional[str] = None
    if use_otl:
        r_xyz_o = rover_hdr.get("approx_xyz")
        r_ok = (
            r_xyz_o is not None
            and len(r_xyz_o) == 3
            and all(math.isfinite(v) for v in r_xyz_o)
            and math.sqrt(sum(v * v for v in r_xyz_o)) >= 3.0e6
        )
        r_xyz_use = (float(r_xyz_o[0]), float(r_xyz_o[1]), float(r_xyz_o[2])) if r_ok else (0.0, 0.0, 0.0)
        otl_dl_errs: List[str] = []
        blq_file = write_otl_blq_file(
            job_dir / "otl.blq",
            str(rover_hdr.get("marker_name") or ""),
            r_xyz_use,
            str(base_hdr.get("marker_name") or ""),
            ref_xyz,
            log_cb=emit,
            dl_err_out=otl_dl_errs,
        )
        if blq_file is None and otl_dl_errs and confirm_gate is not None:
            ok = confirm_gate.ask(
                "otl_blq",
                "OTL-merivuorovesitiedosto puuttuu",
                f"EPN_FES2014b.BLQ-tiedostoa ei voitu ladata tai lukea:\n{otl_dl_errs[0]}\n\n"
                "Haluatko jatkaa ilman OTL-merivuorovesikorjausta (käytetään pelkkää solid-vuorovettä)?",
            )
            if not ok:
                raise _UserCancelledError("Laskenta peruutettu: OTL-tiedosto puuttui.")
            emit("-> Jatketaan käyttäjän valinnan mukaan pelkällä solid-vuorovedellä.")

    erp_file: Optional[str] = None
    if use_spole:
        if ov_t1 and ov_t2 and ov_t2 >= ov_t1:
            erp_dt = (ov_t1 + (ov_t2 - ov_t1) / 2).date()
        elif r_t1 and r_t2 and r_t2 >= r_t1:
            erp_dt = (r_t1 + (r_t2 - r_t1) / 2).date()
        else:
            erp_dt = (ov_t1 or r_t1 or dt.datetime.now(dt.timezone.utc)).date()
        erp_errs: List[str] = []
        erp_mode = "Final" if products_mode.startswith("Final") else "Rapid"
        try:
            if erp_mode.lower() not in failed_prod_tags:
                erp_file = download_erp_file(erp_dt, erp_mode, log_cb=emit, err_out=erp_errs)
        except Exception as exc:
            erp_errs.append(str(exc))
            emit(f"⚠ [ERP] Napavuorovesitiedoston lataus epäonnistui ({exc}) -> spole ohitetaan.")
        if erp_file is None and erp_mode.lower() not in failed_prod_tags and confirm_gate is not None:
            erp_reason = erp_errs[0] if erp_errs else f"ERP-tiedostoa ei löytynyt päivälle {erp_dt.isoformat()}."
            ok = confirm_gate.ask(
                "erp",
                "ERP-tiedosto (pole tide) puuttuu",
                f"Napavuorovesitiedostoa (ERP) ei voitu hakea:\n{erp_reason}\n\n"
                "Haluatko jatkaa ilman pole tide (spole) -korjausta?",
            )
            if not ok:
                raise _UserCancelledError("Laskenta peruutettu: ERP-tiedosto puuttui.")
            emit("-> Jatketaan käyttäjän valinnan mukaan ilman pole tide (spole) -korjausta.")

    rover_obs_run = rover_obs
    base_obs_run = base_obs
    iono2_used = False
    phw_used = False
    if use_iono2 or use_phw:
        sp3_for_ho = [p for p in nav_list if is_precise_orbit_file(p)]
        inx_for_ho = [p for p in nav_list if is_ionex_file(p)]
        if (not sp3_for_ho) or (use_iono2 and not inx_for_ho):
            if ov_t1 and ov_t2 and ov_t2 >= ov_t1:
                ho_dt = (ov_t1 + (ov_t2 - ov_t1) / 2).date()
            elif r_t1 and r_t2 and r_t2 >= r_t1:
                ho_dt = (r_t1 + (r_t2 - r_t1) / 2).date()
            else:
                ho_dt = (ov_t1 or r_t1 or dt.datetime.now(dt.timezone.utc)).date()
            ho_mode = "Final" if products_mode.startswith("Final") else "Rapid"
            if ho_mode.lower() not in failed_prod_tags and not (
                sp3_for_ho and f"ionex_{ho_mode.lower()}" in failed_prod_tags
            ):
                ho_dl, ho_inx_missing_ok = _download_precise_with_confirm(
                    ho_dt,
                    ho_mode,
                    confirm_gate,
                    emit,
                    allow_prompt=True,
                    raise_without_gate=False,
                    has_inx_already=bool(inx_for_ho) or (not use_iono2),
                    for_ho_only=True,
                    need_bds=need_bds,
                )
                if ho_dl is None:
                    failed_prod_tags.add(ho_mode.lower())
                    emit("⚠ [HO] SP3/IONEX-tuotteita ei voitu ladata -> I2/PHW ohitetaan.")
                else:
                    if ho_inx_missing_ok:
                        failed_prod_tags.add(f"ionex_{ho_mode.lower()}")
                    if not sp3_for_ho:
                        sp3_for_ho = [pathlib.Path(x) for x in ho_dl["sp3_files"]]
                    if use_iono2 and not inx_for_ho:
                        inx_for_ho = [pathlib.Path(x) for x in ho_dl["inx_files"]]
        if sp3_for_ho and (not use_iono2 or inx_for_ho or use_phw):
            try:
                sp3_orbits = _parse_sp3_orbits(sp3_for_ho)
                gim_obj = _parse_ionex_gim(inx_for_ho) if (use_iono2 and inx_for_ho) else None
                if use_iono2 and gim_obj is None:
                    emit("⚠ [HO] IONEX GIM puuttuu tai on virheellinen -> 2. kertaluvun ionosfäärikorjaus (I2) ohitetaan.")
                do_i2_now = bool(use_iono2 and gim_obj is not None and sp3_orbits)
                do_phw_now = bool(use_phw and sp3_orbits)
                if do_i2_now or do_phw_now:
                    r_xyz_h = rover_hdr.get("approx_xyz")
                    r_ok_h = (
                        r_xyz_h is not None
                        and len(r_xyz_h) == 3
                        and all(math.isfinite(v) for v in r_xyz_h)
                        and math.sqrt(sum(v * v for v in r_xyz_h)) >= 3.0e6
                    )
                    r_xyz_ho = (float(r_xyz_h[0]), float(r_xyz_h[1]), float(r_xyz_h[2])) if r_ok_h else ref_xyz
                    rov_out = job_dir / "ho_corr" / "rover" / rover_obs.name
                    bas_out = job_dir / "ho_corr" / "base" / base_obs.name
                    st_r = apply_rinex3_ho_corrections(
                        rover_obs, rov_out, r_xyz_ho, sp3_orbits, gim_obj,
                        use_iono2=do_i2_now, use_phw=do_phw_now, log_cb=emit, label="Rover",
                    )
                    st_b = apply_rinex3_ho_corrections(
                        base_obs, bas_out, ref_xyz, sp3_orbits, gim_obj,
                        use_iono2=do_i2_now, use_phw=do_phw_now, log_cb=emit, label="Base",
                    )
                    if (st_r["applied_iono2"] or st_r["applied_phw"]) and (st_b["applied_iono2"] or st_b["applied_phw"]):
                        rover_obs_run = rov_out
                        base_obs_run = bas_out
                        iono2_used = bool(st_r["applied_iono2"] and st_b["applied_iono2"])
                        phw_used = bool(st_r["applied_phw"] and st_b["applied_phw"])
            except Exception as exc:
                emit(f"⚠ [HO] RINEX-esikorjaus epäonnistui ({exc}) -> käytetään alkuperäisiä havaintoja.")

    tide_parts = ["solid"]
    if blq_file:
        tide_parts.append("otl")
    if erp_file:
        tide_parts.append("spole")
    tidecorr_str = "+".join(tide_parts)

    rov_rnxopts: List[str] = []
    base_rnxopts: List[str] = []
    rov_g2 = _detect_gps_l2_rnxopt(rover_obs)
    base_g2 = _detect_gps_l2_rnxopt(base_obs)
    if rov_g2:
        rov_rnxopts.append(rov_g2)
        emit(f"[RINEX] Rover GPS L2: ensisijainen L2-koodi tyhjä -> asetetaan misc-rnxopt1+={rov_g2}")
    if base_g2:
        base_rnxopts.append(base_g2)
        emit(f"[RINEX] Tukiasema GPS L2: ensisijainen L2-koodi tyhjä -> asetetaan misc-rnxopt2+={base_g2}")
    if need_bds and freq_opt == "l1+l2":
        rov_b2 = _detect_bds_b2_rnxopt(rover_obs)
        base_b2 = _detect_bds_b2_rnxopt(base_obs)
        if rov_b2 and base_b2 and rov_b2 == base_b2:
            rov_rnxopts.append(rov_b2)
            base_rnxopts.append(base_b2)
            emit(f"[RINEX] BeiDou B2 (BDS-3): molemmissa tiedostoissa {rov_b2[3:]} hallitsee -> asetetaan misc-rnxopt1/2+={rov_b2}")
        elif rov_b2 != base_b2:
            emit("[RINEX] BeiDou B2: rover ja tukiasema eivät jaa samaa B2b (C7D) -signaalia -> käytetään B2I (C7I, BDS-2).")
    rov_rnxopt = " ".join(rov_rnxopts)
    base_rnxopt = " ".join(base_rnxopts)

    navsys_mask = _compute_navsys_bitmask(systems)
    niter_opt = "3" if pos_opt == "kinematic" else "1"
    conf_path = job_dir / "ppk.conf"
    conf_lines = [
        f"pos1-posmode       ={pos_opt}",
        f"pos1-frequency     ={freq_opt}",
        "pos1-soltype       =combined",
        f"pos1-elmask        ={elev_mask}",
        "pos1-dynamics      =off",
        f"pos1-tidecorr      ={tidecorr_str}",
        f"pos1-ionoopt       ={ionoopt}",
        f"pos1-tropopt       ={tropopt}",
        f"pos1-sateph        ={sateph_opt}",
        f"pos1-navsys        ={navsys_mask}",
        f"pos1-posopt1       ={'on' if sat_atx_path else 'off'}",
        f"pos1-posopt2       ={'on' if atx_path else 'off'}",
        "pos2-armode        =continuous",
        "pos2-gloarmode     =off",
        f"pos2-bdsarmode     ={'on' if need_bds else 'off'}",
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
        f"pos2-niter         ={niter_opt}",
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
        f"misc-rnxopt1       ={rov_rnxopt}",
        f"misc-rnxopt2       ={base_rnxopt}",
        f"file-satantfile    ={sat_atx_path or ''}",
        f"file-rcvantfile    ={atx_path or ''}",
        f"file-vmffile       ={vmf_file or ''}",
        f"file-blqfile       ={blq_file or ''}",
        f"file-eopfile       ={erp_file or ''}",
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
    precise_navs = [n for n in nav_list if is_precise_orbit_file(n) or is_ionex_file(n) or is_orbex_file(n)]
    # rnx2rtkp enforces MAXFILE=16 total inputs (rover + base + brdc + precise)
    max_brdc = max(0, 16 - 2 - len(precise_navs))
    all_brdc = [n for n in nav_list if not is_precise_orbit_file(n) and not is_ionex_file(n) and not is_orbex_file(n)]
    if len(precise_navs) > 14:
        precise_navs = precise_navs[:14]
        emit("[Varoitus] rnx2rtkp enimmäismäärä on 16 syöttötiedostoa; osaa tarkoista tuotteista ei voitu välittää.")
    brdc_navs = all_brdc[:max_brdc]
    if len(all_brdc) > len(brdc_navs):
        emit(f"[Info] rnx2rtkp 16 tiedoston raja: rajattiin brdc-tiedostot {len(all_brdc)} → {len(brdc_navs)}, jotta tarkat tuotteet (SP3/INX/OBX) mahtuvat mukaan.")
    input_files = [str(rover_obs_run), str(base_obs_run)] + [str(n) for n in (brdc_navs + precise_navs)]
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
        "posmode": pos_opt,
        "vmf_used": bool(vmf_file),
        "otl_used": bool(blq_file),
        "spole_used": bool(erp_file),
        "iono2_used": iono2_used,
        "phw_used": phw_used,
        "atx_path": atx_path,
        "sat_atx_path": sat_atx_path,
        "common_args": common_args,
        "input_files": input_files,
        "frame_transform": frame_transform,
    }


def _pick_representative_row(rows: List[Dict[str, Any]], posmode: str) -> Optional[Dict[str, Any]]:
    """Select representative solution row (min-variance smoothed FIX epoch for static, latest for kinematic)."""
    if not rows:
        return None
    fix_rows = [r for r in rows if r["q"] == 1]
    pool = fix_rows if fix_rows else rows
    if posmode == "static":
        return min(pool, key=lambda r: r["sdx"] ** 2 + r["sdy"] ** 2 + r["sdz"] ** 2)
    return pool[-1]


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
    posmode: str = "static",
    cancel_token: Optional[_CancelToken] = None,
) -> List[Tuple[int, str, List[str], List[Dict[str, Any]], float]]:
    total_w = len(windows)
    first_wid = windows[0][0] if windows else 1

    def _run_win(
        win: Tuple[int, Optional[dt.datetime], Optional[dt.datetime], str],
    ) -> Tuple[int, str, List[str], List[Dict[str, Any]], float]:
        if cancel_token is not None:
            cancel_token.check()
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
            on_line=emit if (stream_first and w_id == first_wid) else None,
            prefix=f"[{tag} {w_id}/{total_w}] ",
            cancel_token=cancel_token,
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
        c_rep = _pick_representative_row(ch_rows, posmode)
        fix_p = 100.0 * len(c_fix) / max(len(ch_rows), 1) if ch_rows else 0.0
        if c_rep:
            emit(
                f"[{tag} {w_id}/{total_w} {label} · {elapsed_w:.1f} s] "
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
        try:
            for fut in concurrent.futures.as_completed(futs):
                results.append(fut.result())
        except _UserCancelledError:
            for f in futs:
                f.cancel()
            raise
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

    cancel_token: Optional[_CancelToken] = params.get("_cancel_token")
    prep = _prepare_ppk_inputs(params, emit)
    if cancel_token is not None:
        cancel_token.check()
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
    pos_opt = prep.get("posmode", "static")
    atx_path = prep["atx_path"]
    common_args = prep["common_args"]
    input_files = prep["input_files"]

    pos_llh = job_dir / "solution_llh.pos"
    pos_xyz = job_dir / "solution_xyz.pos"

    res_headers: List[str] = []
    xyz_rows: List[Dict[str, Any]] = []
    chunk_summaries: List[Dict[str, Any]] = []
    full_arc_rep: Optional[Dict[str, Any]] = None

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
            cancel_token=cancel_token,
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
    elif pos_opt == "static" and dur_s >= 12.0 * 3600.0:
        assert ov_t1 is not None and ov_t2 is not None
        sub_n = 3 if (dur_s >= 18.0 * 3600.0 and cpu_n >= 4) else 2
        step_s = dur_s / sub_n
        ts_full = ov_t1 - dt.timedelta(seconds=30)
        te_full = ov_t2 + dt.timedelta(seconds=30)
        windows: List[Tuple[int, Optional[dt.datetime], Optional[dt.datetime], str]] = [
            (0, ts_full, te_full, f"Koko kaari ({dur_s/3600.0:.1f} h)")
        ]
        for idx in range(sub_n):
            ts_dt = ts_full if idx == 0 else (ov_t1 + dt.timedelta(seconds=int(round(idx * step_s))))
            te_dt = te_full if idx == sub_n - 1 else (ov_t1 + dt.timedelta(seconds=max(0, int(round((idx + 1) * step_s)) - 1)))
            windows.append((idx + 1, ts_dt, te_dt, f"{ts_dt.strftime('%H:%M')}–{te_dt.strftime('%H:%M')}"))
        n_par = min(cpu_n, len(windows))
        emit(
            f"Staattinen koko kaari + {sub_n} x ~{step_s/3600.0:.1f} h vakausosaratkaisua "
            f"({n_par} ydintä)..."
        )
        t_par0 = time.monotonic()
        chunk_results = _run_parallel_windows(
            rnx2rtkp, common_args, input_files, job_dir, windows, solver_timeout, n_par, emit,
            tag="Kaari", posmode=pos_opt, cancel_token=cancel_token,
        )
        for c_id, _lbl, ch_hdrs, ch_rows, elapsed_c in chunk_results:
            if not ch_rows:
                continue
            if c_id == 0:
                if ch_hdrs:
                    res_headers = list(ch_hdrs)
                xyz_rows = list(ch_rows)
                pos_xyz.write_text(
                    "\n".join([*res_headers, *(r["raw"] for r in ch_rows)]) + "\n", encoding="utf-8"
                )
                full_arc_rep = _pick_representative_row(ch_rows, pos_opt)
            else:
                c_fix = [r for r in ch_rows if r["q"] == 1]
                c_rep = _pick_representative_row(ch_rows, pos_opt)
                assert c_rep is not None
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
        if not xyz_rows and chunk_summaries:
            # Fallback if full-arc failed to emit rows
            for c_id, _lbl, ch_hdrs, ch_rows, _ in chunk_results:
                if ch_rows:
                    if ch_hdrs and not res_headers:
                        res_headers = list(ch_hdrs)
                    xyz_rows.extend(ch_rows)
            pos_xyz.write_text(
                "\n".join([*res_headers, *(r["raw"] for r in xyz_rows)]) + "\n", encoding="utf-8"
            )
        emit(f"Koko kaari + osaratkaisut valmiit ajassa {time.monotonic() - t_par0:.1f} s.")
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
            rnx2rtkp, common_args, input_files, job_dir, windows, solver_timeout, n_workers, emit,
            tag="Osa", posmode=pos_opt, cancel_token=cancel_token,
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
            c_rep = _pick_representative_row(ch_rows, pos_opt)
            assert c_rep is not None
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

    ft_info = prep.get("frame_transform")
    if ft_info and ft_info.get("frame") != ft_info.get("target_frame"):
        fr_name = ft_info["frame"]
        fr_epoch = float(ft_info["epoch"])
        fr_target = str(ft_info.get("target_frame") or "ITRF2020")
        fr_epsg = str(ft_info.get("target_epsg") or "EPSG:9988")
        tr_pts = _transform_xyz_points_nkg(
            [(r["x"], r["y"], r["z"]) for r in xyz_rows],
            fr_name,
            to_itrf=False,
            epoch=fr_epoch,
            target_epsg=fr_epsg,
        )
        new_raw_lines: List[str] = []
        for row, (nx, ny, nz) in zip(xyz_rows, tr_pts):
            row["x"], row["y"], row["z"] = nx, ny, nz
            row["raw"] = (
                f"{row['ts_full']:23s}  {nx:13.4f}  {ny:13.4f}  {nz:13.4f} {row['q']:3d} {row['ns']:3d} "
                f"{row['sdx']:8.4f} {row['sdy']:8.4f} {row['sdz']:8.4f} "
                f"{row['sdxy']:8.4f} {row['sdyz']:8.4f} {row['sdzx']:8.4f} {row['age']:6.2f} {row['ratio']:6.1f}"
            )
            new_raw_lines.append(row["raw"])
        pos_xyz.write_text("\n".join([*res_headers, *new_raw_lines]) + "\n", encoding="utf-8")
        if chunk_summaries:
            ch_pts = _transform_xyz_points_nkg(
                [(c["x"], c["y"], c["z"]) for c in chunk_summaries],
                fr_name,
                to_itrf=False,
                epoch=fr_epoch,
                target_epsg=fr_epsg,
            )
            for ch, (cx, cy, cz) in zip(chunk_summaries, ch_pts):
                ch["x"], ch["y"], ch["z"] = cx, cy, cz
        ref_xyz = _transform_xyz_points_nkg(
            [ref_xyz], fr_name, to_itrf=False, epoch=fr_epoch, target_epsg=fr_epsg
        )[0]
        emit(f"[Kehys] NKG2020 ({fr_target} @ {fr_epoch:.4f} -> {fr_name}): tulokset muunnettu takaisin.")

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
    rep_row = _pick_representative_row(xyz_rows, pos_opt)
    assert rep_row is not None

    chunk_spread_mm = None
    if full_arc_rep is not None:
        sol_xyz = [rep_row["x"], rep_row["y"], rep_row["z"]]
        sol_sdxyz = (rep_row["sdx"], rep_row["sdy"], rep_row["sdz"])
        sol_q = rep_row["q"]
        sol_ns = rep_row["ns"]
        sol_ratio = rep_row["ratio"]
        if chunk_summaries:
            fix_chunks = [c for c in chunk_summaries if c["q"] == 1]
            use_chunks = fix_chunks if fix_chunks else chunk_summaries
            ces = [abs(ecef_diff_to_enu(sol_xyz[0], sol_xyz[1], sol_xyz[2], c["x"], c["y"], c["z"])[0]) * 1000.0 for c in use_chunks]
            cns = [abs(ecef_diff_to_enu(sol_xyz[0], sol_xyz[1], sol_xyz[2], c["x"], c["y"], c["z"])[1]) * 1000.0 for c in use_chunks]
            cus = [abs(ecef_diff_to_enu(sol_xyz[0], sol_xyz[1], sol_xyz[2], c["x"], c["y"], c["z"])[2]) * 1000.0 for c in use_chunks]
            chunk_spread_mm = {
                "e_mm": round(max(ces), 2),
                "n_mm": round(max(cns), 2),
                "u_mm": round(max(cus), 2),
            }
            emit(
                f"Koko kaaren staattinen tulos (6–12 h vakausvertailu, {len(use_chunks)} osaa): "
                f"osien max poikkeama E/N/U = {chunk_spread_mm['e_mm']}/{chunk_spread_mm['n_mm']}/{chunk_spread_mm['u_mm']} mm"
            )
    elif len(chunk_summaries) > 1:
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
    if len(chunk_summaries) > 1 and full_arc_rep is None:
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

    l1l2_avg_shift_mm = 0.0
    if bool(params.get("use_l1l2_avg", False)):
        rover_ant_raw = re.sub(r"[\s\"]+", " ", str(rover_hdr.get("antenna") or "")).strip()
        freq_used = str(params.get("frequency") or "l1+l2").strip().lower()
        pco_map = get_antenna_pco_neu_m(rover_ant_raw, atx_path) if atx_path else {}
        if "G01" in pco_map and "G02" in pco_map:
            g01_u = pco_map["G01"][2]
            g02_u = pco_map["G02"][2]
            du_m = 0.5 * (g01_u + g02_u)
            if abs(du_m) >= 1e-6:
                sol_xyz = list(apply_enu_offset_to_ecef(sol_xyz[0], sol_xyz[1], sol_xyz[2], 0.0, 0.0, du_m))
                sol_lat, sol_lon, sol_h = ecef_to_llh(sol_xyz[0], sol_xyz[1], sol_xyz[2])
                l1l2_avg_shift_mm = round(du_m * 1000.0, 2)
                emit(
                    f"[L1/L2-keskiarvo] Rover '{rover_ant_raw}' ({pathlib.Path(atx_path).name}): "
                    f"korkeutta siirretty {l1l2_avg_shift_mm:+.2f} mm "
                    f"(G01={g01_u*1000:+.2f}, G02={g02_u*1000:+.2f} mm) -> H={sol_h:.4f} m "
                    f"(raaka .pos jää alkuperäiseksi)."
                )
            else:
                emit(
                    f"ℹ [L1/L2-keskiarvo] Roverin '{rover_ant_raw}' G01/G02-keskiarvo on 0.00 mm -> lisäsiirtoa ei tehty."
                )
        elif ionoopt == "dual-freq":
            emit(
                "⚠ [L1/L2-keskiarvo] VAROITUS: Ilman roverin G01/G02-kalibrointia ÄLÄ käytä dual-freq-tilaa "
                "— korkeus voi heittää ~+40 mm! Käytä lyhyellä välillä brdc-tilaa tai kytke custom .atx päälle. "
                "Lisäsiirtoa ei tehty."
            )
        elif freq_used == "l1":
            emit(
                "⚠ [L1/L2-keskiarvo] Huom: taajuus on pelkkä 'l1' (ei l1+l2) eikä roverilla ole G01/G02-kalibrointia "
                "-> tulos on L1-korkeus, ei L1+L2-keskiarvo. Lisäsiirtoa ei tehty."
            )
        else:
            extra_len = " (⚠ pitkällä kantavälillä suositus on dual-freq + custom .atx)" if baseline_km >= 15.0 else ""
            emit(
                f"ℹ [L1/L2-keskiarvo] Ilman roverin G01/G02-kalibrointia ({ionoopt}) tulos on jo kalibroimaton "
                f"L1+L2-keskiarvo -> lisäsiirtoa ei tehty.{extra_len}"
            )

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
        "vmf_used": prep.get("vmf_used", False),
        "otl_used": prep.get("otl_used", False),
        "spole_used": prep.get("spole_used", False),
        "iono2_used": prep.get("iono2_used", False),
        "phw_used": prep.get("phw_used", False),
        "l1l2_avg_shift_mm": l1l2_avg_shift_mm,
        "frame_transform": ft_info,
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


def _compute_multibase_weight(row: Dict[str, Any], weight_mode: str) -> float:
    """Compute unnormalized network weight for one base-station solution."""
    fix_frac = max(0.01, float(row["fix_pct"]) / 100.0)
    dist_km = max(0.5, float(row["baseline_km"]) or 0.5)
    sig_3d = max(
        0.001,
        math.sqrt(float(row["sdn_m"]) ** 2 + float(row["sde_m"]) ** 2 + float(row["sdu_m"]) ** 2),
    )
    if weight_mode.startswith("FIX% / (d²"):
        return fix_frac / ((dist_km ** 2) * (sig_3d ** 2))
    if weight_mode.startswith("FIX% / d²"):
        return fix_frac / (dist_km ** 2)
    if weight_mode.startswith("1 / σ²"):
        return 1.0 / (sig_3d ** 2)
    return 1.0


def run_multibase_network_job(
    params: Dict[str, Any],
    log_cb: Optional[Callable[[str], None]] = None,
) -> Dict[str, Any]:
    t0 = time.monotonic()
    cb = log_cb or params.get("log_cb")
    cancel_token: Optional[_CancelToken] = params.get("_cancel_token")

    def emit(msg: str) -> None:
        if cb:
            try:
                cb(f"[{dt.datetime.now().strftime('%H:%M:%S')}] {msg}")
            except Exception:
                pass

    rover_raw = pathlib.Path(str(params["rover_path"]).strip()).expanduser()
    if not rover_raw.is_file():
        raise FileNotFoundError(f"Rover-tiedostoa ei löydy: {rover_raw}")

    raw_sc = params.get("station_configs")
    station_cfgs: List[Dict[str, Any]] = []
    if isinstance(raw_sc, list) and raw_sc:
        for item in raw_sc:
            if not isinstance(item, dict):
                continue
            if not bool(item.get("enabled", True)):
                continue
            p_str = str(item.get("path") or "").strip()
            if p_str:
                station_cfgs.append(dict(item, path=p_str))
    else:
        for p in params.get("base_zips", []):
            p_str = str(p).strip()
            if p_str:
                station_cfgs.append({"path": p_str, "enabled": True})

    if not station_cfgs:
        raise ValueError("Lisää ja valitse käyttöön vähintään yksi tukiaseman MML .zip-, SWEPOS-kansio- tai RINEX-tiedosto.")
    for item in station_cfgs:
        zp = pathlib.Path(item["path"]).expanduser()
        if not zp.exists():
            raise FileNotFoundError(f"Tukiasemapakettia tai kansiota ei löydy: {zp}")

    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    net_dir = WORK_DIR / "jobs" / f"multibase_{stamp}"
    net_dir.mkdir(parents=True, exist_ok=True)
    if cancel_token is not None:
        cancel_token.register_job_dir(net_dir)
    emit(f"Verkkolaskennan työkansio: {net_dir}")

    tr_hint = str(params.get("rtcm_time") or "").strip()
    if not tr_hint and rover_raw.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
        m_date = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", rover_raw.stem)
        if m_date:
            tr_hint = f"{m_date.group(1)}/{m_date.group(2)}/{m_date.group(3)} 12:00:00"
            emit(f"Tunnistettiin RTCM3-päivä tiedostonimestä: -tr {tr_hint}")

    thin_30s = bool(params.get("thin_30s", False))
    if rover_raw.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
        convbin = find_rtklib_binary("convbin")
        if not convbin:
            raise FileNotFoundError("convbin-työkalua tarvitaan .rtcm3 -> RINEX -muunnokseen.")
        rover_obs = _convert_rtcm3(
            rover_raw, net_dir / (rover_raw.stem + ".obs"), False, convbin, tr_hint, log_cb=emit,
            cancel_token=cancel_token, interval_s=(30 if thin_30s else None),
        )
    else:
        prepared_r = prepare_rinex_file(rover_raw, net_dir / "rover")
        obs_cands = [p for p in prepared_r if not is_nav_file(p) and not is_ignored_file(p)]
        rover_obs = obs_cands[0] if obs_cands else prepared_r[0]
        if thin_30s and _detect_rinex_interval(rover_obs) < 29.5:
            thinned_p = net_dir / "rover" / f"{rover_obs.stem}_30s.obs"
            _copy_clean_rinex_obs(rover_obs, thinned_p, thin_interval_s=30, log_cb=emit)
            rover_obs = thinned_p

    rover_hdr = parse_rinex_header(rover_obs)
    emit(f"Rover valmis: {rover_obs.name} ({rover_hdr.get('first_obs') or '?'} -> {rover_hdr.get('last_obs') or '?'})")

    # Unpack all base packages first and group observation files by station marker_name ACROSS all packages
    # (e.g. combining 12h MML ekku.zip + tokku.zip into one continuous 24h arc per station).
    grouped_entries: List[Dict[str, Any]] = []
    global_navs: List[str] = []
    _ovr_keys = (
        "products_mode",
        "atmo_mode",
        "frequency",
        "systems",
        "posmode",
        "elev_mask",
        "extra_delta_h",
        "use_vmf3",
        "use_otl",
        "use_spole",
        "use_iono2",
        "use_phw",
        "use_atx",
    )

    def _dedup_nav_keep_largest(paths: List[str]) -> List[str]:
        by_name: Dict[str, Tuple[int, str]] = {}
        for ps in paths:
            pp = pathlib.Path(ps)
            try:
                sz = pp.stat().st_size if pp.is_file() else 0
            except OSError:
                sz = 0
            prev = by_name.get(pp.name)
            if prev is None or sz > prev[0]:
                by_name[pp.name] = (sz, ps)
        return [v[1] for v in by_name.values()]

    for idx, st_cfg in enumerate(station_cfgs, start=1):
        zp = pathlib.Path(st_cfg["path"]).expanduser()
        if zp.is_dir():
            emit(f"--- [{idx}/{len(station_cfgs)}] Luetaan tukiasemakansio: {zp.name} ---")
            plain = [
                p
                for p in sorted(zp.iterdir())
                if p.is_file()
                and not is_ignored_file(p)
                and not p.name.lower().endswith((".gz", ".zip", ".bz2", ".z"))
            ]
            obs_list = [
                p
                for p in plain
                if not is_nav_file(p)
                and (p.suffix.lower() in (".rnx", ".obs", ".rxo") or bool(re.match(r"^\.\d{2}[oOdD]$", p.suffix)))
            ]
            nav_list = [str(p) for p in plain if is_nav_file(p)]
            if not obs_list:
                unpack_dir = net_dir / "bases" / f"{idx:02d}_{zp.name}"
                for sub in sorted(zp.iterdir()):
                    if sub.is_file() and not is_ignored_file(sub):
                        prepared = prepare_rinex_file(sub, unpack_dir)
                        obs_list.extend(p for p in prepared if not is_ignored_file(p) and not is_nav_file(p))
                        nav_list.extend(str(p) for p in prepared if not is_ignored_file(p) and is_nav_file(p))
            nav_list = list(dict.fromkeys(nav_list))
            global_navs.extend(nav_list)
        else:
            emit(f"--- [{idx}/{len(station_cfgs)}] Puretaan tukiasemapaketti: {zp.name} ---")
            unpack_dir = net_dir / "bases" / f"{idx:02d}_{zp.stem}"
            prepared = prepare_rinex_file(zp, unpack_dir)
            obs_list = [p for p in prepared if not is_ignored_file(p) and not is_nav_file(p)]
            nav_list = [str(p) for p in prepared if not is_ignored_file(p) and is_nav_file(p)]
            global_navs.extend(nav_list)
        if not obs_list:
            emit(f"  [OHITETAAN] Lähteestä {zp.name} ei löytynyt havaintotiedostoa.")
            continue
        for op in obs_list:
            hdr = parse_rinex_header(op)
            mk = (hdr.get("marker_name") or op.stem[:4] or zp.stem).strip()
            mk_u = mk.upper()
            xyz = hdr.get("approx_xyz")
            target: Optional[Dict[str, Any]] = None
            for grp in grouped_entries:
                if grp["mk_u"] != mk_u:
                    continue
                g_xyz = grp["xyz"]
                if xyz is not None and g_xyz is not None:
                    if math.dist(xyz, g_xyz) >= 100.0:
                        continue
                target = grp
                break
            if target is None:
                grouped_entries.append(
                    {
                        "mk": mk,
                        "mk_u": mk_u,
                        "xyz": xyz,
                        "sources": [zp.name],
                        "obs_files": [str(op)],
                        "nav_files": list(nav_list),
                        "cfg": dict(st_cfg),
                    }
                )
            else:
                if str(op) not in target["obs_files"]:
                    target["obs_files"].append(str(op))
                if zp.name not in target["sources"]:
                    target["sources"].append(zp.name)
                if target["xyz"] is None and xyz is not None:
                    target["xyz"] = xyz
                target["nav_files"].extend(nav_list)
                for ok in _ovr_keys:
                    cur_v = target["cfg"].get(ok)
                    new_v = st_cfg.get(ok)
                    if (cur_v is None or str(cur_v).strip() == "") and new_v is not None and str(new_v).strip() != "":
                        target["cfg"][ok] = new_v

    station_groups: List[Tuple[str, str, List[str], List[str], Dict[str, Any]]] = []
    for g_idx, grp in enumerate(grouped_entries, start=1):
        mk = grp["mk"]
        o_files: List[str] = grp["obs_files"]
        src_label = " + ".join(grp["sources"])
        n_files = _dedup_nav_keep_largest(grp["nav_files"])
        if len(o_files) > 1:
            safe_mk = re.sub(r"[^A-Za-z0-9._-]+", "_", mk).strip("_") or f"sta{g_idx}"
            first_p = pathlib.Path(o_files[0])
            m_tag = re.search(r"([A-Z0-9]{4}\d{2}(?:SWE|FIN|NOR|DNK))", first_p.name.upper())
            m_stem = m_tag.group(1) if m_tag else safe_mk
            m_ext = first_p.suffix.lower()
            if m_ext not in (".rxo", ".rnx", ".obs"):
                m_ext = ".rnx"
            all_bkg = all(
                any(pt.name.lower() == "bkg" for pt in pathlib.Path(p).parents)
                or bool(re.match(r"^[A-Z0-9]{9}_[RS]_\d{11}_01D_", pathlib.Path(p).name.upper()))
                for p in o_files
            )
            merge_dir = net_dir / "bases" / "merged" / ("bkg" if all_bkg else "")
            merged_obs = merge_rinex_obs_files(
                [pathlib.Path(p) for p in o_files],
                merge_dir / f"{m_stem}_merged{m_ext}",
                log_cb=emit,
            )
            o_files = [str(merged_obs)]
        station_groups.append((mk, src_label, o_files, n_files, grp["cfg"]))

    atmo_req = str(params.get("atmo_mode") or "Auto-vertailu (valitse paras per asema)")
    products_req = str(params.get("products_mode") or "Broadcast (vakio)")
    freq_req = str(params.get("frequency") or "l1+l2").strip().lower()
    sys_req = str(params.get("systems") or "G,E")
    pos_req = str(params.get("posmode") or "static").strip().lower()
    mask_req = str(params.get("elev_mask") or "15")
    dh_req = float(params.get("extra_delta_h") or 0.0)
    use_atx_req = bool(params.get("use_atx", True))
    min_fix = float(params.get("min_fix_pct") or 30.0)

    use_vmf3 = bool(params.get("use_vmf3", False))
    use_otl = bool(params.get("use_otl", False))
    use_spole = bool(params.get("use_spole", False))
    use_iono2 = bool(params.get("use_iono2", False))
    use_phw = bool(params.get("use_phw", False))
    use_l1l2_avg = bool(params.get("use_l1l2_avg", False))
    all_prod_modes = [products_req] + [str(sc.get("products_mode") or "") for sc in station_cfgs]
    all_sys_modes = [sys_req] + [str(sc.get("systems") or "") for sc in station_cfgs]
    need_bds_mb = any("C" in _parse_sys_set(s) for s in all_sys_modes if s)
    need_rapid = any(m.startswith("Rapid") for m in all_prod_modes if m)
    need_final = any(m.startswith("Final") for m in all_prod_modes if m)
    need_any_vmf3 = use_vmf3 or any(sc.get("use_vmf3") is True for sc in station_cfgs)
    need_any_otl = use_otl or any(sc.get("use_otl") is True for sc in station_cfgs)
    need_any_spole = use_spole or any(sc.get("use_spole") is True for sc in station_cfgs)
    need_any_ho = use_iono2 or use_phw or any(sc.get("use_iono2") is True or sc.get("use_phw") is True for sc in station_cfgs)

    confirm_gate: Optional[_ConfirmGate] = params.get("_confirm_gate")
    disabled_prod_tags: set[str] = set()
    skip_prod_dl_tags: set[str] = set()
    vmf3_disabled = False
    otl_disabled = False
    spole_disabled = False

    # Pre-download Rapid/Final SP3 + IONEX once if either global or any station needs them
    products_by_tag: Dict[str, List[str]] = {"rapid": [], "final": []}
    if need_rapid or need_final or need_any_spole or need_any_ho:
        t1_s, t2_s = rover_hdr.get("first_obs"), rover_hdr.get("last_obs")
        if t1_s and t2_s:
            t1 = dt.datetime.strptime(t1_s, "%Y-%m-%d %H:%M:%S")
            t2 = dt.datetime.strptime(t2_s, "%Y-%m-%d %H:%M:%S")
            prod_date = (t1 + (t2 - t1) / 2).date() if t2 >= t1 else t1.date()
        elif t1_s:
            prod_date = dt.datetime.strptime(t1_s, "%Y-%m-%d %H:%M:%S").date()
        else:
            prod_date = dt.datetime.now(dt.timezone.utc).date()
        if need_rapid or (need_any_ho and not need_final):
            need_any_i2_mb = use_iono2 or any(sc.get("use_iono2") is True for sc in station_cfgs)
            dl_prod, inx_missing_ok = _download_precise_with_confirm(
                prod_date,
                "Rapid",
                confirm_gate,
                emit,
                allow_prompt=True,
                raise_without_gate=need_rapid,
                has_inx_already=(not need_rapid) and (not need_any_i2_mb),
                for_ho_only=not need_rapid,
                need_bds=need_bds_mb,
            )
            if dl_prod is None:
                disabled_prod_tags.add("rapid")
            else:
                products_by_tag["rapid"] = dl_prod["sp3_files"] + dl_prod["inx_files"] + dl_prod.get("obx_files", [])
                if inx_missing_ok:
                    skip_prod_dl_tags.add("rapid")
        if need_final:
            dl_prod, inx_missing_ok = _download_precise_with_confirm(
                prod_date, "Final", confirm_gate, emit, allow_prompt=True, need_bds=need_bds_mb
            )
            if dl_prod is None:
                disabled_prod_tags.add("final")
            else:
                products_by_tag["final"] = dl_prod["sp3_files"] + dl_prod["inx_files"] + dl_prod.get("obx_files", [])
                if inx_missing_ok:
                    skip_prod_dl_tags.add("final")
        if need_any_spole:
            erp_tag = "Final" if need_final else "Rapid"
            if erp_tag.lower() not in disabled_prod_tags:
                erp_errs: List[str] = []
                erp_res: Optional[str] = None
                try:
                    erp_res = download_erp_file(prod_date, erp_tag, log_cb=emit, err_out=erp_errs)
                except Exception as exc:
                    erp_errs.append(str(exc))
                    emit(f"⚠ [ERP] Esilataus epäonnistui ({exc}) -> pole tide (spole) ohitetaan.")
                if erp_res is None and confirm_gate is not None:
                    erp_reason = erp_errs[0] if erp_errs else f"ERP-tiedostoa ei löytynyt päivälle {prod_date.isoformat()}."
                    ok = confirm_gate.ask(
                        "erp",
                        "ERP-tiedosto (pole tide) puuttuu",
                        f"Napavuorovesitiedostoa (ERP) ei voitu hakea:\n{erp_reason}\n\n"
                        "Haluatko jatkaa ilman pole tide (spole) -korjausta?",
                    )
                    if not ok:
                        raise _UserCancelledError("Laskenta peruutettu: ERP-tiedosto puuttui.")
                    spole_disabled = True
                    emit("-> Jatketaan käyttäjän valinnan mukaan ilman pole tide (spole) -korjausta.")

    trop_model_req = str(params.get("trop_model") or "VMF3 (TU Wien)")
    if need_any_vmf3 and not trop_model_req.startswith("MEPS"):
        t1_s, t2_s = rover_hdr.get("first_obs"), rover_hdr.get("last_obs")
        vt1 = dt.datetime.strptime(t1_s, "%Y-%m-%d %H:%M:%S") if t1_s else dt.datetime.now(dt.timezone.utc)
        vt2 = dt.datetime.strptime(t2_s, "%Y-%m-%d %H:%M:%S") if t2_s else vt1
        try:
            download_vmf3_for_span(vt1, vt2, log_cb=emit)
        except Exception as exc:
            if trop_model_req.startswith("Auto"):
                emit(f"⚠ [Auto] VMF3 ei saatavilla ({exc}) -> käytetään MEPS 2.5 km (MET Norway).")
            elif confirm_gate is not None:
                emit(f"⚠ [VMF3] Esilataus epäonnistui ({exc})")
                ok = confirm_gate.ask(
                    "vmf3",
                    "VMF3-säämalli puuttuu",
                    f"VMF3-säämallia ei voitu ladata:\n{exc}\n\n"
                    "Haluatko jatkaa ilman VMF3-säämallia (käytetään Saastamoista)?",
                )
                if not ok:
                    raise _UserCancelledError("Laskenta peruutettu: VMF3-säämalli puuttui.")
                vmf3_disabled = True
                emit("-> Jatketaan käyttäjän valinnan mukaan ilman VMF3-säämallia (Saastamoinen).")
            else:
                emit(f"⚠ [VMF3] Esilataus epäonnistui ({exc}) -> yritetään aseman laskennassa tai Saastamoisella.")
    elif need_any_vmf3 and trop_model_req.startswith("MEPS"):
        emit("[MEPS] Valittu säämalli: MEPS 2.5 km (MET Norway) — ohitetaan TU Wien VMF3 -esilataus.")

    if need_any_otl:
        try:
            _ensure_epn_blq(log_cb=emit)
        except Exception as exc:
            if confirm_gate is not None:
                emit(f"⚠ [OTL] Esilataus epäonnistui ({exc})")
                ok = confirm_gate.ask(
                    "otl_blq",
                    "OTL-merivuorovesitiedosto puuttuu",
                    f"EPN_FES2014b.BLQ-tiedostoa ei voitu ladata tai lukea:\n{exc}\n\n"
                    "Haluatko jatkaa ilman OTL-merivuorovesikorjausta (käytetään pelkkää solid-vuorovettä)?",
                )
                if not ok:
                    raise _UserCancelledError("Laskenta peruutettu: OTL-tiedosto puuttui.")
                otl_disabled = True
                emit("-> Jatketaan käyttäjän valinnan mukaan pelkällä solid-vuorovedellä.")
            else:
                emit(f"⚠ [OTL] Esilataus epäonnistui ({exc}) -> jatketaan pelkällä solid-vuorovedellä.")

    def _sig3d(sol_d: Dict[str, Any]) -> float:
        return math.sqrt(sol_d["sdn_m"] ** 2 + sol_d["sde_m"] ** 2 + sol_d["sdu_m"] ** 2)

    req_cores = str(params.get("cores_mode") or "Auto (moniydin)")
    per_station_cores = "1 ydin" if (len(station_groups) > 1 and req_cores != "Moniydin") else req_cores
    parallel_stations = len(station_groups) if (len(station_groups) > 1 and req_cores != "Moniydin") else 1
    max_par_workers = min(parallel_stations, max(2, os.cpu_count() or 4), 8)
    if len(station_groups) > 1 and per_station_cores == "1 ydin":
        emit(
            f"Rinnakkaislaskenta: {len(station_groups)} asemaa yhtä aikaa ({max_par_workers} ydintä, 1 yhtenäinen kaari / asema)."
        )

    def _solve_one_station(task: Tuple[int, str, str, List[str], List[str], Dict[str, Any]]) -> Optional[Tuple[int, Dict[str, Any]]]:
        if cancel_token is not None:
            cancel_token.check()
        s_idx, st_name, src_name, obs_files, nav_list, st_cfg = task
        st_products = str(st_cfg.get("products_mode") or "").strip() or products_req
        if st_products.startswith("Final"):
            if "final" in disabled_prod_tags:
                st_products = "Broadcast (vakio)"
                st_extra = []
            else:
                st_extra = products_by_tag.get("final", [])
        elif st_products.startswith("Rapid"):
            if "rapid" in disabled_prod_tags:
                st_products = "Broadcast (vakio)"
                st_extra = []
            else:
                st_extra = products_by_tag.get("rapid", [])
        else:
            st_extra = []

        st_atmo = str(st_cfg.get("atmo_mode") or "").strip() or atmo_req
        st_freq = (str(st_cfg.get("frequency") or "").strip() or freq_req).lower()
        st_sys = str(st_cfg.get("systems") or "").strip() or sys_req
        st_pos = (str(st_cfg.get("posmode") or "").strip() or pos_req).lower()
        st_mask = str(st_cfg.get("elev_mask") or "").strip() or mask_req
        st_vmf3 = False if vmf3_disabled else (st_cfg["use_vmf3"] if st_cfg.get("use_vmf3") is not None else use_vmf3)
        st_otl = False if otl_disabled else (st_cfg["use_otl"] if st_cfg.get("use_otl") is not None else use_otl)
        st_spole = False if spole_disabled else (st_cfg["use_spole"] if st_cfg.get("use_spole") is not None else use_spole)
        st_iono2 = st_cfg["use_iono2"] if st_cfg.get("use_iono2") is not None else use_iono2
        st_phw = st_cfg["use_phw"] if st_cfg.get("use_phw") is not None else use_phw
        st_atx = st_cfg["use_atx"] if st_cfg.get("use_atx") is not None else use_atx_req
        st_dh_raw = str(st_cfg.get("extra_delta_h") or "").strip()
        st_dh = float(st_dh_raw) if st_dh_raw else dh_req

        use_navs = list(dict.fromkeys((nav_list or global_navs) + st_extra))
        if not use_navs:
            emit(f"  [VAROITUS] Asemalle {st_name} ei löytynyt navigointitiedostoa; ohitetaan.")
            return None
        safe_st = re.sub(r"[^A-Za-z0-9._-]+", "_", st_name).strip("_") or f"sta{s_idx}"
        sta_job_dir = net_dir / "stations" / f"{s_idx:02d}_{safe_st}"
        emit(
            f"--- [{s_idx}/{len(station_groups)}] Käynnistetään tukiasema: {st_name} "
            f"({len(obs_files)} obs, sys={st_sys}, freq={st_freq}, mask={st_mask}°, mode={st_pos}, "
            f"vmf3={'on' if st_vmf3 else 'off'}, otl={'on' if st_otl else 'off'}, atx={'on' if st_atx else 'off'}, ytimet={per_station_cores}) ---"
        )
        base_ppk = {
            "job_dir": str(sta_job_dir),
            "reuse_converted": {
                "rover_obs": str(rover_obs),
                "base_obs_list": obs_files,
                "nav_list": use_navs,
            },
            "systems": st_sys,
            "products_mode": st_products,
            "frequency": st_freq,
            "posmode": st_pos,
            "cores_mode": per_station_cores,
            "elev_mask": st_mask,
            "extra_delta_h": st_dh,
            "apply_delta_h": bool(params.get("apply_delta_h", True)),
            "auto_frame": bool(params.get("auto_frame", True)),
            "use_atx": st_atx,
            "atx_path": params.get("atx_path") or "",
            "use_vmf3": st_vmf3,
            "trop_model": trop_model_req,
            "use_otl": st_otl,
            "use_spole": st_spole,
            "use_iono2": st_iono2,
            "use_phw": st_phw,
            "use_l1l2_avg": use_l1l2_avg,
            "_confirm_gate": confirm_gate,
            "_cancel_token": cancel_token,
            "_skip_prod_dl_tags": skip_prod_dl_tags | disabled_prod_tags,
        }
        sta_cb = (lambda line, _n=st_name: emit(f"[{_n}] {line}")) if parallel_stations > 1 else cb
        try:
            if st_atmo.startswith("Auto-vertailu"):
                has_inx_here = any(is_ionex_file(pathlib.Path(x)) for x in st_extra)
                candidates_atmo = ["Lyhyt (brdc + saas)"]
                if has_inx_here:
                    candidates_atmo.append("IONEX (ionex-tec + saas)")
                res = run_ppk_job(
                    dict(base_ppk, atmo_mode=candidates_atmo[0], job_dir=str(sta_job_dir / "brdc")),
                    log_cb=sta_cb,
                )
                best_label = f"{res['ionoopt']}+{res['tropopt']}"
                cmp_parts = [f"{res['ionoopt']} {res['fix_pct']:.0f}%"]

                if has_inx_here:
                    res_inx = run_ppk_job(
                        dict(base_ppk, atmo_mode="IONEX (ionex-tec + saas)", job_dir=str(sta_job_dir / "ionex")),
                        log_cb=sta_cb,
                    )
                    cmp_parts.append(f"ionex {res_inx['fix_pct']:.0f}%")
                    f_b, f_i = res["fix_pct"], res_inx["fix_pct"]
                    s_b, s_i = _sig3d(res["solution"]), _sig3d(res_inx["solution"])
                    if (f_i - f_b >= 3.0) or (abs(f_i - f_b) < 3.0 and f_i >= min_fix and s_i <= s_b):
                        res = res_inx
                        best_label = "ionex-tec+saas"

                if res["baseline_km"] >= 15.0:
                    emit(f"  [Vertailu] {st_name} ({res['baseline_km']:.1f} km >= 15 km): testataan Iono-free (MW L5+L3)...")
                    res_if = run_ppk_job(
                        dict(base_ppk, atmo_mode="Iono-free (dual-freq + saas)", job_dir=str(sta_job_dir / "iflc")),
                        log_cb=sta_cb,
                    )
                    cmp_parts.append(f"iflc {res_if['fix_pct']:.0f}%")
                    f_cur, f_if = res["fix_pct"], res_if["fix_pct"]
                    if (f_if - f_cur >= 3.0) or (abs(f_if - f_cur) < 3.0 and f_if >= min_fix and res["baseline_km"] >= 25.0):
                        res = res_if
                        best_label = "dual-freq+vmf3" if res.get("vmf_used") else "dual-freq+saas"

                atmo_note = f"{best_label} ({' / '.join(cmp_parts)})"
                emit(f"  [Vertailu] {st_name} valinta: {atmo_note}")
            else:
                res = run_ppk_job(dict(base_ppk, atmo_mode=st_atmo), log_cb=sta_cb)
                atmo_note = f"{res['ionoopt']}+{'vmf3' if res.get('vmf_used') else res['tropopt']}"

            if res.get("otl_used"):
                atmo_note = f"{atmo_note}+otl"
            if res.get("spole_used"):
                atmo_note = f"{atmo_note}+spole"
            if res.get("iono2_used"):
                atmo_note = f"{atmo_note}+I2"
            if res.get("phw_used"):
                atmo_note = f"{atmo_note}+phw"
            l12_mm = float(res.get("l1l2_avg_shift_mm") or 0.0)
            if abs(l12_mm) > 0.0:
                atmo_note = f"{atmo_note}+L12ka({l12_mm:+.1f}mm)"

            sol = res["solution"]
            ft = res.get("frame_transform")
            param_note = f"{st_freq} · {st_sys} · {atmo_note}"
            emit(
                f"✓ [{st_name}] Valmis ({res['baseline_km']:.1f} km): FIX={res['fix_pct']:.2f}% | "
                f"H={sol['height']:.4f} m | {param_note}"
            )
            row_dict = {
                "station": st_name,
                "source": src_name,
                "baseline_km": res["baseline_km"],
                "atmo_used": param_note,
                "frame": str(ft["frame"]) if ft else "",
                "fix_pct": res["fix_pct"],
                "fix_epochs": res["fix_epochs"],
                "total_epochs": res["total_epochs"],
                "x": sol["x"],
                "y": sol["y"],
                "z": sol["z"],
                "lat": sol["lat"],
                "lon": sol["lon"],
                "height": sol["height"],
                "sdn_m": sol["sdn_m"],
                "sde_m": sol["sde_m"],
                "sdu_m": sol["sdu_m"],
                "ratio": sol["ratio"],
                "ns": sol["ns"],
                "job_dir": res["job_dir"],
            }
            return s_idx, (row_dict, ft)
        except _UserCancelledError:
            raise
        except Exception as exc:
            emit(f"  [VIRHE] Asema {st_name} epäonnistui: {exc}")
            return None

    indexed_rows: List[Tuple[int, Dict[str, Any]]] = []
    tasks = [
        (s_idx, st_name, src_name, obs_files, nav_list, st_cfg)
        for s_idx, (st_name, src_name, obs_files, nav_list, st_cfg) in enumerate(station_groups, start=1)
    ]
    if max_par_workers > 1:
        with concurrent.futures.ThreadPoolExecutor(max_workers=max_par_workers) as pool:
            futs = [pool.submit(_solve_one_station, t) for t in tasks]
            try:
                for fut in concurrent.futures.as_completed(futs):
                    item = fut.result()
                    if item is not None:
                        indexed_rows.append(item)
            except _UserCancelledError:
                for f in futs:
                    f.cancel()
                raise
    else:
        for t in tasks:
            if cancel_token is not None:
                cancel_token.check()
            item = _solve_one_station(t)
            if item is not None:
                indexed_rows.append(item)
    if cancel_token is not None:
        cancel_token.check()
    indexed_rows.sort(key=lambda it: it[0])
    rows: List[Dict[str, Any]] = [it[1][0] for it in indexed_rows]
    ft_by_row: Dict[int, Optional[Dict[str, Any]]] = {id(it[1][0]): it[1][1] for it in indexed_rows}

    if not rows:
        raise RuntimeError("Yhtään tukiasemalaskentaa ei onnistunut.")

    min_fix = float(params.get("min_fix_pct") or 30.0)
    weight_mode = str(params.get("weight_mode") or "FIX% / (d² · σ²) (Suositeltu)")
    accepted = [r for r in rows if r["fix_pct"] >= min_fix]
    used_fallback = False
    if not accepted:
        accepted = list(rows)
        used_fallback = True
        emit(f"VAROITUS: Yksikään asema ei ylittänyt {min_fix:.0f}% FIX-rajaa; käytetään kaikkia asemia.")

    raw_weights = {id(r): _compute_multibase_weight(r, weight_mode) for r in accepted}
    w_sum = sum(raw_weights.values()) or float(len(accepted))

    # Harmonize mixed frames (and optionally output into user-selected or rover's Nordic frame)
    # before computing weighted coordinates, spreads, summary diffs, and rover header diff.
    out_frame_pref = str(params.get("output_frame") or "Auto (roverin/lähin kehys)").strip()
    explicit_ref = out_frame_pref if out_frame_pref in ("SWEREF99", "EUREF-FIN", "EUREF89", "ETRS89-DNK", "ITRF2020") else ""
    frame_used = ""
    ft_rows = [r for r in rows if ft_by_row.get(id(r))]
    distinct_frames = {str(ft_by_row[id(r)]["frame"]) for r in ft_rows}  # type: ignore[index]
    nordic_frames = {f for f in distinct_frames if f in _NKG_FRAME_CRS}

    ref_frame = ""
    if explicit_ref:
        ref_frame = explicit_ref
    elif nordic_frames:
        acc_nordic = [r for r in accepted if ft_by_row.get(id(r)) and str(ft_by_row[id(r)]["frame"]) in _NKG_FRAME_CRS]  # type: ignore[index]
        pick_pool = acc_nordic if acc_nordic else [r for r in ft_rows if str(ft_by_row[id(r)]["frame"]) in _NKG_FRAME_CRS]  # type: ignore[index]
        ref_row = max(pick_pool, key=lambda r: raw_weights.get(id(r), 0.0)) if acc_nordic else min(pick_pool, key=lambda r: r["baseline_km"])
        ref_frame = str(ft_by_row[id(ref_row)]["frame"])  # type: ignore[index]
    elif distinct_frames:
        rover_fr = _detect_nordic_frame_from_xyz(rover_hdr.get("approx_xyz"))
        if rover_fr:
            ref_frame = rover_fr
        else:
            ref_frame = next(iter(distinct_frames))

    if ref_frame:
        frame_used = ref_frame
        need_harmonize = bool(explicit_ref) or len(distinct_frames) > 1 or any(f != ref_frame for f in distinct_frames)
        if need_harmonize and ft_rows:
            converted_names: List[str] = []
            unconverted_names: List[str] = []
            for r in rows:
                ft = ft_by_row.get(id(r))
                if not ft:
                    unconverted_names.append(r["station"])
                    continue
                src_fr = str(ft["frame"])
                if src_fr == ref_frame:
                    continue
                fr_epoch = float(ft["epoch"])
                fr_epsg = str(ft.get("target_epsg") or "EPSG:9988")
                fr_target = str(ft.get("target_frame") or "ITRF2020")
                if src_fr == fr_target:
                    itrf_pt = (r["x"], r["y"], r["z"])
                else:
                    itrf_pt = _transform_xyz_points_nkg(
                        [(r["x"], r["y"], r["z"])],
                        src_fr,
                        to_itrf=True,
                        epoch=fr_epoch,
                        target_epsg=fr_epsg,
                        log_cb=emit,
                    )[0]
                if ref_frame == fr_target:
                    ref_pt = itrf_pt
                else:
                    ref_pt = _transform_xyz_points_nkg(
                        [itrf_pt],
                        ref_frame,
                        to_itrf=False,
                        epoch=fr_epoch,
                        target_epsg=fr_epsg,
                        log_cb=emit,
                    )[0]
                r["x"], r["y"], r["z"] = ref_pt
                r["lat"], r["lon"], r["height"] = ecef_to_llh(*ref_pt)
                r["frame"] = f"{src_fr}->{ref_frame}"
                converted_names.append(f"{r['station']}({src_fr})")
            if converted_names:
                emit(
                    f"[Kehys] Yhdenmukaistettu tulostuskehykseen {ref_frame}: "
                    + ", ".join(converted_names)
                )
            if unconverted_names:
                emit(
                    f"⚠ [Kehys] Asemilla {', '.join(unconverted_names)} ei ollut tunnistettua kehysmuunnosta — "
                    f"jätettiin alkuperäiseen kehykseensä."
                )

    wx = sum(r["x"] * (raw_weights[id(r)] / w_sum) for r in accepted)
    wy = sum(r["y"] * (raw_weights[id(r)] / w_sum) for r in accepted)
    wz = sum(r["z"] * (raw_weights[id(r)] / w_sum) for r in accepted)
    wlat, wlon, wh = ecef_to_llh(wx, wy, wz)

    has_rov_xyz = bool(rover_hdr.get("approx_xyz") and any(abs(v) > 1.0 for v in rover_hdr["approx_xyz"]))
    rx_hdr, ry_hdr, rz_hdr = rover_hdr["approx_xyz"] if has_rov_xyz else (0.0, 0.0, 0.0)

    for r in rows:
        if id(r) in raw_weights:
            r["accepted"] = True
            r["weight_pct"] = round(100.0 * raw_weights[id(r)] / w_sum, 2)
        else:
            r["accepted"] = False
            r["weight_pct"] = 0.0
        de_m, dn_m, du_m = ecef_diff_to_enu(wx, wy, wz, r["x"], r["y"], r["z"])
        r["de_mm"] = round(de_m * 1000.0, 2)
        r["dn_mm"] = round(dn_m * 1000.0, 2)
        r["du_mm"] = round(du_m * 1000.0, 2)
        if has_rov_xyz:
            rde_m, rdn_m, rdu_m = ecef_diff_to_enu(rx_hdr, ry_hdr, rz_hdr, r["x"], r["y"], r["z"])
            r["rov_de_mm"] = round(rde_m * 1000.0, 2)
            r["rov_dn_mm"] = round(rdn_m * 1000.0, 2)
            r["rov_du_mm"] = round(rdu_m * 1000.0, 2)
        else:
            r["rov_de_mm"] = None
            r["rov_dn_mm"] = None
            r["rov_du_mm"] = None

    enu_vs_rov = None
    if has_rov_xyz:
        w_de, w_dn, w_du = ecef_diff_to_enu(rx_hdr, ry_hdr, rz_hdr, wx, wy, wz)
        enu_vs_rov = {
            "e_mm": round(w_de * 1000.0, 2),
            "n_mm": round(w_dn * 1000.0, 2),
            "u_mm": round(w_du * 1000.0, 2),
        }
        emit(
            f"[Rover] Otsikon lähettämä sijainti ({rx_hdr:.4f}, {ry_hdr:.4f}, {rz_hdr:.4f}) | "
            f"Painotetun tuloksen ero roveriin E/N/U = {enu_vs_rov['e_mm']:+.1f} / {enu_vs_rov['n_mm']:+.1f} / {enu_vs_rov['u_mm']:+.1f} mm"
        )

    spread_e = round(max(r["de_mm"] for r in accepted) - min(r["de_mm"] for r in accepted), 2)
    spread_n = round(max(r["dn_mm"] for r in accepted) - min(r["dn_mm"] for r in accepted), 2)
    spread_u = round(max(r["du_mm"] for r in accepted) - min(r["du_mm"] for r in accepted), 2)
    weighted_fix = round(sum(r["fix_pct"] * (r["weight_pct"] / 100.0) for r in accepted), 2)

    csv_path = net_dir / "multibase_summary.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    elapsed = round(time.monotonic() - t0, 1)
    emit(f"Verkkopainotus valmis ({elapsed:.1f} s): {len(accepted)}/{len(rows)} asemaa hyväksytty.")
    return {
        "job_dir": str(net_dir),
        "csv_path": str(csv_path),
        "elapsed_s": elapsed,
        "used_fallback": used_fallback,
        "accepted_count": len(accepted),
        "total_count": len(rows),
        "frame_used": frame_used,
        "weighted_fix_pct": weighted_fix,
        "spread_mm": {"e": spread_e, "n": spread_n, "u": spread_u},
        "solution": {
            "x": wx,
            "y": wy,
            "z": wz,
            "lat": wlat,
            "lon": wlon,
            "height": wh,
        },
        "enu_diff_vs_rover_header_mm": enu_vs_rov,
        "rows": rows,
    }


def calibrate_rover_l1_l2_atx(
    params: Dict[str, Any],
    log_cb: Optional[Callable[[str], None]] = None,
) -> Dict[str, Any]:
    """
    Measure the rover antenna's relative L2/E5a PCO (vs L1) on a short baseline
    by comparing L1-only vs Iono-free (MW L5+L3) solutions, and write custom_rover.atx.
    """
    def emit(msg: str) -> None:
        if log_cb:
            try:
                log_cb(f"[{dt.datetime.now().strftime('%H:%M:%S')}] {msg}")
            except Exception:
                pass

    base_atx = find_antenna_atx(None)
    if not base_atx:
        raise FileNotFoundError("Perus-ANTEX-tiedostoa (igs14.atx) ei löytynyt.")

    emit("Vaihe 1/3: Ajetaan L1-only-ratkaisu lähitukiasemaa vastaan...")
    p_l1 = dict(params)
    p_l1["atx_path"] = base_atx
    p_l1["frequency"] = "l1"
    p_l1["atmo_mode"] = "Lyhyt (brdc + saas)"
    p_l1["products_mode"] = "Broadcast (vakio)"
    p_l1["posmode"] = "static"
    res_l1 = run_ppk_job(p_l1, log_cb=log_cb)

    if res_l1["baseline_km"] > 35.0:
        emit(
            f"⚠ VAROITUS: Kantaväli on {res_l1['baseline_km']:.1f} km. "
            "L1/L2-itsekalibrointi suositellaan tekemään < 15–25 km asemalla."
        )

    emit("Vaihe 2/3: Ajetaan Iono-free (MW L5+L3 + saas) samalle datalle...")
    p_if = dict(params)
    p_if["reuse_converted"] = res_l1["prepared_cache"]
    p_if["atx_path"] = base_atx
    p_if["frequency"] = "l1+l2"
    p_if["atmo_mode"] = "Iono-free (dual-freq + saas)"
    p_if["products_mode"] = "Broadcast (vakio)"
    p_if["posmode"] = "static"
    res_if = run_ppk_job(p_if, log_cb=log_cb)

    s1 = res_l1["solution"]
    s2 = res_if["solution"]
    de_m, dn_m, du_m = ecef_diff_to_enu(s1["x"], s1["y"], s1["z"], s2["x"], s2["y"], s2["z"])

    # H_IF = H_L1 + c2 * (H_L1 - H_L2), where c2 = f2^2 / (f1^2 - f2^2) = 1.545728 for GPS L1/L2
    c2 = (1227.60 ** 2) / (1575.42 ** 2 - 1227.60 ** 2)
    l2_n_mm = round(-dn_m * 1000.0 / c2, 2)
    l2_e_mm = round(-de_m * 1000.0 / c2, 2)
    l2_u_mm = round(-du_m * 1000.0 / c2, 2)

    rover_ant = re.sub(r"[\s\"]+", " ", str((res_l1.get("rover_header") or {}).get("antenna") or "")).strip()
    if not rover_ant or rover_ant == "*":
        rover_ant = "ADVNULLANTENNA"
    ant_parts = rover_ant.split()
    ant_model = ant_parts[0][:15]
    ant_radome = ant_parts[1][:4] if len(ant_parts) > 1 else "NONE"
    type_line = f"{ant_model:<16s}{ant_radome:<4s}"

    zeros_19 = "  +0.00" * 19

    def _freq_blk(code: str, n: float, e: float, u: float) -> str:
        return (
            f"   {code:3s}                                                      START OF FREQUENCY  \n"
            f"{n:10.2f}{e:10.2f}{u:10.2f}                              NORTH / EAST / UP   \n"
            f"   NOAZI {zeros_19}\n"
            f"   {code:3s}                                                      END OF FREQUENCY    \n"
        )

    custom_block = (
        "                                                            START OF ANTENNA    \n"
        f"{type_line}                                        TYPE / SERIAL NO    \n"
        "SELF-CAL            PPK_STUDIO               4    24-DEC-26 METH / BY / # / DATE\n"
        "     0.0                                                    DAZI                \n"
        "     0.0  90.0   5.0                                        ZEN1 / ZEN2 / DZEN  \n"
        "     4                                                      # OF FREQUENCIES    \n"
        + _freq_blk("G01", 0.0, 0.0, 0.0)
        + _freq_blk("G02", l2_n_mm, l2_e_mm, l2_u_mm)
        + _freq_blk("E01", 0.0, 0.0, 0.0)
        + _freq_blk("E05", l2_n_mm, l2_e_mm, l2_u_mm)
        + "                                                            END OF ANTENNA      \n"
    )

    emit("Vaihe 3/3: Kirjoitetaan oma custom_rover.atx...")
    orig_lines = pathlib.Path(base_atx).read_text(encoding="utf-8", errors="replace").splitlines()
    kept_lines: List[str] = []
    skip = False
    for idx, ln in enumerate(orig_lines):
        if "START OF ANTENNA" in ln and idx + 1 < len(orig_lines):
            nxt = " ".join(orig_lines[idx + 1][:20].split())
            if nxt == f"{ant_model} {ant_radome}":
                skip = True
        if not skip:
            kept_lines.append(ln)
        if skip and "END OF ANTENNA" in ln:
            skip = False

    out_atx = WORK_DIR / "custom_rover.atx"
    out_atx.write_text("\n".join(kept_lines) + "\n" + custom_block, encoding="utf-8")
    _ATX_ANTENNA_CACHE.pop(str(out_atx), None)
    emit(
        f"L1/L2-kalibrointi valmis! Mitattu L2 PCO (vs L1): N={l2_n_mm:+.2f}, E={l2_e_mm:+.2f}, U={l2_u_mm:+.2f} mm -> {out_atx.name}"
    )
    return {
        "atx_path": str(out_atx),
        "antenna": f"{ant_model} {ant_radome}",
        "baseline_km": res_l1["baseline_km"],
        "l1_fix_pct": res_l1["fix_pct"],
        "if_fix_pct": res_if["fix_pct"],
        "l2_pco_mm": {"n": l2_n_mm, "e": l2_e_mm, "u": l2_u_mm},
    }


# ---------------------------------------------------------------------------
# PRIDE-PPPAR (Single-station PPP-AR, zero base stations, CODE Bern products)
# ---------------------------------------------------------------------------
_CODE_BERN_BASE_URL = "https://www.aiub.unibe.ch/download/CODE"
_BKG_BRDC_BASE_URL = "https://igs.bkg.bund.de/root_ftp/IGS/BRDC"


def find_pride_pppar_paths() -> Dict[str, Optional[pathlib.Path]]:
    """Locate PRIDE-PPPAR bin/ and table/ directories (supports PyInstaller frozen bundles)."""
    roots: List[pathlib.Path] = []
    if getattr(sys, "frozen", False):
        exe_dir = pathlib.Path(sys.executable).resolve().parent
        roots.append(exe_dir / "pride_pppar")
        meipass = getattr(sys, "_MEIPASS", None)
        if meipass:
            roots.append(pathlib.Path(meipass) / "pride_pppar")
    here = pathlib.Path(__file__).resolve().parent
    roots.extend(
        [
            here / "pride_pppar",
            here.parent / "pride_pppar",
            WORK_DIR / "pride_pppar",
        ]
    )
    candidates: List[Tuple[pathlib.Path, pathlib.Path]] = [(r / "bin", r / "table") for r in roots]
    candidates.append((pathlib.Path("/tmp/pride_bin"), pathlib.Path("/tmp/pride_pppar/table")))
    required_bins = ("sp3orb", "otl", "tedit", "lsq", "redig", "arsig", "spp")
    exe_suf = ".exe" if os.name == "nt" else ""
    for bin_dir, tab_dir in candidates:
        if (
            bin_dir.is_dir()
            and tab_dir.is_dir()
            and all((bin_dir / (b + exe_suf)).is_file() for b in required_bins)
        ):
            return {"bin": bin_dir, "table": tab_dir}
    return {"bin": None, "table": None}


def _http_download_file(
    url: str,
    dest: pathlib.Path,
    timeout: int = 120,
    cancel_token: Optional[_CancelToken] = None,
) -> None:
    if cancel_token is not None:
        cancel_token.check()
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(dest.suffix + ".part")
    req = urllib.request.Request(url, headers={"User-Agent": "PPK-Studio/1.0"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp, open(tmp, "wb") as fout:
            while True:
                if cancel_token is not None:
                    cancel_token.check()
                chunk = resp.read(65536)
                if not chunk:
                    break
                fout.write(chunk)
        tmp.replace(dest)
    except Exception:
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError:
                pass
        raise


_IERS_LEAP_SEC_URL = "https://hpiers.obspm.fr/iers/bul/bulc/Leap_Second.dat"
_EN_MONTHS = {
    "january": 1, "february": 2, "march": 3, "april": 4, "may": 5, "june": 6,
    "july": 7, "august": 8, "september": 9, "october": 10, "november": 11, "december": 12,
}


def _parse_pride_leap_sec_max_mjd(path: pathlib.Path) -> Optional[int]:
    if not path.is_file():
        return None
    last_mjd: Optional[int] = None
    for ln in path.read_text(encoding="utf-8", errors="replace").splitlines():
        s = ln.strip()
        if not s or s.startswith(("+", "-")):
            continue
        ps_ = s.split()
        if len(ps_) >= 2:
            try:
                last_mjd = int(float(ps_[0]))
            except ValueError:
                pass
    return last_mjd


def _convert_iers_leap_to_pride(raw_text: str) -> str:
    rows: List[Tuple[int, int]] = []
    exp_mjd: Optional[int] = None
    for ln in raw_text.splitlines():
        s = ln.strip()
        if not s:
            continue
        if s.startswith("#"):
            m = re.search(r"File expires on\s+(\d{1,2})\s+([A-Za-z]+)\s+(\d{4})", s, re.IGNORECASE)
            if m:
                mon = _EN_MONTHS.get(m.group(2).lower())
                if mon:
                    exp_dt = dt.datetime(int(m.group(3)), mon, int(m.group(1)))
                    exp_mjd = int((exp_dt - dt.datetime(1858, 11, 17)).days)
            continue
        ps_ = s.split()
        if len(ps_) >= 5:
            try:
                mjd = int(round(float(ps_[0])))
                tai_utc = int(round(float(ps_[4])))
                if mjd >= 45151:
                    rows.append((mjd - 1, tai_utc))
            except ValueError:
                pass
    if not rows:
        raise RuntimeError("IERS Leap_Second.dat -tiedostosta ei löytynyt karkaussekunteja.")
    last_mjd, last_sec = rows[-1]
    if exp_mjd is None or exp_mjd <= last_mjd:
        raise RuntimeError("IERS Leap_Second.dat -tiedostosta puuttui voimassaolopäivä.")
    out = ["+leap sec *"]
    for mjd_i, sec_i in rows:
        out.append(f" {mjd_i:5d}  {sec_i:2d}")
    out.append(f" {exp_mjd:5d}  {last_sec + 1:2d}")
    out.append("-leap sec")
    return "\n".join(out) + "\n"


def _ensure_pride_leap_sec(
    tab_dir: pathlib.Path,
    obs_mjd: int,
    emit: Callable[[str], None],
    cancel_token: Optional[_CancelToken] = None,
) -> pathlib.Path:
    """Ensure a PRIDE-format leap.sec covering obs_mjd (auto-fetches IERS if stale)."""
    cache_p = WORK_DIR / "products" / "pride_table" / "leap.sec"
    for cand in (cache_p, tab_dir / "leap.sec"):
        mx = _parse_pride_leap_sec_max_mjd(cand)
        if mx is not None and obs_mjd <= mx:
            return cand

    emit(f"[PPP] Paikallinen leap.sec on vanhentunut (tarvitaan MJD {obs_mjd}); haetaan IERS:ltä...")
    tmp_p = cache_p.with_suffix(".iers.tmp")
    try:
        _http_download_file(_IERS_LEAP_SEC_URL, tmp_p, timeout=30, cancel_token=cancel_token)
        pride_txt = _convert_iers_leap_to_pride(tmp_p.read_text(encoding="utf-8", errors="replace"))
        cache_p.parent.mkdir(parents=True, exist_ok=True)
        cache_p.write_text(pride_txt, encoding="utf-8")
        mx_new = _parse_pride_leap_sec_max_mjd(cache_p)
        emit(f"[PPP] Päivitetty leap.sec (voimassa MJD {mx_new} asti).")
        if mx_new is None or obs_mjd > mx_new:
            raise RuntimeError(f"Haettu IERS leap.sec päättyy MJD {mx_new} (tarvitaan {obs_mjd}).")
        return cache_p
    finally:
        if tmp_p.exists():
            try:
                tmp_p.unlink()
            except OSError:
                pass


def _download_code_bern_products(
    year: int,
    doy: int,
    cache_dir: pathlib.Path,
    emit: Callable[[str], None],
    cancel_token: Optional[_CancelToken] = None,
) -> Dict[str, pathlib.Path]:
    """Download & cache European CODE products (FINAL archive first, RAPID fallback) from AIUB Bern + BRDC nav from BKG."""
    cache_dir.mkdir(parents=True, exist_ok=True)
    tag = f"{year:04d}{doy:03d}"
    suffixes = {
        "sp3": "01D_05M_ORB.SP3",
        "clk": "01D_30S_CLK.CLK",
        "obx": "01D_30S_ATT.OBX",
        "bia": "01D_01D_OSB.BIA",
        "erp": "01D_01D_ERP.ERP",
    }
    paths: Dict[str, pathlib.Path] = {}
    for key, suf in suffixes.items():
        if cancel_token is not None:
            cancel_token.check()
        fin_name = f"COD0OPSFIN_{tag}0000_{suf}"
        rap_name = f"COD0OPSRAP_{tag}0000_{suf}"
        fin_dest = cache_dir / fin_name
        rap_dest = cache_dir / rap_name
        if fin_dest.is_file() and fin_dest.stat().st_size > 200:
            emit(f"[CODE] Välimuisti (FINAL): {fin_name}")
            paths[key] = fin_dest
            continue
        if rap_dest.is_file() and rap_dest.stat().st_size > 200:
            emit(f"[CODE] Välimuisti (RAPID): {rap_name}")
            paths[key] = rap_dest
            continue

        # Prefer FINAL archive (.gz) for older dates, fallback to rolling RAPID
        got: Optional[pathlib.Path] = None
        for label, url, dest, is_gz in (
            ("FINAL", f"{_CODE_BERN_BASE_URL}/{year:04d}/{fin_name}.gz", fin_dest, True),
            ("RAPID", f"{_CODE_BERN_BASE_URL}/{rap_name}", rap_dest, False),
        ):
            try:
                t0 = time.monotonic()
                emit(f"[CODE] Ladataan Bernistä ({label}): {dest.name} ...")
                if is_gz:
                    gz_tmp = cache_dir / f"{dest.name}.gz"
                    _http_download_file(url, gz_tmp, timeout=180, cancel_token=cancel_token)
                    with gzip.open(gz_tmp, "rb") as fin, open(dest, "wb") as fout:
                        shutil.copyfileobj(fin, fout)
                    try:
                        gz_tmp.unlink()
                    except OSError:
                        pass
                else:
                    _http_download_file(url, dest, timeout=180, cancel_token=cancel_token)
                mb = dest.stat().st_size / (1024 * 1024)
                emit(f"[CODE] Valmis ({time.monotonic() - t0:.1f} s, {mb:.1f} MB): {dest.name}")
                got = dest
                break
            except Exception as exc:
                if label == "FINAL":
                    continue
                raise RuntimeError(f"CODE Bern -lataus epäonnistui ({dest.name}): {exc}") from exc
        if got is None:
            raise RuntimeError(f"CODE Bern -tiedostoa ei löytynyt: {fin_name} / {rap_name}")
        paths[key] = got

    brdc_cands = (
        f"BRDC00IGS_R_{tag}0000_01D_MN.rnx",
        f"BRDC00WRD_R_{tag}0000_01D_MN.rnx",
        f"BRDM00DLR_S_{tag}0000_01D_MN.rnx",
    )
    brdc_dest: Optional[pathlib.Path] = None
    for cand_name in brdc_cands:
        cand_p = cache_dir / cand_name
        if cand_p.is_file() and cand_p.stat().st_size > 10000:
            emit(f"[BKG] Välimuisti: {cand_name}")
            brdc_dest = cand_p
            break
    if brdc_dest is None:
        last_exc: Optional[Exception] = None
        for cand_name in brdc_cands:
            gz_url = f"{_BKG_BRDC_BASE_URL}/{year:04d}/{doy:03d}/{cand_name}.gz"
            gz_tmp = cache_dir / f"{cand_name}.gz"
            cand_p = cache_dir / cand_name
            try:
                emit(f"[BKG] Ladataan navigointitiedosto: {cand_name}.gz ...")
                t0 = time.monotonic()
                _http_download_file(gz_url, gz_tmp, timeout=120, cancel_token=cancel_token)
                with gzip.open(gz_tmp, "rb") as fin, open(cand_p, "wb") as fout:
                    shutil.copyfileobj(fin, fout)
                try:
                    gz_tmp.unlink()
                except OSError:
                    pass
                emit(f"[BKG] Valmis ({time.monotonic() - t0:.1f} s): {cand_name}")
                brdc_dest = cand_p
                break
            except Exception as exc:
                last_exc = exc
                continue
        if brdc_dest is None:
            raise RuntimeError(f"BKG BRDC-navigointitiedostoa ei löytynyt päivälle {year}-{doy:03d}: {last_exc}")
    paths["nav"] = brdc_dest
    return paths


def _merge_atx_for_pride(base_atx: pathlib.Path, custom_atx: pathlib.Path, out_atx: pathlib.Path) -> List[str]:
    """Copy base IGS ANTEX and append custom antenna block(s), replacing matching names."""
    def _extract_blocks(txt: str) -> List[Tuple[str, str]]:
        blocks: List[Tuple[str, str]] = []
        cur: List[str] = []
        name = ""
        for line in txt.splitlines():
            if "START OF ANTENNA" in line:
                cur = [line]
                name = ""
            elif cur:
                cur.append(line)
                if "TYPE / SERIAL NO" in line:
                    name = line[:20].strip()
                elif "END OF ANTENNA" in line:
                    blocks.append((name, "\n".join(cur)))
                    cur = []
                    name = ""
        return blocks

    custom_blocks = _extract_blocks(custom_atx.read_text(encoding="utf-8", errors="replace"))
    custom_names = {n for n, _ in custom_blocks if n}
    if not custom_names:
        shutil.copy2(base_atx, out_atx)
        return []

    with open(base_atx, "r", encoding="utf-8", errors="replace") as fin, open(out_atx, "w", encoding="utf-8") as fout:
        in_skip = False
        cur_lines: List[str] = []
        for line in fin:
            if "START OF ANTENNA" in line:
                cur_lines = [line]
                in_skip = False
            elif cur_lines:
                cur_lines.append(line)
                if "TYPE / SERIAL NO" in line and line[:20].strip() in custom_names:
                    in_skip = True
                elif "END OF ANTENNA" in line:
                    if not in_skip:
                        fout.writelines(cur_lines)
                    cur_lines = []
                    in_skip = False
            else:
                fout.write(line)
        for _, blk in custom_blocks:
            fout.write(blk + "\n")
    return sorted(custom_names)


def _detect_rinex_interval(obs_path: pathlib.Path) -> float:
    """Detect observation interval (seconds) from RINEX header or first two epochs."""
    epochs: List[dt.datetime] = []
    with open(obs_path, "r", encoding="utf-8", errors="replace") as f:
        in_hdr = True
        for line in f:
            if in_hdr:
                if len(line) >= 60 and line[60:].strip() == "INTERVAL":
                    try:
                        val = float(line[:60].strip())
                        if val > 0:
                            return val
                    except ValueError:
                        pass
                elif "END OF HEADER" in line:
                    in_hdr = False
            else:
                if line.startswith(">"):
                    parts = line[1:].split()
                    if len(parts) >= 6:
                        try:
                            s_f = float(parts[5])
                            sec = int(s_f)
                            usec = int(round((s_f - sec) * 1_000_000))
                            epochs.append(
                                dt.datetime(
                                    int(parts[0]), int(parts[1]), int(parts[2]),
                                    int(parts[3]), int(parts[4]), sec, min(usec, 999999)
                                )
                            )
                            if len(epochs) >= 3:
                                break
                        except ValueError:
                            pass
    if len(epochs) >= 2:
        diffs = [(epochs[i + 1] - epochs[i]).total_seconds() for i in range(len(epochs) - 1)]
        pos = [d for d in diffs if d > 0.05]
        if pos:
            return round(min(pos), 2)
    return 30.0


def _parse_pride_pos_file(pos_path: pathlib.Path) -> Dict[str, Any]:
    """Parse PRIDE-PPPAR pos_YYYYDOY_XXXX output file."""
    txt = pos_path.read_text(encoding="utf-8", errors="replace")
    amb_line = ""
    xyz: Optional[Tuple[float, float, float]] = None
    sig0: Optional[float] = None
    nobs: Optional[int] = None
    mjd: Optional[float] = None
    for line in txt.splitlines():
        if "AMB FIXING" in line and not line.strip().startswith("AMB FIXING METHOD"):
            amb_line = line[:60].strip()
        elif line.startswith(" 0001") or (len(line) > 50 and line[0] == " " and not line.startswith(" *")):
            parts = line.split()
            if len(parts) >= 13:
                try:
                    mjd = float(parts[1])
                    xyz = (float(parts[2]), float(parts[3]), float(parts[4]))
                    sig0 = float(parts[11])
                    nobs = int(parts[12])
                except ValueError:
                    pass
    if xyz is None:
        raise RuntimeError(f"PRIDE-PPPAR-tulostiedostosta ({pos_path.name}) ei löytynyt koordinaattiriviä.")
    return {"xyz": xyz, "sig0": sig0, "nobs": nobs, "mjd": mjd, "amb_line": amb_line}


def _run_pride_ppp_job(
    obs_input: pathlib.Path,
    output_frame: str = "EUREF-FIN",
    custom_atx: Optional[pathlib.Path] = None,
    extra_dh: float = 0.0,
    use_l1l2_avg: bool = False,
    thin_30s: bool = True,
    log_cb: Optional[Callable[[str], None]] = None,
    cancel_token: Optional[_CancelToken] = None,
) -> Dict[str, Any]:
    """Run single-station static PPP-AR via PRIDE-PPPAR using European CODE Bern products."""
    emit = log_cb or (lambda _s: None)
    paths_pride = find_pride_pppar_paths()
    bin_dir = paths_pride["bin"]
    tab_dir = paths_pride["table"]
    if bin_dir is None or tab_dir is None:
        raise RuntimeError(
            "PRIDE-PPPAR-binäärejä tai taulukoita ei löytynyt. "
            f"Odotettu sijainti: {WORK_DIR / 'pride_pppar' / 'bin'} ja /table."
        )
    if not obs_input.is_file():
        raise RuntimeError(f"Havaintotiedostoa ei löytynyt: {obs_input}")

    ts_tag = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    job_dir = WORK_DIR / "jobs" / f"ppp_{ts_tag}"
    job_dir.mkdir(parents=True, exist_ok=True)
    work_dir = job_dir / "work"
    work_dir.mkdir(parents=True, exist_ok=True)

    try:
        # 1. Convert RTCM3 -> RINEX .obs if needed
        src_ext = obs_input.suffix.lower()
        converted_from_rtcm = False
        if src_ext in (".rtcm", ".rtcm3", ".bin"):
            convbin = find_rtklib_binary("convbin")
            if not convbin:
                raise RuntimeError("convbin puuttuu; .rtcm3-tiedostoa ei voi muuntaa.")
            tr_hint = ""
            m_date = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", obs_input.stem)
            if m_date:
                tr_hint = f"{m_date.group(1)}/{m_date.group(2)}/{m_date.group(3)} 12:00:00"
                if not pathlib.Path(str(obs_input) + ".tag").is_file():
                    emit(f"[PPP] Tunnistettiin RTCM3-päivä tiedostonimestä: -tr {tr_hint}")
            raw_obs = job_dir / f"{obs_input.stem}.obs"
            _convert_rtcm3(
                obs_input, raw_obs, False, convbin, tr_hint=tr_hint,
                log_cb=emit, cancel_token=cancel_token, interval_s=(30 if thin_30s else None),
            )
            converted_from_rtcm = True
        else:
            raw_obs = obs_input

        # 2. Parse RINEX header & session time
        hdr = parse_rinex_header(raw_obs)
        first_str = hdr.get("first_obs")
        last_str = hdr.get("last_obs")
        approx_xyz = hdr.get("approx_xyz")
        if not first_str or not last_str:
            raise RuntimeError("RINEX-tiedostosta ei löytynyt havaintoaikaväliä (first_obs/last_obs).")
        t_first = dt.datetime.strptime(first_str, "%Y-%m-%d %H:%M:%S")
        t_last = dt.datetime.strptime(last_str, "%Y-%m-%d %H:%M:%S")
        # If first obs is just before midnight (e.g. 23:59:30), snap session start to 00:00:00 of the next day
        if t_first.date() < t_last.date() and t_first.hour == 23 and t_first.minute >= 58:
            next_day = (t_first + dt.timedelta(minutes=5)).date()
            t_start = dt.datetime(next_day.year, next_day.month, next_day.day, 0, 0, 0)
        else:
            t_start = t_first
        t_end = dt.datetime(t_start.year, t_start.month, t_start.day, 23, 59, 30)
        if t_last < t_end:
            t_end = t_last
        sess_len = (t_end - t_start).total_seconds()
        if sess_len < 600:
            raise RuntimeError(f"Liian lyhyt havaintojakso PPP-laskentaan ({sess_len:.0f} s; tarvitaan vähintään 10 min).")

        orig_interval = _detect_rinex_interval(raw_obs)
        if orig_interval <= 0:
            orig_interval = 30.0
        rnx_ver = hdr.get("rinex_version")
        can_thin_rnx = (rnx_ver is None) or (float(rnx_ver) >= 3.0)
        do_thin_rnx = bool(thin_30s and not converted_from_rtcm and orig_interval < 29.5 and can_thin_rnx)
        interval = 30.0 if (do_thin_rnx or (thin_30s and converted_from_rtcm and orig_interval < 29.5)) else orig_interval
        year = t_start.year
        doy = t_start.timetuple().tm_yday
        obs_epoch = year + (doy - 0.5) / (366.0 if (year % 4 == 0 and (year % 100 != 0 or year % 400 == 0)) else 365.0)
        emit(
            f"[PPP] Aineisto: {raw_obs.name} | {t_start:%Y-%m-%d %H:%M:%S} – {t_end:%Y-%m-%d %H:%M:%S} "
            f"({sess_len / 3600:.2f} h, väli {interval:.0f} s, DOY {doy:03d})"
        )

        # 3. Copy & clean RINEX observation header into work_dir (bare filename avoids spaces/non-ASCII in Fortran)
        clean_obs_name = f"ppp0{doy:03d}0.{str(year)[-2:]}o"
        clean_obs = work_dir / clean_obs_name
        _copy_clean_rinex_obs(
            raw_obs, clean_obs, strip_ant_quotes=True,
            thin_interval_s=(30 if do_thin_rnx else None), log_cb=emit,
        )

        # 4. Download / reuse CODE Bern rapid products + BKG BRDC nav
        prod_cache = WORK_DIR / "products" / "code_ppp" / f"{year:04d}" / f"{doy:03d}"
        prods = _download_code_bern_products(year, doy, prod_cache, emit=emit, cancel_token=cancel_token)

        # 5. Prepare PRIDE working directory
        obs_mjd_int = int((t_start - dt.datetime(1858, 11, 17)).days) + 1
        leap_src = _ensure_pride_leap_sec(tab_dir, obs_mjd_int, emit=emit, cancel_token=cancel_token)
        shutil.copy2(leap_src, work_dir / "leap.sec")
        for tbl_name in (
            "FES2004S1.dat", "Love_load_cm.dat", "file_name", "gpt3_1.grd",
            "oceanload", "orography_ell", "orography_ell_1x1", "sat_parameters",
        ):
            src_t = tab_dir / tbl_name
            dst_t = work_dir / tbl_name
            if src_t.is_file() and not dst_t.exists():
                try:
                    dst_t.symlink_to(src_t)
                except OSError:
                    shutil.copy2(src_t, dst_t)

        # Select latest igs20_*.atx in table/
        atx_cands = sorted(tab_dir.glob("igs20_*.atx"))
        base_atx = atx_cands[-1] if atx_cands else (tab_dir / "igs14_2247.atx")
        if not base_atx.is_file():
            raise RuntimeError(f"PRIDE-PPPAR ANTEX-perustiedostoa ei löytynyt hakemistosta: {tab_dir}")
        abs_atx = work_dir / "abs_igs.atx"
        injected_ants: List[str] = []
        if custom_atx is not None and custom_atx.is_file():
            injected_ants = _merge_atx_for_pride(base_atx, custom_atx, abs_atx)
            rov_ant_clean = re.sub(r"[\s\"]+", " ", str(hdr.get("antenna") or "")).strip()
            matched_rov = [a for a in injected_ants if rov_ant_clean and rov_ant_clean in re.sub(r"\s+", " ", a)]
            if len(injected_ants) <= 5:
                ant_desc = ", ".join(injected_ants) or "ei uusia"
            else:
                ant_desc = f"{len(injected_ants)} antennia"
                if matched_rov:
                    ant_desc += f"; rover: {rov_ant_clean}"
            emit(f"[PPP] Oma antennikalibrointi liitetty: {custom_atx.name} ({ant_desc})")
        else:
            try:
                abs_atx.symlink_to(base_atx)
            except OSError:
                shutil.copy2(base_atx, abs_atx)

        tag = f"{year:04d}{doy:03d}"
        nav_name = prods["nav"].name
        link_map = {
            prods["sp3"].name: prods["sp3"],
            f"sck_{tag}": prods["clk"],
            f"att_{tag}": prods["obx"],
            f"fcb_{tag}": prods["bia"],
            "igserp": prods["erp"],
            nav_name: prods["nav"],
        }
        for dst_name, src_p in link_map.items():
            dst_p = work_dir / dst_name
            if dst_p.exists() or dst_p.is_symlink():
                dst_p.unlink()
            try:
                dst_p.symlink_to(src_p)
            except OSError:
                shutil.copy2(src_p, dst_p)

        exe_suf = ".exe" if os.name == "nt" else ""

        def _pbin(name: str) -> str:
            return str(bin_dir / (name + exe_suf))

        # Approx XYZ fallback via PRIDE spp if header lacks valid coordinates
        if not approx_xyz or not any(abs(v) > 100.0 for v in approx_xyz):
            emit("[PPP] Otsikossa ei kelvollista koordinaattia; ajetaan SPP...")
            spp_cmd = [
                _pbin("spp"),
                "-elev", "10", "-trop", "saas",
                "-ts", t_start.strftime("%Y/%m/%d"), t_start.strftime("%H:%M:%S.000"),
                "-te", t_end.strftime("%Y/%m/%d"), t_end.strftime("%H:%M:%S.00"),
                "-ti", f"{int(round(interval))}", "-twnd", "0.01",
                "-o", f"kin_{tag}_0001", clean_obs_name, nav_name,
            ]
            _run_stream_proc(spp_cmd, timeout=180, on_line=emit, prefix="[spp] ", cancel_token=cancel_token, cwd=str(work_dir))
            kin_p = work_dir / f"kin_{tag}_0001"
            if kin_p.is_file():
                for ln in kin_p.read_text(encoding="utf-8", errors="replace").splitlines():
                    ps = ln.split()
                    if len(ps) >= 6 and ps[0].isdigit():
                        try:
                            approx_xyz = [float(ps[2]), float(ps[3]), float(ps[4])]
                            break
                        except ValueError:
                            pass
        if not approx_xyz or not any(abs(v) > 100.0 for v in approx_xyz):
            raise RuntimeError("Alkuarvokoordinaattia (APPROX POSITION XYZ) ei saatu selville.")

        ax, ay, az = float(approx_xyz[0]), float(approx_xyz[1]), float(approx_xyz[2])
        alat, alon, ah = ecef_to_llh(ax, ay, az)
        (work_dir / "sit.xyz").write_text(f" 0001 {ax:14.4f} {ay:14.4f} {az:14.4f}\n", encoding="utf-8")

        # 6. Build PRIDE config file from template
        cfg_tpl = (tab_dir / "config_template").read_text(encoding="utf-8", errors="replace")
        # Enable GPS + Galileo only (matching tested CODE Bern workflow)
        cfg_lines: List[str] = []
        in_sat = False
        for line in cfg_tpl.splitlines():
            ls = line.strip()
            if ls.startswith("Frequency combination"):
                line = "Frequency combination  = G12 R12 E15 C26 J12"
            elif ls.startswith("Interval"):
                line = f"Interval               = {interval:g}"
            elif ls.startswith("Session time"):
                line = f"Session time           = {t_start:%Y %m %d %H %M %S}.00 {sess_len:.2f}"
            elif ls.startswith("Table directory"):
                line = f"Table directory        = {tab_dir.as_posix()}/"
            elif ls.startswith("Product directory"):
                line = f"Product directory      = {prod_cache.as_posix()}/"
            elif ls.startswith("Satellite orbit"):
                line = f"Satellite orbit        = {prods['sp3'].name}"
            elif ls.startswith("Satellite clock"):
                line = f"Satellite clock        = {prods['clk'].name}"
            elif ls.startswith("ERP"):
                line = f"ERP                    = {prods['erp'].name}"
            elif ls.startswith("Quaternions"):
                line = f"Quaternions            = {prods['obx'].name}"
            elif ls.startswith("Code/phase bias"):
                line = f"Code/phase bias        = {prods['bia'].name}"
            elif ls.startswith("Strict editing"):
                line = "Strict editing         = YES"
            elif ls.startswith("RCK model"):
                line = "RCK model              = WNO"
            elif ls.startswith("ISB model"):
                line = "ISB model              = NO"
            elif ls.startswith("ZTD model"):
                line = "ZTD model              = STO"
            elif ls.startswith("Iono 2nd"):
                line = "Iono 2nd               = NO"
            elif ls.startswith("Tides"):
                line = "Tides                  = SOLID/OCEAN/POLE"
            elif ls.startswith("HTG model"):
                line = "HTG model              = PWC:720"
            elif ls.startswith("Ambiguity co-var"):
                line = "Ambiguity co-var        = NO"
            elif ls.startswith("Ambiguity duration"):
                line = "Ambiguity duration      = 600"
            elif ls.startswith("AI Ambiguity validation"):
                line = "AI Ambiguity validation = YES"
            elif ls.startswith("Cutoff elevation"):
                line = "Cutoff elevation        = 15"
            elif ls.startswith("PCO on wide-lane"):
                line = "PCO on wide-lane        = YES"
            elif ls == "+GNSS satellites":
                in_sat = True
            elif ls == "-GNSS satellites":
                in_sat = False
            elif in_sat and ls and not ls.startswith("*"):
                raw_s = ls.lstrip("#")
                if raw_s.startswith(("R", "C", "J")):
                    line = "#" + raw_s
                elif raw_s.startswith(("G", "E")):
                    line = " " + raw_s
            elif ls.startswith(("0001 ", "xxxx ", "XXXX ")):
                line = " 0001 S  GMF 9000 0.000  7 0.20 .0004 .005 0.002 0.30 0.01 300 10.00 10.00 10.00 0"
            cfg_lines.append(line)
        cfg_path = work_dir / "config_ppp"
        cfg_path.write_text("\n".join(cfg_lines) + "\n", encoding="utf-8")

        def _exec_pride(label: str, cmd: List[str], quiet: bool = False) -> Tuple[int, str]:
            rc, tail = _run_stream_proc(
                cmd,
                timeout=600,
                on_line=(None if quiet else emit),
                prefix=f"[{label}] ",
                cancel_token=cancel_token,
                cwd=str(work_dir),
            )
            if rc != 0:
                raise RuntimeError(f"PRIDE-PPPAR ({label}) epäonnistui (koodi {rc}):\n{tail}")
            return rc, tail

        # 7. Run PRIDE-PPPAR pipeline
        t_comp0 = time.monotonic()
        emit("[PPP] Vaihe 1/5: sp3orb & valtamerikuorma (otl)...")
        _exec_pride("sp3orb", [_pbin("sp3orb"), prods["sp3"].name, "-cfg", "config_ppp"], quiet=True)
        _exec_pride(
            "otl",
            [
                _pbin("otl"),
                "-b", f"{alat:.7f}", "-l", f"{alon:.7f}", "-h", f"{ah:.4f}",
                "-s", t_start.strftime("%Y/%m/%d"), t_start.strftime("%H:%M:%S.000"),
                "-e", t_end.strftime("%Y/%m/%d"), t_end.strftime("%H:%M:%S.00"),
                "-i", f"{interval:g}",
                "-o", f"otl_{tag}_0001",
            ],
            quiet=True,
        )

        emit("[PPP] Vaihe 2/5: tedit (syklien esitarkistus)...")
        _exec_pride(
            "tedit",
            [
                _pbin("tedit"), clean_obs_name,
                "-time",
                f"{t_start.year:04d}", f"{t_start.month:02d}", f"{t_start.day:02d}",
                f"{t_start.hour:02d}", f"{t_start.minute:02d}", f"{t_start.second:02d}.00",
                "-len", f"{sess_len:.2f}",
                "-int", f"{interval:g}",
                "-xyz", f"{ax:.4f}", f"{ay:.4f}", f"{az:.4f}",
                "-short", "1200", "-lc_check", "only",
                "-rhd", f"log_{tag}_0001", "-pc_check", "300", "-elev", "7",
                "-rnxn", nav_name, "-osb", f"fcb_{tag}",
                "-freq", "G12", "R12", "E15", "C26", "J12",
                "-trunc_dbd", "n", "-tighter_thre", "no", "-twnd", "0.01", "-sys", "GE",
            ],
            quiet=True,
        )

        short_epochs = max(1, int(round(600.0 / interval)))
        emit(f"[PPP] Vaihe 3/5: lsq + redig -siivous (short={short_epochs} epookkia)...")
        for jmp in (400, 200, 100, 50):
            _exec_pride(f"lsq-{jmp}", [_pbin("lsq"), "config_ppp", clean_obs_name], quiet=True)
            _, rtail = _exec_pride(
                f"redig-{jmp}",
                [_pbin("redig"), f"res_{tag}", "-jmp", str(jmp), "-sht", str(short_epochs)],
                quiet=True,
            )
            rem_m = re.search(r"NEWLY REMOVED:\s+(\d+)\s+([\d.]+%)", rtail)
            amb_m = re.search(r"NEWLY AMBIGUT:\s+(\d+)\s+([\d.]+%)", rtail)
            if rem_m or amb_m:
                emit(
                    f"[PPP]   jmp={jmp} mm: poistettu {rem_m.group(1) if rem_m else '?'} ({rem_m.group(2) if rem_m else '?'}), "
                    f"uusia ambig. {amb_m.group(1) if amb_m else '?'}"
                )

        # Float final
        _exec_pride("lsq-float", [_pbin("lsq"), "config_ppp", clean_obs_name], quiet=True)
        pos_file = work_dir / f"pos_{tag}_0001"
        res_float = _parse_pride_pos_file(pos_file)
        shutil.copy2(pos_file, job_dir / "pos_float")

        emit("[PPP] Vaihe 4/5: arsig (WL/NL-ambiguitettien kiinnitys)...")
        _, ar_tail = _exec_pride("arsig", [_pbin("arsig"), "config_ppp"], quiet=True)
        wl_pct = ""
        nl_pct = ""
        ar_m = re.search(r"FR\(ind\):\s+(\d+)\s+(\d+)\s+(\d+)\s+([\d.]+%)\s+([\d.]+%)", ar_tail)
        if ar_m:
            nl_n, wl_n, tot_n, wl_pct, nl_pct = ar_m.groups()
            emit(f"[PPP]   Kiinnitys: WL {wl_n}/{tot_n} ({wl_pct}), NL {nl_n}/{wl_n} ({nl_pct})")
        else:
            emit("[PPP]   Huom: arsig ei palauttanut WL/NL-yhteenvetoriviä.")

        emit("[PPP] Vaihe 5/5: lsq (kiinnitetty ratkaisu)...")
        _exec_pride("lsq-fix", [_pbin("lsq"), "config_ppp", clean_obs_name], quiet=True)
        res_fix = _parse_pride_pos_file(pos_file)
        shutil.copy2(pos_file, job_dir / "pos_fixed")

        itrf_xyz = res_fix["xyz"]
        itrf_lat, itrf_lon, itrf_h = ecef_to_llh(*itrf_xyz)
        l1l2_avg_shift_mm = 0.0
        if use_l1l2_avg:
            rover_ant_raw = re.sub(r"[\s\"]+", " ", str(hdr.get("antenna") or "")).strip()
            atx_lookup = str(custom_atx) if (custom_atx is not None and custom_atx.is_file()) else str(base_atx)
            pco_map = get_antenna_pco_neu_m(rover_ant_raw, atx_lookup)
            if "G01" in pco_map and "G02" in pco_map:
                g01_u = pco_map["G01"][2]
                g02_u = pco_map["G02"][2]
                du_m = 0.5 * (g01_u + g02_u)
                if abs(du_m) >= 1e-6:
                    itrf_xyz = apply_enu_offset_to_ecef(itrf_xyz[0], itrf_xyz[1], itrf_xyz[2], 0.0, 0.0, du_m)
                    itrf_lat, itrf_lon, itrf_h = ecef_to_llh(*itrf_xyz)
                    l1l2_avg_shift_mm = round(du_m * 1000.0, 2)
                    emit(
                        f"[L1/L2-keskiarvo] Rover '{rover_ant_raw}' ({pathlib.Path(atx_lookup).name}): "
                        f"korkeutta siirretty {l1l2_avg_shift_mm:+.2f} mm "
                        f"(G01={g01_u*1000:+.2f}, G02={g02_u*1000:+.2f} mm)"
                    )
                else:
                    emit(f"ℹ [L1/L2-keskiarvo] Roverin '{rover_ant_raw}' G01/G02-keskiarvo on 0.00 mm -> lisäsiirtoa ei tehty.")
            else:
                emit(
                    f"⚠ [L1/L2-keskiarvo] Roverin '{rover_ant_raw}' G01/G02-kalibrointia ei löytynyt ({pathlib.Path(atx_lookup).name}) "
                    "-> lisäsiirtoa ei tehty."
                )

        out_xyz = itrf_xyz
        frame_note = "ITRF2020 (raaka)"
        if output_frame in _NKG_FRAME_CRS:
            try:
                out_xyz = _transform_xyz_points_nkg(
                    [itrf_xyz], output_frame, to_itrf=False, epoch=obs_epoch, target_epsg="EPSG:9988", log_cb=emit
                )[0]
                frame_note = f"{output_frame} (NKG2020 @ {obs_epoch:.3f})"
                emit(f"[PPP] Kehysmuunnos valmis: ITRF2020 -> {frame_note}")
            except Exception as exc:
                emit(f"⚠ [PPP] NKG2020-muunnos epäonnistui ({exc}); näytetään ITRF2020-koordinaatit.")
                frame_note = "ITRF2020 (muunnos epäonnistui)"

        out_lat, out_lon, out_h = ecef_to_llh(*out_xyz)
        if abs(extra_dh) > 1e-9:
            out_h_corr = out_h - extra_dh
            itrf_h_corr = itrf_h - extra_dh
        else:
            out_h_corr = out_h
            itrf_h_corr = itrf_h

        elapsed_s = time.monotonic() - t_comp0
        emit(f"[PPP] Valmis ({elapsed_s:.1f} s) | {frame_note} | H = {out_h_corr:.4f} m | Sig0 = {res_fix['sig0']:.3f}")

        result = {
            "job_dir": str(job_dir),
            "obs_name": raw_obs.name,
            "frame": frame_note,
            "epoch": obs_epoch,
            "session_hours": sess_len / 3600.0,
            "interval_s": interval,
            "antenna": hdr.get("antenna", ""),
            "injected_ant_count": len(injected_ants),
            "l1l2_avg_shift_mm": l1l2_avg_shift_mm,
            "extra_dh": extra_dh,
            "itrf_xyz": list(itrf_xyz),
            "itrf_llh": [itrf_lat, itrf_lon, itrf_h_corr],
            "out_xyz": list(out_xyz),
            "out_llh": [out_lat, out_lon, out_h_corr],
            "float_xyz": list(res_float["xyz"]),
            "sig0": res_fix["sig0"],
            "nobs": res_fix["nobs"],
            "amb_line": res_fix["amb_line"],
            "wl_pct": wl_pct,
            "nl_pct": nl_pct,
            "elapsed_s": elapsed_s,
        }
        (job_dir / "ppp_result.json").write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
        return result
    except _UserCancelledError:
        shutil.rmtree(job_dir, ignore_errors=True)
        raise


# ---------------------------------------------------------------------------
# Background Qt worker & custom widgets
# ---------------------------------------------------------------------------
class _FnThread(QThread):
    succeeded = pyqtSignal(object)
    failed = pyqtSignal(str)
    cancelled = pyqtSignal(str)
    logged = pyqtSignal(str)
    confirm_requested = pyqtSignal(str, str, object)
    choice_requested = pyqtSignal(str, str, object, object)

    def __init__(self, fn: Callable[..., Any], pass_log: bool = False, pass_confirm: bool = False) -> None:
        super().__init__()
        self._fn = fn
        self._pass_log = pass_log
        self._pass_confirm = pass_confirm
        self._confirm_gate = _ConfirmGate(self._ask_confirm, self._ask_choice) if pass_confirm else None

    def _ask_confirm(self, title: str, msg: str) -> bool:
        ev = threading.Event()
        box: List[Any] = [False, ev]
        self.confirm_requested.emit(title, msg, box)
        ev.wait()
        return bool(box[0])

    def _ask_choice(self, title: str, msg: str, options: List[str]) -> int:
        ev = threading.Event()
        box: List[Any] = [-1, ev]
        self.choice_requested.emit(title, msg, options, box)
        ev.wait()
        return int(box[0])

    def run(self) -> None:
        try:
            if self._pass_log and self._pass_confirm:
                res = self._fn(self.logged.emit, self._confirm_gate)
            elif self._pass_log:
                res = self._fn(self.logged.emit)
            elif self._pass_confirm:
                res = self._fn(self._confirm_gate)
            else:
                res = self._fn()
            self.succeeded.emit(res)
        except _UserCancelledError as exc:
            self.cancelled.emit(str(exc))
        except Exception as exc:
            self.failed.emit(str(exc))


class NoWheelComboBox(QComboBox):
    """Alasvetovalikko, joka ei muuta arvoa hiiren rullalla valikon ollessa kiinni."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, event: Any) -> None:
        if self.view() and self.view().isVisible():
            super().wheelEvent(event)
            return
        event.ignore()


class MountComboBox(NoWheelComboBox):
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
QLabel#BadgeMuted {
    background-color: #f1f5f9;
    color: #475569;
    border: 1px solid #cbd5e1;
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
QPushButton#DangerBtn:hover {
    background-color: #b91c1c;
}
QPushButton#DangerBtn:disabled {
    background-color: #e2e8f0;
    color: #94a3b8;
    border: 1px solid #cbd5e1;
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
        self.resize(1180, 780)
        self.setMinimumSize(900, 640)

        self.cfg = load_config()
        self.recorder = NtripRecorder()
        self.mount_entries: List[Dict[str, str]] = []
        self._threads: List[QThread] = []
        self._ppk_cancel: Optional[_CancelToken] = None
        self._mb_cancel: Optional[_CancelToken] = None
        self._ppp_cancel: Optional[_CancelToken] = None
        self.last_job_dir: Optional[str] = None
        self._last_ppk_result: Optional[Dict[str, Any]] = None
        self._last_ppk_sig: Optional[Tuple[Any, ...]] = None
        self._last_cycle_result: Optional[Dict[str, Any]] = None
        self.rover_hdr: Dict[str, Any] = {}
        self.mb_rover_hdr: Dict[str, Any] = {}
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
        sidebar.setFixedWidth(210)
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
                "2 · PPK-laskenta (Rover + Tukari)",
                "3 · Syklianalyysi & graafit",
                "4 · Monen tukarin painotus",
                "5 · PPP-laskenta (ilman tukaria)",
            ]
        ):
            b = QPushButton(text)
            b.setObjectName("NavBtn")
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.clicked.connect(lambda _c=False, i=idx: self._switch_page(i))
            sb_lay.addWidget(b)
            self.nav_btns.append(b)

        sb_lay.addStretch(1)

        # RTKLIB + PROJ tools badge block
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
        proj_st = find_proj_status()
        p_row = QHBoxLayout()
        p_row.addWidget(QLabel("proj / NKG20"))
        p_badge = QLabel(
            "OK"
            if proj_st["ok"]
            else "Auto-lataus"
            if proj_st["engine"]
            else "Puuttuu"
        )
        p_badge.setObjectName(
            "BadgeOk"
            if proj_st["ok"]
            else "BadgeWarn"
            if proj_st["engine"]
            else "BadgeErr"
        )
        extra_txt = ", ".join(proj_st.get("extra_grids") or []) or "ladataan tarvittaessa (NO jne.)"
        p_badge.setToolTip(
            f"Moottori: {proj_st['engine'] or 'ei'} | Perusgridi: {proj_st['grid'] or 'ladataan tarvittaessa'} | Lisägridit: {extra_txt}"
        )
        p_row.addWidget(p_badge)
        tc_lay.addLayout(p_row)
        pride_st = find_pride_pppar_paths()
        pr_ok = bool(pride_st["bin"] and pride_st["table"])
        pr_row = QHBoxLayout()
        pr_row.addWidget(QLabel("PRIDE-PPP"))
        pr_badge = QLabel("OK" if pr_ok else "Puuttuu")
        pr_badge.setObjectName("BadgeOk" if pr_ok else "BadgeWarn")
        pr_badge.setToolTip(
            f"bin: {pride_st['bin'] or 'ei'} | table: {pride_st['table'] or 'ei'}"
        )
        pr_row.addWidget(pr_badge)
        tc_lay.addLayout(pr_row)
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
        self.stack.addWidget(self._build_page_ppk_unified())
        self.stack.addWidget(self._build_page_cycles())
        self.stack.addWidget(self._build_page_multibase())
        self.stack.addWidget(self._build_page_ppp())

        self._switch_page(0)

    def _switch_page(self, idx: int) -> None:
        self.stack.setCurrentIndex(idx)
        for i, btn in enumerate(self.nav_btns):
            btn.setProperty("active", "true" if i == idx else "false")
            btn.style().unpolish(btn)
            btn.style().polish(btn)
        if idx == 1:
            self._refresh_overlap_status()
        elif idx == 2:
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

    # ---------------- Page 5: Multi-Base Network Weighting ----------------
    def _build_page_multibase(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(24, 22, 24, 24)
        lay.setSpacing(14)

        title = QLabel("4. Monen tukiaseman verkkopainotus (SWEPOS / MML .zip + RTCM3)")
        title.setObjectName("PageTitle")
        lay.addWidget(title)

        card_in, il = self._make_card("Rover-tallenne & tukiasemat (SWEPOS-ryhmähaku tai MML .zip / RINEX)")
        self.mb_rover_drop = FileDropZone(
            "Pudota Roverin .rtcm3 / .obs / .rnx -tiedosto tähän tai klikkaa valitaksesi",
            "RTCM3 muunnetaan RINEXiksi kerran ja lasketaan kaikkia tukiasemia vastaan",
        )
        self.mb_rover_drop.clicked.connect(self._pick_mb_rover)
        self.mb_rover_drop.filesDropped.connect(lambda p: self._set_mb_rover(p[0]))
        il.addWidget(self.mb_rover_drop)

        r_row = QHBoxLayout()
        self.ed_mb_rover = QLineEdit()
        b_pick_r = QPushButton("Selaa...")
        b_pick_r.clicked.connect(self._pick_mb_rover)
        r_row.addWidget(self.ed_mb_rover, 1)
        r_row.addWidget(b_pick_r)
        il.addLayout(self._field("Rover-tiedosto (.rtcm3 / .obs)", self._wrap_widget(r_row)))

        mb_src_tabs = QTabWidget()

        tab_mb_swepos = QWidget()
        swl = QVBoxLayout(tab_mb_swepos)
        swl.setContentsMargins(6, 10, 6, 6)
        swl.setSpacing(8)
        sw_top = QHBoxLayout()
        self.ed_mb_min_km = QLineEdit("40")
        self.ed_mb_min_km.setFixedWidth(68)
        self.ed_mb_max_km = QLineEdit("100")
        self.ed_mb_max_km.setFixedWidth(68)
        self.ed_mb_year = QLineEdit(str(dt.datetime.now(dt.timezone.utc).year))
        self.ed_mb_year.setFixedWidth(68)
        self.ed_mb_doy = QLineEdit()
        self.ed_mb_doy.setFixedWidth(58)
        self.ed_mb_doy.setPlaceholderText("auto")
        self.btn_mb_ftp_list = QPushButton("🔍 Hae & lajittele asemat")
        self.btn_mb_ftp_list.setToolTip("Hakee SWEPOS FTP:ltä saatavilla olevat asemat (käyttää sivun 2 FTP-tunnuksia) ja lajittelee ne etäisyyden mukaan")
        self.btn_mb_ftp_list.clicked.connect(self._on_mb_ftp_stations)
        self.btn_mb_ftp_range = QPushButton("☑ Valitse väli (km)")
        self.btn_mb_ftp_range.clicked.connect(self._apply_mb_swepos_range)
        self.btn_mb_ftp_none = QPushButton("Tyhjennä valinta")
        self.btn_mb_ftp_none.clicked.connect(self._clear_mb_swepos_selection)
        sw_top.addLayout(self._field("Min km", self.ed_mb_min_km))
        sw_top.addLayout(self._field("Max km", self.ed_mb_max_km))
        sw_top.addLayout(self._field("Vuosi", self.ed_mb_year))
        sw_top.addLayout(self._field("DOY", self.ed_mb_doy))
        sw_top.addWidget(self.btn_mb_ftp_list)
        sw_top.addWidget(self.btn_mb_ftp_range)
        sw_top.addWidget(self.btn_mb_ftp_none)
        sw_top.addStretch(1)
        swl.addLayout(sw_top)

        self.lst_mb_swepos = QListWidget()
        self.lst_mb_swepos.setMaximumHeight(135)
        self.lst_mb_swepos.itemChanged.connect(self._update_mb_swepos_status)
        swl.addWidget(self.lst_mb_swepos)

        sw_bot = QHBoxLayout()
        self.btn_mb_ftp_dl = QPushButton("⬇ Lataa valitut SWEPOS-asemat listaan")
        self.btn_mb_ftp_dl.setObjectName("PrimaryBtn")
        self.btn_mb_ftp_dl.clicked.connect(self._on_mb_ftp_download)
        self.lbl_mb_swepos_status = QLabel("Hae ensin asemat (40–100 km tai haluamasi väli), ruksaa asemat ja lataa ne alle.")
        self.lbl_mb_swepos_status.setObjectName("Muted")
        self.lbl_mb_swepos_status.setWordWrap(True)
        sw_bot.addWidget(self.btn_mb_ftp_dl)
        sw_bot.addWidget(self.lbl_mb_swepos_status, 1)
        swl.addLayout(sw_bot)
        mb_src_tabs.addTab(tab_mb_swepos, "Ruotsi — SWEPOS FTP (hae monta asemaa kerralla)")

        tab_mb_mml = QWidget()
        mmll = QVBoxLayout(tab_mb_mml)
        mmll.setContentsMargins(6, 10, 6, 6)
        mmll.setSpacing(8)
        self.mb_zip_drop = FileDropZone(
            "Pudota MML-tukiasemien .zip-paketit tähän (useita kerralla) tai klikkaa lisätäksesi",
            "Jokainen .zip puretaan automaattisesti omaksi tukiasemakseen (obs + nav)",
        )
        self.mb_zip_drop.clicked.connect(self._pick_mb_zips)
        self.mb_zip_drop.filesDropped.connect(self._ingest_mb_zips)
        mmll.addWidget(self.mb_zip_drop)

        z_btns = QHBoxLayout()
        b_add_zips = QPushButton("+ Lisää MML .zip / RINEX...")
        b_add_zips.clicked.connect(self._pick_mb_zips)
        z_btns.addWidget(b_add_zips)
        z_btns.addStretch(1)
        mmll.addLayout(z_btns)
        mb_src_tabs.addTab(tab_mb_mml, "Suomi — MML .zip / RINEX")

        tab_mb_bkg = QWidget()
        bkl = QVBoxLayout(tab_mb_bkg)
        bkl.setContentsMargins(6, 10, 6, 6)
        bkl.setSpacing(8)
        bk_top = QHBoxLayout()
        bk_top.setSpacing(6)
        self.cmb_mb_bkg_net = NoWheelComboBox()
        self.cmb_mb_bkg_net.addItems(["EUREF", "IGS"])
        self.cmb_mb_bkg_net.setFixedWidth(78)
        self.ed_mb_bkg_cc = QLineEdit("NOR,FIN,SWE,DNK")
        self.ed_mb_bkg_cc.setFixedWidth(135)
        self.ed_mb_bkg_cc.setPlaceholderText("kaikki")
        self.ed_mb_bkg_cc.setToolTip("Pilkuilla erotetut 3-kirjaimiset maakoodit (esim. NOR,FIN,SWE,DNK,EST,ISL) tai tyhjä = kaikki")
        self.ed_mb_bkg_min_km = QLineEdit("0")
        self.ed_mb_bkg_min_km.setFixedWidth(52)
        self.ed_mb_bkg_max_km = QLineEdit("800")
        self.ed_mb_bkg_max_km.setFixedWidth(58)
        self.ed_mb_bkg_year = QLineEdit(str(dt.datetime.now(dt.timezone.utc).year))
        self.ed_mb_bkg_year.setFixedWidth(58)
        self.ed_mb_bkg_doy = QLineEdit()
        self.ed_mb_bkg_doy.setFixedWidth(48)
        self.ed_mb_bkg_doy.setPlaceholderText("auto")
        self.btn_mb_bkg_list = QPushButton("🔍 Hae && lajittele")
        self.btn_mb_bkg_list.setToolTip("Hakee BKG/BEV:n ilmaiset EUREF/IGS-asemat ilman kirjautumista ja lajittelee ne etäisyyden mukaan")
        self.btn_mb_bkg_list.clicked.connect(self._on_mb_bkg_stations)
        self.btn_mb_bkg_range = QPushButton("☑ Valitse väli (km)")
        self.btn_mb_bkg_range.clicked.connect(self._apply_mb_bkg_range)
        self.btn_mb_bkg_none = QPushButton("Tyhjennä valinta")
        self.btn_mb_bkg_none.clicked.connect(self._clear_mb_bkg_selection)
        bk_top.addLayout(self._field("Verkko", self.cmb_mb_bkg_net))
        bk_top.addLayout(self._field("Maat", self.ed_mb_bkg_cc))
        bk_top.addLayout(self._field("Min km", self.ed_mb_bkg_min_km))
        bk_top.addLayout(self._field("Max km", self.ed_mb_bkg_max_km))
        bk_top.addLayout(self._field("Vuosi", self.ed_mb_bkg_year))
        bk_top.addLayout(self._field("DOY", self.ed_mb_bkg_doy))
        bk_top.addStretch(1)
        bkl.addLayout(bk_top)
        bk_btns = QHBoxLayout()
        bk_btns.addWidget(self.btn_mb_bkg_list)
        bk_btns.addWidget(self.btn_mb_bkg_range)
        bk_btns.addWidget(self.btn_mb_bkg_none)
        bk_btns.addStretch(1)
        bkl.addLayout(bk_btns)

        self.lst_mb_bkg = QListWidget()
        self.lst_mb_bkg.setMaximumHeight(135)
        self.lst_mb_bkg.itemChanged.connect(self._update_mb_bkg_status)
        bkl.addWidget(self.lst_mb_bkg)

        bk_bot = QHBoxLayout()
        self.btn_mb_bkg_dl = QPushButton("⬇ Lataa valitut BKG-asemat listaan")
        self.btn_mb_bkg_dl.setObjectName("PrimaryBtn")
        self.btn_mb_bkg_dl.clicked.connect(self._on_mb_bkg_download)
        self.lbl_mb_bkg_status = QLabel("Ilmainen HTTPS (ei tunnuksia): hae EUREF/IGS-asemat useasta maasta kerralla ja lataa listaan.")
        self.lbl_mb_bkg_status.setObjectName("Muted")
        self.lbl_mb_bkg_status.setWordWrap(True)
        bk_bot.addWidget(self.btn_mb_bkg_dl)
        bk_bot.addWidget(self.lbl_mb_bkg_status, 1)
        bkl.addLayout(bk_bot)
        mb_src_tabs.addTab(tab_mb_bkg, "Eurooppa — BKG EUREF / IGS (ilmainen)")

        il.addWidget(mb_src_tabs)

        list_wrap = QVBoxLayout()
        list_wrap.setSpacing(4)
        lbl_st_hdr = QLabel("Tukiasemat & asemakohtaiset parametrit ('<Oletus>' käyttää yleisasetuksia):")
        lbl_st_hdr.setWordWrap(True)
        list_wrap.addWidget(lbl_st_hdr)
        list_hdr = QHBoxLayout()
        b_copy_defs = QPushButton("📋 Kopioi yleisasetukset riveille")
        b_copy_defs.setToolTip("Kopioi yllä valitut yleisasetukset jokaiselle tukiasemariville erikseen muokattavaksi")
        b_copy_defs.clicked.connect(self._copy_mb_defaults_to_rows)
        b_reset_defs = QPushButton("↺ Palauta <Oletus>")
        b_reset_defs.setToolTip("Palauttaa kaikkien asemien parametrit käyttämään yllä olevia yleisasetuksia")
        b_reset_defs.clicked.connect(self._reset_mb_rows_to_default)
        b_clr_zips = QPushButton("Tyhjennä lista")
        b_clr_zips.clicked.connect(self._clear_mb_station_rows)
        list_hdr.addWidget(b_copy_defs)
        list_hdr.addWidget(b_reset_defs)
        list_hdr.addWidget(b_clr_zips)
        list_hdr.addStretch(1)
        list_wrap.addLayout(list_hdr)
        il.addLayout(list_wrap)

        self.tbl_mb_stations = QTableWidget(0, 11)
        self.tbl_mb_stations.setHorizontalHeaderLabels(
            ["Käytä", "Tukiasema / Paketti", "Radat", "Atmosfääri", "Taajuudet", "Konstell.", "Tila", "Maski (°)", "VMF3", ".atx", "Poista"]
        )
        hdr_st = self.tbl_mb_stations.horizontalHeader()
        hdr_st.setSectionResizeMode(QHeaderView.ResizeMode.Interactive)
        hdr_st.setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
        col_widths = {0: 52, 2: 140, 3: 185, 4: 92, 5: 92, 6: 92, 7: 68, 8: 82, 9: 82, 10: 54}
        for c_i, cw in col_widths.items():
            self.tbl_mb_stations.setColumnWidth(c_i, cw)
        self.tbl_mb_stations.verticalHeader().setDefaultSectionSize(32)
        self.tbl_mb_stations.verticalHeader().setVisible(False)
        self.tbl_mb_stations.setAlternatingRowColors(True)
        self.tbl_mb_stations.setMinimumHeight(185)
        il.addWidget(self.tbl_mb_stations)

        preset_row = QHBoxLayout()
        preset_row.setSpacing(10)
        self.cmb_mb_preset = NoWheelComboBox()
        self.cmb_mb_preset.addItems(self._PPK_PRESET_NAMES)
        self.cmb_mb_preset.setToolTip(
            "Valitsee suoraan testitulosten perusteella parhaat asetukset (Radat, Atmosfääri, Maski, VMF3, OTL)."
        )
        self.cmb_mb_preset.currentTextChanged.connect(lambda t: self._on_preset_selected(t))
        self.lbl_mb_preset_hint = QLabel("")
        self.lbl_mb_preset_hint.setObjectName("Muted")
        self.lbl_mb_preset_hint.setWordWrap(True)
        self.ed_mb_mask = QLineEdit("15")
        self.ed_mb_mask.setFixedWidth(54)
        self.ed_mb_mask.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.ed_mb_mask.setToolTip("Korkeuskulmamaski (°). 10° on paras est-ztd:llä täyskalibroidussa 24 h ajossa; muuten 15°.")
        self.ed_mb_mask.textEdited.connect(lambda t: self._sync_mask_from_mb(t))
        preset_row.addLayout(self._field("Suositusprofiili (pikavalinta)", self.cmb_mb_preset))
        preset_row.addLayout(self._field("Maski (°)", self.ed_mb_mask))
        preset_row.addWidget(self.lbl_mb_preset_hint, 1)
        il.addLayout(preset_row)

        opt_row1 = QHBoxLayout()
        opt_row1.setSpacing(8)
        self.cmb_mb_weight = NoWheelComboBox()
        self.cmb_mb_weight.addItems(
            [
                "FIX% / (d² · σ²) (Suositeltu)",
                "FIX% / d² (Etäisyyspainotus)",
                "1 / σ² (Keskihajontapainotus)",
                "Tasapaino (keskiarvo)",
            ]
        )
        self.cmb_mb_atmo = NoWheelComboBox()
        self.cmb_mb_atmo.addItems(
            [
                "Auto-vertailu (valitse paras per asema)",
                "Iono-free (dual-freq + saas)",
                "Iono-free + ZTD (dual-freq + est-ztd)",
                "Iono-free + ZTD + Grad (dual-freq + est-ztdgrad)",
                "IONEX (ionex-tec + saas)",
                "Lyhyt (brdc + saas)",
                "Auto",
                "Pitkä (est-stec + est-ztd)",
            ]
        )
        self.cmb_mb_products = NoWheelComboBox()
        self.cmb_mb_products.addItems(
            [
                "Broadcast (vakio)",
                "Rapid (.sp3 + IONEX, auto)",
                "Final (.sp3 + IONEX, auto)",
            ]
        )
        self.cmb_mb_freq = NoWheelComboBox()
        self.cmb_mb_freq.addItems(["l1+l2", "l1+l2+l5"])
        self.cmb_mb_sys = NoWheelComboBox()
        self.cmb_mb_sys.addItems(["G,E", "G,E,C", "G,R,E,C", "G", "G,R", "G,R,E"])
        self.cmb_mb_posmode = NoWheelComboBox()
        self.cmb_mb_posmode.addItems(["static", "kinematic"])
        self.ed_mb_min_fix = QLineEdit("30")
        self.ed_mb_min_fix.setFixedWidth(56)
        self.cmb_mb_out_frame = NoWheelComboBox()
        self.cmb_mb_out_frame.addItems(
            [
                "Auto (roverin/lähin kehys)",
                "SWEREF99",
                "EUREF-FIN",
                "EUREF89",
                "ETRS89-DNK",
                "ITRF2020",
            ]
        )
        self.ed_mb_tr = QLineEdit()
        self.ed_mb_tr.setPlaceholderText("auto nimestä YYYYMMDD")
        opt_row1.addLayout(self._field("Painotus", self.cmb_mb_weight))
        opt_row1.addLayout(self._field("Radat & Ionosfääri", self.cmb_mb_products))
        opt_row1.addLayout(self._field("Atmosfäärimalli", self.cmb_mb_atmo))
        il.addLayout(opt_row1)

        opt_row2 = QHBoxLayout()
        opt_row2.setSpacing(8)
        opt_row2.addLayout(self._field("Taajuudet", self.cmb_mb_freq))
        opt_row2.addLayout(self._field("Konstellaatiot", self.cmb_mb_sys))
        opt_row2.addLayout(self._field("Tila", self.cmb_mb_posmode))
        opt_row2.addLayout(self._field("Tulostuskehys", self.cmb_mb_out_frame))
        opt_row2.addLayout(self._field("Min FIX-%", self.ed_mb_min_fix))
        opt_row2.addLayout(self._field("RTCM3-aika (-tr)", self.ed_mb_tr))
        il.addLayout(opt_row2)

        mb_help_row = QHBoxLayout()
        self.lbl_mb_atmo_help = QLabel()
        self.lbl_mb_atmo_help.setObjectName("Muted")
        self.lbl_mb_atmo_help.setWordWrap(True)
        b_mb_help = QPushButton("❓ Mallien selitykset")
        b_mb_help.clicked.connect(self._show_atmo_help_dialog)
        mb_help_row.addWidget(self.lbl_mb_atmo_help, 1)
        mb_help_row.addWidget(b_mb_help)
        il.addLayout(mb_help_row)
        self.cmb_mb_atmo.currentTextChanged.connect(self._update_atmo_help_labels)

        mb_atx_row = QHBoxLayout()
        self.chk_mb_use_atx = QCheckBox("Käytä antennikalibrointia (.atx)")
        self.chk_mb_use_atx.setToolTip("Valinnainen: ota pois käytöstä vertaillaksesi tulosta ilman ANTEX (.atx) -kalibrointia.")
        self.chk_mb_use_atx.toggled.connect(lambda c: self._on_toggle_atx(c, from_mb=True))
        self.ed_mb_atx_path = QLineEdit()
        self.ed_mb_atx_path.setPlaceholderText("Tyhjä = oletus (igs14.atx) tai valitse custom_rover.atx...")
        self.ed_mb_atx_path.editingFinished.connect(lambda: self._on_atx_path_edited(from_mb=True))
        self.btn_mb_browse_atx = QPushButton("Valitse .atx...")
        self.btn_mb_browse_atx.setToolTip("Valitse antennikalibrointitiedosto (.atx) tietokoneelta")
        self.btn_mb_browse_atx.clicked.connect(self._on_browse_atx)
        self.btn_mb_custom_atx = QPushButton("Oma kalibrointi")
        self.btn_mb_custom_atx.setToolTip("Ota käyttöön tallennettu oma L1/L2-kalibrointi (custom_rover.atx)")
        self.btn_mb_custom_atx.clicked.connect(self._on_use_custom_atx)
        self.btn_mb_reset_atx = QPushButton("Oletus-.atx")
        self.btn_mb_reset_atx.setToolTip("Poista oma L2-korjaus ja palauta vakio igs14.atx")
        self.btn_mb_reset_atx.clicked.connect(self._on_reset_atx)
        self.lbl_mb_atx = QLabel("-")
        self.lbl_mb_atx.setObjectName("BadgeOk")
        mb_atx_row.addWidget(self.chk_mb_use_atx)
        mb_atx_row.addWidget(self.ed_mb_atx_path, 1)
        mb_atx_row.addWidget(self.btn_mb_browse_atx)
        mb_atx_row.addWidget(self.btn_mb_custom_atx)
        mb_atx_row.addWidget(self.btn_mb_reset_atx)
        mb_atx_row.addWidget(self.lbl_mb_atx)
        il.addLayout(mb_atx_row)

        mb_opt2_row = QHBoxLayout()
        self.chk_mb_vmf3 = QCheckBox("Säämalli:")
        self.chk_mb_vmf3.setToolTip(
            "Käyttää valittua säämallia (TU Wien VMF3/V3GR tai MET Norway MEPS 2.5 km)."
        )
        self.chk_mb_vmf3.toggled.connect(lambda c: self._on_toggle_vmf3(c))
        mb_opt2_row.addWidget(self.chk_mb_vmf3)
        self.cmb_mb_trop_model = NoWheelComboBox()
        self.cmb_mb_trop_model.addItems(["VMF3 (TU Wien)", "MEPS 2.5 km (MET Norway)", "Auto (VMF3 → MEPS)"])
        self.cmb_mb_trop_model.currentTextChanged.connect(lambda t: self._on_change_trop_model(t))
        mb_opt2_row.addWidget(self.cmb_mb_trop_model)
        self.chk_mb_otl = QCheckBox("Merivuorovesi (OTL / FES2014b)")
        self.chk_mb_otl.setToolTip(
            "Lataa EPNCB EPN_FES2014b.BLQ-kertoimet (solid+otl). Tärkeä Atlantin/Jäämeren rannikolla (esim. LROC, CASC, KILP, TRO1). Kytkeytyy vain jos molemmat asemat ovat 500 km sisällä EPN-verkosta."
        )
        self.chk_mb_otl.toggled.connect(lambda c: self._on_toggle_otl(c))
        mb_opt2_row.addWidget(self.chk_mb_otl)
        mb_opt2_row.addStretch(1)
        self.btn_mb_sci_toggle = QPushButton("▸ Tieteelliset lisäkorjaukset (< 1 mm)")
        self.btn_mb_sci_toggle.setCheckable(True)
        self.btn_mb_sci_toggle.setToolTip("Näytä/piilota harvoin tarvittavat < 1 mm korjaukset (pole tide, I2, phase windup).")
        self.btn_mb_sci_toggle.toggled.connect(lambda c: self._on_toggle_sci_panel(c))
        mb_opt2_row.addWidget(self.btn_mb_sci_toggle)
        il.addLayout(mb_opt2_row)

        self.mb_sci_panel = QWidget()
        mb_sci_wrap = QVBoxLayout(self.mb_sci_panel)
        mb_sci_wrap.setContentsMargins(12, 2, 0, 2)
        mb_sci_wrap.setSpacing(2)
        mb_sci_lay = QHBoxLayout()
        self.chk_mb_spole = QCheckBox("Napavuorovesi (ERP)")
        self.chk_mb_spole.setToolTip(
            "Lataa automaattisesti IGS Rapid/Final ERP-tiedoston ja ottaa käyttöön pole tide (spole) -korjauksen (< 1 mm)."
        )
        self.chk_mb_spole.toggled.connect(lambda c: self._on_toggle_spole(c))
        mb_sci_lay.addWidget(self.chk_mb_spole)
        self.chk_mb_iono2 = QCheckBox("2. kert. ionosfääri (I2)")
        self.chk_mb_iono2.setToolTip(
            "Esikorjaa RINEX 3.x -havainnot IGRF-14 + IONEX GIM -mallilla (1/f³-termi). Hyöty lähinnä kesällä/korkeassa TEC:ssä."
        )
        self.chk_mb_iono2.toggled.connect(lambda c: self._on_toggle_iono2(c))
        mb_sci_lay.addWidget(self.chk_mb_iono2)
        self.chk_mb_phw = QCheckBox("Phase windup (Wu 1993)")
        self.chk_mb_phw.setToolTip(
            "Esikorjaa RINEX 3.x -kantoaaltovaiheet (Wu et al. 1993). Voi laskea FIXiä hieman yksittäisillä asemilla."
        )
        self.chk_mb_phw.toggled.connect(lambda c: self._on_toggle_phw(c))
        mb_sci_lay.addWidget(self.chk_mb_phw)
        mb_sci_lay.addStretch(1)
        mb_sci_wrap.addLayout(mb_sci_lay)
        lbl_mb_sci_note = QLabel("Suomen talvessa vaikutus < 1 mm (pidä normaalisti pois päältä).")
        lbl_mb_sci_note.setObjectName("Muted")
        lbl_mb_sci_note.setWordWrap(True)
        mb_sci_wrap.addWidget(lbl_mb_sci_note)
        self.mb_sci_panel.setVisible(False)
        il.addWidget(self.mb_sci_panel)

        mb_l1l2_row = QHBoxLayout()
        self.chk_mb_l1l2_avg = QCheckBox("Muunna tulos L1/L2-keskiarvoksi (roverin .atx)")
        self.chk_mb_l1l2_avg.setToolTip(
            "Siirtää korkeutta automaattisesti roverin G01/G02-vaihekeskipisteiden puoliväliin valitusta .atx-tiedostosta (esim. custom_rover.atx) "
            "vieraita L1+L2-rovereita varten.\n"
            "• ÄLÄ käytä dual-freq-tilaa ilman antennikalibrointia (~+40 mm korkeusvirhe).\n"
            "• Lyhyellä (< 15 km) brdc-ajolla ilman kalibrointia tulos on jo L1+L2-keskiarvo, jolloin ohjelma ei tee lisäsiirtoa."
        )
        self.chk_mb_l1l2_avg.toggled.connect(lambda c: self._on_toggle_l1l2_avg(c))
        self.lbl_mb_l1l2_hint = QLabel("")
        self.lbl_mb_l1l2_hint.setWordWrap(True)
        self.lbl_mb_l1l2_hint.setVisible(False)
        mb_l1l2_row.addWidget(self.chk_mb_l1l2_avg)
        mb_l1l2_row.addWidget(self.lbl_mb_l1l2_hint, 1)
        self.chk_mb_thin_30s = QCheckBox("Harvenna 30 s väleille (nopeampi)")
        self.chk_mb_thin_30s.setToolTip(
            "Harventaa roverin .rtcm3 / 1 Hz .obs -havainnot 30 s väleille (convbin -ti 30). "
            "Nopeuttaa pitkää staattista laskentaa huomattavasti."
        )
        self.chk_mb_thin_30s.toggled.connect(lambda c: self._on_toggle_thin_30s(c))
        mb_l1l2_row.addWidget(self.chk_mb_thin_30s)
        il.addLayout(mb_l1l2_row)

        act_row = QHBoxLayout()
        self.btn_mb_solve = QPushButton("▶ Laske verkkopainotus (kaikki tukiasemat)")
        self.btn_mb_solve.setObjectName("PrimaryBtn")
        self.btn_mb_solve.setMinimumHeight(38)
        self.btn_mb_solve.clicked.connect(self._on_solve_multibase)
        self.btn_mb_stop = QPushButton("■ Pysäytä")
        self.btn_mb_stop.setObjectName("DangerBtn")
        self.btn_mb_stop.setMinimumHeight(38)
        self.btn_mb_stop.setEnabled(False)
        self.btn_mb_stop.setToolTip("Pysäyttää käynnissä olevan verkkolaskennan ja poistaa sen luomat tiedostot")
        self.btn_mb_stop.clicked.connect(self._on_stop_multibase)
        self.btn_mb_open = QPushButton("Avaa tuloskansio")
        self.btn_mb_open.clicked.connect(lambda: self._open_folder(self.last_mb_dir or str(WORK_DIR / "jobs")))
        act_row.addWidget(self.btn_mb_solve)
        act_row.addWidget(self.btn_mb_stop)
        act_row.addWidget(self.btn_mb_open)
        act_row.addStretch(1)
        il.addLayout(act_row)

        self.mb_pbar = QProgressBar()
        self.mb_pbar.setRange(0, 0)
        self.mb_pbar.setVisible(False)
        il.addWidget(self.mb_pbar)
        lay.addWidget(card_in)

        card_res, rl = self._make_card("Verkkotasoitetut & painotetut koordinaatit")
        kpi_row = QHBoxLayout()
        kpi_row.setSpacing(10)
        self.kpi_mb_acc = self._make_kpi("Hyväksytyt asemat", "-")
        self.kpi_mb_fix = self._make_kpi("Painotettu FIX-%", "-")
        self.kpi_mb_spread = self._make_kpi("Hajonta E/N/U (max-min)", "-")
        self.kpi_mb_h = self._make_kpi("Painotettu korkeus H", "-")
        for k in (self.kpi_mb_acc[0], self.kpi_mb_fix[0], self.kpi_mb_spread[0], self.kpi_mb_h[0]):
            kpi_row.addWidget(k)
        rl.addLayout(kpi_row)

        self.ed_mb_xyz = QLineEdit()
        self.ed_mb_xyz.setReadOnly(True)
        self.ed_mb_xyz.setFont(QFont("Monospace", 11))
        self.btn_mb_copy_xyz = QPushButton("Kopioi XYZ")
        self.btn_mb_copy_xyz.clicked.connect(
            lambda: self._copy_with_feedback(self.ed_mb_xyz.text(), self.btn_mb_copy_xyz, "Kopioi XYZ")
        )

        self.ed_mb_llh = QLineEdit()
        self.ed_mb_llh.setReadOnly(True)
        self.ed_mb_llh.setFont(QFont("Monospace", 11))
        self.btn_mb_copy_llh = QPushButton("Kopioi GPS Dec")
        self.btn_mb_copy_llh.clicked.connect(
            lambda: self._copy_with_feedback(self.ed_mb_llh.text(), self.btn_mb_copy_llh, "Kopioi GPS Dec")
        )

        cgrid = QGridLayout()
        cgrid.setSpacing(8)
        cgrid.addWidget(QLabel("ECEF XYZ (m):"), 0, 0)
        cgrid.addWidget(self.ed_mb_xyz, 0, 1)
        cgrid.addWidget(self.btn_mb_copy_xyz, 0, 2)
        cgrid.addWidget(QLabel("GPS Dec (Lat, Lon, H):"), 1, 0)
        cgrid.addWidget(self.ed_mb_llh, 1, 1)
        cgrid.addWidget(self.btn_mb_copy_llh, 1, 2)
        rl.addLayout(cgrid)

        self.tbl_mb = QTableWidget(0, 11)
        self.tbl_mb.setHorizontalHeaderLabels(
            ["Asema", "Kantaväli", "Atmosfääri", "FIX-%", "Std 3D (mm)", "Paino (%)", "Lat", "Lon", "H (m)", "Ero verkkoon E/N/U (mm)", "Ero roveriin E/N/U (mm)"]
        )
        self.tbl_mb.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.tbl_mb.setAlternatingRowColors(True)
        self.tbl_mb.setMinimumHeight(170)
        rl.addWidget(self.tbl_mb)

        self.txt_mb_log = QTextEdit()
        self.txt_mb_log.setReadOnly(True)
        self.txt_mb_log.setMinimumHeight(110)
        rl.addWidget(self.txt_mb_log)
        lay.addWidget(card_res, 1)

        self.last_mb_dir = ""
        return page

    # ---------------- Page 2: Unified PPK (Rover + SWEPOS / MML .zip + Solver) ----------------
    def _build_page_ppk_unified(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(24, 22, 24, 24)
        lay.setSpacing(14)

        title = QLabel("2. PPK-laskenta (Rover + SWEPOS / MML .zip)")
        title.setObjectName("PageTitle")
        lay.addWidget(title)

        # Card 1: Rover file
        card_r, rl_in = self._make_card("1. Valitse Rover-tiedosto (.rtcm3 / RINEX)")
        self.rover_drop = FileDropZone(
            "Pudota Roverin .rtcm3 / .obs / .rnx / .crx.gz tähän tai klikkaa valitaksesi",
            "Tukee sekä raakoja str2str-tallenteita (.rtcm3) että RINEX-tiedostoja",
        )
        self.rover_drop.clicked.connect(self._pick_rover_file)
        self.rover_drop.filesDropped.connect(lambda p: self._set_rover_file(p[0]))
        rl_in.addWidget(self.rover_drop)

        r_row = QHBoxLayout()
        self.ed_rover_path = QLineEdit()
        self.ed_rover_path.editingFinished.connect(self._refresh_rover_header)
        b_pick_r = QPushButton("Selaa...")
        b_pick_r.clicked.connect(self._pick_rover_file)
        self.ed_tr = QLineEdit()
        self.ed_tr.setPlaceholderText("auto nimestä YYYYMMDD tai YYYY/MM/DD HH:MM:SS")
        self.ed_tr.setMaximumWidth(250)
        r_row.addWidget(self.ed_rover_path, 1)
        r_row.addWidget(b_pick_r)
        r_row.addWidget(self.ed_tr)
        rl_in.addLayout(self._field("Rover-tiedosto & valinnainen RTCM3-aika (-tr)", self._wrap_widget(r_row)))
        lay.addWidget(card_r)

        # Card 2: Base station (SWEPOS or MML .zip)
        card_b, bl = self._make_card("2. Tukiasema — lataa SWEPOS tai anna MML .zip")
        base_tabs = QTabWidget()

        # Tab A: SWEPOS
        tab_swepos = QWidget()
        fl = QVBoxLayout(tab_swepos)
        fl.setContentsMargins(10, 12, 10, 10)
        fl.setSpacing(10)
        g = QGridLayout()
        g.setSpacing(8)
        self.ed_ftp_host = QLineEdit()
        self.ed_ftp_user = QLineEdit()
        self.ed_ftp_pass = QLineEdit()
        self.ed_ftp_year = QLineEdit()
        self.ed_ftp_doy = QLineEdit()
        self.ed_ftp_station = QLineEdit()
        self.cmb_ftp_stations = NoWheelComboBox()
        self.cmb_ftp_stations.addItem("Valitse asema listasta (klikkaa 'Listaa lähimmät')...")
        self.cmb_ftp_stations.currentIndexChanged.connect(self._on_ftp_station_picked)

        g.addLayout(self._field("FTP-palvelin", self.ed_ftp_host), 0, 0, 1, 2)
        g.addLayout(self._field("Käyttäjä", self.ed_ftp_user), 0, 2)
        g.addLayout(self._field("Salasana", self._make_pw_row(self.ed_ftp_pass)), 0, 3, 1, 2)
        g.addLayout(self._field("Vuosi", self.ed_ftp_year), 1, 0)
        g.addLayout(self._field("Päivä (DOY)", self.ed_ftp_doy), 1, 1)
        g.addLayout(self._field("Asema", self.ed_ftp_station), 1, 2)
        g.addLayout(self._field("Lähimmät asemat (klikkaa)", self.cmb_ftp_stations), 1, 3, 1, 2)

        ftp_btns = QHBoxLayout()
        b_auto = QPushButton("⚡ Hae SWEPOS Roverin ajan mukaan")
        b_auto.setObjectName("PrimaryBtn")
        b_auto.clicked.connect(self._on_ftp_auto_from_rover)
        b_dl = QPushButton("Lataa päivä")
        b_dl.clicked.connect(self._on_ftp_download)
        b_days = QPushButton("Hae päivät")
        b_days.clicked.connect(self._on_ftp_days)
        b_st = QPushButton("📍 Listaa lähimmät asemat")
        b_st.clicked.connect(self._on_ftp_stations)
        ftp_btns.addWidget(b_auto)
        ftp_btns.addWidget(b_dl)
        ftp_btns.addWidget(b_days)
        ftp_btns.addWidget(b_st)
        ftp_btns.addStretch(1)
        fl.addLayout(g)
        fl.addLayout(ftp_btns)

        self.lbl_ftp_status = QLabel("Valitse ensin Rover yllä ja klikkaa 'Hae SWEPOS Roverin ajan mukaan'.")
        self.lbl_ftp_status.setObjectName("Muted")
        self.lbl_ftp_status.setWordWrap(True)
        fl.addWidget(self.lbl_ftp_status)
        base_tabs.addTab(tab_swepos, "Ruotsi — SWEPOS (automaattihaku)")

        # Tab B: MML .zip / RINEX
        tab_mml = QWidget()
        ml = QVBoxLayout(tab_mml)
        ml.setContentsMargins(10, 12, 10, 10)
        ml.setSpacing(10)
        self.base_drop = FileDropZone(
            "Pudota MML .zip, RINEX tai .rtcm3 tähän tai klikkaa valitaksesi",
            "Purkaa automaattisesti .rxo / .obs / .crx.gz havainnot sekä nav/.rxn/.rxg/.rxl/.rxf/.rxp efemeridit",
        )
        self.base_drop.clicked.connect(self._pick_base_files)
        self.base_drop.filesDropped.connect(self._ingest_base_files)
        ml.addWidget(self.base_drop)

        btn_row = QHBoxLayout()
        b_obs = QPushButton("Valitse MML .zip / RINEX...")
        b_obs.setObjectName("PrimaryBtn")
        b_obs.clicked.connect(self._pick_base_files)
        b_dir = QPushButton("RTCM3-kansio...")
        b_dir.clicked.connect(self._pick_rtcm3_folder)
        b_nav = QPushButton("Lisää efemeridi / .sp3 / .inx...")
        b_nav.clicked.connect(self._pick_nav_files)
        btn_row.addWidget(b_obs)
        btn_row.addWidget(b_dir)
        btn_row.addWidget(b_nav)
        btn_row.addStretch(1)
        ml.addLayout(btn_row)
        base_tabs.addTab(tab_mml, "Suomi — MML .zip / RINEX")

        bl.addWidget(base_tabs)

        self.lbl_base_summary = QLabel("Ei vielä valittua tukiasematiedostoa.")
        self.lbl_base_summary.setObjectName("Muted")
        self.lbl_base_summary.setWordWrap(True)
        bl.addWidget(self.lbl_base_summary)

        self.lbl_overlap = QLabel("Valitse rover- ja tukiasematiedosto nähdäksesi aikavälin yhteensopivuuden.")
        self.lbl_overlap.setObjectName("Muted")
        self.lbl_overlap.setWordWrap(True)
        bl.addWidget(self.lbl_overlap)

        paths_row = QHBoxLayout()
        self.txt_base_paths = QTextEdit()
        self.txt_base_paths.setFixedHeight(58)
        self.txt_nav_paths = QTextEdit()
        self.txt_nav_paths.setFixedHeight(58)
        paths_row.addLayout(self._field("Tukiaseman havainnot", self.txt_base_paths))
        paths_row.addLayout(self._field("Efemeridit / .sp3 / IONEX", self.txt_nav_paths))
        bl.addLayout(paths_row)
        lay.addWidget(card_b)

        # Card 3: Solver options & results
        card_res, rl = self._make_card("3. Asetukset & laskentatulos")

        preset_row = QHBoxLayout()
        preset_row.setSpacing(10)
        self.cmb_preset = NoWheelComboBox()
        self.cmb_preset.addItems(self._PPK_PRESET_NAMES)
        self.cmb_preset.setToolTip(
            "Valitsee suoraan testitulosten perusteella parhaat asetukset (Radat, Atmosfääri, Maski, VMF3, OTL)."
        )
        self.cmb_preset.currentTextChanged.connect(lambda t: self._on_preset_selected(t))
        self.lbl_preset_hint = QLabel("")
        self.lbl_preset_hint.setObjectName("Muted")
        self.lbl_preset_hint.setWordWrap(True)
        preset_row.addLayout(self._field("Suositusprofiili (pikavalinta)", self.cmb_preset))
        preset_row.addWidget(self.lbl_preset_hint, 1)
        rl.addLayout(preset_row)

        opt_row1 = QHBoxLayout()
        opt_row1.setSpacing(8)
        self.cmb_products = NoWheelComboBox()
        self.cmb_products.addItems(
            [
                "Broadcast (vakio)",
                "Rapid (.sp3 + IONEX, auto)",
                "Final (.sp3 + IONEX, auto)",
            ]
        )
        self.cmb_sys = NoWheelComboBox()
        self.cmb_sys.addItems(["G,E", "G,E,C", "G,R,E,C", "G", "G,R", "G,R,E"])
        self.cmb_atmo = NoWheelComboBox()
        self.cmb_atmo.addItems(
            [
                "Auto",
                "Iono-free (dual-freq + saas)",
                "Iono-free + ZTD (dual-freq + est-ztd)",
                "Iono-free + ZTD + Grad (dual-freq + est-ztdgrad)",
                "IONEX (ionex-tec + saas)",
                "Lyhyt (brdc + saas)",
                "Pitkä (est-stec + est-ztd)",
            ]
        )
        self.cmb_freq = NoWheelComboBox()
        self.cmb_freq.addItems(["l1+l2", "l1+l2+l5"])
        self.cmb_freq.currentTextChanged.connect(lambda _t: self._update_base_summary())
        self.cmb_posmode = NoWheelComboBox()
        self.cmb_posmode.addItems(["static", "kinematic"])
        self.cmb_cores = NoWheelComboBox()
        self.cmb_cores.addItems(["Auto (moniydin)", "Moniydin", "1 ydin"])
        self.ed_mask = QLineEdit()
        self.ed_mask.setFixedWidth(56)
        self.ed_mask.textEdited.connect(lambda t: self._sync_mask_from_single(t))
        self.ed_extra_dh = QLineEdit()
        self.ed_extra_dh.setFixedWidth(74)
        self.ed_extra_dh.setPlaceholderText("0.000")
        self.chk_delta_h = QCheckBox("Lisää tukiaseman DELTA H (RINEX)")
        self.chk_auto_frame = QCheckBox("Muunna .sp3-kehys automaattisesti")
        self.chk_auto_frame.setToolTip("SWEREF 99 / EUREF-FIN ↔ ITRF2020")
        opt_row1.addLayout(self._field("Radat & Ionosfääri", self.cmb_products))
        opt_row1.addLayout(self._field("Atmosfäärimalli", self.cmb_atmo))
        opt_row1.addLayout(self._field("Konstellaatiot", self.cmb_sys))
        opt_row1.addLayout(self._field("Taajuudet", self.cmb_freq))
        rl.addLayout(opt_row1)

        opt_row2 = QHBoxLayout()
        opt_row2.setSpacing(8)
        opt_row2.addLayout(self._field("Tila", self.cmb_posmode))
        opt_row2.addLayout(self._field("Ytimet", self.cmb_cores))
        opt_row2.addLayout(self._field("Maski (°)", self.ed_mask))
        opt_row2.addLayout(self._field("Lisäkorkeus (m)", self.ed_extra_dh))
        opt_row2.addStretch(1)
        rl.addLayout(opt_row2)

        help_row = QHBoxLayout()
        self.lbl_atmo_help = QLabel()
        self.lbl_atmo_help.setObjectName("Muted")
        self.lbl_atmo_help.setWordWrap(True)
        b_atmo_help = QPushButton("❓ Mallien selitykset")
        b_atmo_help.clicked.connect(self._show_atmo_help_dialog)
        help_row.addWidget(self.lbl_atmo_help, 1)
        help_row.addWidget(b_atmo_help)
        rl.addLayout(help_row)
        self.cmb_atmo.currentTextChanged.connect(self._update_atmo_help_labels)

        self.chk_vmf3 = QCheckBox("Säämalli:")
        self.chk_vmf3.setToolTip(
            "Käyttää valittua säämallia (TU Wien VMF3/V3GR tai MET Norway MEPS 2.5 km)."
        )
        self.chk_vmf3.toggled.connect(lambda c: self._on_toggle_vmf3(c))
        self.cmb_trop_model = NoWheelComboBox()
        self.cmb_trop_model.addItems(["VMF3 (TU Wien)", "MEPS 2.5 km (MET Norway)", "Auto (VMF3 → MEPS)"])
        self.cmb_trop_model.currentTextChanged.connect(lambda t: self._on_change_trop_model(t))
        chk_row1 = QHBoxLayout()
        chk_row1.addWidget(self.chk_delta_h)
        chk_row1.addWidget(self.chk_auto_frame)
        self.chk_thin_30s = QCheckBox("Harvenna 30 s väleille (nopeampi)")
        self.chk_thin_30s.setToolTip(
            "Harventaa roverin .rtcm3 / 1 Hz .obs -havainnot 30 s väleille (convbin -ti 30). "
            "Nopeuttaa staattista laskentaa; jätä pois päältä kinemaattisessa 1 Hz ajossa."
        )
        self.chk_thin_30s.toggled.connect(lambda c: self._on_toggle_thin_30s(c))
        chk_row1.addWidget(self.chk_thin_30s)
        chk_row1.addStretch(1)
        rl.addLayout(chk_row1)

        chk_row2 = QHBoxLayout()
        chk_row2.addWidget(self.chk_vmf3)
        chk_row2.addWidget(self.cmb_trop_model)
        self.chk_otl = QCheckBox("Merivuorovesi (OTL / FES2014b)")
        self.chk_otl.setToolTip(
            "Valinnainen: lataa EPNCB EPN_FES2014b.BLQ-kertoimet ja ottaa käyttöön solid+otl-vuorovesikorjauksen (tarkka EPN-asemille, interpoloitu lähimmistä 500 km sisällä)."
        )
        self.chk_otl.toggled.connect(lambda c: self._on_toggle_otl(c))
        chk_row2.addWidget(self.chk_otl)
        chk_row2.addStretch(1)
        self.btn_sci_toggle = QPushButton("▸ Tieteelliset (< 1 mm)")
        self.btn_sci_toggle.setCheckable(True)
        self.btn_sci_toggle.setToolTip("Näytä/piilota harvoin tarvittavat < 1 mm korjaukset (pole tide, I2, phase windup).")
        self.btn_sci_toggle.toggled.connect(lambda c: self._on_toggle_sci_panel(c))
        chk_row2.addWidget(self.btn_sci_toggle)
        rl.addLayout(chk_row2)

        self.sci_panel = QWidget()
        sci_wrap = QVBoxLayout(self.sci_panel)
        sci_wrap.setContentsMargins(12, 2, 0, 2)
        sci_wrap.setSpacing(2)
        sci_row = QHBoxLayout()
        self.chk_spole = QCheckBox("Napavuorovesi (ERP)")
        self.chk_spole.setToolTip(
            "Lataa automaattisesti IGS Rapid/Final ERP-tiedoston ja ottaa käyttöön pole tide (spole) -korjauksen (< 1 mm)."
        )
        self.chk_spole.toggled.connect(lambda c: self._on_toggle_spole(c))
        self.chk_iono2 = QCheckBox("2. kert. ionosfääri (I2)")
        self.chk_iono2.setToolTip(
            "Esikorjaa RINEX 3.x -havainnot IGRF-14 + IONEX GIM -mallilla (1/f³-termi). Hyöty lähinnä kesällä/korkeassa TEC:ssä."
        )
        self.chk_iono2.toggled.connect(lambda c: self._on_toggle_iono2(c))
        self.chk_phw = QCheckBox("Phase windup (Wu 1993)")
        self.chk_phw.setToolTip(
            "Esikorjaa RINEX 3.x -kantoaaltovaiheet (Wu et al. 1993). Voi laskea FIXiä hieman yksittäisillä asemilla."
        )
        self.chk_phw.toggled.connect(lambda c: self._on_toggle_phw(c))
        sci_row.addWidget(self.chk_spole)
        sci_row.addWidget(self.chk_iono2)
        sci_row.addWidget(self.chk_phw)
        sci_row.addStretch(1)
        sci_wrap.addLayout(sci_row)
        lbl_sci_note = QLabel("Suomen talvessa vaikutus < 1 mm (pidä normaalisti pois päältä).")
        lbl_sci_note.setObjectName("Muted")
        lbl_sci_note.setWordWrap(True)
        sci_wrap.addWidget(lbl_sci_note)
        self.sci_panel.setVisible(False)
        rl.addWidget(self.sci_panel)

        l1l2_row = QHBoxLayout()
        self.chk_l1l2_avg = QCheckBox("Muunna tulos L1/L2-keskiarvoksi (roverin .atx)")
        self.chk_l1l2_avg.setToolTip(
            "Siirtää korkeutta automaattisesti roverin G01/G02-vaihekeskipisteiden puoliväliin valitusta .atx-tiedostosta (esim. custom_rover.atx) "
            "vieraita L1+L2-rovereita varten.\n"
            "• ÄLÄ käytä dual-freq-tilaa ilman antennikalibrointia (~+40 mm korkeusvirhe).\n"
            "• Lyhyellä (< 15 km) brdc-ajolla ilman kalibrointia tulos on jo L1+L2-keskiarvo, jolloin ohjelma ei tee lisäsiirtoa."
        )
        self.chk_l1l2_avg.toggled.connect(lambda c: self._on_toggle_l1l2_avg(c))
        self.lbl_l1l2_hint = QLabel("")
        self.lbl_l1l2_hint.setWordWrap(True)
        self.lbl_l1l2_hint.setVisible(False)
        l1l2_row.addWidget(self.chk_l1l2_avg)
        l1l2_row.addWidget(self.lbl_l1l2_hint, 1)
        rl.addLayout(l1l2_row)

        atx_row = QHBoxLayout()
        self.chk_use_atx = QCheckBox("Käytä antennikalibrointia (.atx)")
        self.chk_use_atx.setToolTip("Valinnainen: ota pois käytöstä, jos et halua käyttää ANTEX (.atx) -kalibrointia ollenkaan.")
        self.chk_use_atx.toggled.connect(self._on_toggle_atx)
        self.ed_atx_path = QLineEdit()
        self.ed_atx_path.setPlaceholderText("Tyhjä = automaattinen oletus (igs14.atx) tai valitse oma .atx-tiedosto...")
        self.ed_atx_path.editingFinished.connect(self._on_atx_path_edited)
        self.btn_browse_atx = QPushButton("Valitse .atx...")
        self.btn_browse_atx.setToolTip("Valitse oma antennikalibrointitiedosto (.atx) tietokoneelta")
        self.btn_browse_atx.clicked.connect(self._on_browse_atx)
        self.lbl_atx = QLabel("Antennikalibrointi (.atx): -")
        self.lbl_atx.setObjectName("BadgeOk")
        self.btn_cal_atx = QPushButton("🔧 Kalibroi L1/L2")
        self.btn_cal_atx.setToolTip("Mittaa kiinalaisen antennin L1 vs L2 vaihekeskipiste-ero lähiasemalla ja tallentaa custom_rover.atx")
        self.btn_cal_atx.clicked.connect(self._on_calibrate_rover_atx)
        self.btn_reset_atx = QPushButton("Oletus-.atx")
        self.btn_reset_atx.setToolTip("Palauta automaattinen oletustiedosto (igs14.atx)")
        self.btn_reset_atx.clicked.connect(self._on_reset_atx)
        atx_row.addWidget(self.chk_use_atx)
        atx_row.addWidget(self.ed_atx_path, 1)
        atx_row.addWidget(self.btn_browse_atx)
        atx_row.addWidget(self.btn_cal_atx)
        atx_row.addWidget(self.btn_reset_atx)
        atx_row.addWidget(self.lbl_atx)
        rl.addLayout(atx_row)

        act_row = QHBoxLayout()
        self.btn_solve = QPushButton("▶ Laske tarkat koordinaatit (RTKLIB)")
        self.btn_solve.setObjectName("PrimaryBtn")
        self.btn_solve.setMinimumHeight(38)
        self.btn_solve.clicked.connect(self._on_solve_ppk)
        self.btn_stop = QPushButton("■ Pysäytä")
        self.btn_stop.setObjectName("DangerBtn")
        self.btn_stop.setMinimumHeight(38)
        self.btn_stop.setEnabled(False)
        self.btn_stop.setToolTip("Pysäyttää käynnissä olevan laskennan ja poistaa sen luomat tiedostot")
        self.btn_stop.clicked.connect(self._on_stop_ppk)
        self.btn_open_job = QPushButton("Avaa tuloskansio")
        self.btn_open_job.clicked.connect(lambda: self._open_folder(self.last_job_dir or str(WORK_DIR / "jobs")))
        self.btn_go_cycles = QPushButton("📊 Syklianalyysi")
        self.btn_go_cycles.clicked.connect(lambda: self._switch_page(2))
        act_row.addWidget(self.btn_solve)
        act_row.addWidget(self.btn_stop)
        act_row.addWidget(self.btn_go_cycles)
        act_row.addWidget(self.btn_open_job)
        act_row.addStretch(1)
        rl.addLayout(act_row)

        self.pbar = QProgressBar()
        self.pbar.setRange(0, 0)
        self.pbar.setVisible(False)
        rl.addWidget(self.pbar)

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

        title = QLabel("3. Aikajaksoanalyysi (15 / 30 / 60 min), ionosfääri & datan rajaus")
        title.setObjectName("PageTitle")
        lay.addWidget(title)

        card_ctrl, cl = self._make_card("Analyysin asetukset (käyttää sivujen 2–3 tiedostoja ja antennikorkoa)")
        self.lbl_cycle_info = QLabel("Valitse rover- ja tukiasematiedosto sivuilla 2–3.")
        self.lbl_cycle_info.setObjectName("Muted")
        self.lbl_cycle_info.setWordWrap(True)
        cl.addWidget(self.lbl_cycle_info)

        crow = QHBoxLayout()
        crow.setSpacing(10)
        self.cmb_cycle_min = NoWheelComboBox()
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

    # ---------------- Page 5: Multi-Base Network Weighting ----------------
    def _build_page_multibase(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(24, 22, 24, 24)
        lay.setSpacing(14)

        title = QLabel("4. Monen tukiaseman verkkopainotus (SWEPOS / MML .zip + RTCM3)")
        title.setObjectName("PageTitle")
        lay.addWidget(title)

        card_in, il = self._make_card("Rover-tallenne & tukiasemat (SWEPOS-ryhmähaku tai MML .zip / RINEX)")
        self.mb_rover_drop = FileDropZone(
            "Pudota Roverin .rtcm3 / .obs / .rnx -tiedosto tähän tai klikkaa valitaksesi",
            "RTCM3 muunnetaan RINEXiksi kerran ja lasketaan kaikkia tukiasemia vastaan",
        )
        self.mb_rover_drop.clicked.connect(self._pick_mb_rover)
        self.mb_rover_drop.filesDropped.connect(lambda p: self._set_mb_rover(p[0]))
        il.addWidget(self.mb_rover_drop)

        r_row = QHBoxLayout()
        self.ed_mb_rover = QLineEdit()
        b_pick_r = QPushButton("Selaa...")
        b_pick_r.clicked.connect(self._pick_mb_rover)
        r_row.addWidget(self.ed_mb_rover, 1)
        r_row.addWidget(b_pick_r)
        il.addLayout(self._field("Rover-tiedosto (.rtcm3 / .obs)", self._wrap_widget(r_row)))

        mb_src_tabs = QTabWidget()

        tab_mb_swepos = QWidget()
        swl = QVBoxLayout(tab_mb_swepos)
        swl.setContentsMargins(6, 10, 6, 6)
        swl.setSpacing(8)
        sw_top = QHBoxLayout()
        self.ed_mb_min_km = QLineEdit("40")
        self.ed_mb_min_km.setFixedWidth(68)
        self.ed_mb_max_km = QLineEdit("100")
        self.ed_mb_max_km.setFixedWidth(68)
        self.ed_mb_year = QLineEdit(str(dt.datetime.now(dt.timezone.utc).year))
        self.ed_mb_year.setFixedWidth(68)
        self.ed_mb_doy = QLineEdit()
        self.ed_mb_doy.setFixedWidth(58)
        self.ed_mb_doy.setPlaceholderText("auto")
        self.btn_mb_ftp_list = QPushButton("🔍 Hae & lajittele asemat")
        self.btn_mb_ftp_list.setToolTip("Hakee SWEPOS FTP:ltä saatavilla olevat asemat (käyttää sivun 2 FTP-tunnuksia) ja lajittelee ne etäisyyden mukaan")
        self.btn_mb_ftp_list.clicked.connect(self._on_mb_ftp_stations)
        self.btn_mb_ftp_range = QPushButton("☑ Valitse väli (km)")
        self.btn_mb_ftp_range.clicked.connect(self._apply_mb_swepos_range)
        self.btn_mb_ftp_none = QPushButton("Tyhjennä valinta")
        self.btn_mb_ftp_none.clicked.connect(self._clear_mb_swepos_selection)
        sw_top.addLayout(self._field("Min km", self.ed_mb_min_km))
        sw_top.addLayout(self._field("Max km", self.ed_mb_max_km))
        sw_top.addLayout(self._field("Vuosi", self.ed_mb_year))
        sw_top.addLayout(self._field("DOY", self.ed_mb_doy))
        sw_top.addWidget(self.btn_mb_ftp_list)
        sw_top.addWidget(self.btn_mb_ftp_range)
        sw_top.addWidget(self.btn_mb_ftp_none)
        sw_top.addStretch(1)
        swl.addLayout(sw_top)

        self.lst_mb_swepos = QListWidget()
        self.lst_mb_swepos.setMaximumHeight(135)
        self.lst_mb_swepos.itemChanged.connect(self._update_mb_swepos_status)
        swl.addWidget(self.lst_mb_swepos)

        sw_bot = QHBoxLayout()
        self.btn_mb_ftp_dl = QPushButton("⬇ Lataa valitut SWEPOS-asemat listaan")
        self.btn_mb_ftp_dl.setObjectName("PrimaryBtn")
        self.btn_mb_ftp_dl.clicked.connect(self._on_mb_ftp_download)
        self.lbl_mb_swepos_status = QLabel("Hae ensin asemat (40–100 km tai haluamasi väli), ruksaa asemat ja lataa ne alle.")
        self.lbl_mb_swepos_status.setObjectName("Muted")
        self.lbl_mb_swepos_status.setWordWrap(True)
        sw_bot.addWidget(self.btn_mb_ftp_dl)
        sw_bot.addWidget(self.lbl_mb_swepos_status, 1)
        swl.addLayout(sw_bot)
        mb_src_tabs.addTab(tab_mb_swepos, "Ruotsi — SWEPOS FTP (hae monta asemaa kerralla)")

        tab_mb_mml = QWidget()
        mmll = QVBoxLayout(tab_mb_mml)
        mmll.setContentsMargins(6, 10, 6, 6)
        mmll.setSpacing(8)
        self.mb_zip_drop = FileDropZone(
            "Pudota MML-tukiasemien .zip-paketit tähän (useita kerralla) tai klikkaa lisätäksesi",
            "Jokainen .zip puretaan automaattisesti omaksi tukiasemakseen (obs + nav)",
        )
        self.mb_zip_drop.clicked.connect(self._pick_mb_zips)
        self.mb_zip_drop.filesDropped.connect(self._ingest_mb_zips)
        mmll.addWidget(self.mb_zip_drop)

        z_btns = QHBoxLayout()
        b_add_zips = QPushButton("+ Lisää MML .zip / RINEX...")
        b_add_zips.clicked.connect(self._pick_mb_zips)
        z_btns.addWidget(b_add_zips)
        z_btns.addStretch(1)
        mmll.addLayout(z_btns)
        mb_src_tabs.addTab(tab_mb_mml, "Suomi — MML .zip / RINEX")

        tab_mb_bkg = QWidget()
        bkl = QVBoxLayout(tab_mb_bkg)
        bkl.setContentsMargins(6, 10, 6, 6)
        bkl.setSpacing(8)
        bk_top = QHBoxLayout()
        bk_top.setSpacing(6)
        self.cmb_mb_bkg_net = NoWheelComboBox()
        self.cmb_mb_bkg_net.addItems(["EUREF", "IGS"])
        self.cmb_mb_bkg_net.setFixedWidth(78)
        self.ed_mb_bkg_cc = QLineEdit("NOR,FIN,SWE,DNK")
        self.ed_mb_bkg_cc.setFixedWidth(135)
        self.ed_mb_bkg_cc.setPlaceholderText("kaikki")
        self.ed_mb_bkg_cc.setToolTip("Pilkuilla erotetut 3-kirjaimiset maakoodit (esim. NOR,FIN,SWE,DNK,EST,ISL) tai tyhjä = kaikki")
        self.ed_mb_bkg_min_km = QLineEdit("0")
        self.ed_mb_bkg_min_km.setFixedWidth(52)
        self.ed_mb_bkg_max_km = QLineEdit("800")
        self.ed_mb_bkg_max_km.setFixedWidth(58)
        self.ed_mb_bkg_year = QLineEdit(str(dt.datetime.now(dt.timezone.utc).year))
        self.ed_mb_bkg_year.setFixedWidth(58)
        self.ed_mb_bkg_doy = QLineEdit()
        self.ed_mb_bkg_doy.setFixedWidth(48)
        self.ed_mb_bkg_doy.setPlaceholderText("auto")
        self.btn_mb_bkg_list = QPushButton("🔍 Hae && lajittele")
        self.btn_mb_bkg_list.setToolTip("Hakee BKG/BEV:n ilmaiset EUREF/IGS-asemat ilman kirjautumista ja lajittelee ne etäisyyden mukaan")
        self.btn_mb_bkg_list.clicked.connect(self._on_mb_bkg_stations)
        self.btn_mb_bkg_range = QPushButton("☑ Valitse väli (km)")
        self.btn_mb_bkg_range.clicked.connect(self._apply_mb_bkg_range)
        self.btn_mb_bkg_none = QPushButton("Tyhjennä valinta")
        self.btn_mb_bkg_none.clicked.connect(self._clear_mb_bkg_selection)
        bk_top.addLayout(self._field("Verkko", self.cmb_mb_bkg_net))
        bk_top.addLayout(self._field("Maat", self.ed_mb_bkg_cc))
        bk_top.addLayout(self._field("Min km", self.ed_mb_bkg_min_km))
        bk_top.addLayout(self._field("Max km", self.ed_mb_bkg_max_km))
        bk_top.addLayout(self._field("Vuosi", self.ed_mb_bkg_year))
        bk_top.addLayout(self._field("DOY", self.ed_mb_bkg_doy))
        bk_top.addStretch(1)
        bkl.addLayout(bk_top)
        bk_btns = QHBoxLayout()
        bk_btns.addWidget(self.btn_mb_bkg_list)
        bk_btns.addWidget(self.btn_mb_bkg_range)
        bk_btns.addWidget(self.btn_mb_bkg_none)
        bk_btns.addStretch(1)
        bkl.addLayout(bk_btns)

        self.lst_mb_bkg = QListWidget()
        self.lst_mb_bkg.setMaximumHeight(135)
        self.lst_mb_bkg.itemChanged.connect(self._update_mb_bkg_status)
        bkl.addWidget(self.lst_mb_bkg)

        bk_bot = QHBoxLayout()
        self.btn_mb_bkg_dl = QPushButton("⬇ Lataa valitut BKG-asemat listaan")
        self.btn_mb_bkg_dl.setObjectName("PrimaryBtn")
        self.btn_mb_bkg_dl.clicked.connect(self._on_mb_bkg_download)
        self.lbl_mb_bkg_status = QLabel("Ilmainen HTTPS (ei tunnuksia): hae EUREF/IGS-asemat useasta maasta kerralla ja lataa listaan.")
        self.lbl_mb_bkg_status.setObjectName("Muted")
        self.lbl_mb_bkg_status.setWordWrap(True)
        bk_bot.addWidget(self.btn_mb_bkg_dl)
        bk_bot.addWidget(self.lbl_mb_bkg_status, 1)
        bkl.addLayout(bk_bot)
        mb_src_tabs.addTab(tab_mb_bkg, "Eurooppa — BKG EUREF / IGS (ilmainen)")

        il.addWidget(mb_src_tabs)

        list_wrap = QVBoxLayout()
        list_wrap.setSpacing(4)
        lbl_st_hdr = QLabel("Tukiasemat & asemakohtaiset parametrit ('<Oletus>' käyttää yleisasetuksia):")
        lbl_st_hdr.setWordWrap(True)
        list_wrap.addWidget(lbl_st_hdr)
        list_hdr = QHBoxLayout()
        b_copy_defs = QPushButton("📋 Kopioi yleisasetukset riveille")
        b_copy_defs.setToolTip("Kopioi yllä valitut yleisasetukset jokaiselle tukiasemariville erikseen muokattavaksi")
        b_copy_defs.clicked.connect(self._copy_mb_defaults_to_rows)
        b_reset_defs = QPushButton("↺ Palauta <Oletus>")
        b_reset_defs.setToolTip("Palauttaa kaikkien asemien parametrit käyttämään yllä olevia yleisasetuksia")
        b_reset_defs.clicked.connect(self._reset_mb_rows_to_default)
        b_clr_zips = QPushButton("Tyhjennä lista")
        b_clr_zips.clicked.connect(self._clear_mb_station_rows)
        list_hdr.addWidget(b_copy_defs)
        list_hdr.addWidget(b_reset_defs)
        list_hdr.addWidget(b_clr_zips)
        list_hdr.addStretch(1)
        list_wrap.addLayout(list_hdr)
        il.addLayout(list_wrap)

        self.tbl_mb_stations = QTableWidget(0, 11)
        self.tbl_mb_stations.setHorizontalHeaderLabels(
            ["Käytä", "Tukiasema / Paketti", "Radat", "Atmosfääri", "Taajuudet", "Konstell.", "Tila", "Maski (°)", "VMF3", ".atx", "Poista"]
        )
        hdr_st = self.tbl_mb_stations.horizontalHeader()
        hdr_st.setSectionResizeMode(QHeaderView.ResizeMode.Interactive)
        hdr_st.setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
        col_widths = {0: 52, 2: 140, 3: 185, 4: 92, 5: 92, 6: 92, 7: 68, 8: 82, 9: 82, 10: 54}
        for c_i, cw in col_widths.items():
            self.tbl_mb_stations.setColumnWidth(c_i, cw)
        self.tbl_mb_stations.verticalHeader().setDefaultSectionSize(32)
        self.tbl_mb_stations.verticalHeader().setVisible(False)
        self.tbl_mb_stations.setAlternatingRowColors(True)
        self.tbl_mb_stations.setMinimumHeight(185)
        il.addWidget(self.tbl_mb_stations)

        preset_row = QHBoxLayout()
        preset_row.setSpacing(10)
        self.cmb_mb_preset = NoWheelComboBox()
        self.cmb_mb_preset.addItems(self._PPK_PRESET_NAMES)
        self.cmb_mb_preset.setToolTip(
            "Valitsee suoraan testitulosten perusteella parhaat asetukset (Radat, Atmosfääri, Maski, VMF3, OTL)."
        )
        self.cmb_mb_preset.currentTextChanged.connect(lambda t: self._on_preset_selected(t))
        self.lbl_mb_preset_hint = QLabel("")
        self.lbl_mb_preset_hint.setObjectName("Muted")
        self.lbl_mb_preset_hint.setWordWrap(True)
        self.ed_mb_mask = QLineEdit("15")
        self.ed_mb_mask.setFixedWidth(54)
        self.ed_mb_mask.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.ed_mb_mask.setToolTip("Korkeuskulmamaski (°). 10° on paras est-ztd:llä täyskalibroidussa 24 h ajossa; muuten 15°.")
        self.ed_mb_mask.textEdited.connect(lambda t: self._sync_mask_from_mb(t))
        preset_row.addLayout(self._field("Suositusprofiili (pikavalinta)", self.cmb_mb_preset))
        preset_row.addLayout(self._field("Maski (°)", self.ed_mb_mask))
        preset_row.addWidget(self.lbl_mb_preset_hint, 1)
        il.addLayout(preset_row)

        opt_row1 = QHBoxLayout()
        opt_row1.setSpacing(8)
        self.cmb_mb_weight = NoWheelComboBox()
        self.cmb_mb_weight.addItems(
            [
                "FIX% / (d² · σ²) (Suositeltu)",
                "FIX% / d² (Etäisyyspainotus)",
                "1 / σ² (Keskihajontapainotus)",
                "Tasapaino (keskiarvo)",
            ]
        )
        self.cmb_mb_atmo = NoWheelComboBox()
        self.cmb_mb_atmo.addItems(
            [
                "Auto-vertailu (valitse paras per asema)",
                "Iono-free (dual-freq + saas)",
                "Iono-free + ZTD (dual-freq + est-ztd)",
                "Iono-free + ZTD + Grad (dual-freq + est-ztdgrad)",
                "IONEX (ionex-tec + saas)",
                "Lyhyt (brdc + saas)",
                "Auto",
                "Pitkä (est-stec + est-ztd)",
            ]
        )
        self.cmb_mb_products = NoWheelComboBox()
        self.cmb_mb_products.addItems(
            [
                "Broadcast (vakio)",
                "Rapid (.sp3 + IONEX, auto)",
                "Final (.sp3 + IONEX, auto)",
            ]
        )
        self.cmb_mb_freq = NoWheelComboBox()
        self.cmb_mb_freq.addItems(["l1+l2", "l1+l2+l5"])
        self.cmb_mb_sys = NoWheelComboBox()
        self.cmb_mb_sys.addItems(["G,E", "G,E,C", "G,R,E,C", "G", "G,R", "G,R,E"])
        self.cmb_mb_posmode = NoWheelComboBox()
        self.cmb_mb_posmode.addItems(["static", "kinematic"])
        self.ed_mb_min_fix = QLineEdit("30")
        self.ed_mb_min_fix.setFixedWidth(56)
        self.cmb_mb_out_frame = NoWheelComboBox()
        self.cmb_mb_out_frame.addItems(
            [
                "Auto (roverin/lähin kehys)",
                "SWEREF99",
                "EUREF-FIN",
                "EUREF89",
                "ETRS89-DNK",
                "ITRF2020",
            ]
        )
        self.ed_mb_tr = QLineEdit()
        self.ed_mb_tr.setPlaceholderText("auto nimestä YYYYMMDD")
        opt_row1.addLayout(self._field("Painotus", self.cmb_mb_weight))
        opt_row1.addLayout(self._field("Radat & Ionosfääri", self.cmb_mb_products))
        opt_row1.addLayout(self._field("Atmosfäärimalli", self.cmb_mb_atmo))
        il.addLayout(opt_row1)

        opt_row2 = QHBoxLayout()
        opt_row2.setSpacing(8)
        opt_row2.addLayout(self._field("Taajuudet", self.cmb_mb_freq))
        opt_row2.addLayout(self._field("Konstellaatiot", self.cmb_mb_sys))
        opt_row2.addLayout(self._field("Tila", self.cmb_mb_posmode))
        opt_row2.addLayout(self._field("Tulostuskehys", self.cmb_mb_out_frame))
        opt_row2.addLayout(self._field("Min FIX-%", self.ed_mb_min_fix))
        opt_row2.addLayout(self._field("RTCM3-aika (-tr)", self.ed_mb_tr))
        il.addLayout(opt_row2)

        mb_help_row = QHBoxLayout()
        self.lbl_mb_atmo_help = QLabel()
        self.lbl_mb_atmo_help.setObjectName("Muted")
        self.lbl_mb_atmo_help.setWordWrap(True)
        b_mb_help = QPushButton("❓ Mallien selitykset")
        b_mb_help.clicked.connect(self._show_atmo_help_dialog)
        mb_help_row.addWidget(self.lbl_mb_atmo_help, 1)
        mb_help_row.addWidget(b_mb_help)
        il.addLayout(mb_help_row)
        self.cmb_mb_atmo.currentTextChanged.connect(self._update_atmo_help_labels)

        mb_atx_row = QHBoxLayout()
        self.chk_mb_use_atx = QCheckBox("Käytä antennikalibrointia (.atx)")
        self.chk_mb_use_atx.setToolTip("Valinnainen: ota pois käytöstä vertaillaksesi tulosta ilman ANTEX (.atx) -kalibrointia.")
        self.chk_mb_use_atx.toggled.connect(lambda c: self._on_toggle_atx(c, from_mb=True))
        self.ed_mb_atx_path = QLineEdit()
        self.ed_mb_atx_path.setPlaceholderText("Tyhjä = oletus (igs14.atx) tai valitse custom_rover.atx...")
        self.ed_mb_atx_path.editingFinished.connect(lambda: self._on_atx_path_edited(from_mb=True))
        self.btn_mb_browse_atx = QPushButton("Valitse .atx...")
        self.btn_mb_browse_atx.setToolTip("Valitse antennikalibrointitiedosto (.atx) tietokoneelta")
        self.btn_mb_browse_atx.clicked.connect(self._on_browse_atx)
        self.btn_mb_custom_atx = QPushButton("Oma kalibrointi")
        self.btn_mb_custom_atx.setToolTip("Ota käyttöön tallennettu oma L1/L2-kalibrointi (custom_rover.atx)")
        self.btn_mb_custom_atx.clicked.connect(self._on_use_custom_atx)
        self.btn_mb_reset_atx = QPushButton("Oletus-.atx")
        self.btn_mb_reset_atx.setToolTip("Poista oma L2-korjaus ja palauta vakio igs14.atx")
        self.btn_mb_reset_atx.clicked.connect(self._on_reset_atx)
        self.lbl_mb_atx = QLabel("-")
        self.lbl_mb_atx.setObjectName("BadgeOk")
        mb_atx_row.addWidget(self.chk_mb_use_atx)
        mb_atx_row.addWidget(self.ed_mb_atx_path, 1)
        mb_atx_row.addWidget(self.btn_mb_browse_atx)
        mb_atx_row.addWidget(self.btn_mb_custom_atx)
        mb_atx_row.addWidget(self.btn_mb_reset_atx)
        mb_atx_row.addWidget(self.lbl_mb_atx)
        il.addLayout(mb_atx_row)

        mb_opt2_row = QHBoxLayout()
        self.chk_mb_vmf3 = QCheckBox("Säämalli:")
        self.chk_mb_vmf3.setToolTip(
            "Käyttää valittua säämallia (TU Wien VMF3/V3GR tai MET Norway MEPS 2.5 km)."
        )
        self.chk_mb_vmf3.toggled.connect(lambda c: self._on_toggle_vmf3(c))
        mb_opt2_row.addWidget(self.chk_mb_vmf3)
        self.cmb_mb_trop_model = NoWheelComboBox()
        self.cmb_mb_trop_model.addItems(["VMF3 (TU Wien)", "MEPS 2.5 km (MET Norway)", "Auto (VMF3 → MEPS)"])
        self.cmb_mb_trop_model.currentTextChanged.connect(lambda t: self._on_change_trop_model(t))
        mb_opt2_row.addWidget(self.cmb_mb_trop_model)
        self.chk_mb_otl = QCheckBox("Merivuorovesi (OTL / FES2014b)")
        self.chk_mb_otl.setToolTip(
            "Lataa EPNCB EPN_FES2014b.BLQ-kertoimet (solid+otl). Tärkeä Atlantin/Jäämeren rannikolla (esim. LROC, CASC, KILP, TRO1). Kytkeytyy vain jos molemmat asemat ovat 500 km sisällä EPN-verkosta."
        )
        self.chk_mb_otl.toggled.connect(lambda c: self._on_toggle_otl(c))
        mb_opt2_row.addWidget(self.chk_mb_otl)
        mb_opt2_row.addStretch(1)
        self.btn_mb_sci_toggle = QPushButton("▸ Tieteelliset lisäkorjaukset (< 1 mm)")
        self.btn_mb_sci_toggle.setCheckable(True)
        self.btn_mb_sci_toggle.setToolTip("Näytä/piilota harvoin tarvittavat < 1 mm korjaukset (pole tide, I2, phase windup).")
        self.btn_mb_sci_toggle.toggled.connect(lambda c: self._on_toggle_sci_panel(c))
        mb_opt2_row.addWidget(self.btn_mb_sci_toggle)
        il.addLayout(mb_opt2_row)

        self.mb_sci_panel = QWidget()
        mb_sci_wrap = QVBoxLayout(self.mb_sci_panel)
        mb_sci_wrap.setContentsMargins(12, 2, 0, 2)
        mb_sci_wrap.setSpacing(2)
        mb_sci_lay = QHBoxLayout()
        self.chk_mb_spole = QCheckBox("Napavuorovesi (ERP)")
        self.chk_mb_spole.setToolTip(
            "Lataa automaattisesti IGS Rapid/Final ERP-tiedoston ja ottaa käyttöön pole tide (spole) -korjauksen (< 1 mm)."
        )
        self.chk_mb_spole.toggled.connect(lambda c: self._on_toggle_spole(c))
        mb_sci_lay.addWidget(self.chk_mb_spole)
        self.chk_mb_iono2 = QCheckBox("2. kert. ionosfääri (I2)")
        self.chk_mb_iono2.setToolTip(
            "Esikorjaa RINEX 3.x -havainnot IGRF-14 + IONEX GIM -mallilla (1/f³-termi). Hyöty lähinnä kesällä/korkeassa TEC:ssä."
        )
        self.chk_mb_iono2.toggled.connect(lambda c: self._on_toggle_iono2(c))
        mb_sci_lay.addWidget(self.chk_mb_iono2)
        self.chk_mb_phw = QCheckBox("Phase windup (Wu 1993)")
        self.chk_mb_phw.setToolTip(
            "Esikorjaa RINEX 3.x -kantoaaltovaiheet (Wu et al. 1993). Voi laskea FIXiä hieman yksittäisillä asemilla."
        )
        self.chk_mb_phw.toggled.connect(lambda c: self._on_toggle_phw(c))
        mb_sci_lay.addWidget(self.chk_mb_phw)
        mb_sci_lay.addStretch(1)
        mb_sci_wrap.addLayout(mb_sci_lay)
        lbl_mb_sci_note = QLabel("Suomen talvessa vaikutus < 1 mm (pidä normaalisti pois päältä).")
        lbl_mb_sci_note.setObjectName("Muted")
        lbl_mb_sci_note.setWordWrap(True)
        mb_sci_wrap.addWidget(lbl_mb_sci_note)
        self.mb_sci_panel.setVisible(False)
        il.addWidget(self.mb_sci_panel)

        mb_l1l2_row = QHBoxLayout()
        self.chk_mb_l1l2_avg = QCheckBox("Muunna tulos L1/L2-keskiarvoksi (roverin .atx)")
        self.chk_mb_l1l2_avg.setToolTip(
            "Siirtää korkeutta automaattisesti roverin G01/G02-vaihekeskipisteiden puoliväliin valitusta .atx-tiedostosta (esim. custom_rover.atx) "
            "vieraita L1+L2-rovereita varten.\n"
            "• ÄLÄ käytä dual-freq-tilaa ilman antennikalibrointia (~+40 mm korkeusvirhe).\n"
            "• Lyhyellä (< 15 km) brdc-ajolla ilman kalibrointia tulos on jo L1+L2-keskiarvo, jolloin ohjelma ei tee lisäsiirtoa."
        )
        self.chk_mb_l1l2_avg.toggled.connect(lambda c: self._on_toggle_l1l2_avg(c))
        self.lbl_mb_l1l2_hint = QLabel("")
        self.lbl_mb_l1l2_hint.setWordWrap(True)
        self.lbl_mb_l1l2_hint.setVisible(False)
        mb_l1l2_row.addWidget(self.chk_mb_l1l2_avg)
        mb_l1l2_row.addWidget(self.lbl_mb_l1l2_hint, 1)
        self.chk_mb_thin_30s = QCheckBox("Harvenna 30 s väleille (nopeampi)")
        self.chk_mb_thin_30s.setToolTip(
            "Harventaa roverin .rtcm3 / 1 Hz .obs -havainnot 30 s väleille (convbin -ti 30). "
            "Nopeuttaa pitkää staattista laskentaa huomattavasti."
        )
        self.chk_mb_thin_30s.toggled.connect(lambda c: self._on_toggle_thin_30s(c))
        mb_l1l2_row.addWidget(self.chk_mb_thin_30s)
        il.addLayout(mb_l1l2_row)

        act_row = QHBoxLayout()
        self.btn_mb_solve = QPushButton("▶ Laske verkkopainotus (kaikki tukiasemat)")
        self.btn_mb_solve.setObjectName("PrimaryBtn")
        self.btn_mb_solve.setMinimumHeight(38)
        self.btn_mb_solve.clicked.connect(self._on_solve_multibase)
        self.btn_mb_stop = QPushButton("■ Pysäytä")
        self.btn_mb_stop.setObjectName("DangerBtn")
        self.btn_mb_stop.setMinimumHeight(38)
        self.btn_mb_stop.setEnabled(False)
        self.btn_mb_stop.setToolTip("Pysäyttää käynnissä olevan verkkolaskennan ja poistaa sen luomat tiedostot")
        self.btn_mb_stop.clicked.connect(self._on_stop_multibase)
        self.btn_mb_open = QPushButton("Avaa tuloskansio")
        self.btn_mb_open.clicked.connect(lambda: self._open_folder(self.last_mb_dir or str(WORK_DIR / "jobs")))
        act_row.addWidget(self.btn_mb_solve)
        act_row.addWidget(self.btn_mb_stop)
        act_row.addWidget(self.btn_mb_open)
        act_row.addStretch(1)
        il.addLayout(act_row)

        self.mb_pbar = QProgressBar()
        self.mb_pbar.setRange(0, 0)
        self.mb_pbar.setVisible(False)
        il.addWidget(self.mb_pbar)
        lay.addWidget(card_in)

        card_res, rl = self._make_card("Verkkotasoitetut & painotetut koordinaatit")
        kpi_row = QHBoxLayout()
        kpi_row.setSpacing(10)
        self.kpi_mb_acc = self._make_kpi("Hyväksytyt asemat", "-")
        self.kpi_mb_fix = self._make_kpi("Painotettu FIX-%", "-")
        self.kpi_mb_spread = self._make_kpi("Hajonta E/N/U (max-min)", "-")
        self.kpi_mb_h = self._make_kpi("Painotettu korkeus H", "-")
        for k in (self.kpi_mb_acc[0], self.kpi_mb_fix[0], self.kpi_mb_spread[0], self.kpi_mb_h[0]):
            kpi_row.addWidget(k)
        rl.addLayout(kpi_row)

        self.ed_mb_xyz = QLineEdit()
        self.ed_mb_xyz.setReadOnly(True)
        self.ed_mb_xyz.setFont(QFont("Monospace", 11))
        self.btn_mb_copy_xyz = QPushButton("Kopioi XYZ")
        self.btn_mb_copy_xyz.clicked.connect(
            lambda: self._copy_with_feedback(self.ed_mb_xyz.text(), self.btn_mb_copy_xyz, "Kopioi XYZ")
        )

        self.ed_mb_llh = QLineEdit()
        self.ed_mb_llh.setReadOnly(True)
        self.ed_mb_llh.setFont(QFont("Monospace", 11))
        self.btn_mb_copy_llh = QPushButton("Kopioi GPS Dec")
        self.btn_mb_copy_llh.clicked.connect(
            lambda: self._copy_with_feedback(self.ed_mb_llh.text(), self.btn_mb_copy_llh, "Kopioi GPS Dec")
        )

        cgrid = QGridLayout()
        cgrid.setSpacing(8)
        cgrid.addWidget(QLabel("ECEF XYZ (m):"), 0, 0)
        cgrid.addWidget(self.ed_mb_xyz, 0, 1)
        cgrid.addWidget(self.btn_mb_copy_xyz, 0, 2)
        cgrid.addWidget(QLabel("GPS Dec (Lat, Lon, H):"), 1, 0)
        cgrid.addWidget(self.ed_mb_llh, 1, 1)
        cgrid.addWidget(self.btn_mb_copy_llh, 1, 2)
        rl.addLayout(cgrid)

        self.tbl_mb = QTableWidget(0, 11)
        self.tbl_mb.setHorizontalHeaderLabels(
            ["Asema", "Kantaväli", "Atmosfääri", "FIX-%", "Std 3D (mm)", "Paino (%)", "Lat", "Lon", "H (m)", "Ero verkkoon E/N/U (mm)", "Ero roveriin E/N/U (mm)"]
        )
        self.tbl_mb.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.tbl_mb.setAlternatingRowColors(True)
        self.tbl_mb.setMinimumHeight(170)
        rl.addWidget(self.tbl_mb)

        self.txt_mb_log = QTextEdit()
        self.txt_mb_log.setReadOnly(True)
        self.txt_mb_log.setMinimumHeight(110)
        rl.addWidget(self.txt_mb_log)
        lay.addWidget(card_res, 1)

        self.last_mb_dir = ""
        return page

    # ---------------- Page 5: PPP (PRIDE-PPPAR, zero base stations) ----------------
    def _build_page_ppp(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(24, 20, 24, 20)
        lay.setSpacing(14)

        hdr = QLabel("PPP-laskenta — ilman tukiasemaa (PRIDE-PPPAR)")
        hdr.setObjectName("PageTitle")
        sub = QLabel(
            "Laskee staattisen PPP-AR-ratkaisun suoraan roverin havaintotiedostosta Euroopan Bernin CODE rapid -tuotteilla "
            "(SP3 + CLK + OBX + OSB.BIA + ERP). Ei vaadi tukiasemaa. Muuntaa ITRF2020-tuloksen haluamaasi kehykseen NKG2020-mallilla."
        )
        sub.setObjectName("PageSub")
        sub.setWordWrap(True)
        lay.addWidget(hdr)
        lay.addWidget(sub)

        # Input card
        card_in, il = self._make_card("Aineisto & asetukset")
        self.ed_ppp_obs = QLineEdit()
        self.ed_ppp_obs.setPlaceholderText("Valitse roverin .obs / .rnx / .26o / .rtcm3 -tiedosto...")
        btn_ppp_obs = QPushButton("Selaa...")
        btn_ppp_obs.clicked.connect(self._pick_ppp_obs)
        obs_row = QHBoxLayout()
        obs_row.addWidget(self.ed_ppp_obs, 1)
        obs_row.addWidget(btn_ppp_obs)
        il.addLayout(self._field("Rover-havaintotiedosto (.obs / .rnx / .26o / .rtcm3)", self._wrap_widget(obs_row)))

        self.cmb_ppp_frame = NoWheelComboBox()
        self.cmb_ppp_frame.addItems(
            ["EUREF-FIN", "SWEREF99", "EUREF89", "ETRS89-DNK", "ITRF2020 (raaka)"]
        )
        self.ed_ppp_dh = QLineEdit("0.0")
        self.ed_ppp_dh.setToolTip("Vähennetään lasketusta ellipsoidikorosta H (metriä), esim. sauvankorkeus.")
        row_opts = QHBoxLayout()
        row_opts.addLayout(self._field("Tuloksen koordinaattijärjestelmä", self.cmb_ppp_frame), 2)
        row_opts.addLayout(self._field("Antennikorkeus ΔH (m, vähennetään)", self.ed_ppp_dh), 1)
        il.addLayout(row_opts)

        self.ed_ppp_atx = QLineEdit()
        self.ed_ppp_atx.setPlaceholderText("Tyhjä = oletus (IGS20 ANTEX) tai valitse oma .atx (esim. custom_rover.atx)")
        btn_ppp_atx = QPushButton("Selaa .atx...")
        btn_ppp_atx.clicked.connect(self._pick_ppp_atx)
        self.btn_ppp_custom_atx = QPushButton("Käytä custom_rover.atx")
        self.btn_ppp_custom_atx.clicked.connect(self._use_ppp_custom_atx)
        btn_ppp_clear_atx = QPushButton("Tyhjennä")
        btn_ppp_clear_atx.clicked.connect(lambda: self.ed_ppp_atx.clear())
        atx_row = QHBoxLayout()
        atx_row.addWidget(self.ed_ppp_atx, 1)
        atx_row.addWidget(btn_ppp_atx)
        atx_row.addWidget(self.btn_ppp_custom_atx)
        atx_row.addWidget(btn_ppp_clear_atx)
        il.addLayout(self._field("Valinnainen antennikalibrointi (.atx)", self._wrap_widget(atx_row)))

        ppp_chk_row = QHBoxLayout()
        self.chk_ppp_l1l2_avg = QCheckBox("Muunna tulos L1/L2-keskiarvoksi (roverin .atx)")
        self.chk_ppp_l1l2_avg.setToolTip(
            "Siirtää PPP-korkeutta automaattisesti roverin G01/G02-vaihekeskipisteiden puoliväliin valitusta .atx-tiedostosta "
            "(esim. custom_rover.atx), jotta tulos vastaa suoraan PPK:n L12ka-tilaa."
        )
        self.chk_ppp_thin_30s = QCheckBox("Harvenna 30 s väleille (suositus PPP:ssä)")
        self.chk_ppp_thin_30s.setToolTip(
            "Harventaa .rtcm3 / 1 Hz .obs -aineiston 30 s väleille (convbin -ti 30). "
            "CODE-kellotuotteet ovat 30 s välein, joten 30 s harvennus on ~20x nopeampi ja yhtä tarkka."
        )
        self.chk_ppp_thin_30s.setChecked(True)
        ppp_chk_row.addWidget(self.chk_ppp_l1l2_avg)
        ppp_chk_row.addWidget(self.chk_ppp_thin_30s)
        ppp_chk_row.addStretch(1)
        il.addLayout(ppp_chk_row)

        self.lbl_ppp_info = QLabel("Valitse havaintotiedosto ja paina 'Laske PPP'.")
        self.lbl_ppp_info.setObjectName("FieldLabel")
        self.lbl_ppp_info.setWordWrap(True)
        il.addWidget(self.lbl_ppp_info)

        act_row = QHBoxLayout()
        self.btn_ppp_run = QPushButton("Laske PPP (CODE Bern)")
        self.btn_ppp_run.setObjectName("PrimaryBtn")
        self.btn_ppp_run.clicked.connect(self._on_run_ppp)
        self.btn_ppp_stop = QPushButton("Pysäytä")
        self.btn_ppp_stop.setObjectName("DangerBtn")
        self.btn_ppp_stop.setEnabled(False)
        self.btn_ppp_stop.clicked.connect(self._on_stop_ppp)
        self.btn_ppp_open = QPushButton("Avaa tuloskansio")
        self.btn_ppp_open.setEnabled(False)
        self.btn_ppp_open.clicked.connect(lambda: self._open_folder(self.last_ppp_dir))
        act_row.addWidget(self.btn_ppp_run)
        act_row.addWidget(self.btn_ppp_stop)
        act_row.addWidget(self.btn_ppp_open)
        act_row.addStretch(1)
        il.addLayout(act_row)
        lay.addWidget(card_in)

        # Result card
        card_res, rl = self._make_card("PPP-tulos & loki")
        kpi_row = QHBoxLayout()
        kpi_row.setSpacing(10)
        self.kpi_ppp_fix = self._make_kpi("WL / NL kiinnitys", "-")
        self.kpi_ppp_fix[0].setToolTip(
            "WL (Wide-Lane) = karkean vaihe-ambiguitetin lukitus-% (hyvä > 95%).\n"
            "NL (Narrow-Lane) = tarkan (~2 mm) vaihe-ambiguitetin lukitus-% (hyvä > 95%)."
        )
        self.kpi_ppp_sig0 = self._make_kpi("Sig0 / havainnot", "-")
        self.kpi_ppp_sig0[0].setToolTip(
            "Sig0 = jäännösvirhekerroin (pienempi on parempi).\n"
            "1.5–3.0 = erinomainen · 3–10 = kohtalainen · > 10 = kohinaa / piikkejä."
        )
        self.kpi_ppp_frame = self._make_kpi("Kehys", "-")
        self.kpi_ppp_h = self._make_kpi("Korkeus H (m)", "-")
        for k in (self.kpi_ppp_fix[0], self.kpi_ppp_sig0[0], self.kpi_ppp_frame[0], self.kpi_ppp_h[0]):
            kpi_row.addWidget(k)
        rl.addLayout(kpi_row)

        self.lbl_ppp_quality_help = QLabel(
            "Laatumittarit:  WL / NL > 95% = hyvä kiinnitys  ·  Sig0 (pienempi parempi): 1.5–3.0 = erinomainen, 3–10 = kohtalainen, > 10 = kohinaa/piikkejä"
        )
        self.lbl_ppp_quality_help.setObjectName("Muted")
        self.lbl_ppp_quality_help.setWordWrap(True)
        rl.addWidget(self.lbl_ppp_quality_help)

        self.ed_ppp_xyz = QLineEdit()
        self.ed_ppp_xyz.setReadOnly(True)
        self.ed_ppp_xyz.setFont(QFont("Monospace", 11))
        self.btn_ppp_copy_xyz = QPushButton("Kopioi XYZ")
        self.btn_ppp_copy_xyz.clicked.connect(
            lambda: self._copy_with_feedback(self.ed_ppp_xyz.text(), self.btn_ppp_copy_xyz, "Kopioi XYZ")
        )

        self.ed_ppp_llh = QLineEdit()
        self.ed_ppp_llh.setReadOnly(True)
        self.ed_ppp_llh.setFont(QFont("Monospace", 11))
        self.btn_ppp_copy_llh = QPushButton("Kopioi GPS Dec")
        self.btn_ppp_copy_llh.clicked.connect(
            lambda: self._copy_with_feedback(self.ed_ppp_llh.text(), self.btn_ppp_copy_llh, "Kopioi GPS Dec")
        )

        self.ed_ppp_itrf = QLineEdit()
        self.ed_ppp_itrf.setReadOnly(True)
        self.ed_ppp_itrf.setFont(QFont("Monospace", 10))
        self.btn_ppp_copy_itrf = QPushButton("Kopioi ITRF2020")
        self.btn_ppp_copy_itrf.clicked.connect(
            lambda: self._copy_with_feedback(self.ed_ppp_itrf.text(), self.btn_ppp_copy_itrf, "Kopioi ITRF2020")
        )

        cgrid = QGridLayout()
        cgrid.setSpacing(8)
        cgrid.addWidget(QLabel("ECEF XYZ (m):"), 0, 0)
        cgrid.addWidget(self.ed_ppp_xyz, 0, 1)
        cgrid.addWidget(self.btn_ppp_copy_xyz, 0, 2)
        cgrid.addWidget(QLabel("GPS Dec (Lat, Lon, H):"), 1, 0)
        cgrid.addWidget(self.ed_ppp_llh, 1, 1)
        cgrid.addWidget(self.btn_ppp_copy_llh, 1, 2)
        cgrid.addWidget(QLabel("Raaka ITRF2020 (Lat, Lon, H):"), 2, 0)
        cgrid.addWidget(self.ed_ppp_itrf, 2, 1)
        cgrid.addWidget(self.btn_ppp_copy_itrf, 2, 2)
        rl.addLayout(cgrid)

        self.txt_ppp_log = QTextEdit()
        self.txt_ppp_log.setReadOnly(True)
        self.txt_ppp_log.setMinimumHeight(180)
        rl.addWidget(self.txt_ppp_log)
        lay.addWidget(card_res, 1)

        self.last_ppp_dir = ""
        return page

    def _pick_ppp_obs(self) -> None:
        start_dir = str(pathlib.Path(self.ed_ppp_obs.text()).parent) if self.ed_ppp_obs.text().strip() else str(WORK_DIR)
        fp, _ = QFileDialog.getOpenFileName(
            self,
            "Valitse rover-havaintotiedosto",
            start_dir,
            "GNSS-havainnot (*.obs *.rnx *.rxo *.2?o *.3?o *.rtcm3 *.rtcm *.bin);;Kaikki tiedostot (*)",
        )
        if fp:
            self.ed_ppp_obs.setText(fp)
            self._save_ui_to_config()

    def _pick_ppp_atx(self) -> None:
        start_dir = str(pathlib.Path(self.ed_ppp_atx.text()).parent) if self.ed_ppp_atx.text().strip() else str(WORK_DIR)
        fp, _ = QFileDialog.getOpenFileName(
            self,
            "Valitse ANTEX-kalibrointitiedosto",
            start_dir,
            "ANTEX (*.atx *.ATX);;Kaikki tiedostot (*)",
        )
        if fp:
            self.ed_ppp_atx.setText(fp)
            self._save_ui_to_config()

    def _use_ppp_custom_atx(self) -> None:
        custom_atx = WORK_DIR / "custom_rover.atx"
        if custom_atx.is_file():
            self.ed_ppp_atx.setText(str(custom_atx))
            self._save_ui_to_config()
        else:
            QMessageBox.information(
                self,
                "custom_rover.atx puuttuu",
                f"Tiedostoa {custom_atx} ei löytynyt.\nVoit luoda sen PPK-välilehden antennikalibroinnilla.",
            )

    def _on_stop_ppp(self) -> None:
        if self._ppp_cancel is not None:
            self._ppp_cancel.cancel()
            self.txt_ppp_log.append("Pysäytyspyyntö lähetetty...")
            self.btn_ppp_stop.setEnabled(False)

    def _on_run_ppp(self) -> None:
        obs_txt = self.ed_ppp_obs.text().strip()
        if not obs_txt:
            QMessageBox.warning(self, "Tiedosto puuttuu", "Valitse ensin rover-havaintotiedosto.")
            return
        obs_path = pathlib.Path(obs_txt).expanduser()
        if not obs_path.is_file():
            QMessageBox.warning(self, "Tiedostoa ei löydy", f"Tiedostoa ei löytynyt:\n{obs_path}")
            return
        try:
            extra_dh = float((self.ed_ppp_dh.text() or "0").replace(",", ".").strip())
        except ValueError:
            QMessageBox.warning(self, "Virheellinen arvo", "Antennikorkeus ΔH ei ole kelvollinen numero.")
            return

        atx_txt = self.ed_ppp_atx.text().strip()
        custom_atx = pathlib.Path(atx_txt).expanduser() if atx_txt else None
        out_frame = self.cmb_ppp_frame.currentText()
        self._save_ui_to_config()

        self.txt_ppp_log.clear()
        self.txt_ppp_log.append(f"Aloitetaan PPP-laskenta: {obs_path.name} -> {out_frame}")
        self.lbl_ppp_info.setText("Laskenta käynnissä (CODE Bern + PRIDE-PPPAR)...")
        self.btn_ppp_run.setEnabled(False)
        self.btn_ppp_stop.setEnabled(True)
        self.btn_ppp_open.setEnabled(False)
        self._ppp_cancel = _CancelToken()
        token = self._ppp_cancel

        use_l1l2_avg = self.chk_ppp_l1l2_avg.isChecked()
        thin_30s = self.chk_ppp_thin_30s.isChecked()

        def _work(log_cb: Callable[[str], None]) -> Dict[str, Any]:
            return _run_pride_ppp_job(
                obs_input=obs_path,
                output_frame=out_frame,
                custom_atx=custom_atx,
                extra_dh=extra_dh,
                use_l1l2_avg=use_l1l2_avg,
                thin_30s=thin_30s,
                log_cb=log_cb,
                cancel_token=token,
            )

        def _done(res: Dict[str, Any]) -> None:
            self._ppp_cancel = None
            self.btn_ppp_run.setEnabled(True)
            self.btn_ppp_stop.setEnabled(False)
            self.last_ppp_dir = res.get("job_dir", "")
            self.btn_ppp_open.setEnabled(bool(self.last_ppp_dir))

            ox, oy, oz = res["out_xyz"]
            olat, olon, oh = res["out_llh"]
            ilat, ilon, ih = res["itrf_llh"]
            self.ed_ppp_xyz.setText(f"{ox:.4f}, {oy:.4f}, {oz:.4f}")
            self.ed_ppp_llh.setText(f"{olat:.8f}, {olon:.8f}, {oh:.4f}")
            self.ed_ppp_itrf.setText(f"{ilat:.8f}, {ilon:.8f}, {ih:.4f}")

            wl_s = res.get("wl_pct") or "-"
            nl_s = res.get("nl_pct") or "-"
            sig0_v = float(res.get("sig0") or 0.0)
            sig0_tag = "erinomainen" if sig0_v <= 3.5 else ("kohtalainen" if sig0_v <= 10.0 else "korkea kohina")
            self.kpi_ppp_fix[1].setText(f"WL {wl_s} / NL {nl_s}")
            self.kpi_ppp_sig0[1].setText(f"{sig0_v:.3f} ({sig0_tag}) / {res['nobs']}")
            self.kpi_ppp_frame[1].setText(res["frame"].split(" (")[0])
            self.kpi_ppp_h[1].setText(f"{oh:.4f} m")
            l12_mm = float(res.get("l1l2_avg_shift_mm") or 0.0)
            l12_txt = f" | L12ka {l12_mm:+.1f} mm" if abs(l12_mm) >= 0.01 else ""
            self.lbl_ppp_info.setText(
                f"Valmis ({res['elapsed_s']:.1f} s) | {res['session_hours']:.2f} h @ {res['interval_s']:g} s | "
                f"Antenni: {res.get('antenna') or '-'}{l12_txt}"
            )

        def _fail(err: str) -> None:
            self._ppp_cancel = None
            self.btn_ppp_run.setEnabled(True)
            self.btn_ppp_stop.setEnabled(False)
            self.lbl_ppp_info.setText("PPP-laskenta epäonnistui.")
            self.txt_ppp_log.append(f"VIRHE: {err}")
            QMessageBox.critical(self, "PPP-virhe", err)

        def _cancel(msg: str) -> None:
            self._ppp_cancel = None
            self.btn_ppp_run.setEnabled(True)
            self.btn_ppp_stop.setEnabled(False)
            self.lbl_ppp_info.setText("PPP-laskenta pysäytetty.")
            self.txt_ppp_log.append(f"Peruutettu: {msg}")

        self._run_bg(
            _work,
            on_ok=_done,
            on_err=_fail,
            on_log=lambda s: self.txt_ppp_log.append(s),
            on_cancel=_cancel,
        )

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
        idx_prod = self.cmb_products.findText(c.get("ppk_products", "Broadcast (vakio)"))
        if idx_prod >= 0:
            self.cmb_products.setCurrentIndex(idx_prod)
        idx = self.cmb_sys.findText(c.get("ppk_systems", "G,E"))
        if idx >= 0:
            self.cmb_sys.setCurrentIndex(idx)
        idx_atmo = self.cmb_atmo.findText(c.get("ppk_atmo", "Auto"))
        if idx_atmo >= 0:
            self.cmb_atmo.setCurrentIndex(idx_atmo)
        idx_freq = self.cmb_freq.findText(c.get("ppk_freq", "l1+l2"))
        if idx_freq >= 0:
            self.cmb_freq.setCurrentIndex(idx_freq)
        idx_pm = self.cmb_posmode.findText(c.get("ppk_posmode", "static"))
        if idx_pm >= 0:
            self.cmb_posmode.setCurrentIndex(idx_pm)
        idx_cores = self.cmb_cores.findText(c.get("ppk_cores", "Auto (moniydin)"))
        if idx_cores >= 0:
            self.cmb_cores.setCurrentIndex(idx_cores)
        idx_cyc = self.cmb_cycle_min.findText(c.get("ppk_cycle_min", "30 min"))
        if idx_cyc >= 0:
            self.cmb_cycle_min.setCurrentIndex(idx_cyc)
        self.ed_mask.setText(str(c.get("ppk_mask", "15")))
        if hasattr(self, "ed_mb_mask"):
            self.ed_mb_mask.setText(self.ed_mask.text())
        self.ed_extra_dh.setText(str(c.get("ppk_extra_dh", "0.0")))
        self.ed_tr.setText(c.get("ppk_tr", ""))
        self.chk_delta_h.setChecked(bool(c.get("ppk_delta_h", True)))
        self.chk_auto_frame.setChecked(bool(c.get("ppk_auto_frame", True)))
        self._set_vmf3_state(bool(c.get("ppk_use_vmf3", True)))
        self._set_trop_model_state(str(c.get("ppk_trop_model", "VMF3 (TU Wien)")))
        self._set_otl_state(bool(c.get("ppk_use_otl", False)))
        self._set_spole_state(bool(c.get("ppk_use_spole", False)))
        self._set_iono2_state(bool(c.get("ppk_use_iono2", False)))
        self._set_phw_state(bool(c.get("ppk_use_phw", False)))
        self._set_l1l2_avg_state(bool(c.get("ppk_use_l1l2_avg", False)))
        self._set_thin_30s_state(bool(c.get("ppk_thin_30s", False)))
        self._set_atx_state(bool(c.get("ppk_use_atx", True)), c.get("ppk_atx_path", ""))

        self.ed_mb_rover.setText(c.get("mb_rover_path", ""))
        if hasattr(self, "ed_ppp_obs"):
            self.ed_ppp_obs.setText(c.get("ppp_obs_path", ""))
            idx_pf = self.cmb_ppp_frame.findText(c.get("ppp_frame", "EUREF-FIN"))
            if idx_pf >= 0:
                self.cmb_ppp_frame.setCurrentIndex(idx_pf)
            self.ed_ppp_atx.setText(c.get("ppp_atx_path", ""))
            self.chk_ppp_l1l2_avg.setChecked(bool(c.get("ppp_use_l1l2_avg", False)))
            self.chk_ppp_thin_30s.setChecked(bool(c.get("ppp_thin_30s", True)))
            self.ed_ppp_dh.setText(str(c.get("ppp_extra_dh", "0.0")))
        self.ed_mb_min_km.setText(str(c.get("mb_swepos_min_km", "40")))
        self.ed_mb_max_km.setText(str(c.get("mb_swepos_max_km", "100")))
        self.ed_mb_year.setText(str(c.get("mb_ftp_year", c.get("ftp_year", dt.datetime.now(dt.timezone.utc).year))))
        self.ed_mb_doy.setText(str(c.get("mb_ftp_doy", "")))
        self._clear_mb_station_rows(save=False)
        mb_sc = c.get("mb_station_configs")
        if isinstance(mb_sc, list) and mb_sc:
            for item in mb_sc:
                if isinstance(item, dict) and str(item.get("path") or "").strip():
                    self._add_mb_station_row(item, save=False)
        else:
            for p_str in c.get("mb_base_zips", []):
                if str(p_str).strip():
                    self._add_mb_station_row({"path": str(p_str).strip(), "enabled": True}, save=False)
        idx_mbw = self.cmb_mb_weight.findText(c.get("mb_weight_mode", "FIX% / (d² · σ²) (Suositeltu)"))
        if idx_mbw >= 0:
            self.cmb_mb_weight.setCurrentIndex(idx_mbw)
        idx_mba = self.cmb_mb_atmo.findText(c.get("mb_atmo", "Auto-vertailu (valitse paras per asema)"))
        if idx_mba >= 0:
            self.cmb_mb_atmo.setCurrentIndex(idx_mba)
        idx_mbprod = self.cmb_mb_products.findText(c.get("mb_products", "Broadcast (vakio)"))
        if idx_mbprod >= 0:
            self.cmb_mb_products.setCurrentIndex(idx_mbprod)
        idx_mbf = self.cmb_mb_freq.findText(c.get("mb_freq", "l1+l2"))
        if idx_mbf >= 0:
            self.cmb_mb_freq.setCurrentIndex(idx_mbf)
        idx_mbs = self.cmb_mb_sys.findText(c.get("mb_sys", "G,E"))
        if idx_mbs >= 0:
            self.cmb_mb_sys.setCurrentIndex(idx_mbs)
        idx_mbp = self.cmb_mb_posmode.findText(c.get("mb_posmode", "static"))
        if idx_mbp >= 0:
            self.cmb_mb_posmode.setCurrentIndex(idx_mbp)
        self.ed_mb_min_fix.setText(str(c.get("mb_min_fix", "30")))
        idx_mbfr = self.cmb_mb_out_frame.findText(c.get("mb_out_frame", "Auto (roverin/lähin kehys)"))
        if idx_mbfr >= 0:
            self.cmb_mb_out_frame.setCurrentIndex(idx_mbfr)

        if c.get("base_paths"):
            bp = pathlib.Path(c["base_paths"][0])
            if bp.is_file():
                self.base_hdr = parse_rinex_header(bp)
                self._update_base_summary()
        if c.get("rover_path") and pathlib.Path(c["rover_path"]).is_file():
            self._refresh_rover_header()
        if c.get("mb_rover_path") and pathlib.Path(c["mb_rover_path"]).is_file():
            self._refresh_mb_rover_header()
        self._update_sci_toggle_labels()
        self._update_atmo_help_labels()

    _PPK_PRESET_NAMES = [
        "Mukautettu",
        "Lyhyt (< 25 km, Broadcast)",
        "Oma antenni / yleisasetus (25–4 600 km)",
        "Täyskalibroitu 24 h (50–1 700 km)",
        "Mantereiden välinen (> 4 600 km)",
    ]

    _PPK_PRESETS = {
        "Lyhyt (< 25 km, Broadcast)": {
            "products": "Broadcast (vakio)",
            "atmo": "Lyhyt (brdc + saas)",
            "mask": "15",
            "vmf3": False,
            "otl": False,
            "hint": "Paras < 10–25 km väleille (esim. 0LUL 2.6 km = 1.8 mm). Toimii myös ilman custom .atx -kalibrointia.",
        },
        "Oma antenni / yleisasetus (25–4 600 km)": {
            "products": "Rapid (.sp3 + IONEX, auto)",
            "atmo": "Iono-free (dual-freq + saas)",
            "mask": "15",
            "vmf3": True,
            "otl": True,
            "hint": "Suositus omalle antennille (ilman NOAZI PCV:tä), lyhyille (< 6 h) ajoille ja > 2 000 km väleille (LULEA 22 asemaa: 12.8 mm RMS 3D, LROC 2 400–2 850 km: 6.0 mm).",
        },
        "Täyskalibroitu 24 h (50–1 700 km)": {
            "products": "Rapid (.sp3 + IONEX, auto)",
            "atmo": "Iono-free + ZTD (dual-freq + est-ztd)",
            "mask": "10",
            "vmf3": True,
            "otl": True,
            "hint": "Paras kun MOLEMMILLA päillä on igs20.atx PCV + 24 h dataa (LROC 320–1 700 km: 2.6–6.2 mm, 0BEN 6–1 000 km: 9.0 mm RMS 3D).",
        },
        "Mantereiden välinen (> 4 600 km)": {
            "products": "Rapid (.sp3 + IONEX, auto)",
            "atmo": "Iono-free (dual-freq + saas)",
            "mask": "15",
            "vmf3": True,
            "otl": False,
            "hint": "OTL pois päältä, ettei toispuoleinen EPN-vuorovesi vääristä Euroopan ulkopuolisia tukiasemia (4 800–6 000 km: 22.4 mm vs 33.6 mm).",
        },
    }

    def _sync_mask_from_single(self, text: str) -> None:
        if hasattr(self, "ed_mb_mask") and self.ed_mb_mask.text() != text:
            self.ed_mb_mask.setText(text)

    def _sync_mask_from_mb(self, text: str) -> None:
        if hasattr(self, "ed_mask") and self.ed_mask.text() != text:
            self.ed_mask.setText(text)

    def _on_preset_selected(self, name: str) -> None:
        for cmb in (getattr(self, "cmb_preset", None), getattr(self, "cmb_mb_preset", None)):
            if cmb is not None and cmb.currentText() != name:
                cmb.blockSignals(True)
                idx = cmb.findText(name)
                if idx >= 0:
                    cmb.setCurrentIndex(idx)
                cmb.blockSignals(False)
        spec = self._PPK_PRESETS.get(name)
        hint_txt = spec["hint"] if spec else "Valitse profiili yltä asettaaksesi testatut oletukset yhdellä klikkauksella."
        for lbl in (getattr(self, "lbl_preset_hint", None), getattr(self, "lbl_mb_preset_hint", None)):
            if lbl is not None:
                lbl.setText(hint_txt)
        if not spec:
            return
        for cmb, val in (
            (self.cmb_products, spec["products"]),
            (self.cmb_mb_products, spec["products"]),
            (self.cmb_atmo, spec["atmo"]),
            (self.cmb_mb_atmo, spec["atmo"]),
        ):
            idx = cmb.findText(val)
            if idx >= 0:
                cmb.blockSignals(True)
                cmb.setCurrentIndex(idx)
                cmb.blockSignals(False)
        self.ed_mask.setText(spec["mask"])
        if hasattr(self, "ed_mb_mask"):
            self.ed_mb_mask.setText(spec["mask"])
        self._set_vmf3_state(bool(spec["vmf3"]))
        self._set_otl_state(bool(spec["otl"]))
        self._set_spole_state(False)
        self._set_iono2_state(False)
        self._set_phw_state(False)
        self._update_atmo_help_labels()
        self._save_ui_to_config()

    def _on_toggle_sci_panel(self, expanded: bool) -> None:
        for btn in (getattr(self, "btn_sci_toggle", None), getattr(self, "btn_mb_sci_toggle", None)):
            if btn is not None and btn.isChecked() != expanded:
                btn.blockSignals(True)
                btn.setChecked(expanded)
                btn.blockSignals(False)
        for pnl in (getattr(self, "sci_panel", None), getattr(self, "mb_sci_panel", None)):
            if pnl is not None:
                pnl.setVisible(expanded)
        self._update_sci_toggle_labels()

    def _update_sci_toggle_labels(self) -> None:
        if not hasattr(self, "chk_spole"):
            return
        n_on = sum(int(c.isChecked()) for c in (self.chk_spole, self.chk_iono2, self.chk_phw))
        suffix = f" ({n_on} päällä)" if n_on else ""
        for btn in (getattr(self, "btn_sci_toggle", None), getattr(self, "btn_mb_sci_toggle", None)):
            if btn is not None:
                arrow = "▾" if btn.isChecked() else "▸"
                btn.setText(f"{arrow} Tieteelliset lisäkorjaukset (< 1 mm){suffix}")

    @staticmethod
    def _atmo_short_help(choice: str) -> str:
        if choice.startswith("Auto-vertailu"):
            return "ℹ️ Auto-vertailu: testaa joka asemalle brdc+saas, IONEX (jos valittu) ja ≥15 km matkalla modatun MW L5+L3 Iono-free (dual-freq+saas) ja valitsee parhaan."
        if choice.startswith("IONEX"):
            return "ℹ️ IONEX (ionex-tec + saas): käyttää globaalia CODE/IGS-ionosfäärikarttaa (Rapid/Final) + Saastamoinen."
        if choice.startswith("Lyhyt"):
            return "ℹ️ Lyhyt (brdc + saas): navigaatiosanomien Klobuchar-malli + Saastamoinen. Paras < 15 km matkoilla."
        if choice.startswith("Pitkä"):
            return "ℹ️ Pitkä (est-stec + est-ztd): estimoi ionosfäärin ja troposfäärin suoraan datasta (usein 0 % FIX vakiossa RTKLIB:ssä)."
        if choice.startswith("Iono-free + ZTD + Grad"):
            return "ℹ️ Iono-free + ZTD + Grad (MW L5+L3 + est-ztdgrad): estimoi sekä ZTD:n että N/E-gradientit. Vain pitkille (>12–24 h, >100 km) ja kalibroiduille ajoille."
        if choice.startswith("Iono-free + ZTD"):
            return "ℹ️ Iono-free + ZTD (MW L5+L3 + est-ztd): poistaa ionosfäärin ja estimoi troposfäärin ZTD:n. Käytä vain pitkissä (>6–24h) ja kalibroiduissa ajoissa."
        if choice.startswith("Iono-free"):
            return "ℹ️ Iono-free (MW L5+L3 + saas): modattu Melbourne–Wübbena Wide-lane + Narrow-lane FIX! Kumoaa ionosfäärin tarkasti myös 30–70+ km matkoilla."
        return "ℹ️ Auto: valitsee IONEX+saas (jos ladattu), muuten < 15 km brdc+saas tai ≥ 15 km Iono-free (MW L5+L3 + saas)."

    def _update_atmo_help_labels(self) -> None:
        if hasattr(self, "lbl_atmo_help"):
            self.lbl_atmo_help.setText(self._atmo_short_help(self.cmb_atmo.currentText()))
        if hasattr(self, "lbl_mb_atmo_help"):
            self.lbl_mb_atmo_help.setText(self._atmo_short_help(self.cmb_mb_atmo.currentText()))
        self._update_l1l2_hints()

    def _show_atmo_help_dialog(self) -> None:
        txt = (
            "ATMOSFÄÄRIMALLIEN SELITYKSET (RTKLIB rnx2rtkp)\n\n"
            "1. IONEX (ionex-tec + saas) — Suositus 15–50 km:\n"
            "   Käyttää todellista globaalia IONEX-ionosfäärikarttaa (CODE/IGS, ladataan Rapid/Final-tilassa)\n"
            "   sekä Saastamoisen troposfäärimallia. Parantaa FIX-astetta ilman kohinan kasvua.\n\n"
            "2. Lyhyt (brdc + saas) — Suositus < 15 km tai kun IONEX puuttuu:\n"
            "   Käyttää navigaatiosanomien Klobuchar-ionosfäärimallia ja Saastamoisen troposfääriä.\n"
            "   Antaa vakaimman FIXin lyhyillä matkoilla ja toimii myös 30–50 km 24h-datalla.\n\n"
            "3. Pitkä (est-stec + est-ztd):\n"
            "   Estimoi jokaisen satelliitin ionosfääri- ja troposfääriviiveen vaihehavainnoista.\n"
            "   Vakiossa rnx2rtkp:ssä FIX jää tällä usein 0 %:iin.\n\n"
            "4. Iono-free (MW L5+L3 + saas) — Modattu RTKLIB, suositus 15–70+ km:\n"
            "   Käyttää modattua Melbourne–Wübbena Wide-lane (L5) + Narrow-lane (L3) -vaiheratkaisua!\n"
            "   Kumoaa 1. kertaluvun ionosfäärin matemaattisesti kokonaan ja lukitsee FIXit ~99–100 %\n"
            "   varmuudella myös 40–68 km matkoilla ilman ZTD-korkeusvääristymää.\n\n"
            "5. Iono-free + ZTD (MW L5+L3 + est-ztd):\n"
            "   Sama kuin yllä, mutta estimoi lisäksi troposfäärin ZTD:n datasta (vain pitkät >6–24h ajot\n"
            "   kalibroidulla antennilla; lyhyillä tai kalibroimattomalla voi siirtää korkeutta ~5–15 cm).\n\n"
            "6. Iono-free + ZTD + Grad (MW L5+L3 + est-ztdgrad):\n"
            "   Estimoi ZTD:n lisäksi N/E-suuntaiset troposfäärigradientit (Bernese/GAMIT-tyyliin).\n"
            "   Käytä vain pitkillä >12–24h ja >100 km kalibroiduilla ajoilla.\n\n"
            "Muut RTKLIB:n raakavalinnat (harvemmin tarpeen PPK:ssa):\n"
            "• iono=off (ei ionosfäärikorjausta, vain < 2–5 km ultralyhyille väleille)\n"
            "• iono=sbas (EGNOS/WAAS-kartta, lähinnä yksitaajuusvastaanottimille)\n"
            "• iono=qzs-brdc (vain Japanin QZSS-alueelle)\n"
            "• trop=est-ztdgrad (ZTD + vaakagradientit hyvin pitkille > 100 km väleille)"
        )
        QMessageBox.information(self, "Atmosfäärimallien selitykset", txt)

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
                "ppk_products": self.cmb_products.currentText(),
                "ppk_systems": self.cmb_sys.currentText(),
                "ppk_atmo": self.cmb_atmo.currentText(),
                "ppk_freq": self.cmb_freq.currentText(),
                "ppk_posmode": self.cmb_posmode.currentText(),
                "ppk_cores": self.cmb_cores.currentText(),
                "ppk_cycle_min": self.cmb_cycle_min.currentText(),
                "ppk_mask": self.ed_mask.text().strip(),
                "ppk_extra_dh": self.ed_extra_dh.text().strip(),
                "ppk_tr": self.ed_tr.text().strip(),
                "ppk_delta_h": self.chk_delta_h.isChecked(),
                "ppk_auto_frame": self.chk_auto_frame.isChecked(),
                "ppk_use_vmf3": self.chk_vmf3.isChecked(),
                "ppk_trop_model": self.cmb_trop_model.currentText(),
                "ppk_use_otl": self.chk_otl.isChecked(),
                "ppk_use_spole": self.chk_spole.isChecked(),
                "ppk_use_iono2": self.chk_iono2.isChecked(),
                "ppk_use_phw": self.chk_phw.isChecked(),
                "ppk_use_l1l2_avg": self.chk_l1l2_avg.isChecked(),
                "ppk_thin_30s": self.chk_thin_30s.isChecked(),
                "ppk_use_atx": self.chk_use_atx.isChecked(),
                "ppk_atx_path": self.ed_atx_path.text().strip(),
                "mb_rover_path": self.ed_mb_rover.text().strip(),
                "mb_swepos_min_km": self.ed_mb_min_km.text().strip(),
                "mb_swepos_max_km": self.ed_mb_max_km.text().strip(),
                "mb_ftp_year": self.ed_mb_year.text().strip(),
                "mb_ftp_doy": self.ed_mb_doy.text().strip(),
                "mb_station_configs": self._get_mb_station_configs(),
                "mb_base_zips": [sc["path"] for sc in self._get_mb_station_configs()],
                "mb_weight_mode": self.cmb_mb_weight.currentText(),
                "mb_products": self.cmb_mb_products.currentText(),
                "mb_atmo": self.cmb_mb_atmo.currentText(),
                "mb_freq": self.cmb_mb_freq.currentText(),
                "mb_sys": self.cmb_mb_sys.currentText(),
                "mb_posmode": self.cmb_mb_posmode.currentText(),
                "mb_min_fix": self.ed_mb_min_fix.text().strip(),
                "mb_out_frame": self.cmb_mb_out_frame.currentText(),
                "ppp_obs_path": self.ed_ppp_obs.text().strip(),
                "ppp_frame": self.cmb_ppp_frame.currentText(),
                "ppp_atx_path": self.ed_ppp_atx.text().strip(),
                "ppp_use_l1l2_avg": self.chk_ppp_l1l2_avg.isChecked(),
                "ppp_thin_30s": self.chk_ppp_thin_30s.isChecked(),
                "ppp_extra_dh": self.ed_ppp_dh.text().strip(),
            }
        )
        save_config(self.cfg)

    # ---------------- Background Thread Runner ----------------
    def _on_confirm_requested(self, title: str, msg: str, box: object) -> None:
        """Display a modal yes/cancel confirmation dialog on the main GUI thread."""
        res_box: List[Any] = box  # type: ignore[assignment]
        try:
            mb = QMessageBox(self)
            mb.setIcon(QMessageBox.Icon.Warning)
            mb.setWindowTitle(title)
            mb.setText(msg)
            btn_yes = mb.addButton("Jatka", QMessageBox.ButtonRole.AcceptRole)
            btn_cancel = mb.addButton("Peruuta", QMessageBox.ButtonRole.RejectRole)
            mb.setDefaultButton(btn_cancel)
            mb.setEscapeButton(btn_cancel)
            mb.exec()
            res_box[0] = (mb.clickedButton() is btn_yes)
        except Exception:
            res_box[0] = False
        finally:
            res_box[1].set()

    def _on_choice_requested(self, title: str, msg: str, options_obj: object, box: object) -> None:
        """Display a modal multi-option warning dialog on the main GUI thread."""
        res_box: List[Any] = box  # type: ignore[assignment]
        options: List[str] = list(options_obj)  # type: ignore[arg-type]
        try:
            mb = QMessageBox(self)
            mb.setIcon(QMessageBox.Icon.Warning)
            mb.setWindowTitle(title)
            mb.setText(msg)
            buttons = []
            for idx, lbl in enumerate(options):
                role = (
                    QMessageBox.ButtonRole.AcceptRole
                    if idx == 0
                    else QMessageBox.ButtonRole.RejectRole
                    if idx == len(options) - 1
                    else QMessageBox.ButtonRole.ActionRole
                )
                buttons.append(mb.addButton(lbl, role))
            if buttons:
                mb.setDefaultButton(buttons[0])
                mb.setEscapeButton(buttons[-1])
            mb.exec()
            clicked = mb.clickedButton()
            res_box[0] = buttons.index(clicked) if clicked in buttons else -1
        except Exception:
            res_box[0] = -1
        finally:
            res_box[1].set()

    def _run_bg(
        self,
        fn: Callable[..., Any],
        on_ok: Callable[[Any], None],
        on_err: Callable[[str], None],
        on_log: Optional[Callable[[str], None]] = None,
        on_cancel: Optional[Callable[[str], None]] = None,
        pass_confirm: bool = False,
    ) -> None:
        thread = _FnThread(fn, pass_log=on_log is not None, pass_confirm=pass_confirm)

        def cleanup() -> None:
            if thread in self._threads:
                self._threads.remove(thread)
            thread.deleteLater()

        if on_log is not None:
            thread.logged.connect(on_log)
        if pass_confirm:
            thread.confirm_requested.connect(self._on_confirm_requested, Qt.ConnectionType.QueuedConnection)
            thread.choice_requested.connect(self._on_choice_requested, Qt.ConnectionType.QueuedConnection)
        thread.succeeded.connect(lambda res: (cleanup(), on_ok(res)))
        thread.cancelled.connect(
            lambda msg: (cleanup(), on_cancel(msg) if on_cancel is not None else on_err(msg))
        )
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
            self._switch_page(1)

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
            "Navigointi / SP3 / IONEX (*.nav *.rxn *.rxg *.rxl *.rxf *.rxp *.rnx *.sp3 *.inx *.gz *.rtcm3 *.rtcm);;Kaikki (*)",
        )
        if paths:
            self.txt_nav_paths.setPlainText("\n".join(paths))
            self._save_ui_to_config()

    def _update_base_summary(self) -> None:
        h = self.base_hdr
        if not h or not h.get("path"):
            return
        span = f"{h.get('first_obs') or '?'} – {h.get('last_obs') or '?'}"
        ant = h.get("antenna") or "-"
        warn_txt = ""
        if not self.chk_use_atx.isChecked():
            self.lbl_base_summary.setStyleSheet("")
        else:
            custom_atx = self.ed_atx_path.text().strip()
            atx_found = custom_atx if (custom_atx and pathlib.Path(custom_atx).expanduser().is_file()) else find_antenna_atx(None if not custom_atx else custom_atx)
            chk = check_antenna_in_atx(ant, atx_found)
            if chk["status"] == "missing":
                warn_txt = f"  |  ⚠ VAROITUS: Antennia '{chk['ant']}' ei löydy .atx-tiedostosta!"
                self.lbl_base_summary.setStyleSheet("color: #b91c1c; font-weight: 600;")
            elif chk["status"] == "radome_fallback":
                if "l5" in self.cmb_freq.currentText().lower() and not chk.get("has_g05", True):
                    warn_txt = f"  |  ⚠ Kupua '{chk['ant']}' ei löydy; mallilta '{chk['matched']}' puuttuu G05 (suositus: l1+l2)"
                    self.lbl_base_summary.setStyleSheet("color: #b91c1c; font-weight: 600;")
                else:
                    warn_txt = f"  |  ⚠ Kupua '{chk['ant']}' ei löydy .atx:stä (käytetään '{chk['matched']}')"
                    self.lbl_base_summary.setStyleSheet("color: #b45309; font-weight: 600;")
            elif chk["status"] == "no_atx":
                warn_txt = "  |  ⚠ .atx-tiedostoa ei löydy!"
                self.lbl_base_summary.setStyleSheet("color: #b91c1c; font-weight: 600;")
            elif "l5" in self.cmb_freq.currentText().lower() and not chk.get("has_g05", True):
                warn_txt = f"  |  ⚠ Antennilta '{chk['matched']}' puuttuu G05 (L5/E5a) -> käytä l1+l2!"
                self.lbl_base_summary.setStyleSheet("color: #b91c1c; font-weight: 600;")
            else:
                self.lbl_base_summary.setStyleSheet("")
        self.lbl_base_summary.setText(
            f"Asema: {h.get('marker_name') or '-'}  ·  Aikaväli: {span}  ·  "
            f"Antenni: {ant}  ·  DELTA H: {(h.get('delta_hen') or [0.0])[0]} m{warn_txt}"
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

    def _on_ftp_station_picked(self, idx: int) -> None:
        if idx < 0:
            return
        st_code = self.cmb_ftp_stations.itemData(idx)
        if isinstance(st_code, str) and st_code.strip():
            self.ed_ftp_station.setText(st_code.strip())
            self._save_ui_to_config()

    def _infer_rover_midpoint_dt(self) -> dt.datetime:
        target_dt = dt.datetime.now(dt.timezone.utc)
        if self.rover_hdr.get("first_obs"):
            try:
                t1 = dt.datetime.strptime(self.rover_hdr["first_obs"], "%Y-%m-%d %H:%M:%S")
                t2_str = self.rover_hdr.get("last_obs")
                if t2_str:
                    t2 = dt.datetime.strptime(t2_str, "%Y-%m-%d %H:%M:%S")
                    return t1 + (t2 - t1) / 2 if t2 >= t1 else t1
                return t1
            except Exception:
                pass
        if self.ed_rover_path.text().strip():
            rp = pathlib.Path(self.ed_rover_path.text().strip())
            m_d = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", rp.stem)
            if m_d:
                return dt.datetime(int(m_d.group(1)), int(m_d.group(2)), int(m_d.group(3)), 12, 0, 0)
            if rp.is_file():
                return dt.datetime.fromtimestamp(rp.stat().st_mtime, tz=dt.timezone.utc)
        return target_dt

    def _on_ftp_stations(self) -> None:
        self._save_ui_to_config()
        host = self.ed_ftp_host.text().strip()
        user = self.ed_ftp_user.text().strip()
        passwd = self.ed_ftp_pass.text()
        doy = self.ed_ftp_doy.text().strip()
        if not doy:
            tdt = self._infer_rover_midpoint_dt()
            self.ed_ftp_year.setText(str(tdt.year))
            doy = f"{tdt.timetuple().tm_yday:03d}"
            self.ed_ftp_doy.setText(doy)
        year = int(self.ed_ftp_year.text())
        rover_xyz = self.rover_hdr.get("approx_xyz")
        rover_path_str = self.ed_rover_path.text().strip()
        tr_hint = self.ed_tr.text().strip()
        if not tr_hint and rover_path_str:
            m_d = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", pathlib.Path(rover_path_str).stem)
            if m_d:
                tr_hint = f"{m_d.group(1)}/{m_d.group(2)}/{m_d.group(3)} 12:00:00"

        self.lbl_ftp_status.setText("Haetaan SWEPOS-asemia ja etäisyyksiä...")

        def _work(emit: Optional[Callable[[str], None]] = None) -> Dict[str, Any]:
            r_xyz = rover_xyz
            if (not r_xyz or not any(abs(v) > 1.0 for v in r_xyz)) and rover_path_str:
                rp = pathlib.Path(rover_path_str)
                if rp.is_file():
                    if emit:
                        emit("Luetaan Roverin sijainti etäisyyksien laskemiseksi...")
                    hdr = inspect_gnss_file(rp, tr_hint)
                    r_xyz = hdr.get("approx_xyz")
            use_doy = doy
            try:
                rows = swepos_list_stations_sorted(host, user, passwd, year, use_doy, r_xyz, log_cb=emit)
            except Exception:
                days = swepos_list_days(host, user, passwd, year)
                if not days:
                    raise
                use_doy = days[0]
                rows = swepos_list_stations_sorted(host, user, passwd, year, use_doy, r_xyz, log_cb=emit)
            return {"doy": use_doy, "rows": rows, "has_rov": bool(r_xyz and any(abs(v) > 1.0 for v in r_xyz))}

        def _ok(res: Dict[str, Any]) -> None:
            rows = res["rows"]
            self.ed_ftp_doy.setText(res["doy"])
            self.cmb_ftp_stations.blockSignals(True)
            self.cmb_ftp_stations.clear()
            for r in rows:
                d_str = f" ({r['dist_km']:.1f} km)" if r["dist_km"] is not None else ""
                label = f"{r['station']} · {r['marker']}{d_str}"
                self.cmb_ftp_stations.addItem(label, r["station"])
            cur_st = self.ed_ftp_station.text().strip()
            pick_idx = self.cmb_ftp_stations.findData(cur_st)
            if pick_idx >= 0:
                self.cmb_ftp_stations.setCurrentIndex(pick_idx)
            elif rows:
                self.cmb_ftp_stations.setCurrentIndex(0)
                self.ed_ftp_station.setText(rows[0]["station"])
            self.cmb_ftp_stations.blockSignals(False)
            top = ", ".join(
                f"{r['station']} ({r['dist_km']:.1f} km)" if r["dist_km"] is not None else r["station"]
                for r in rows[:6]
            )
            hdr_msg = f"Lähimmät {len(rows)} asemaa (DOY {res['doy']}): " if res["has_rov"] else f"Asemat ({len(rows)} kpl, DOY {res['doy']}): "
            self.lbl_ftp_status.setText(f"{hdr_msg}{top}...")
            self._save_ui_to_config()

        self._run_bg(
            _work,
            _ok,
            lambda err: self.lbl_ftp_status.setText(f"FTP-virhe: {err}"),
            on_log=lambda msg: self.lbl_ftp_status.setText(msg),
        )

    def _on_ftp_auto_from_rover(self) -> None:
        target_dt = self._infer_rover_midpoint_dt()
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
            self._update_l1l2_hints()
            return
        tr_hint = self.ed_tr.text().strip()
        if not tr_hint and rp.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
            m_d = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", rp.stem)
            if m_d:
                tr_hint = f"{m_d.group(1)}/{m_d.group(2)}/{m_d.group(3)} 12:00:00"
        self.lbl_overlap.setText("Tarkistetaan Rover-tiedoston aikaväliä...")
        self._run_bg(
            lambda: inspect_gnss_file(rp, tr_hint),
            lambda hdr: (setattr(self, "rover_hdr", hdr), self._refresh_overlap_status(), self._update_l1l2_hints()),
            lambda _err: (self._refresh_overlap_status(), self._update_l1l2_hints()),
        )

    def _refresh_mb_rover_header(self) -> None:
        if not hasattr(self, "ed_mb_rover"):
            return
        rp = pathlib.Path(self.ed_mb_rover.text().strip())
        if not rp.is_file():
            self.mb_rover_hdr = {}
            self._update_l1l2_hints()
            return
        tr_hint = ""
        if rp.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
            m_d = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", rp.stem)
            if m_d:
                tr_hint = f"{m_d.group(1)}/{m_d.group(2)}/{m_d.group(3)} 12:00:00"
        self._run_bg(
            lambda: inspect_gnss_file(rp, tr_hint),
            lambda hdr: (setattr(self, "mb_rover_hdr", hdr), self._update_l1l2_hints()),
            lambda _err: (setattr(self, "mb_rover_hdr", {}), self._update_l1l2_hints()),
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
            "products_mode": self.cmb_products.currentText(),
            "systems": self.cmb_sys.currentText(),
            "atmo_mode": self.cmb_atmo.currentText(),
            "frequency": self.cmb_freq.currentText(),
            "posmode": self.cmb_posmode.currentText(),
            "cores_mode": self.cmb_cores.currentText(),
            "elev_mask": self.ed_mask.text().strip(),
            "extra_delta_h": float(self.ed_extra_dh.text().strip() or 0.0),
            "rtcm_time": self.ed_tr.text().strip(),
            "apply_delta_h": self.chk_delta_h.isChecked(),
            "auto_frame": self.chk_auto_frame.isChecked(),
            "use_vmf3": self.chk_vmf3.isChecked(),
            "trop_model": self.cmb_trop_model.currentText(),
            "use_otl": self.chk_otl.isChecked(),
            "use_spole": self.chk_spole.isChecked(),
            "use_iono2": self.chk_iono2.isChecked(),
            "use_phw": self.chk_phw.isChecked(),
            "use_l1l2_avg": self.chk_l1l2_avg.isChecked(),
            "thin_30s": self.chk_thin_30s.isChecked(),
            "use_atx": self.chk_use_atx.isChecked(),
            "atx_path": self.ed_atx_path.text().strip() if self.chk_use_atx.isChecked() else "",
        }

    def _params_sig(self, p: Dict[str, Any]) -> Tuple[Any, ...]:
        return (
            p["rover_path"],
            tuple(x.strip() for x in p["base_paths"] if x.strip()),
            tuple(x.strip() for x in p["nav_paths"] if x.strip()),
            p.get("products_mode"),
            p["systems"],
            p["atmo_mode"],
            p.get("frequency"),
            p.get("posmode"),
            p["elev_mask"],
            p["extra_delta_h"],
            p["rtcm_time"],
            p["apply_delta_h"],
            p.get("auto_frame", True),
            p.get("use_vmf3", True),
            p.get("trop_model", "VMF3 (TU Wien)"),
            p.get("use_otl", False),
            p.get("use_spole", False),
            p.get("use_iono2", False),
            p.get("use_phw", False),
            p.get("use_l1l2_avg", False),
            p.get("thin_30s", False),
            p.get("use_atx", True),
            p["atx_path"],
        )

    def _set_thin_30s_state(self, thin: bool) -> None:
        for chk in (getattr(self, "chk_thin_30s", None), getattr(self, "chk_mb_thin_30s", None)):
            if chk is None:
                continue
            chk.blockSignals(True)
            chk.setChecked(thin)
            chk.blockSignals(False)

    def _on_toggle_thin_30s(self, checked: bool) -> None:
        self._set_thin_30s_state(checked)
        self._save_ui_to_config()

    def _set_vmf3_state(self, use_vmf3: bool) -> None:
        for chk in (self.chk_vmf3, self.chk_mb_vmf3):
            chk.blockSignals(True)
            chk.setChecked(use_vmf3)
            chk.blockSignals(False)

    def _on_toggle_vmf3(self, checked: bool) -> None:
        self._set_vmf3_state(checked)
        self._save_ui_to_config()

    def _set_trop_model_state(self, model_name: str) -> None:
        for cmb in (getattr(self, "cmb_trop_model", None), getattr(self, "cmb_mb_trop_model", None)):
            if cmb is None:
                continue
            cmb.blockSignals(True)
            idx = cmb.findText(model_name)
            if idx >= 0:
                cmb.setCurrentIndex(idx)
            cmb.blockSignals(False)

    def _on_change_trop_model(self, model_name: str) -> None:
        self._set_trop_model_state(model_name)
        self._save_ui_to_config()

    def _set_otl_state(self, use_otl: bool) -> None:
        for chk in (self.chk_otl, self.chk_mb_otl):
            chk.blockSignals(True)
            chk.setChecked(use_otl)
            chk.blockSignals(False)

    def _on_toggle_otl(self, checked: bool) -> None:
        self._set_otl_state(checked)
        self._save_ui_to_config()

    def _set_spole_state(self, enabled: bool) -> None:
        for chk in (self.chk_spole, self.chk_mb_spole):
            chk.blockSignals(True)
            chk.setChecked(enabled)
            chk.blockSignals(False)
        self._update_sci_toggle_labels()

    def _on_toggle_spole(self, checked: bool) -> None:
        self._set_spole_state(checked)
        self._save_ui_to_config()

    def _set_iono2_state(self, enabled: bool) -> None:
        for chk in (self.chk_iono2, self.chk_mb_iono2):
            chk.blockSignals(True)
            chk.setChecked(enabled)
            chk.blockSignals(False)
        self._update_sci_toggle_labels()

    def _on_toggle_iono2(self, checked: bool) -> None:
        self._set_iono2_state(checked)
        self._save_ui_to_config()

    def _set_phw_state(self, enabled: bool) -> None:
        for chk in (self.chk_phw, self.chk_mb_phw):
            chk.blockSignals(True)
            chk.setChecked(enabled)
            chk.blockSignals(False)
        self._update_sci_toggle_labels()

    def _on_toggle_phw(self, checked: bool) -> None:
        self._set_phw_state(checked)
        self._save_ui_to_config()

    def _set_l1l2_avg_state(self, enabled: bool) -> None:
        for chk in (self.chk_l1l2_avg, self.chk_mb_l1l2_avg):
            chk.blockSignals(True)
            chk.setChecked(enabled)
            chk.blockSignals(False)
        self._update_l1l2_hints()

    def _on_toggle_l1l2_avg(self, checked: bool) -> None:
        self._set_l1l2_avg_state(checked)
        self._save_ui_to_config()

    def _update_l1l2_hints(self) -> None:
        if not hasattr(self, "chk_l1l2_avg") or not hasattr(self, "lbl_l1l2_hint"):
            return
        enabled = self.chk_l1l2_avg.isChecked()
        pairs = [(self.lbl_l1l2_hint, self.cmb_atmo, getattr(self, "rover_hdr", None) or {})]
        if hasattr(self, "lbl_mb_l1l2_hint") and hasattr(self, "cmb_mb_atmo"):
            pairs.append((self.lbl_mb_l1l2_hint, self.cmb_mb_atmo, getattr(self, "mb_rover_hdr", None) or {}))
        if not enabled:
            for lbl, _, _ in pairs:
                lbl.setVisible(False)
                lbl.setText("")
            return

        use_atx = self.chk_use_atx.isChecked()
        atx_raw = self.ed_atx_path.text().strip()
        atx_file = atx_raw if (use_atx and atx_raw and pathlib.Path(atx_raw).expanduser().is_file()) else (find_antenna_atx(None) if use_atx else None)
        atx_name = pathlib.Path(atx_file).name if atx_file else "-"

        for lbl, cmb, hdr in pairs:
            rov_ant = re.sub(r"[\s\"]+", " ", str(hdr.get("antenna") or "")).strip()
            if not rov_ant or rov_ant == "*":
                rov_ant = "ADVNULLANTENNA"
            pco_map = get_antenna_pco_neu_m(rov_ant, atx_file) if atx_file else {}
            has_g12 = "G01" in pco_map and "G02" in pco_map
            atmo_txt = cmb.currentText()
            if has_g12:
                du_mm = 0.5 * (pco_map["G01"][2] + pco_map["G02"][2]) * 1000.0
                lbl.setText(f"ℹ Automaattinen korkeussiirto: {du_mm:+.2f} mm ({rov_ant} / {atx_name})")
                lbl.setObjectName("BadgeOk")
            elif "Iono-free" in atmo_txt or "dual-freq" in atmo_txt or "Auto" in atmo_txt:
                lbl.setText("⚠ Älä käytä dual-freq-tilaa ilman antennikalibrointia (~+40 mm virhe)! Käytä brdc (lyhyt < 15 km) tai valitse custom .atx.")
                lbl.setObjectName("BadgeWarn")
            else:
                lbl.setText("ℹ Ilman kalibrointia (brdc) tulos on jo L1+L2-keskiarvo — lisäsiirtoa ei tehdä (vain < 15 km).")
                lbl.setObjectName("BadgeMuted")
            lbl.style().unpolish(lbl)
            lbl.style().polish(lbl)
            lbl.setVisible(True)

    def _set_atx_state(self, use_atx: bool, custom_path: str) -> None:
        for chk in (self.chk_use_atx, self.chk_mb_use_atx):
            chk.blockSignals(True)
            chk.setChecked(use_atx)
            chk.blockSignals(False)
        for ed in (self.ed_atx_path, self.ed_mb_atx_path):
            ed.blockSignals(True)
            ed.setText(custom_path)
            ed.blockSignals(False)
        self._refresh_atx_ui()

    def _refresh_atx_ui(self) -> None:
        use_atx = self.chk_use_atx.isChecked()
        for ed in (self.ed_atx_path, self.ed_mb_atx_path):
            ed.setEnabled(use_atx)
        for btn in (self.btn_browse_atx, self.btn_reset_atx, self.btn_mb_browse_atx, self.btn_mb_reset_atx):
            btn.setEnabled(use_atx)
        has_custom = (WORK_DIR / "custom_rover.atx").is_file()
        self.btn_mb_custom_atx.setEnabled(has_custom)

        custom_raw = self.ed_atx_path.text().strip()
        if not use_atx:
            badge_txt = "Pois käytöstä (valinnainen)"
            badge_obj = "BadgeMuted"
            badge_tip = "ANTEX (.atx) ei ole käytössä tässä ajossa."
        elif custom_raw:
            cp = pathlib.Path(custom_raw).expanduser()
            if cp.is_file():
                badge_txt = f"✓ {cp.name}"
                badge_obj = "BadgeOk"
                badge_tip = str(cp)
            else:
                badge_txt = f"⚠ Ei löydy: {cp.name}"
                badge_obj = "BadgeWarn"
                badge_tip = f"Tiedostoa ei löydy: {cp}"
        else:
            atx_found = find_antenna_atx(None)
            if atx_found:
                badge_txt = f"✓ Oletus: {pathlib.Path(atx_found).name}"
                badge_obj = "BadgeOk"
                badge_tip = atx_found
            else:
                badge_txt = "⚠ Oletus-.atx puuttuu"
                badge_obj = "BadgeWarn"
                badge_tip = "Oletus-ANTEX-tiedostoa (igs14.atx) ei löytynyt."

        for lbl in (self.lbl_atx, self.lbl_mb_atx):
            lbl.setText(badge_txt)
            lbl.setObjectName(badge_obj)
            lbl.setToolTip(badge_tip)
            lbl.style().unpolish(lbl)
            lbl.style().polish(lbl)
        self._update_l1l2_hints()

    def _on_toggle_atx(self, checked: bool, from_mb: bool = False) -> None:
        cur_path = (self.ed_mb_atx_path if from_mb else self.ed_atx_path).text().strip()
        self._set_atx_state(checked, cur_path)
        self._save_ui_to_config()
        self._update_base_summary()

    def _on_atx_path_edited(self, from_mb: bool = False) -> None:
        src_chk = self.chk_mb_use_atx if from_mb else self.chk_use_atx
        src_ed = self.ed_mb_atx_path if from_mb else self.ed_atx_path
        self._set_atx_state(src_chk.isChecked(), src_ed.text().strip())
        self._save_ui_to_config()
        self._update_base_summary()

    def _on_browse_atx(self) -> None:
        cur = self.ed_atx_path.text().strip()
        start_dir = str(pathlib.Path(cur).expanduser().parent) if cur else str(WORK_DIR)
        if not pathlib.Path(start_dir).is_dir():
            start_dir = str(pathlib.Path.home())
        path, _ = QFileDialog.getOpenFileName(
            self,
            "Valitse antennikalibrointitiedosto (.atx)",
            start_dir,
            "ANTEX-tiedostot (*.atx *.ATX);;Kaikki tiedostot (*)",
        )
        if path:
            self._set_atx_state(True, path)
            self._save_ui_to_config()
            self._update_base_summary()

    def _on_use_custom_atx(self) -> None:
        custom_atx = WORK_DIR / "custom_rover.atx"
        if not custom_atx.is_file():
            QMessageBox.information(
                self,
                APP_TITLE,
                f"Tiedostoa {custom_atx} ei ole vielä luotu.\nKalibroi se ensin sivulla 2 napilla 'Kalibroi L1/L2'.",
            )
            return
        self._set_atx_state(True, str(custom_atx))
        self._save_ui_to_config()
        self._update_base_summary()

    def _on_reset_atx(self) -> None:
        self._set_atx_state(True, "")
        self._save_ui_to_config()
        self._update_base_summary()

    def _on_calibrate_rover_atx(self) -> None:
        self._save_ui_to_config()
        params = self._collect_ppk_params()
        if not params.get("rover_path") or not [x for x in params.get("base_paths", []) if x.strip()]:
            QMessageBox.warning(self, APP_TITLE, "Valitse ensin Rover- ja lähitukiasematiedosto (< 25 km).")
            return
        self.btn_cal_atx.setEnabled(False)
        self.btn_solve.setEnabled(False)
        self.pbar.setVisible(True)
        self.txt_ppk_log.setPlainText("Käynnistetään kiinalaisen antennin L1/L2-itsekalibrointi...")

        def on_log(line: str) -> None:
            tc = self.txt_ppk_log.textCursor()
            tc.movePosition(tc.MoveOperation.End)
            tc.insertText(line + "\n")
            self.txt_ppk_log.setTextCursor(tc)

        def ok(res: Dict[str, Any]) -> None:
            self.btn_cal_atx.setEnabled(True)
            self.btn_solve.setEnabled(True)
            self.pbar.setVisible(False)
            self._set_atx_state(True, res["atx_path"])
            self._save_ui_to_config()
            self._update_base_summary()
            pco = res["l2_pco_mm"]
            QMessageBox.information(
                self,
                APP_TITLE,
                f"Oma L1/L2-kalibrointi valmis!\n\n"
                f"Antenni: {res['antenna']}\n"
                f"Kantaväli: {res['baseline_km']:.2f} km (L1 FIX {res['l1_fix_pct']}%, IFLC FIX {res['if_fix_pct']}%)\n"
                f"Mitattu L2 PCO (vs L1): N={pco['n']:+.2f}, E={pco['e']:+.2f}, U={pco['u']:+.2f} mm\n\n"
                f"Tallennettu: {res['atx_path']}",
            )

        def err(msg: str) -> None:
            self.btn_cal_atx.setEnabled(True)
            self.btn_solve.setEnabled(True)
            self.pbar.setVisible(False)
            QMessageBox.critical(self, APP_TITLE, f"Kalibrointi epäonnistui:\n{msg}")

        self._run_bg(lambda emit=None: calibrate_rover_l1_l2_atx(params, emit), ok, err, on_log=on_log)

    def _on_stop_ppk(self) -> None:
        tok = self._ppk_cancel
        if tok is None or tok.is_cancelled():
            return
        self.btn_stop.setEnabled(False)
        tc = self.txt_ppk_log.textCursor()
        tc.movePosition(tc.MoveOperation.End)
        tc.insertText("\n[Pysäytys] Pysäytetään laskenta ja poistetaan väliaikaiset tiedostot...\n")
        self.txt_ppk_log.setTextCursor(tc)
        tok.cancel()

    def _on_solve_ppk(self) -> None:
        self._save_ui_to_config()
        params = self._collect_ppk_params()
        sig = self._params_sig(params)
        token = _CancelToken()
        self._ppk_cancel = token
        self.btn_solve.setEnabled(False)
        self.btn_stop.setEnabled(True)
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
            self._ppk_cancel = None
            self.btn_solve.setEnabled(True)
            self.btn_stop.setEnabled(False)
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
            tides_lbl = "+".join(
                ["solid"]
                + (["otl"] if res.get("otl_used") else [])
                + (["spole"] if res.get("spole_used") else [])
            )
            ho_lbl = (" + I2" if res.get("iono2_used") else "") + (" + PHW" if res.get("phw_used") else "")
            lines = [
                f"GPS Dec (Lat, Lon, H): {s['lat']:.9f}, {s['lon']:.9f}, {s['height']:.4f} m",
                f"GPS DDM (Deg Min)    : {ddm_str}",
                f"GPS DMS (Deg Min Sec): {dms_str}",
                f"ECEF XYZ             : {s['x']:.4f}, {s['y']:.4f}, {s['z']:.4f} m",
                f"Suorituskyky / Malli : {res.get('workers_used', 1)} ydintä · {res.get('elapsed_s', 0.0)} s · {res.get('baseline_km', 0.0)} km · {res.get('ionoopt')} + {res.get('tropopt')} · {tides_lbl}{ho_lbl} · ATX: {atx_name}",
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

        def cancel(msg: str) -> None:
            removed = token.cleanup_job_dirs()
            if self.last_job_dir and self.last_job_dir in removed:
                self.last_job_dir = None
            self._ppk_cancel = None
            self.btn_solve.setEnabled(True)
            self.btn_stop.setEnabled(False)
            self.pbar.setVisible(False)
            note = f"\n■ {msg}"
            if removed:
                note += "\nPoistettu työkansio: " + ", ".join(removed)
            _append_log(note)

        def err(msg: str) -> None:
            if token.is_cancelled():
                cancel("Laskenta pysäytettiin käyttäjän toimesta.")
                return
            self._ppk_cancel = None
            self.btn_solve.setEnabled(True)
            self.btn_stop.setEnabled(False)
            self.pbar.setVisible(False)
            _append_log(f"\nVIRHE:\n{msg}")
            QMessageBox.warning(self, APP_TITLE, msg)

        self._run_bg(
            lambda log_fn, gate: run_ppk_job(
                dict(params, _confirm_gate=gate, _cancel_token=token), log_cb=log_fn
            ),
            ok,
            err,
            on_log=on_log,
            on_cancel=cancel,
            pass_confirm=True,
        )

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

        def cancel(msg: str) -> None:
            self.btn_run_cycles.setEnabled(True)
            self.pbar_cycles.setVisible(False)
            self.lbl_cycle_log.setText(msg)

        self._run_bg(
            lambda log_fn, gate: run_cycle_analysis(dict(params, _confirm_gate=gate), log_cb=log_fn),
            ok,
            err,
            on_log=self.lbl_cycle_log.setText,
            on_cancel=cancel,
            pass_confirm=True,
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

        def cancel(msg: str) -> None:
            self.btn_solve_selected.setEnabled(True)
            self.pbar_cycles.setVisible(False)
            self.lbl_sel_result.setText(msg)

        self._run_bg(
            lambda log_fn, gate: solve_selected_spans(dict(params, _confirm_gate=gate), spans, log_cb=log_fn),
            ok,
            err,
            on_log=self.lbl_cycle_log.setText,
            on_cancel=cancel,
            pass_confirm=True,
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

    # ---------------- Page 5 Actions ----------------
    def _pick_mb_rover(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "Valitse Rover-tallenne (.rtcm3 / RINEX)",
            self.ed_rec_dir.text() or str(WORK_DIR),
            "GNSS (*.rtcm3 *.rtcm *.obs *.rnx *.rxo *.crx *.gz);;Kaikki (*)",
        )
        if path:
            self._set_mb_rover(path)

    def _set_mb_rover(self, path: str) -> None:
        self.ed_mb_rover.setText(path)
        m_d = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", pathlib.Path(path).stem)
        if m_d:
            d = dt.date(int(m_d.group(1)), int(m_d.group(2)), int(m_d.group(3)))
            self.ed_mb_year.setText(str(d.year))
            self.ed_mb_doy.setText(f"{d.timetuple().tm_yday:03d}")
        self._save_ui_to_config()
        self._refresh_mb_rover_header()

    def _mb_swepos_bounds(self) -> Tuple[float, float]:
        try:
            lo = float(self.ed_mb_min_km.text().strip() or 0.0)
        except Exception:
            lo = 0.0
        try:
            hi = float(self.ed_mb_max_km.text().strip() or 1e6)
        except Exception:
            hi = 1e6
        if hi < lo:
            lo, hi = hi, lo
        return lo, hi

    def _update_mb_swepos_status(self, _item: Optional[QListWidgetItem] = None) -> None:
        checked: List[str] = []
        for i in range(self.lst_mb_swepos.count()):
            it = self.lst_mb_swepos.item(i)
            if it and it.checkState() == Qt.CheckState.Checked:
                data = it.data(Qt.ItemDataRole.UserRole) or {}
                checked.append(str(data.get("station") or ""))
        if not self.lst_mb_swepos.count():
            return
        preview = ", ".join(checked[:6]) + ("..." if len(checked) > 6 else "")
        self.lbl_mb_swepos_status.setText(
            f"Valittuna {len(checked)} / {self.lst_mb_swepos.count()} asemaa"
            + (f": {preview}" if checked else ".")
        )

    def _apply_mb_swepos_range(self) -> None:
        lo, hi = self._mb_swepos_bounds()
        self.lst_mb_swepos.blockSignals(True)
        for i in range(self.lst_mb_swepos.count()):
            it = self.lst_mb_swepos.item(i)
            if not it:
                continue
            data = it.data(Qt.ItemDataRole.UserRole) or {}
            d_km = data.get("dist_km")
            in_range = d_km is not None and (lo <= float(d_km) <= hi)
            it.setCheckState(Qt.CheckState.Checked if in_range else Qt.CheckState.Unchecked)
        self.lst_mb_swepos.blockSignals(False)
        self._update_mb_swepos_status()
        self._save_ui_to_config()

    def _clear_mb_swepos_selection(self) -> None:
        self.lst_mb_swepos.blockSignals(True)
        for i in range(self.lst_mb_swepos.count()):
            it = self.lst_mb_swepos.item(i)
            if it:
                it.setCheckState(Qt.CheckState.Unchecked)
        self.lst_mb_swepos.blockSignals(False)
        self._update_mb_swepos_status()

    def _on_mb_ftp_stations(self) -> None:
        self._save_ui_to_config()
        host = self.ed_ftp_host.text().strip()
        user = self.ed_ftp_user.text().strip()
        passwd = self.ed_ftp_pass.text()
        if not host or not user:
            QMessageBox.warning(self, APP_TITLE, "Syötä ensin SWEPOS FTP -osoite, tunnus ja salasana sivun 2 SWEPOS-kohdassa.")
            return
        rover_path_str = self.ed_mb_rover.text().strip() or self.ed_rover_path.text().strip()
        tr_hint = self.ed_mb_tr.text().strip() or self.ed_tr.text().strip()
        if not tr_hint and rover_path_str:
            m_d = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", pathlib.Path(rover_path_str).stem)
            if m_d:
                tr_hint = f"{m_d.group(1)}/{m_d.group(2)}/{m_d.group(3)} 12:00:00"
        doy = self.ed_mb_doy.text().strip()
        try:
            year = int(self.ed_mb_year.text().strip() or dt.datetime.now(dt.timezone.utc).year)
        except Exception:
            year = dt.datetime.now(dt.timezone.utc).year

        self.btn_mb_ftp_list.setEnabled(False)
        self.lbl_mb_swepos_status.setText("Haetaan SWEPOS-asemia ja lasketaan etäisyyksiä roverista...")

        def _work(emit: Optional[Callable[[str], None]] = None) -> Dict[str, Any]:
            r_xyz: Optional[List[float]] = None
            inferred_dt: Optional[dt.datetime] = None
            if rover_path_str and pathlib.Path(rover_path_str).expanduser().is_file():
                rp = pathlib.Path(rover_path_str).expanduser()
                if emit:
                    emit("Luetaan Roverin sijainti etäisyyksien laskemiseksi...")
                hdr = inspect_gnss_file(rp, tr_hint)
                r_xyz = hdr.get("approx_xyz")
                if hdr.get("first_obs"):
                    try:
                        t1 = dt.datetime.strptime(hdr["first_obs"], "%Y-%m-%d %H:%M:%S")
                        t2_str = hdr.get("last_obs")
                        t2 = dt.datetime.strptime(t2_str, "%Y-%m-%d %H:%M:%S") if t2_str else t1
                        inferred_dt = t1 + (t2 - t1) / 2 if t2 >= t1 else t1
                    except Exception:
                        pass
            use_year = year
            use_doy = doy
            if not use_doy:
                tdt = inferred_dt or dt.datetime.now(dt.timezone.utc)
                use_year = tdt.year
                use_doy = f"{tdt.timetuple().tm_yday:03d}"
            try:
                rows = swepos_list_stations_sorted(host, user, passwd, use_year, use_doy, r_xyz, log_cb=emit)
            except Exception:
                days = swepos_list_days(host, user, passwd, use_year)
                if not days:
                    raise
                use_doy = days[0]
                rows = swepos_list_stations_sorted(host, user, passwd, use_year, use_doy, r_xyz, log_cb=emit)
            return {
                "year": use_year,
                "doy": use_doy,
                "rows": rows,
                "has_rov": bool(r_xyz and any(abs(v) > 1.0 for v in r_xyz)),
            }

        def _ok(res: Dict[str, Any]) -> None:
            self.btn_mb_ftp_list.setEnabled(True)
            self.ed_mb_year.setText(str(res["year"]))
            self.ed_mb_doy.setText(res["doy"])
            lo, hi = self._mb_swepos_bounds()
            self.lst_mb_swepos.blockSignals(True)
            self.lst_mb_swepos.clear()
            for r in res["rows"]:
                d_km = r["dist_km"]
                d_str = f" ({d_km:.1f} km)" if d_km is not None else ""
                item = QListWidgetItem(f"{r['station']} · {r['marker']}{d_str}")
                item.setData(Qt.ItemDataRole.UserRole, {"station": r["station"], "dist_km": d_km})
                item.setFlags(item.flags() | Qt.ItemFlag.ItemIsUserCheckable)
                in_range = d_km is not None and (lo <= float(d_km) <= hi)
                item.setCheckState(Qt.CheckState.Checked if in_range else Qt.CheckState.Unchecked)
                self.lst_mb_swepos.addItem(item)
            self.lst_mb_swepos.blockSignals(False)
            self._update_mb_swepos_status()
            self._save_ui_to_config()

        def _err(msg: str) -> None:
            self.btn_mb_ftp_list.setEnabled(True)
            self.lbl_mb_swepos_status.setText(f"FTP-virhe: {msg}")
            QMessageBox.warning(self, APP_TITLE, f"SWEPOS-asemien haku epäonnistui:\n{msg}")

        self._run_bg(_work, _ok, _err, on_log=self.lbl_mb_swepos_status.setText)

    def _on_mb_ftp_download(self) -> None:
        self._save_ui_to_config()
        selected: List[str] = []
        for i in range(self.lst_mb_swepos.count()):
            it = self.lst_mb_swepos.item(i)
            if it and it.checkState() == Qt.CheckState.Checked:
                data = it.data(Qt.ItemDataRole.UserRole) or {}
                st = str(data.get("station") or "").strip()
                if st:
                    selected.append(st)
        if not selected:
            QMessageBox.warning(self, APP_TITLE, "Valitse ensin vähintään yksi SWEPOS-asema listasta.")
            return
        doy = self.ed_mb_doy.text().strip()
        if not doy:
            QMessageBox.warning(self, APP_TITLE, "Syötä DOY tai hae asemat ensin.")
            return
        year = int(self.ed_mb_year.text().strip() or dt.datetime.now(dt.timezone.utc).year)
        host = self.ed_ftp_host.text().strip()
        user = self.ed_ftp_user.text().strip()
        passwd = self.ed_ftp_pass.text()

        self.btn_mb_ftp_dl.setEnabled(False)
        self.mb_pbar.setVisible(True)
        self.lbl_mb_swepos_status.setText(f"Ladataan {len(selected)} SWEPOS-asemaa (DOY {doy})...")

        def _ok(dirs: List[str]) -> None:
            self.btn_mb_ftp_dl.setEnabled(True)
            self.mb_pbar.setVisible(False)
            self._ingest_mb_zips(dirs)
            self.lbl_mb_swepos_status.setText(f"✓ Lisätty {len(dirs)} SWEPOS-asemaa laskentalistaan (DOY {doy}).")

        def _err(msg: str) -> None:
            self.btn_mb_ftp_dl.setEnabled(True)
            self.mb_pbar.setVisible(False)
            self.lbl_mb_swepos_status.setText(f"Latausvirhe: {msg}")
            QMessageBox.critical(self, APP_TITLE, f"SWEPOS-lataus epäonnistui:\n{msg}")

        self._run_bg(
            lambda emit=None: swepos_download_many(host, user, passwd, year, doy, selected, log_cb=emit),
            _ok,
            _err,
            on_log=self.lbl_mb_swepos_status.setText,
        )

    def _mb_bkg_bounds(self) -> Tuple[float, float]:
        try:
            lo = float(self.ed_mb_bkg_min_km.text().strip().replace(",", ".") or "0")
        except ValueError:
            lo = 0.0
        try:
            hi = float(self.ed_mb_bkg_max_km.text().strip().replace(",", ".") or "800")
        except ValueError:
            hi = 800.0
        return (lo, hi) if lo <= hi else (hi, lo)

    def _update_mb_bkg_status(self, _item: Optional[QListWidgetItem] = None) -> None:
        checked: List[str] = []
        for i in range(self.lst_mb_bkg.count()):
            it = self.lst_mb_bkg.item(i)
            if it and it.checkState() == Qt.CheckState.Checked:
                data = it.data(Qt.ItemDataRole.UserRole) or {}
                checked.append(str(data.get("station") or ""))
        if not self.lst_mb_bkg.count():
            return
        preview = ", ".join(checked[:6]) + ("..." if len(checked) > 6 else "")
        self.lbl_mb_bkg_status.setText(
            f"Valittuna {len(checked)} / {self.lst_mb_bkg.count()} BKG-asemaa"
            + (f": {preview}" if checked else ".")
        )

    def _apply_mb_bkg_range(self) -> None:
        lo, hi = self._mb_bkg_bounds()
        self.lst_mb_bkg.blockSignals(True)
        for i in range(self.lst_mb_bkg.count()):
            it = self.lst_mb_bkg.item(i)
            if not it:
                continue
            data = it.data(Qt.ItemDataRole.UserRole) or {}
            d_km = data.get("dist_km")
            in_range = d_km is not None and (lo <= float(d_km) <= hi)
            it.setCheckState(Qt.CheckState.Checked if in_range else Qt.CheckState.Unchecked)
        self.lst_mb_bkg.blockSignals(False)
        self._update_mb_bkg_status()

    def _clear_mb_bkg_selection(self) -> None:
        self.lst_mb_bkg.blockSignals(True)
        for i in range(self.lst_mb_bkg.count()):
            it = self.lst_mb_bkg.item(i)
            if it:
                it.setCheckState(Qt.CheckState.Unchecked)
        self.lst_mb_bkg.blockSignals(False)
        self._update_mb_bkg_status()

    def _on_mb_bkg_stations(self) -> None:
        net = self.cmb_mb_bkg_net.currentText().strip() or "EUREF"
        cc_filter = self.ed_mb_bkg_cc.text().strip()
        rover_path_str = self.ed_mb_rover.text().strip() or self.ed_rover_path.text().strip()
        tr_hint = self.ed_mb_tr.text().strip() or self.ed_tr.text().strip()
        if not tr_hint and rover_path_str:
            m_d = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", pathlib.Path(rover_path_str).stem)
            if m_d:
                tr_hint = f"{m_d.group(1)}/{m_d.group(2)}/{m_d.group(3)} 12:00:00"
        doy = self.ed_mb_bkg_doy.text().strip()
        try:
            year = int(self.ed_mb_bkg_year.text().strip() or dt.datetime.now(dt.timezone.utc).year)
        except Exception:
            year = dt.datetime.now(dt.timezone.utc).year

        self.btn_mb_bkg_list.setEnabled(False)
        self.lbl_mb_bkg_status.setText(f"Haetaan BKG {net} -asemia (igs.bkg.bund.de)...")

        def _work(emit: Optional[Callable[[str], None]] = None) -> Dict[str, Any]:
            r_xyz: Optional[List[float]] = None
            inferred_dt: Optional[dt.datetime] = None
            if rover_path_str and pathlib.Path(rover_path_str).expanduser().is_file():
                rp = pathlib.Path(rover_path_str).expanduser()
                if emit:
                    emit("Luetaan Roverin sijainti etäisyyksien laskemiseksi...")
                hdr = inspect_gnss_file(rp, tr_hint)
                r_xyz = hdr.get("approx_xyz")
                if hdr.get("first_obs"):
                    try:
                        t1 = dt.datetime.strptime(hdr["first_obs"], "%Y-%m-%d %H:%M:%S")
                        t2_str = hdr.get("last_obs")
                        t2 = dt.datetime.strptime(t2_str, "%Y-%m-%d %H:%M:%S") if t2_str else t1
                        inferred_dt = t1 + (t2 - t1) / 2 if t2 >= t1 else t1
                    except Exception:
                        pass
            use_year = year
            use_doy = doy
            if not use_doy:
                tdt = inferred_dt or (dt.datetime.now(dt.timezone.utc) - dt.timedelta(days=1))
                use_year = tdt.year
                use_doy = f"{tdt.timetuple().tm_yday:03d}"
            else:
                use_doy = f"{int(use_doy):03d}" if use_doy.isdigit() else use_doy
            rows = bkg_list_stations_sorted(net, use_year, use_doy, r_xyz, country_filter=cc_filter, log_cb=emit)
            return {"year": use_year, "doy": use_doy, "network": net, "rows": rows}

        def _ok(res: Dict[str, Any]) -> None:
            self.btn_mb_bkg_list.setEnabled(True)
            self.ed_mb_bkg_year.setText(str(res["year"]))
            self.ed_mb_bkg_doy.setText(res["doy"])
            lo, hi = self._mb_bkg_bounds()
            self.lst_mb_bkg.blockSignals(True)
            self.lst_mb_bkg.clear()
            for r in res["rows"]:
                d_km = r["dist_km"]
                d_str = f" ({d_km:.1f} km)" if d_km is not None else ""
                item = QListWidgetItem(f"{r['station']} · {r['marker']} [{r['country']}]{d_str}")
                item.setData(Qt.ItemDataRole.UserRole, r)
                item.setFlags(item.flags() | Qt.ItemFlag.ItemIsUserCheckable)
                in_range = d_km is not None and (lo <= float(d_km) <= hi)
                item.setCheckState(Qt.CheckState.Checked if in_range else Qt.CheckState.Unchecked)
                self.lst_mb_bkg.addItem(item)
            self.lst_mb_bkg.blockSignals(False)
            if not res["rows"]:
                self.lbl_mb_bkg_status.setText(
                    f"Ei asemia ({res['network']} {res['year']}/{res['doy']}, maat='{cc_filter or 'kaikki'}')."
                )
            else:
                self._update_mb_bkg_status()

        def _err(msg: str) -> None:
            self.btn_mb_bkg_list.setEnabled(True)
            self.lbl_mb_bkg_status.setText(f"BKG-virhe: {msg}")
            QMessageBox.warning(self, APP_TITLE, f"BKG-asemien haku epäonnistui:\n{msg}")

        self._run_bg(_work, _ok, _err, on_log=self.lbl_mb_bkg_status.setText)

    def _on_mb_bkg_download(self) -> None:
        selected: List[Dict[str, Any]] = []
        for i in range(self.lst_mb_bkg.count()):
            it = self.lst_mb_bkg.item(i)
            if it and it.checkState() == Qt.CheckState.Checked:
                data = it.data(Qt.ItemDataRole.UserRole) or {}
                if data.get("station") and data.get("obs_file"):
                    selected.append(data)
        if not selected:
            QMessageBox.warning(self, APP_TITLE, "Valitse ensin vähintään yksi BKG-asema listasta.")
            return
        doy = self.ed_mb_bkg_doy.text().strip()
        if not doy:
            QMessageBox.warning(self, APP_TITLE, "Syötä DOY tai hae asemat ensin.")
            return
        year = int(self.ed_mb_bkg_year.text().strip() or dt.datetime.now(dt.timezone.utc).year)

        self.btn_mb_bkg_dl.setEnabled(False)
        self.mb_pbar.setVisible(True)
        self.lbl_mb_bkg_status.setText(f"Ladataan {len(selected)} BKG-asemaa (DOY {doy})...")

        def _ok(dirs: List[str]) -> None:
            self.btn_mb_bkg_dl.setEnabled(True)
            self.mb_pbar.setVisible(False)
            self._ingest_mb_zips(dirs)
            self.lbl_mb_bkg_status.setText(f"✓ Lisätty {len(dirs)} BKG-asemaa laskentalistaan (DOY {doy}).")

        def _err(msg: str) -> None:
            self.btn_mb_bkg_dl.setEnabled(True)
            self.mb_pbar.setVisible(False)
            self.lbl_mb_bkg_status.setText(f"BKG-latausvirhe: {msg}")
            QMessageBox.critical(self, APP_TITLE, f"BKG-lataus epäonnistui:\n{msg}")

        self._run_bg(
            lambda emit=None: bkg_download_many(year, doy, selected, log_cb=emit),
            _ok,
            _err,
            on_log=self.lbl_mb_bkg_status.setText,
        )

    def _pick_mb_zips(self) -> None:
        paths, _ = QFileDialog.getOpenFileNames(
            self,
            "Valitse MML-tukiasemien .zip- / RINEX-tiedostot",
            str(pathlib.Path.home() / "Downloads"),
            "MML / RINEX (*.zip *.rnx *.obs *.rxo *.crx *.gz);;Kaikki (*)",
        )
        if paths:
            self._ingest_mb_zips(paths)

    def _add_mb_station_row(self, cfg: Dict[str, Any], save: bool = True) -> None:
        p_str = str(cfg.get("path") or "").strip()
        if not p_str:
            return
        r = self.tbl_mb_stations.rowCount()
        self.tbl_mb_stations.insertRow(r)

        chk = QCheckBox()
        chk.setChecked(bool(cfg.get("enabled", True)))
        chk.toggled.connect(lambda _c: self._save_ui_to_config())
        chk_wrap = QWidget()
        chk_lay = QHBoxLayout(chk_wrap)
        chk_lay.setContentsMargins(0, 0, 0, 0)
        chk_lay.setAlignment(Qt.AlignmentFlag.AlignCenter)
        chk_lay.addWidget(chk)
        self.tbl_mb_stations.setCellWidget(r, 0, chk_wrap)

        p_obj = pathlib.Path(p_str)
        name_item = QTableWidgetItem(p_obj.name or p_str)
        name_item.setToolTip(p_str)
        name_item.setData(Qt.ItemDataRole.UserRole, p_str)
        name_item.setFlags(name_item.flags() & ~Qt.ItemFlag.ItemIsEditable)
        self.tbl_mb_stations.setItem(r, 1, name_item)

        def _mk_cmb(items: List[str], val: str) -> NoWheelComboBox:
            cmb = NoWheelComboBox()
            cmb.addItems(items)
            if val:
                idx = cmb.findText(val)
                if idx >= 0:
                    cmb.setCurrentIndex(idx)
            cmb.currentTextChanged.connect(lambda _t: self._save_ui_to_config())
            return cmb

        cmb_prod = _mk_cmb(
            ["<Oletus>", "Broadcast (vakio)", "Rapid (.sp3 + IONEX, auto)", "Final (.sp3 + IONEX, auto)"],
            str(cfg.get("products_mode") or ""),
        )
        cmb_atmo = _mk_cmb(
            [
                "<Oletus>",
                "Auto-vertailu (valitse paras per asema)",
                "Iono-free (dual-freq + saas)",
                "Iono-free + ZTD (dual-freq + est-ztd)",
                "Iono-free + ZTD + Grad (dual-freq + est-ztdgrad)",
                "IONEX (ionex-tec + saas)",
                "Lyhyt (brdc + saas)",
                "Auto",
                "Pitkä (est-stec + est-ztd)",
            ],
            str(cfg.get("atmo_mode") or ""),
        )
        cmb_freq = _mk_cmb(["<Oletus>", "l1+l2", "l1+l2+l5"], str(cfg.get("frequency") or ""))
        cmb_sys = _mk_cmb(["<Oletus>", "G,E", "G,E,C", "G,R,E,C", "G", "G,R", "G,R,E"], str(cfg.get("systems") or ""))
        cmb_pos = _mk_cmb(["<Oletus>", "static", "kinematic"], str(cfg.get("posmode") or ""))

        ed_mask = QLineEdit(str(cfg.get("elev_mask") or ""))
        ed_mask.setPlaceholderText("oletus")
        ed_mask.setAlignment(Qt.AlignmentFlag.AlignCenter)
        ed_mask.editingFinished.connect(self._save_ui_to_config)

        vmf_val = cfg.get("use_vmf3")
        vmf_txt = "Päällä" if vmf_val is True else ("Pois" if vmf_val is False else "")
        cmb_vmf = _mk_cmb(["<Oletus>", "Päällä", "Pois"], vmf_txt)

        atx_val = cfg.get("use_atx")
        atx_txt = "Päällä" if atx_val is True else ("Pois" if atx_val is False else "")
        cmb_atx = _mk_cmb(["<Oletus>", "Päällä", "Pois"], atx_txt)

        btn_del = QPushButton("✕")
        btn_del.setToolTip("Poista tämä tukiasema listalta")
        btn_del.clicked.connect(lambda _c=False, b=btn_del: self._remove_mb_station_by_btn(b))

        self.tbl_mb_stations.setCellWidget(r, 2, cmb_prod)
        self.tbl_mb_stations.setCellWidget(r, 3, cmb_atmo)
        self.tbl_mb_stations.setCellWidget(r, 4, cmb_freq)
        self.tbl_mb_stations.setCellWidget(r, 5, cmb_sys)
        self.tbl_mb_stations.setCellWidget(r, 6, cmb_pos)
        self.tbl_mb_stations.setCellWidget(r, 7, ed_mask)
        self.tbl_mb_stations.setCellWidget(r, 8, cmb_vmf)
        self.tbl_mb_stations.setCellWidget(r, 9, cmb_atx)
        self.tbl_mb_stations.setCellWidget(r, 10, btn_del)

        if save:
            self._save_ui_to_config()

    def _remove_mb_station_by_btn(self, btn: QPushButton) -> None:
        for r in range(self.tbl_mb_stations.rowCount()):
            if self.tbl_mb_stations.cellWidget(r, 10) is btn:
                self.tbl_mb_stations.removeRow(r)
                self._save_ui_to_config()
                break

    def _clear_mb_station_rows(self, save: bool = True) -> None:
        self.tbl_mb_stations.setRowCount(0)
        if save:
            self._save_ui_to_config()

    def _copy_mb_defaults_to_rows(self) -> None:
        self.tbl_mb_stations.blockSignals(True)
        vmf_txt = "Päällä" if self.chk_mb_vmf3.isChecked() else "Pois"
        atx_txt = "Päällä" if self.chk_mb_use_atx.isChecked() else "Pois"
        mask_txt = self.ed_mask.text().strip()
        for r in range(self.tbl_mb_stations.rowCount()):
            for col, target in [
                (2, self.cmb_mb_products.currentText()),
                (3, self.cmb_mb_atmo.currentText()),
                (4, self.cmb_mb_freq.currentText()),
                (5, self.cmb_mb_sys.currentText()),
                (6, self.cmb_mb_posmode.currentText()),
                (8, vmf_txt),
                (9, atx_txt),
            ]:
                cmb = self.tbl_mb_stations.cellWidget(r, col)
                if isinstance(cmb, QComboBox):
                    idx = cmb.findText(target)
                    if idx >= 0:
                        cmb.setCurrentIndex(idx)
            ed_m = self.tbl_mb_stations.cellWidget(r, 7)
            if isinstance(ed_m, QLineEdit):
                ed_m.setText(mask_txt)
        self.tbl_mb_stations.blockSignals(False)
        self._save_ui_to_config()

    def _reset_mb_rows_to_default(self) -> None:
        for r in range(self.tbl_mb_stations.rowCount()):
            for col in (2, 3, 4, 5, 6, 8, 9):
                cmb = self.tbl_mb_stations.cellWidget(r, col)
                if isinstance(cmb, QComboBox):
                    cmb.setCurrentIndex(0)
            ed_m = self.tbl_mb_stations.cellWidget(r, 7)
            if isinstance(ed_m, QLineEdit):
                ed_m.clear()
        self._save_ui_to_config()

    def _get_mb_station_configs(self) -> List[Dict[str, Any]]:
        out: List[Dict[str, Any]] = []
        for r in range(self.tbl_mb_stations.rowCount()):
            it = self.tbl_mb_stations.item(r, 1)
            if not it:
                continue
            p_str = str(it.data(Qt.ItemDataRole.UserRole) or "").strip()
            if not p_str:
                continue
            chk_wrap = self.tbl_mb_stations.cellWidget(r, 0)
            chk = chk_wrap.findChild(QCheckBox) if chk_wrap else None
            enabled = chk.isChecked() if chk else True

            def _cmb_val(col: int) -> str:
                w = self.tbl_mb_stations.cellWidget(r, col)
                if isinstance(w, QComboBox):
                    t = w.currentText().strip()
                    return "" if t == "<Oletus>" else t
                return ""

            def _tri(col: int) -> Optional[bool]:
                t = _cmb_val(col)
                if t == "Päällä":
                    return True
                if t == "Pois":
                    return False
                return None

            ed_m = self.tbl_mb_stations.cellWidget(r, 7)
            mask_val = ed_m.text().strip() if isinstance(ed_m, QLineEdit) else ""

            out.append(
                {
                    "path": p_str,
                    "enabled": enabled,
                    "products_mode": _cmb_val(2),
                    "atmo_mode": _cmb_val(3),
                    "frequency": _cmb_val(4),
                    "systems": _cmb_val(5),
                    "posmode": _cmb_val(6),
                    "elev_mask": mask_val,
                    "use_vmf3": _tri(8),
                    "use_atx": _tri(9),
                }
            )
        return out

    def _ingest_mb_zips(self, paths: List[str]) -> None:
        existing = {sc["path"] for sc in self._get_mb_station_configs()}
        added = False
        for p in paths:
            ps = p.strip()
            if ps and ps not in existing:
                self._add_mb_station_row({"path": ps, "enabled": True}, save=False)
                existing.add(ps)
                added = True
        if added:
            self._save_ui_to_config()

    def _on_stop_multibase(self) -> None:
        tok = self._mb_cancel
        if tok is None or tok.is_cancelled():
            return
        self.btn_mb_stop.setEnabled(False)
        tc = self.txt_mb_log.textCursor()
        tc.movePosition(tc.MoveOperation.End)
        tc.insertText("\n[Pysäytys] Pysäytetään verkkolaskenta ja poistetaan väliaikaiset tiedostot...\n")
        self.txt_mb_log.setTextCursor(tc)
        tok.cancel()

    def _on_solve_multibase(self) -> None:
        self._save_ui_to_config()
        station_configs = self._get_mb_station_configs()
        enabled_configs = [sc for sc in station_configs if sc.get("enabled", True)]
        if not self.ed_mb_rover.text().strip() or not enabled_configs:
            QMessageBox.warning(self, APP_TITLE, "Valitse Rover-tiedosto ja merkitse vähintään yksi tukiasema käyttöön.")
            return

        params = {
            "rover_path": self.ed_mb_rover.text().strip(),
            "base_zips": [sc["path"] for sc in enabled_configs],
            "station_configs": enabled_configs,
            "weight_mode": self.cmb_mb_weight.currentText(),
            "products_mode": self.cmb_mb_products.currentText(),
            "atmo_mode": self.cmb_mb_atmo.currentText(),
            "frequency": self.cmb_mb_freq.currentText(),
            "min_fix_pct": float(self.ed_mb_min_fix.text().strip() or 30.0),
            "rtcm_time": self.ed_mb_tr.text().strip(),
            "systems": self.cmb_mb_sys.currentText(),
            "posmode": self.cmb_mb_posmode.currentText(),
            "cores_mode": self.cmb_cores.currentText(),
            "elev_mask": self.ed_mask.text().strip(),
            "extra_delta_h": float(self.ed_extra_dh.text().strip() or 0.0),
            "apply_delta_h": self.chk_delta_h.isChecked(),
            "auto_frame": self.chk_auto_frame.isChecked(),
            "output_frame": self.cmb_mb_out_frame.currentText(),
            "use_vmf3": self.chk_mb_vmf3.isChecked(),
            "trop_model": self.cmb_mb_trop_model.currentText(),
            "use_otl": self.chk_mb_otl.isChecked(),
            "use_spole": self.chk_mb_spole.isChecked(),
            "use_iono2": self.chk_mb_iono2.isChecked(),
            "use_phw": self.chk_mb_phw.isChecked(),
            "use_l1l2_avg": self.chk_mb_l1l2_avg.isChecked(),
            "thin_30s": self.chk_mb_thin_30s.isChecked(),
            "use_atx": self.chk_mb_use_atx.isChecked(),
            "atx_path": self.ed_mb_atx_path.text().strip() if self.chk_mb_use_atx.isChecked() else "",
        }
        token = _CancelToken()
        self._mb_cancel = token
        self.btn_mb_solve.setEnabled(False)
        self.btn_mb_stop.setEnabled(True)
        self.mb_pbar.setVisible(True)
        self.txt_mb_log.setPlainText("Käynnistetään monen tukiaseman verkkopainotus...")

        def on_log(line: str) -> None:
            tc = self.txt_mb_log.textCursor()
            tc.movePosition(tc.MoveOperation.End)
            tc.insertText(line + "\n")
            self.txt_mb_log.setTextCursor(tc)
            sb = self.txt_mb_log.verticalScrollBar()
            if sb:
                sb.setValue(sb.maximum())

        def ok(res: Dict[str, Any]) -> None:
            self._mb_cancel = None
            self.btn_mb_solve.setEnabled(True)
            self.btn_mb_stop.setEnabled(False)
            self.mb_pbar.setVisible(False)
            self.last_mb_dir = res["job_dir"]
            s = res["solution"]
            sp = res["spread_mm"]

            self.kpi_mb_acc[1].setText(f"{res['accepted_count']} / {res['total_count']}")
            self.kpi_mb_fix[1].setText(f"{res['weighted_fix_pct']:.2f}%")
            self.kpi_mb_spread[1].setText(f"{sp['e']:.1f} / {sp['n']:.1f} / {sp['u']:.1f} mm")
            self.kpi_mb_h[1].setText(f"{s['height']:.4f} m")

            self.ed_mb_xyz.setText(f"{s['x']:.4f} {s['y']:.4f} {s['z']:.4f}")
            self.ed_mb_llh.setText(f"{s['lat']:.9f}, {s['lon']:.9f}, {s['height']:.4f}")

            rows = res["rows"]
            self.tbl_mb.setRowCount(len(rows))
            for r_idx, r in enumerate(rows):
                sig3d_mm = math.sqrt(r["sdn_m"] ** 2 + r["sde_m"] ** 2 + r["sdu_m"] ** 2) * 1000.0
                rov_diff_txt = (
                    f"{r['rov_de_mm']:+.1f} / {r['rov_dn_mm']:+.1f} / {r['rov_du_mm']:+.1f}"
                    if r.get("rov_de_mm") is not None
                    else "-"
                )
                vals = [
                    r["station"],
                    self._fmt_baseline(r["baseline_km"]),
                    r.get("atmo_used", "-"),
                    f"{r['fix_pct']:.2f}%",
                    f"{sig3d_mm:.1f}",
                    f"{r['weight_pct']:.1f}%" if r["accepted"] else "Hylätty",
                    f"{r['lat']:.9f}",
                    f"{r['lon']:.9f}",
                    f"{r['height']:.4f}",
                    f"{r['de_mm']:+.1f} / {r['dn_mm']:+.1f} / {r['du_mm']:+.1f}",
                    rov_diff_txt,
                ]
                for c_idx, txt in enumerate(vals):
                    item = QTableWidgetItem(txt)
                    item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
                    self.tbl_mb.setItem(r_idx, c_idx, item)

        def cancel(msg: str) -> None:
            removed = token.cleanup_job_dirs()
            if getattr(self, "last_mb_dir", None) in removed:
                self.last_mb_dir = None
            self._mb_cancel = None
            self.btn_mb_solve.setEnabled(True)
            self.btn_mb_stop.setEnabled(False)
            self.mb_pbar.setVisible(False)
            note = f"\n■ {msg}"
            if removed:
                note += "\nPoistettu työkansio: " + ", ".join(removed)
            on_log(note)

        def err(msg: str) -> None:
            if token.is_cancelled():
                cancel("Verkkolaskenta pysäytettiin käyttäjän toimesta.")
                return
            self._mb_cancel = None
            self.btn_mb_solve.setEnabled(True)
            self.btn_mb_stop.setEnabled(False)
            self.mb_pbar.setVisible(False)
            QMessageBox.critical(self, APP_TITLE, f"Verkkopainotus epäonnistui:\n{msg}")

        self._run_bg(
            lambda emit, gate: run_multibase_network_job(
                dict(params, _confirm_gate=gate, _cancel_token=token), emit
            ),
            ok,
            err,
            on_log=on_log,
            on_cancel=cancel,
            pass_confirm=True,
        )

    def _open_folder(self, target: str) -> None:
        pathlib.Path(target).mkdir(parents=True, exist_ok=True)
        if os.name == "nt":
            os.startfile(target)  # type: ignore[attr-defined]
        elif sys.platform == "darwin":
            subprocess.Popen(["open", target])
        else:
            subprocess.Popen(["xdg-open", target], env=_ORIG_LINUX_ENV)

    def closeEvent(self, event: Any) -> None:
        self._save_ui_to_config()
        self.recorder.stop()
        super().closeEvent(event)


def main() -> None:
    parser = argparse.ArgumentParser(description="GNSS PPK Studio (Desktop)")
    parser.parse_args()
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    if getattr(sys, "frozen", False) and sys.platform.startswith("linux"):
        QApplication.setAttribute(Qt.ApplicationAttribute.AA_DontUseNativeDialogs, True)
    app = QApplication(sys.argv)
    app.setStyleSheet(QSS)
    win = PpkStudioWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
