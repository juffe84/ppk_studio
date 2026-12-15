#!/usr/bin/env python3
"""
GNSS PPK Studio — Cross-platform (Windows / Linux / macOS) desktop application
for GNSS static post-processing (RTKLIB), SWEPOS Open FTP downloads, Finnish MML
RINEX data, and built-in NTRIP stream recording (str2str).

Zero third-party Python dependencies (Python 3.8+ standard library + tkinter).
"""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import ftplib
import gzip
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
import zipfile
from typing import Any, Callable, Dict, List, Optional, Tuple

import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk


APP_TITLE = "GNSS PPK Studio"
WORK_DIR = pathlib.Path.home() / "gnss_ppk_studio"


# ---------------------------------------------------------------------------
# Geodesy helpers (WGS84 / GRS80)
# ---------------------------------------------------------------------------
_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)


def ecef_to_llh(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """Convert ECEF (m) to geodetic lat (deg), lon (deg), ellipsoidal height (m)."""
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
    """Shift an ECEF coordinate by local (East, North, Up) offset in meters."""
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
    """Return (East, North, Up) vector in meters from ref to target."""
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


# ---------------------------------------------------------------------------
# RTKLIB binary discovery
# ---------------------------------------------------------------------------
def find_rtklib_binary(name: str, custom_dir: Optional[str] = None) -> Optional[str]:
    """Locate rnx2rtkp / convbin / str2str across Windows, Linux, and macOS."""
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


# ---------------------------------------------------------------------------
# Pure-Python Hatanaka CRINEX (CRX -> RNX) decompressor
# ---------------------------------------------------------------------------
class _DiffArc:
    """Polynomial differential integrator used by Hatanaka CRINEX."""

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
    """Decompress CRINEX 3.0 (or 1.0/2.0) text to standard RINEX observation text."""
    lines = crx_text.splitlines()
    if not lines:
        return ""

    first = lines[0]
    if "COMPACT RINEX FORMAT" not in first:
        return crx_text

    crx_ver = first[:20].strip()
    is_crx3 = crx_ver.startswith("3")

    out_lines: List[str] = []
    sys_obs_counts: Dict[str, int] = {}
    rinex_obs_count_v2 = 0
    idx = 0
    n_lines = len(lines)

    cur_sys: Optional[str] = None
    while idx < n_lines:
        line = lines[idx]
        idx += 1
        label = line[60:80].strip() if len(line) >= 60 else ""
        if label in ("CRINEX VERS   / TYPE", "CRINEX PROG / DATE"):
            continue
        out_lines.append(line)
        if label == "SYS / # / OBS TYPES":
            if line[0] != " ":
                cur_sys = line[0]
                sys_obs_counts[cur_sys] = int(line[3:6].strip())
        elif label == "# / TYPES OF OBSERV":
            if line[:6].strip():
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
            first_row = epoch_buf[:32] + "".join(sats[:12])
            out_lines.append(first_row)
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
    name = path.name.lower()
    if re.search(r"(\.nav$|\.rx[nglfp]$|_[gercjm]n\.rnx$|\.\d{2}[nglp]$)", name):
        return True
    return False


def is_ignored_file(path: pathlib.Path) -> bool:
    return path.suffix.lower() in (".lrx", ".txt", ".log", ".md", ".pdf", ".xml", ".json", ".tag")


def prepare_rinex_file(src_path: pathlib.Path, out_dir: pathlib.Path) -> List[pathlib.Path]:
    """Unpack .gz / .zip / .crx / .crx.gz into plain RINEX files inside out_dir."""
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
# RINEX header parser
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
    except Exception as exc:
        info["error"] = str(exc)
    return info


# ---------------------------------------------------------------------------
# NTRIP Sourcetable Browser & str2str Recorder
# ---------------------------------------------------------------------------
def fetch_ntrip_sourcetable(
    host: str, port: int = 2101, user: str = "", password: str = ""
) -> List[Dict[str, str]]:
    """Fetch and parse STR mountpoints from an NTRIP caster sourcetable."""
    if not host.strip():
        raise ValueError("Anna casterin osoite (host).")
    with socket.create_connection((host.strip(), int(port)), timeout=10.0) as sock:
        sock.settimeout(10.0)
        auth_hdr = ""
        if user or password:
            tok = base64.b64encode(f"{user}:{password}".encode("utf-8")).decode("ascii")
            auth_hdr = f"Authorization: Basic {tok}\r\n"
        req = (
            f"GET / HTTP/1.1\r\n"
            f"Host: {host.strip()}:{port}\r\n"
            f"Ntrip-Version: Ntrip/2.0\r\n"
            f"User-Agent: NTRIP PPKStudio/1.0\r\n"
            f"{auth_hdr}"
            f"Connection: close\r\n\r\n"
        )
        sock.sendall(req.encode("ascii"))
        chunks: List[bytes] = []
        while True:
            try:
                data = sock.recv(4096)
            except socket.timeout:
                break
            if not data:
                break
            chunks.append(data)
            if b"ENDSOURCETABLE" in data:
                break
    raw = b"".join(chunks).decode("latin-1", errors="replace")
    entries: List[Dict[str, str]] = []
    for line in raw.splitlines():
        if not line.startswith("STR;"):
            continue
        cols = line.split(";")
        if len(cols) < 12:
            continue
        entries.append(
            {
                "mount": cols[1].strip(),
                "identifier": cols[2].strip(),
                "format": cols[3].strip(),
                "nav_system": cols[6].strip(),
                "country": cols[8].strip(),
                "lat": cols[9].strip(),
                "lon": cols[10].strip(),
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
                now = dt.datetime.now(dt.timezone.utc)
                cand = pathlib.Path(now.strftime(st["current_file"]))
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

        # Fallback if str2str binary is not present (e.g. Windows CMake build)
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
def run_ppk_job(params: Dict[str, Any]) -> Dict[str, Any]:
    job_dir = WORK_DIR / "jobs" / dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    job_dir.mkdir(parents=True, exist_ok=True)
    rtklib_dir = params.get("rtklib_dir") or None

    rnx2rtkp = find_rtklib_binary("rnx2rtkp", rtklib_dir)
    if not rnx2rtkp:
        raise FileNotFoundError(
            "rnx2rtkp-työkalua ei löytynyt. Laita RTKLIB-binäärit bin/-kansioon tai PATHiin."
        )

    rover_raw = pathlib.Path(str(params["rover_path"]).strip()).expanduser()
    if not rover_raw.is_file():
        raise FileNotFoundError(f"Rover-tiedostoa ei löydy: {rover_raw}")

    if rover_raw.suffix.lower() in (".rtcm3", ".rtcm", ".bin"):
        convbin = find_rtklib_binary("convbin", rtklib_dir)
        if not convbin:
            raise FileNotFoundError("convbin-työkalua tarvitaan .rtcm3 -> RINEX -muunnokseen.")
        rover_obs = job_dir / (rover_raw.stem + ".obs")
        cmd = [convbin, "-r", "rtcm3", "-o", str(rover_obs)]
        tr_hint = str(params.get("rtcm_time") or "").strip()
        if tr_hint:
            cmd.extend(["-tr", *tr_hint.split()])
        cmd.append(str(rover_raw))
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
        if res.returncode != 0 or not rover_obs.is_file():
            raise RuntimeError(f"convbin epäonnistui:\n{res.stderr or res.stdout}")
    else:
        prepared = prepare_rinex_file(rover_raw, job_dir / "rover")
        obs_cands = [p for p in prepared if not re.search(r"(nav|n\.rnx|[gercj]n\.rnx)$", p.name, re.I)]
        rover_obs = obs_cands[0] if obs_cands else prepared[0]

    rover_hdr = parse_rinex_header(rover_obs)

    base_paths_raw = [pathlib.Path(p.strip()).expanduser() for p in params["base_paths"] if p.strip()]
    if not base_paths_raw:
        raise ValueError("Tukiaseman havaintotiedosto puuttuu.")
    base_prepared: List[pathlib.Path] = []
    for bp in base_paths_raw:
        if not bp.is_file():
            raise FileNotFoundError(f"Tukiasematiedostoa ei löydy: {bp}")
        base_prepared.extend(prepare_rinex_file(bp, job_dir / "base"))

    base_obs_list: List[pathlib.Path] = []
    extra_nav_list: List[pathlib.Path] = []
    for p in base_prepared:
        if is_ignored_file(p):
            continue
        if is_nav_file(p):
            extra_nav_list.append(p)
        else:
            base_obs_list.append(p)
    if not base_obs_list:
        raise ValueError("Tukiaseman havaintotiedostoa (.obs/.rnx/.rxo) ei löytynyt.")

    base_obs = base_obs_list[0]
    base_hdr = parse_rinex_header(base_obs)

    nav_list: List[pathlib.Path] = list(extra_nav_list)
    for np_str in params.get("nav_paths", []):
        if not np_str.strip():
            continue
        np_p = pathlib.Path(np_str.strip()).expanduser()
        if np_p.is_file():
            nav_list.extend(prepare_rinex_file(np_p, job_dir / "nav"))
    if not nav_list:
        raise ValueError("Navigointi-/efemeriditiedosto (.nav / _GN.rnx) puuttuu.")

    base_xyz = base_hdr.get("approx_xyz")
    if not base_xyz or not any(abs(v) > 1.0 for v in base_xyz):
        raise ValueError("Tukiaseman RINEX-otsikosta ei löytynyt APPROX POSITION XYZ -koordinaatteja.")

    use_delta_h = bool(params.get("apply_delta_h", True))
    dh, de, dn = base_hdr.get("delta_hen", [0.0, 0.0, 0.0])
    if use_delta_h and (abs(dh) > 1e-5 or abs(de) > 1e-5 or abs(dn) > 1e-5):
        ref_xyz = apply_enu_offset_to_ecef(base_xyz[0], base_xyz[1], base_xyz[2], de, dn, dh)
    else:
        ref_xyz = (base_xyz[0], base_xyz[1], base_xyz[2])

    systems = str(params.get("systems") or "G,E")
    elev_mask = str(params.get("elev_mask") or "15")
    pos_llh = job_dir / "solution_llh.pos"
    pos_xyz = job_dir / "solution_xyz.pos"

    common_args = [
        "-r",
        f"{ref_xyz[0]:.4f}",
        f"{ref_xyz[1]:.4f}",
        f"{ref_xyz[2]:.4f}",
        "-p",
        "3",
        "-m",
        elev_mask,
        "-f",
        "2",
        "-c",
        "-sys",
        systems,
    ]
    input_files = [str(rover_obs), str(base_obs)] + [str(n) for n in nav_list[:12]]

    res_llh = subprocess.run(
        [rnx2rtkp, *common_args, "-o", str(pos_llh), *input_files],
        capture_output=True,
        text=True,
        timeout=300,
    )
    if res_llh.returncode != 0 or not pos_llh.is_file():
        raise RuntimeError(f"rnx2rtkp (LLH) epäonnistui:\n{res_llh.stderr or res_llh.stdout}")

    res_xyz = subprocess.run(
        [rnx2rtkp, *common_args, "-e", "-o", str(pos_xyz), *input_files],
        capture_output=True,
        text=True,
        timeout=300,
    )
    if res_xyz.returncode != 0 or not pos_xyz.is_file():
        raise RuntimeError(f"rnx2rtkp (XYZ) epäonnistui:\n{res_xyz.stderr or res_xyz.stdout}")

    q_counts: Dict[int, int] = {}
    last_llh: Optional[List[str]] = None
    for line in pos_llh.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line or line.startswith("%"):
            continue
        cols = line.split()
        if len(cols) >= 14:
            q = int(cols[5])
            q_counts[q] = q_counts.get(q, 0) + 1
            last_llh = cols

    last_xyz: Optional[List[str]] = None
    for line in pos_xyz.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line or line.startswith("%"):
            continue
        cols = line.split()
        if len(cols) >= 14:
            last_xyz = cols

    if not last_llh or not last_xyz:
        r_span = f"{rover_hdr.get('first_obs') or '?'} – {rover_hdr.get('last_obs') or '?'}"
        b_span = f"{base_hdr.get('first_obs') or '?'} – {base_hdr.get('last_obs') or '?'}"
        raise RuntimeError(
            "PPK-laskenta ei tuottanut yhtään kelvollista epookkia.\n"
            f"Tarkista, että havaintoajat menevät päällekkäin:\n"
            f"• Rover ({rover_obs.name}): {r_span}\n"
            f"• Tukiasema ({base_obs.name}): {b_span}"
        )

    total_ep = sum(q_counts.values())
    fix_ep = q_counts.get(1, 0)
    sol_xyz = [float(last_xyz[2]), float(last_xyz[3]), float(last_xyz[4])]

    enu_diff_mm = None
    if rover_hdr.get("approx_xyz") and any(abs(v) > 1.0 for v in rover_hdr["approx_xyz"]):
        rx, ry, rz = rover_hdr["approx_xyz"]
        de_m, dn_m, du_m = ecef_diff_to_enu(rx, ry, rz, sol_xyz[0], sol_xyz[1], sol_xyz[2])
        enu_diff_mm = {
            "e_mm": round(de_m * 1000.0, 2),
            "n_mm": round(dn_m * 1000.0, 2),
            "u_mm": round(du_m * 1000.0, 2),
        }

    return {
        "job_dir": str(job_dir),
        "pos_llh_file": str(pos_llh),
        "pos_xyz_file": str(pos_xyz),
        "rover_header": rover_hdr,
        "base_header": base_hdr,
        "ref_xyz_used": [round(v, 4) for v in ref_xyz],
        "delta_h_applied": use_delta_h,
        "total_epochs": total_ep,
        "fix_epochs": fix_ep,
        "fix_pct": round(100.0 * fix_ep / max(total_ep, 1), 2),
        "q_counts": q_counts,
        "solution": {
            "lat": float(last_llh[2]),
            "lon": float(last_llh[3]),
            "height": float(last_llh[4]),
            "x": sol_xyz[0],
            "y": sol_xyz[1],
            "z": sol_xyz[2],
            "q": int(last_llh[5]),
            "ns": int(last_llh[6]),
            "sdn_m": float(last_llh[7]),
            "sde_m": float(last_llh[8]),
            "sdu_m": float(last_llh[9]),
            "ratio": float(last_llh[14]) if len(last_llh) > 14 else 0.0,
        },
        "enu_diff_vs_rover_header_mm": enu_diff_mm,
    }


# ---------------------------------------------------------------------------
# Desktop GUI (tkinter)
# ---------------------------------------------------------------------------
class PpkStudioApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title(APP_TITLE)
        self.root.geometry("920x700")
        self.root.minsize(780, 600)

        self.recorder = NtripRecorder()
        self.last_job_dir: Optional[str] = None

        self._apply_modern_theme()
        self._build_ui()
        self._poll_recorder()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _apply_modern_theme(self) -> None:
        bg = "#0f172a"
        card = "#1e293b"
        inp = "#0b1324"
        fg = "#e2e8f0"
        muted = "#94a3b8"
        accent = "#0284c7"
        accent_hover = "#0369a1"
        border = "#334155"

        self.root.configure(bg=bg)
        style = ttk.Style()
        if "clam" in style.theme_names():
            style.theme_use("clam")

        style.configure(".", background=bg, foreground=fg, fieldbackground=inp, bordercolor=border)
        style.configure("TFrame", background=bg)
        style.configure("TLabelframe", background=card, bordercolor=border, relief="solid", borderwidth=1)
        style.configure("TLabelframe.Label", background=card, foreground="#38bdf8", font=("TkDefaultFont", 10, "bold"))
        style.configure("TLabel", background=bg, foreground=fg)
        style.configure("Card.TLabel", background=card, foreground=fg)
        style.configure("Muted.TLabel", background=bg, foreground=muted)
        style.configure("TCheckbutton", background=card, foreground=fg)
        style.map("TCheckbutton", background=[("active", card)])

        style.configure("TEntry", fieldbackground=inp, foreground=fg, insertcolor=fg, padding=5)
        style.configure("TCombobox", fieldbackground=inp, foreground=fg, background=card, padding=4)
        style.map("TCombobox", fieldbackground=[("readonly", inp)], selectbackground=[("readonly", accent)])

        style.configure("TButton", background=accent, foreground="#ffffff", padding=(10, 6), font=("TkDefaultFont", 9, "bold"), borderwidth=0)
        style.map("TButton", background=[("active", accent_hover), ("disabled", "#334155")], foreground=[("disabled", muted)])

        style.configure("TNotebook", background=bg, borderwidth=0)
        style.configure("TNotebook.Tab", background="#1e293b", foreground=muted, padding=(14, 8), font=("TkDefaultFont", 10, "bold"), borderwidth=0)
        style.map("TNotebook.Tab", background=[("selected", accent)], foreground=[("selected", "#ffffff")])

    def _build_ui(self) -> None:
        top = ttk.Frame(self.root, padding=(12, 8))
        top.pack(fill="x")
        ttk.Label(top, text=APP_TITLE, font=("TkDefaultFont", 14, "bold")).pack(side="left")

        rnx_ok = bool(find_rtklib_binary("rnx2rtkp"))
        conv_ok = bool(find_rtklib_binary("convbin"))
        str_ok = bool(find_rtklib_binary("str2str"))
        status_txt = (
            f"rnx2rtkp: {'OK' if rnx_ok else 'PUUTTUU'}  |  "
            f"convbin: {'OK' if conv_ok else 'PUUTTUU'}  |  "
            f"str2str: {'OK' if str_ok else 'PUUTTUU'}"
        )
        ttk.Label(top, text=status_txt).pack(side="right")

        nb = ttk.Notebook(self.root)
        nb.pack(fill="both", expand=True, padx=10, pady=(0, 10))
        self.nb = nb

        self.tab_rec = ttk.Frame(nb, padding=12)
        self.tab_base = ttk.Frame(nb, padding=12)
        self.tab_ppk = ttk.Frame(nb, padding=12)

        nb.add(self.tab_rec, text="1. NTRIP-tallennin (str2str)")
        nb.add(self.tab_base, text="2. Tukiasema (SWEPOS / MML)")
        nb.add(self.tab_ppk, text="3. Jälkilaskenta (RTKLIB PPK)")

        self._build_rec_tab()
        self._build_base_tab()
        self._build_ppk_tab()

    # --- Tab 1: Base Station (SWEPOS FTP / MML Local) ---
    def _build_base_tab(self) -> None:
        lf_ftp = ttk.LabelFrame(self.tab_base, text="SWEPOS Open FTP (Ruotsi)", padding=10)
        lf_ftp.pack(fill="x", pady=(0, 10))

        self.ftp_host = tk.StringVar(value="swepos-open.lantmateriet.se")
        self.ftp_user = tk.StringVar()
        self.ftp_pass = tk.StringVar()
        self.ftp_year = tk.StringVar(value=str(dt.datetime.now(dt.timezone.utc).year))
        self.ftp_doy = tk.StringVar()
        self.ftp_station = tk.StringVar(value="0LUL00SWE")

        row1 = ttk.Frame(lf_ftp)
        row1.pack(fill="x", pady=3)
        self._labeled_entry(row1, "FTP-palvelin", self.ftp_host, 28).pack(side="left", padx=(0, 8))
        self._labeled_entry(row1, "Käyttäjä", self.ftp_user, 16).pack(side="left", padx=(0, 8))
        self._labeled_entry(row1, "Salasana", self.ftp_pass, 18, show="*").pack(side="left")

        row2 = ttk.Frame(lf_ftp)
        row2.pack(fill="x", pady=6)
        self._labeled_entry(row2, "Vuosi", self.ftp_year, 8).pack(side="left", padx=(0, 8))
        self._labeled_entry(row2, "Päivä (DOY)", self.ftp_doy, 8).pack(side="left", padx=(0, 4))
        ttk.Button(row2, text="Hae päivät", command=self._on_ftp_days).pack(side="left", padx=(0, 10), pady=(14, 0))
        self._labeled_entry(row2, "Asema", self.ftp_station, 14).pack(side="left", padx=(0, 4))
        ttk.Button(row2, text="Listaa asemat", command=self._on_ftp_stations).pack(side="left", padx=(0, 8), pady=(14, 0))
        ttk.Button(row2, text="Lataa & pura (.crx.gz → .rnx)", command=self._on_ftp_download).pack(side="left", padx=(0, 8), pady=(14, 0))
        ttk.Button(row2, text="Hae tallennuksen ajalta", command=self._on_ftp_auto_from_rover).pack(side="left", pady=(14, 0))

        self.ftp_status = tk.StringVar(value="Syötä SWEPOS-tunnukset tai käytä alla paikallista MML RINEX -dataa.")
        ttk.Label(lf_ftp, textvariable=self.ftp_status, wraplength=840).pack(anchor="w", pady=(4, 0))

        lf_files = ttk.LabelFrame(
            self.tab_base,
            text="Valitut tukiaseman tiedostot (SWEPOS tai Suomen MML / FINPOS)",
            padding=10,
        )
        lf_files.pack(fill="both", expand=True)

        btn_row = ttk.Frame(lf_files)
        btn_row.pack(fill="x", pady=(0, 6))
        ttk.Button(btn_row, text="Valitse havaintotiedosto(t) (.obs/.rnx/.crx.gz/.zip)...", command=self._pick_base_files).pack(side="left", padx=(0, 8))
        ttk.Button(btn_row, text="Valitse navigointitiedosto(t) (.nav/_GN.rnx)...", command=self._pick_nav_files).pack(side="left")

        ttk.Label(lf_files, text="Tukiaseman havaintotiedosto(t):").pack(anchor="w")
        self.base_paths_txt = tk.Text(lf_files, height=3, bg="#0b1324", fg="#e2e8f0", insertbackground="#e2e8f0", relief="flat", bd=4)
        self.base_paths_txt.pack(fill="x", pady=(2, 8))

        ttk.Label(lf_files, text="Navigointi- / efemeriditiedosto(t):").pack(anchor="w")
        self.nav_paths_txt = tk.Text(lf_files, height=4, bg="#0b1324", fg="#e2e8f0", insertbackground="#e2e8f0", relief="flat", bd=4)
        self.nav_paths_txt.pack(fill="x", pady=(2, 6))

        self.base_hdr_var = tk.StringVar(value="")
        ttk.Label(lf_files, textvariable=self.base_hdr_var, wraplength=840).pack(anchor="w")

    # --- Tab 2: PPK Solver ---
    def _build_ppk_tab(self) -> None:
        lf_in = ttk.LabelFrame(self.tab_ppk, text="Oma tukiasema (Rover) & asetukset", padding=10)
        lf_in.pack(fill="x", pady=(0, 10))

        self.rover_path_var = tk.StringVar()
        r1 = ttk.Frame(lf_in)
        r1.pack(fill="x", pady=3)
        self._labeled_entry(r1, "Rover-tiedosto (.obs, .rnx, .crx.gz tai .rtcm3)", self.rover_path_var, 68).pack(side="left", fill="x", expand=True, padx=(0, 8))
        ttk.Button(r1, text="Valitse tiedosto...", command=self._pick_rover_file).pack(side="left", pady=(14, 0))

        r2 = ttk.Frame(lf_in)
        r2.pack(fill="x", pady=6)
        self.sys_var = tk.StringVar(value="G,E")
        self.mask_var = tk.StringVar(value="15")
        self.tr_var = tk.StringVar()
        self.apply_dh_var = tk.BooleanVar(value=True)

        f_sys = ttk.Frame(r2)
        f_sys.pack(side="left", padx=(0, 12))
        ttk.Label(f_sys, text="Konstellaatiot").pack(anchor="w")
        ttk.Combobox(f_sys, textvariable=self.sys_var, values=["G,E", "G,E,C", "G,R,E,C"], width=12, state="readonly").pack()

        self._labeled_entry(r2, "Elevaatiomaski (°)", self.mask_var, 10).pack(side="left", padx=(0, 12))
        self._labeled_entry(r2, "RTCM3-aika (valinnainen: YYYY/MM/DD HH:MM:SS)", self.tr_var, 30).pack(side="left")

        ttk.Checkbutton(
            lf_in,
            text="Lisää tukiaseman RINEX ANTENNA: DELTA H (käytä SWEPOS / MML RINEX -asemilla)",
            variable=self.apply_dh_var,
        ).pack(anchor="w", pady=(6, 6))

        btn_row = ttk.Frame(lf_in)
        btn_row.pack(fill="x")
        self.btn_solve = ttk.Button(btn_row, text="Laske staattinen PPK (RTKLIB)", command=self._on_solve_ppk)
        self.btn_solve.pack(side="left", padx=(0, 10))
        ttk.Button(btn_row, text="Avaa tuloskansio", command=self._open_job_dir).pack(side="left")

        lf_out = ttk.LabelFrame(self.tab_ppk, text="Tulokset & kopioitavat tukiasemakoordinaatit", padding=10)
        lf_out.pack(fill="both", expand=True)

        self.copy_xyz_var = tk.StringVar()
        self.copy_llh_var = tk.StringVar()

        c1 = ttk.Frame(lf_out)
        c1.pack(fill="x", pady=2)
        ttk.Label(c1, text="ECEF XYZ (m):", width=16).pack(side="left")
        ttk.Entry(c1, textvariable=self.copy_xyz_var, font=("TkFixedFont", 10)).pack(side="left", fill="x", expand=True, padx=(0, 6))
        ttk.Button(c1, text="Kopioi XYZ", command=lambda: self._copy_text(self.copy_xyz_var.get())).pack(side="left")

        c2 = ttk.Frame(lf_out)
        c2.pack(fill="x", pady=(2, 8))
        ttk.Label(c2, text="LLH (Lat Lon H):", width=16).pack(side="left")
        ttk.Entry(c2, textvariable=self.copy_llh_var, font=("TkFixedFont", 10)).pack(side="left", fill="x", expand=True, padx=(0, 6))
        ttk.Button(c2, text="Kopioi LLH", command=lambda: self._copy_text(self.copy_llh_var.get())).pack(side="left")

        self.ppk_out = scrolledtext.ScrolledText(lf_out, height=13, font=("TkFixedFont", 10), bg="#0b1324", fg="#e2e8f0", insertbackground="#e2e8f0", relief="flat", bd=4)
        self.ppk_out.pack(fill="both", expand=True)

    # --- Tab 3: NTRIP Recorder ---
    def _build_rec_tab(self) -> None:
        lf_rec = ttk.LabelFrame(self.tab_rec, text="NTRIP-striimin tallennus (sisäänrakennettu str2str)", padding=10)
        lf_rec.pack(fill="x")

        self.rec_host = tk.StringVar()
        self.rec_port = tk.StringVar(value="2101")
        self.rec_mount = tk.StringVar()
        self.rec_user = tk.StringVar()
        self.rec_pass = tk.StringVar()
        self.rec_file = tk.StringVar(value="stream.rtcm3")
        self.rec_dir = tk.StringVar(value=str(WORK_DIR / "recordings"))
        self.rec_daily = tk.BooleanVar(value=False)
        self.rec_gga = tk.BooleanVar(value=False)
        self.rec_lat = tk.StringVar(value="0.0")
        self.rec_lon = tk.StringVar(value="0.0")
        self.rec_hgt = tk.StringVar(value="0.0")

        r1 = ttk.Frame(lf_rec)
        r1.pack(fill="x", pady=4)
        self._labeled_entry(r1, "Caster (host)", self.rec_host, 26).pack(side="left", padx=(0, 8))
        self._labeled_entry(r1, "Portti", self.rec_port, 8).pack(side="left", padx=(0, 8))
        self._labeled_entry(r1, "Mountpoint", self.rec_mount, 18).pack(side="left", padx=(0, 8))
        self._labeled_entry(r1, "Käyttäjä", self.rec_user, 14).pack(side="left", padx=(0, 8))
        self._labeled_entry(r1, "Salasana", self.rec_pass, 14, show="*").pack(side="left")

        r2 = ttk.Frame(lf_rec)
        r2.pack(fill="x", pady=4)
        self._labeled_entry(r2, "Tallennuskansio", self.rec_dir, 46).pack(side="left", fill="x", expand=True, padx=(0, 6))
        ttk.Button(r2, text="Valitse...", command=self._pick_rec_dir).pack(side="left", padx=(0, 8), pady=(14, 0))
        self._labeled_entry(r2, "Tiedostonimi", self.rec_file, 22).pack(side="left")

        r3 = ttk.Frame(lf_rec)
        r3.pack(fill="x", pady=6)
        ttk.Checkbutton(r3, text="Päiväkohtainen jako (UTC)", variable=self.rec_daily).pack(side="left", padx=(0, 14))
        ttk.Checkbutton(r3, text="Lähetä GGA (VRS):", variable=self.rec_gga).pack(side="left", padx=(0, 6))
        self._labeled_entry(r3, "Lat", self.rec_lat, 10).pack(side="left", padx=(0, 4))
        self._labeled_entry(r3, "Lon", self.rec_lon, 10).pack(side="left", padx=(0, 4))
        self._labeled_entry(r3, "H (m)", self.rec_hgt, 8).pack(side="left")

        r4 = ttk.Frame(lf_rec)
        r4.pack(fill="x", pady=8)
        ttk.Button(r4, text="Hae mountpointit", command=self._on_browse_mounts).pack(side="left", padx=(0, 8))
        ttk.Button(r4, text="Aloita tallennus", command=self._on_start_rec).pack(side="left", padx=(0, 8))
        ttk.Button(r4, text="Pysäytä ja siirrä laskentaan", command=self._on_stop_rec).pack(side="left")

        self.rec_status_var = tk.StringVar(value="Valmis")
        ttk.Label(lf_rec, textvariable=self.rec_status_var, font=("TkFixedFont", 10)).pack(anchor="w", pady=(6, 0))

        lf_mounts = ttk.LabelFrame(self.tab_rec, text="Casterin mountpointit (klikkaa valitaksesi)", padding=8)
        lf_mounts.pack(fill="both", expand=True, pady=(10, 0))
        self.mount_entries: List[Dict[str, str]] = []
        self.mount_list = tk.Listbox(lf_mounts, height=10, font=("TkFixedFont", 9), bg="#0b1324", fg="#e2e8f0", selectbackground="#0284c7", selectforeground="#ffffff", relief="flat", bd=4)
        self.mount_list.pack(fill="both", expand=True)
        self.mount_list.bind("<<ListboxSelect>>", self._on_select_mount)

    def _labeled_entry(
        self, parent: tk.Widget, label: str, var: tk.StringVar, width: int, show: str = ""
    ) -> ttk.Frame:
        f = ttk.Frame(parent)
        ttk.Label(f, text=label).pack(anchor="w")
        ttk.Entry(f, textvariable=var, width=width, show=show).pack(fill="x")
        return f

    # --- Actions ---
    def _run_bg(self, fn: Callable[[], Any], on_ok: Callable[[Any], None], on_err: Callable[[Exception], None]) -> None:
        def worker() -> None:
            try:
                res = fn()
                self.root.after(0, lambda: on_ok(res))
            except Exception as exc:
                self.root.after(0, lambda e=exc: on_err(e))

        threading.Thread(target=worker, daemon=True).start()

    def _on_ftp_days(self) -> None:
        self.ftp_status.set("Haetaan päiviä SWEPOS FTP:stä...")
        self._run_bg(
            lambda: swepos_list_days(
                self.ftp_host.get().strip(),
                self.ftp_user.get().strip(),
                self.ftp_pass.get(),
                int(self.ftp_year.get()),
            ),
            lambda days: (
                self.ftp_doy.set(days[0] if days else ""),
                self.ftp_status.set(f"Tuoreimmat päivät (DOY): {', '.join(days[:15])}"),
            ),
            lambda e: self.ftp_status.set(f"FTP-virhe: {e}"),
        )

    def _on_ftp_stations(self) -> None:
        doy = self.ftp_doy.get().strip()
        if not doy:
            messagebox.showwarning(APP_TITLE, "Anna päivä (DOY), esim. 348.")
            return
        self.ftp_status.set("Listataan asemia...")
        self._run_bg(
            lambda: swepos_list_stations(
                self.ftp_host.get().strip(),
                self.ftp_user.get().strip(),
                self.ftp_pass.get(),
                int(self.ftp_year.get()),
                doy,
            ),
            lambda st: self.ftp_status.set(f"Asemat ({len(st)}): {', '.join(st[:30])}..."),
            lambda e: self.ftp_status.set(f"FTP-virhe: {e}"),
        )

    def _on_ftp_download(self) -> None:
        doy = self.ftp_doy.get().strip()
        station = self.ftp_station.get().strip()
        year = int(self.ftp_year.get())
        if not doy or not station:
            messagebox.showwarning(APP_TITLE, "Anna päivä (DOY) ja asema.")
            return
        self.ftp_status.set(f"Ladataan & puretaan {station} ({year}/{doy})...")
        dest = WORK_DIR / "swepos" / f"{year}_{doy}_{station}"

        def ok(res: Dict[str, Any]) -> None:
            self.base_paths_txt.delete("1.0", "end")
            self.base_paths_txt.insert("1.0", "\n".join(res["obs_files"]))
            self.nav_paths_txt.delete("1.0", "end")
            self.nav_paths_txt.insert("1.0", "\n".join(res["nav_files"]))
            h = res.get("header") or {}
            self.base_hdr_var.set(
                f"Tukiasema: {h.get('marker_name', '-')} | Antenni: {h.get('antenna', '-')} | "
                f"DELTA H: {(h.get('delta_hen') or [0.0])[0]} m"
            )
            self.ftp_status.set("Lataus ja CRX -> RNX purku valmis!")

        self._run_bg(
            lambda: swepos_download_day(
                self.ftp_host.get().strip(),
                self.ftp_user.get().strip(),
                self.ftp_pass.get(),
                year,
                doy,
                station,
                dest,
            ),
            ok,
            lambda e: self.ftp_status.set(f"Latausvirhe: {e}"),
        )

    def _pick_base_files(self) -> None:
        paths = filedialog.askopenfilenames(
            title="Valitse tukiaseman RINEX- tai MML .zip -tiedosto(t)",
            filetypes=[("GNSS / MML tiedostot", "*.zip *.obs *.rnx *.rxo *.crx *.gz"), ("Kaikki tiedostot", "*.*")],
        )
        if not paths:
            return
        obs_list: List[str] = []
        nav_list: List[str] = []
        for raw_p in paths:
            p = pathlib.Path(raw_p)
            if p.suffix.lower() in (".zip", ".gz", ".crx"):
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
            self.base_paths_txt.delete("1.0", "end")
            self.base_paths_txt.insert("1.0", "\n".join(obs_list))
            h = parse_rinex_header(pathlib.Path(obs_list[0]))
            self.base_hdr_var.set(
                f"Tukiasema: {h.get('marker_name') or '-'} | Alku: {h.get('first_obs') or '-'} | "
                f"Antenni: {h.get('antenna') or '-'} | DELTA H: {(h.get('delta_hen') or [0.0])[0]} m"
            )
        if nav_list:
            self.nav_paths_txt.delete("1.0", "end")
            self.nav_paths_txt.insert("1.0", "\n".join(nav_list))

    def _pick_nav_files(self) -> None:
        paths = filedialog.askopenfilenames(title="Valitse navigointitiedosto(t)")
        if paths:
            self.nav_paths_txt.delete("1.0", "end")
            self.nav_paths_txt.insert("1.0", "\n".join(paths))

    def _pick_rover_file(self) -> None:
        path = filedialog.askopenfilename(title="Valitse oman aseman tiedosto (.obs/.rnx/.crx.gz/.rtcm3)")
        if path:
            self.rover_path_var.set(path)

    def _pick_rec_dir(self) -> None:
        d = filedialog.askdirectory(title="Valitse tallennuskansio")
        if d:
            self.rec_dir.set(d)

    def _on_solve_ppk(self) -> None:
        base_paths = self.base_paths_txt.get("1.0", "end").splitlines()
        nav_paths = self.nav_paths_txt.get("1.0", "end").splitlines()
        params = {
            "rover_path": self.rover_path_var.get(),
            "base_paths": base_paths,
            "nav_paths": nav_paths,
            "systems": self.sys_var.get(),
            "elev_mask": self.mask_var.get(),
            "rtcm_time": self.tr_var.get(),
            "apply_delta_h": self.apply_dh_var.get(),
        }
        self.btn_solve.configure(state="disabled")
        self.ppk_out.delete("1.0", "end")
        self.ppk_out.insert("end", "Lasketaan staattista PPK-ratkaisua RTKLIB:llä...\n")

        def ok(res: Dict[str, Any]) -> None:
            self.btn_solve.configure(state="normal")
            self.last_job_dir = res["job_dir"]
            s = res["solution"]
            enu = res["enu_diff_vs_rover_header_mm"]
            lines = [
                "=== STAATTINEN PPK-TULOS (RTKLIB) ===",
                f"Lat / Lon        : {s['lat']:.9f}°, {s['lon']:.9f}°",
                f"Korkeus (ellips.): {s['height']:.4f} m",
                f"ECEF XYZ         : {s['x']:.4f}, {s['y']:.4f}, {s['z']:.4f} m",
                f"FIX-aste         : {res['fix_pct']}% ({res['fix_epochs']}/{res['total_epochs']} epookkia)",
                f"Ratio / Satell.  : {s['ratio']:.1f} / {s['ns']}",
                f"Keskihajonta N/E/U: {s['sdn_m']*1000:.1f} / {s['sde_m']*1000:.1f} / {s['sdu_m']*1000:.1f} mm",
                f"Tukiasema ARP    : {res['ref_xyz_used']} ({'DELTA H lisätty' if res['delta_h_applied'] else 'ilman DELTA H'})",
            ]
            if enu:
                lines.append(
                    f"Ero rover-otsikkoon (E/N/U): {enu['e_mm']} / {enu['n_mm']} / {enu['u_mm']} mm"
                )
            lines.extend(
                [
                    f"LLH-tiedosto     : {res['pos_llh_file']}",
                    f"XYZ-tiedosto     : {res['pos_xyz_file']}",
                ]
            )
            self.ppk_out.delete("1.0", "end")
            self.ppk_out.insert("end", "\n".join(lines) + "\n")
            self.copy_xyz_var.set(f"{s['x']:.4f} {s['y']:.4f} {s['z']:.4f}")
            self.copy_llh_var.set(f"{s['lat']:.9f} {s['lon']:.9f} {s['height']:.4f}")

        def err(e: Exception) -> None:
            self.btn_solve.configure(state="normal")
            self.ppk_out.insert("end", f"\nVIRHE: {e}\n")
            messagebox.showerror(APP_TITLE, str(e))

        self._run_bg(lambda: run_ppk_job(params), ok, err)

    def _copy_text(self, text: str) -> None:
        if not text:
            return
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        self.root.update()

    def _on_browse_mounts(self) -> None:
        host = self.rec_host.get().strip()
        port = int(self.rec_port.get() or 2101)
        user = self.rec_user.get().strip()
        passwd = self.rec_pass.get()
        self.rec_status_var.set(f"Haetaan sourcetablea ({host}:{port})...")

        def ok(entries: List[Dict[str, str]]) -> None:
            self.mount_entries = entries
            self.mount_list.delete(0, "end")
            for e in entries:
                self.mount_list.insert(
                    "end",
                    f"{e['mount']:<18} | {e['format']:<12} | {e['nav_system']:<14} | {e['country']} | {e['identifier']}",
                )
            self.rec_status_var.set(f"Löytyi {len(entries)} mountpointia.")

        self._run_bg(
            lambda: fetch_ntrip_sourcetable(host, port, user, passwd),
            ok,
            lambda e: self.rec_status_var.set(f"Sourcetable-virhe: {e}"),
        )

    def _on_select_mount(self, _event: Any) -> None:
        sel = self.mount_list.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.mount_entries):
            mp = self.mount_entries[idx]["mount"]
            self.rec_mount.set(mp)
            if self.rec_file.get() in ("", "stream.rtcm3") or self.rec_file.get().endswith(".rtcm3"):
                self.rec_file.set(f"{mp.lower()}.rtcm3")

    def _on_stop_rec(self) -> None:
        recorded = self.recorder.stop()
        if recorded and pathlib.Path(recorded).is_file():
            self.rover_path_var.set(recorded)
            self.rec_status_var.set(f"Tallennettu & siirretty laskentaan: {recorded}")
            self.nb.select(self.tab_base)

    def _on_ftp_auto_from_rover(self) -> None:
        rover_str = self.rover_path_var.get().strip()
        target_dt = dt.datetime.now(dt.timezone.utc)
        if rover_str and pathlib.Path(rover_str).is_file():
            rp = pathlib.Path(rover_str)
            if rp.suffix.lower() not in (".rtcm3", ".rtcm", ".bin"):
                hdr = parse_rinex_header(rp)
                if hdr.get("first_obs"):
                    try:
                        target_dt = dt.datetime.strptime(hdr["first_obs"], "%Y-%m-%d %H:%M:%S")
                    except Exception:
                        pass
            else:
                target_dt = dt.datetime.fromtimestamp(rp.stat().st_mtime, tz=dt.timezone.utc)
        self.ftp_year.set(str(target_dt.year))
        self.ftp_doy.set(f"{target_dt.timetuple().tm_yday:03d}")
        self._on_ftp_download()

    def _open_job_dir(self) -> None:
        target = self.last_job_dir or str(WORK_DIR / "jobs")
        pathlib.Path(target).mkdir(parents=True, exist_ok=True)
        if os.name == "nt":
            os.startfile(target)  # type: ignore[attr-defined]
        elif sys.platform == "darwin":
            subprocess.Popen(["open", target])
        else:
            subprocess.Popen(["xdg-open", target])

    def _on_start_rec(self) -> None:
        try:
            self.recorder.start(
                {
                    "host": self.rec_host.get(),
                    "port": int(self.rec_port.get() or 2101),
                    "mount": self.rec_mount.get(),
                    "user": self.rec_user.get(),
                    "password": self.rec_pass.get(),
                    "out_dir": self.rec_dir.get(),
                    "filename": self.rec_file.get(),
                    "daily_rotate": self.rec_daily.get(),
                    "send_gga": self.rec_gga.get(),
                    "lat": float(self.rec_lat.get() or 0.0),
                    "lon": float(self.rec_lon.get() or 0.0),
                    "hgt": float(self.rec_hgt.get() or 0.0),
                }
            )
        except Exception as exc:
            messagebox.showerror(APP_TITLE, str(exc))

    def _poll_recorder(self) -> None:
        st = self.recorder.get_status()
        mb = st["bytes"] / 1048576.0
        self.rec_status_var.set(
            f"{st['status']} | {mb:.2f} MB | {st['elapsed_s']} s | {st['current_file'] or '-'}"
        )
        self.root.after(1000, self._poll_recorder)

    def _on_close(self) -> None:
        self.recorder.stop()
        self.root.destroy()


def main() -> None:
    parser = argparse.ArgumentParser(description="GNSS PPK Studio (Desktop)")
    parser.parse_args()
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    root = tk.Tk()
    PpkStudioApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
