#!/usr/bin/env python3
"""Multi-day GPS & Galileo antenna PCO + NOAZI PCV calibration against a short-baseline base station."""
import argparse
import collections
import concurrent.futures
import datetime as dt
import json
import pathlib
import statistics
import subprocess
import sys
import tempfile
from typing import Any, Callable, Dict, List, Optional, Tuple

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))
import ppk_studio  # noqa: E402

DEFAULT_LOGS_DIR = pathlib.Path.home() / "gnss_logs" / "testi4"
DEFAULT_SWEPOS_DIR = ppk_studio.WORK_DIR / "swepos"
DEFAULT_ATX_OUT = ppk_studio.WORK_DIR / "custom_rover.atx"

ANT_TEMPLATE = """                                                            START OF ANTENNA    
{ant_type:<60s}TYPE / SERIAL NO    
LULEA-8D-CAL        PPK_STUDIO               3    25-DEC-26 METH / BY / # / DATE
     0.0                                                    DAZI                
     0.0  90.0   5.0                                        ZEN1 / ZEN2 / DZEN  
     3                                                      # OF FREQUENCIES    
   G01                                                      START OF FREQUENCY  
{g01_neu}                              NORTH / EAST / UP   
   NOAZI{g01_pcv}
   G01                                                      END OF FREQUENCY    
   G02                                                      START OF FREQUENCY  
{g02_neu}                              NORTH / EAST / UP   
   NOAZI{g02_pcv}
   G02                                                      END OF FREQUENCY    
   G05                                                      START OF FREQUENCY  
{g05_neu}                              NORTH / EAST / UP   
   NOAZI{g05_pcv}
   G05                                                      END OF FREQUENCY    
                                                            END OF ANTENNA      
"""


def get_convbin() -> str:
    return ppk_studio.find_rtklib_binary("convbin") or "/home/juha/Documents/RTKLIB/app/consapp/convbin/gcc/convbin"


def get_rnx2rtkp() -> str:
    return ppk_studio.find_rtklib_binary("rnx2rtkp") or "/home/juha/Documents/RTKLIB/app/consapp/rnx2rtkp/gcc/rnx2rtkp"


def get_igs20_atx() -> str:
    return ppk_studio.ensure_igs20_atx() or ppk_studio.find_antenna_atx(None) or ""


def make_atx(
    out_path: pathlib.Path,
    g01_neu: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    g02_neu: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    g05_neu: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    g01_pcv: Optional[List[float]] = None,
    g02_pcv: Optional[List[float]] = None,
    g05_pcv: Optional[List[float]] = None,
    rover_ant_type: str = "ADVNULLANTENNA  NONE",
    custom_src: Optional[str] = None,
) -> pathlib.Path:
    """Append calibrated rover antenna block (G01/G02/G05 PCO+NOAZI) onto igs20.atx base."""
    if g01_pcv is None:
        g01_pcv = [0.0] * 19
    if g02_pcv is None:
        g02_pcv = [0.0] * 19
    if g05_pcv is None:
        g05_pcv = [0.0] * 19
    src_atx = custom_src or get_igs20_atx()
    base_txt = pathlib.Path(src_atx).read_text(encoding="utf-8", errors="ignore")
    ant_key = " ".join(rover_ant_type.split())
    idx = base_txt.find(ant_key.split()[0])
    if idx != -1:
        # Remove any existing matching block so only our calibrated block remains
        lines_out: List[str] = []
        skip = False
        raw_lines = base_txt.splitlines(keepends=True)
        for i, ln in enumerate(raw_lines):
            if "START OF ANTENNA" in ln and i + 1 < len(raw_lines):
                nxt = " ".join(raw_lines[i + 1][:20].split())
                if nxt == ant_key:
                    skip = True
            if not skip:
                lines_out.append(ln)
            if skip and "END OF ANTENNA" in ln:
                skip = False
        base_txt = "".join(lines_out)

    fmt_pcv = lambda arr: "".join(f"{(0.0 if abs(v) < 0.005 else v):8.2f}" for v in arr)
    block = ANT_TEMPLATE.format(
        ant_type=f"{rover_ant_type:<60s}"[:60],
        g01_neu=f"{(0.0 if abs(g01_neu[0]) < 0.005 else g01_neu[0]):10.2f}{(0.0 if abs(g01_neu[1]) < 0.005 else g01_neu[1]):10.2f}{(0.0 if abs(g01_neu[2]) < 0.005 else g01_neu[2]):10.2f}",
        g02_neu=f"{(0.0 if abs(g02_neu[0]) < 0.005 else g02_neu[0]):10.2f}{(0.0 if abs(g02_neu[1]) < 0.005 else g02_neu[1]):10.2f}{(0.0 if abs(g02_neu[2]) < 0.005 else g02_neu[2]):10.2f}",
        g05_neu=f"{(0.0 if abs(g05_neu[0]) < 0.005 else g05_neu[0]):10.2f}{(0.0 if abs(g05_neu[1]) < 0.005 else g05_neu[1]):10.2f}{(0.0 if abs(g05_neu[2]) < 0.005 else g05_neu[2]):10.2f}",
        g01_pcv=fmt_pcv(g01_pcv),
        g02_pcv=fmt_pcv(g02_pcv),
        g05_pcv=fmt_pcv(g05_pcv),
    )
    out_path.write_text(base_txt + block, encoding="utf-8")
    return out_path


def write_conf(
    path: pathlib.Path,
    ref_xyz: Tuple[float, float, float],
    atx_path: pathlib.Path,
    freq: str,
    iono: str,
    base_ant: str = "JNSCR_C146-22-1 NONE",
    rover_ant: str = "ADVNULLANTENNA  NONE",
    elmask: int = 10,
    rnxopt1: str = "",
    rnxopt2: str = "-GL2W",
) -> None:
    sat_atx = get_igs20_atx()
    path.write_text(
        "\n".join([
            "pos1-posmode       =static",
            f"pos1-frequency     ={freq}",
            "pos1-soltype       =combined",
            f"pos1-elmask        ={elmask}",
            "pos1-dynamics      =off",
            "pos1-tidecorr      =solid",
            f"pos1-ionoopt       ={iono}",
            "pos1-tropopt       =saas",
            "pos1-sateph        =brdc",
            "pos1-posopt1       =on",
            "pos1-posopt2       =on",
            "pos2-armode        =continuous",
            "pos2-gloarmode     =off",
            "pos2-bdsarmode     =off",
            "pos2-arfilter      =on",
            "pos2-arthres       =3.0",
            "pos2-arlockcnt     =5",
            f"pos2-arelmask      ={elmask}",
            "pos2-arminfix      =10",
            f"pos2-elmaskhold    ={elmask}",
            "pos2-aroutcnt      =20",
            "pos2-maxage        =30",
            "out-solformat      =xyz",
            "out-outhead        =on",
            "out-outopt         =on",
            "out-timesys        =gpst",
            "out-timeform       =hms",
            "out-solstatic      =all",
            "stats-eratio1      =300",
            "stats-eratio2      =300",
            "stats-errphase     =0.005",
            "stats-errphaseel   =0.005",
            "ant1-postype       =llh",
            f"ant1-anttype       ={rover_ant}",
            "ant2-postype       =xyz",
            f"ant2-pos1          ={ref_xyz[0]:.4f}",
            f"ant2-pos2          ={ref_xyz[1]:.4f}",
            f"ant2-pos3          ={ref_xyz[2]:.4f}",
            f"ant2-anttype       ={base_ant}",
            f"misc-rnxopt1       ={rnxopt1}",
            f"misc-rnxopt2       ={rnxopt2}",
            f"file-satantfile    ={sat_atx}",
            f"file-rcvantfile    ={atx_path}",
        ]) + "\n",
        encoding="utf-8",
    )


def run_rnx(
    conf: pathlib.Path,
    out_pos: pathlib.Path,
    rov_obs: pathlib.Path,
    base_mo: pathlib.Path,
    nav_files: List[pathlib.Path],
    ref_xyz: Tuple[float, float, float],
    sys_str: str,
    ti: int = 10,
    stat: bool = False,
) -> Tuple[Optional[Dict[str, Any]], int, int]:
    cmd = [
        get_rnx2rtkp(), "-k", str(conf), "-ti", str(ti),
        "-r", f"{ref_xyz[0]:.4f}", f"{ref_xyz[1]:.4f}", f"{ref_xyz[2]:.4f}",
        "-sys", sys_str, "-e",
    ]
    if stat:
        cmd.extend(["-y", "2"])
    cmd.extend(["-o", str(out_pos), str(rov_obs), str(base_mo), *(str(p) for p in nav_files)])
    proc = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    if proc.returncode != 0 or not out_pos.is_file():
        raise RuntimeError(f"rnx2rtkp failed ({conf.name}): {proc.stderr[-500:]}")
    _, rows = ppk_studio._parse_xyz_pos_file(out_pos)
    rep = ppk_studio._pick_representative_row(rows, "static")
    q1 = sum(1 for r in rows if r["q"] == 1)
    return rep, q1, len(rows)


def accumulate_sat_stats(stat_path: pathlib.Path, agg: Dict[Tuple[str, int, int], List[float]]) -> None:
    """Accumulate fixed post-fit $SAT carrier-phase residual sum (mm) and count per (sys_char, frq, zen_bin_deg)."""
    epoch_is_fix = False
    for line in stat_path.open("r", encoding="utf-8", errors="ignore"):
        if line.startswith("$POS,"):
            pp = line.split(",")
            epoch_is_fix = len(pp) >= 4 and pp[3].strip() == "1"
            continue
        if not epoch_is_fix or not line.startswith("$SAT,"):
            continue
        p = line.split(",")
        if len(p) < 12:
            continue
        sat = p[3].strip()
        if not sat or sat[0] not in ("G", "E"):
            continue
        frq = int(p[4])
        el = float(p[6])
        resc_m = float(p[8])
        vsat = int(p[9])
        fix_flag = int(p[11])
        if vsat != 1 or fix_flag < 2 or abs(resc_m) > 0.05:
            continue
        zen = 90.0 - el
        b = int(round(zen / 5.0) * 5)
        if 0 <= b <= 80:
            key = (sat[0], frq, b)
            agg[key][0] += resc_m * 1000.0
            agg[key][1] += 1


def pcv_from_res_json(res_json_path: pathlib.Path, scale: float = -1.0) -> Tuple[List[float], List[float], List[float]]:
    """Compute smoothed NOAZI PCV curve (0..90 deg in 5 deg steps) from saved $SAT residual JSON."""
    data = json.loads(res_json_path.read_text(encoding="utf-8"))
    res = data["res"]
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
        curves[frq] = [round(scale * v, 2) for v in sm]
    return curves[1], curves[2], curves[3]


def run_all_days(
    atx_path_fn: Callable[[pathlib.Path], pathlib.Path],
    logs_dir: pathlib.Path = DEFAULT_LOGS_DIR,
    swepos_dir: pathlib.Path = DEFAULT_SWEPOS_DIR,
    base_station: str = "0LUL00SWE",
    collect_residuals: bool = False,
    rover_ant: str = "ADVNULLANTENNA  NONE",
) -> Tuple[List[Dict[str, Any]], Dict[Tuple[str, int, int], List[float]]]:
    rtcm_files = sorted(logs_dir.glob("*.rtcm3"))
    gammas = {
        "G12": 120.0 ** 2 / (154.0 ** 2 - 120.0 ** 2),
        "E12": 1207.14 ** 2 / (1575.42 ** 2 - 1207.14 ** 2),
        "GE12": 120.0 ** 2 / (154.0 ** 2 - 120.0 ** 2),
        "G15": 115.0 ** 2 / (154.0 ** 2 - 115.0 ** 2),
        "E15": 115.0 ** 2 / (154.0 ** 2 - 115.0 ** 2),
        "GE15": 115.0 ** 2 / (154.0 ** 2 - 115.0 ** 2),
    }
    daily: List[Dict[str, Any]] = []
    res_agg: Dict[Tuple[str, int, int], List[float]] = collections.defaultdict(lambda: [0.0, 0])
    convbin = get_convbin()

    with tempfile.TemporaryDirectory(prefix="cal_ant_") as td:
        work = pathlib.Path(td)
        atx_path = atx_path_fn(work)
        for rtcm in rtcm_files:
            # Parse YYYYMMDD date from filename
            parts = [p for p in rtcm.stem.split("_") if len(p) == 8 and p.isdigit()]
            if not parts:
                print(f"SKIP {rtcm.name}: cannot parse YYYYMMDD from filename")
                continue
            dt_obj = dt.datetime.strptime(parts[0], "%Y%m%d")
            doy = dt_obj.timetuple().tm_yday
            ddir = swepos_dir / f"{dt_obj.year}_{doy:03d}_{base_station}"
            mos = sorted(ddir.glob("*_MO.rnx"))
            if not mos:
                print(f"SKIP {rtcm.name}: missing {base_station} DOY {doy} in {swepos_dir}")
                continue
            base_mo = mos[0]
            navs = sorted(ddir.glob("*_GN.rnx")) + sorted(ddir.glob("*_EN.rnx"))
            bh = ppk_studio.parse_rinex_header(base_mo)
            ref_xyz = ppk_studio.apply_enu_offset_to_ecef(
                *bh["approx_xyz"], bh["delta_hen"][1], bh["delta_hen"][2], bh["delta_hen"][0]
            )
            raw_ant = " ".join(str(bh.get("antenna") or "").split())
            if raw_ant:
                chk = ppk_studio.check_antenna_in_atx(raw_ant, str(atx_path))
                matched = (chk.get("matched") or "").split()
                if len(matched) >= 2:
                    base_ant = f"{matched[0][:15]:<16s}{matched[1][:4]:<4s}"
                elif matched:
                    base_ant = f"{matched[0][:15]:<16s}NONE"
                else:
                    base_ant = f"{raw_ant.split()[0][:15]:<16s}NONE"
            else:
                base_ant = "JNSCR_C146-22-1 NONE"
            base_rnxopt = ppk_studio._detect_gps_l2_rnxopt(base_mo)

            day_dir = work / parts[0]
            day_dir.mkdir()
            rov_obs = day_dir / "rov.obs"
            subprocess.run(
                [convbin, "-r", "rtcm3", "-tr", dt_obj.strftime("%Y/%m/%d"), "12:00:00",
                 "-ro", "-TADJ=1.0", "-o", str(rov_obs), str(rtcm)],
                check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            rov_rnxopt = ppk_studio._detect_gps_l2_rnxopt(rov_obs)

            jobs: List[Tuple[str, str, str, str, int, bool]] = [
                ("G_L1", "G", "l1", "brdc", 10, False),
                ("G_IF12", "G", "l1+l2", "dual-freq", 10, False),
                ("G_IF15", "G", "l1+l2+l5", "dual-freq", 10, False),
                ("E_L1", "E", "l1", "brdc", 10, False),
                ("E_IF12", "E", "l1+l2", "dual-freq", 10, False),
                ("E_IF15", "E", "l1+l2+l5", "dual-freq", 10, False),
                ("GE_L1", "G,E", "l1", "brdc", 10, False),
                ("GE_IF12", "G,E", "l1+l2", "dual-freq", 10, False),
                ("GE_IF15", "G,E", "l1+l2+l5", "dual-freq", 10, False),
            ]
            if collect_residuals:
                jobs.extend([
                    ("G_RES", "G", "l1+l2+l5", "brdc", 30, True),
                    ("E_RES", "E", "l1+l2+l5", "brdc", 30, True),
                ])

            for name, _s, freq, iono, _ti, _st in jobs:
                write_conf(
                    day_dir / f"{name}.conf", ref_xyz, atx_path, freq, iono,
                    base_ant=base_ant, rover_ant=rover_ant, elmask=10, rnxopt1=rov_rnxopt, rnxopt2=base_rnxopt,
                )

            res_map: Dict[str, Tuple[Optional[Dict[str, Any]], int, int]] = {}
            with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
                futs = {
                    pool.submit(
                        run_rnx, day_dir / f"{name}.conf", day_dir / f"{name}.pos",
                        rov_obs, base_mo, navs, ref_xyz, sstr, ti, st
                    ): name
                    for name, sstr, freq, iono, ti, st in jobs
                }
                for fut in concurrent.futures.as_completed(futs):
                    res_map[futs[fut]] = fut.result()

            if collect_residuals:
                for rname in ("G_RES", "E_RES"):
                    sp = day_dir / f"{rname}.pos.stat"
                    if sp.is_file():
                        accumulate_sat_stats(sp, res_agg)

            row: Dict[str, Any] = {"date": dt_obj.strftime("%Y-%m-%d"), "doy": doy}
            for tag, k1, k2, gamma in [
                ("G12", "G_L1", "G_IF12", gammas["G12"]),
                ("G15", "G_L1", "G_IF15", gammas["G15"]),
                ("E12", "E_L1", "E_IF12", gammas["E12"]),
                ("E15", "E_L1", "E_IF15", gammas["E15"]),
                ("GE12", "GE_L1", "GE_IF12", gammas["GE12"]),
                ("GE15", "GE_L1", "GE_IF15", gammas["GE15"]),
            ]:
                r1, q1, n1 = res_map[k1]
                r2, q2, n2 = res_map[k2]
                if r1 is None or r2 is None:
                    row[tag] = None
                    continue
                de, dn, du = ppk_studio.ecef_diff_to_enu(r1["x"], r1["y"], r1["z"], r2["x"], r2["y"], r2["z"])
                pn = -dn * 1000.0 / gamma
                pe = -de * 1000.0 / gamma
                pu = -du * 1000.0 / gamma
                llh1 = ppk_studio.ecef_to_llh(r1["x"], r1["y"], r1["z"])
                llh2 = ppk_studio.ecef_to_llh(r2["x"], r2["y"], r2["z"])
                row[tag] = {
                    "fix_l1": f"{100*q1/max(n1,1):.1f}%",
                    "fix_if": f"{100*q2/max(n2,1):.1f}%",
                    "h_l1": llh1[2],
                    "h_if": llh2[2],
                    "if_minus_l1_neu_mm": [round(dn * 1000, 2), round(de * 1000, 2), round(du * 1000, 2)],
                    "pco2_minus_1_neu_mm": [round(pn, 2), round(pe, 2), round(pu, 2)],
                }
            daily.append(row)
            _fmt = lambda r: f"{r['pco2_minus_1_neu_mm']}({r['fix_l1']}/{r['fix_if']})" if r else "NONE"
            print(
                f"{row['date']} DOY{doy}: G12={_fmt(row['G12'])} | E12={_fmt(row['E12'])} | "
                f"GE12={_fmt(row['GE12'])} | G15={_fmt(row['G15'])} | E15={_fmt(row['E15'])}"
            )
            for f in day_dir.iterdir():
                f.unlink()
            day_dir.rmdir()

    return daily, res_agg


def summarize(daily: List[Dict[str, Any]], res_agg: Optional[Dict[Tuple[str, int, int], List[float]]] = None) -> Dict[str, Tuple[float, float, float]]:
    print("\n=== MULTI-DAY SUMMARY (ANTEX N / E / U mm) ===")
    stats: Dict[str, Tuple[float, float, float]] = {}
    for tag in ("G12", "E12", "GE12", "G15", "E15", "GE15"):
        valid = [d[tag] for d in daily if d.get(tag) is not None]
        if len(valid) < 2:
            print(f"{tag:4s}: insufficient days ({len(valid)})")
            continue
        ns = [x["pco2_minus_1_neu_mm"][0] for x in valid]
        es = [x["pco2_minus_1_neu_mm"][1] for x in valid]
        us = [x["pco2_minus_1_neu_mm"][2] for x in valid]
        hl1 = [x["h_l1"] for x in valid]
        hif = [x["h_if"] for x in valid]
        dh = [(x["h_if"] - x["h_l1"]) * 1000.0 for x in valid]
        stats[tag] = (statistics.mean(ns), statistics.mean(es), statistics.mean(us))
        print(
            f"{tag:4s} ({len(valid)}d): PCO2-PCO1 N={statistics.mean(ns):+.2f}±{statistics.stdev(ns):.2f}  "
            f"E={statistics.mean(es):+.2f}±{statistics.stdev(es):.2f}  "
            f"U={statistics.mean(us):+.2f}±{statistics.stdev(us):.2f} mm | "
            f"H_L1={statistics.mean(hl1):.4f}±{statistics.stdev(hl1)*1000:.2f}mm  "
            f"H_IF={statistics.mean(hif):.4f}±{statistics.stdev(hif)*1000:.2f}mm  "
            f"dH={statistics.mean(dh):+.2f}±{statistics.stdev(dh):.2f}mm"
        )
    if res_agg:
        print("\n=== ELEVATION PHASE RESIDUALS resc (mm) BY ZENITH ANGLE ===")
        for sys_ch, frq, lbl in [
            ("G", 1, "GPS L1"), ("G", 2, "GPS L2"), ("G", 3, "GPS L5"),
            ("E", 1, "GAL E1"), ("E", 2, "GAL E5b"), ("E", 3, "GAL E5a"),
        ]:
            vals = []
            for zen in range(0, 85, 5):
                s, cnt = res_agg[(sys_ch, frq, zen)]
                vals.append(f"{zen:2d}:{s/cnt:+.2f}" if cnt > 0 else f"{zen:2d}:--")
            print(f"{lbl:8s}: " + " ".join(vals))
    return stats


def main() -> None:
    ap = argparse.ArgumentParser(description="Multi-day GNSS receiver antenna PCO + NOAZI PCV calibration")
    ap.add_argument("--logs-dir", type=pathlib.Path, default=DEFAULT_LOGS_DIR, help="Directory with YYYYMMDD .rtcm3 logs")
    ap.add_argument("--swepos-dir", type=pathlib.Path, default=DEFAULT_SWEPOS_DIR, help="Directory with SWEPOS YYYY_DOY_STATION folders")
    ap.add_argument("--base-station", default="0LUL00SWE", help="Short-baseline SWEPOS station name")
    ap.add_argument("--g02", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("N", "E", "U"), help="G02 (L2/E5b) PCO mm")
    ap.add_argument("--g05", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("N", "E", "U"), help="G05 (L5/E5a) PCO mm")
    ap.add_argument("--pcv-json", type=pathlib.Path, help="Pass 2 JSON file containing $SAT residuals for NOAZI PCV")
    ap.add_argument("--pcv-scale", type=float, default=-1.0, help="Sign/scale multiplier applied to smoothed $SAT residuals")
    ap.add_argument("--refine-json", type=pathlib.Path, help="Optional Pass 3 JSON to apply damped Newton update (-0.6x)")
    ap.add_argument("--rover-ant", default="ADVNULLANTENNA  NONE", help="Rover antenna string in ANTEX")
    ap.add_argument("--res", action="store_true", help="Collect $SAT carrier-phase residuals for NOAZI PCV")
    ap.add_argument("--out-json", type=pathlib.Path, help="Save daily results & residual bins to JSON")
    ap.add_argument("--write-atx", type=pathlib.Path, help="Only write calibrated .atx file with provided PCO/PCV")
    args = ap.parse_args()

    g01_pcv = g02_pcv = g05_pcv = None
    if args.pcv_json:
        g01_pcv, g02_pcv, g05_pcv = pcv_from_res_json(args.pcv_json, scale=args.pcv_scale)
        if args.refine_json:
            d1, d2, _ = pcv_from_res_json(args.refine_json, scale=-0.6)
            g01_pcv = [round(a + b, 2) for a, b in zip(g01_pcv, d1)]
            g02_pcv = [round(a + b, 2) for a, b in zip(g02_pcv, d2)]
        g05_pcv = [0.0] * 19  # Note: keep G05 NOAZI zero unless calibrated against a G05-equipped station

    if args.write_atx:
        make_atx(
            args.write_atx,
            g02_neu=tuple(args.g02),
            g05_neu=tuple(args.g05),
            g01_pcv=g01_pcv,
            g02_pcv=g02_pcv,
            g05_pcv=g05_pcv,
            rover_ant_type=args.rover_ant,
        )
        print(f"Wrote calibrated ATX to {args.write_atx}")
        return

    print(
        f"Running calibration: base={args.base_station} logs={args.logs_dir} "
        f"g02={args.g02} g05={args.g05} pcv={bool(args.pcv_json)} res={args.res}..."
    )
    daily, res_agg = run_all_days(
        lambda w: make_atx(
            w / "cal.atx", g02_neu=tuple(args.g02), g05_neu=tuple(args.g05),
            g01_pcv=g01_pcv, g02_pcv=g02_pcv, g05_pcv=g05_pcv, rover_ant_type=args.rover_ant,
        ),
        logs_dir=args.logs_dir,
        swepos_dir=args.swepos_dir,
        base_station=args.base_station,
        collect_residuals=args.res,
        rover_ant=args.rover_ant,
    )
    stats = summarize(daily, res_agg if args.res else None)
    if args.out_json:
        args.out_json.write_text(
            json.dumps({"daily": daily, "stats": stats, "res": {f"{k[0]}_{k[1]}_{k[2]}": v for k, v in res_agg.items()}}, indent=2),
            encoding="utf-8",
        )


if __name__ == "__main__":
    main()
