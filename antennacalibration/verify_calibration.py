#!/usr/bin/env python3
"""Verify calibrated custom_rover.atx on short (0LUL00SWE/0BEN00SWE) & long (EMAK.0/BOTE.1) baselines."""
import argparse
import concurrent.futures
import datetime as dt
import pathlib
import subprocess
import sys
import tempfile
from typing import Any, Dict, List, Optional, Tuple

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR.parent))
sys.path.insert(0, str(SCRIPT_DIR))
import ppk_studio  # noqa: E402
import calibrate_antenna as cal  # noqa: E402


def write_long_conf(
    path: pathlib.Path,
    ref_xyz: Tuple[float, float, float],
    base_ant: str,
    atx_path: pathlib.Path,
    freq: str,
    vmf_path: Optional[pathlib.Path],
    elmask: int = 15,
    sateph: str = "precise",
) -> None:
    lines = [
        "pos1-posmode       =static",
        f"pos1-frequency     ={freq}",
        "pos1-soltype       =combined",
        f"pos1-elmask        ={elmask}",
        "pos1-dynamics      =off",
        "pos1-tidecorr      =solid",
        "pos1-ionoopt       =dual-freq",
        "pos1-tropopt       =saas",
        f"pos1-sateph        ={sateph}",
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
        "ant1-anttype       =ADVNULLANTENNA  NONE",
        "ant2-postype       =xyz",
        f"ant2-pos1          ={ref_xyz[0]:.4f}",
        f"ant2-pos2          ={ref_xyz[1]:.4f}",
        f"ant2-pos3          ={ref_xyz[2]:.4f}",
        f"ant2-anttype       ={base_ant}",
        "misc-rnxopt1       =-GL2W",
        "misc-rnxopt2       =-GL2W",
        f"file-satantfile    ={cal.get_igs20_atx()}",
        f"file-rcvantfile    ={atx_path}",
    ]
    if vmf_path and vmf_path.is_file():
        lines.append(f"file-vmffile       ={vmf_path}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_long_job(
    conf: pathlib.Path,
    out_pos: pathlib.Path,
    rov_obs: pathlib.Path,
    base_mo: pathlib.Path,
    navs: List[pathlib.Path],
    sp3: Optional[pathlib.Path],
    ref_xyz: Tuple[float, float, float],
    sys_str: str = "G,E",
) -> Tuple[Optional[Dict[str, Any]], int, int]:
    cmd = [
        cal.get_rnx2rtkp(), "-k", str(conf),
        "-r", f"{ref_xyz[0]:.4f}", f"{ref_xyz[1]:.4f}", f"{ref_xyz[2]:.4f}",
        "-sys", sys_str, "-e", "-o", str(out_pos), str(rov_obs), str(base_mo),
        *(str(p) for p in navs),
    ]
    if sp3 and sp3.is_file():
        cmd.append(str(sp3))
    proc = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    if proc.returncode != 0 or not out_pos.is_file():
        raise RuntimeError(proc.stderr[-400:])
    _, rows = ppk_studio._parse_xyz_pos_file(out_pos)
    rep = ppk_studio._pick_representative_row(rows, "static")
    q1 = sum(1 for r in rows if r["q"] == 1)
    return rep, q1, len(rows)


def main() -> None:
    ap = argparse.ArgumentParser(description="Verify calibrated custom_rover.atx across short & long baselines")
    ap.add_argument("--atx", type=pathlib.Path, default=cal.DEFAULT_ATX_OUT, help="Path to calibrated .atx")
    ap.add_argument("--rtcm", type=pathlib.Path, default=cal.DEFAULT_LOGS_DIR / "LULEA_20261219.rtcm3", help="Test .rtcm3 file")
    ap.add_argument("--date", default="2026-12-19", help="Date YYYY-MM-DD of --rtcm")
    ap.add_argument("--sp3", type=pathlib.Path, default=ppk_studio.WORK_DIR / "products/2026353_rapid/COD0OPSRAP_20263530000_01D_05M_ORB.SP3")
    ap.add_argument("--swepos-dir", type=pathlib.Path, default=cal.DEFAULT_SWEPOS_DIR)
    args = ap.parse_args()

    dt_obj = dt.datetime.strptime(args.date, "%Y-%m-%d")
    doy = dt_obj.timetuple().tm_yday
    epoch = dt_obj.year + (doy - 0.5) / 365.25
    t0 = dt.datetime(dt_obj.year, dt_obj.month, dt_obj.day, 0, 0, 0)
    t1 = t0 + dt.timedelta(days=1)

    with tempfile.TemporaryDirectory(prefix="ver_cal_") as td:
        w = pathlib.Path(td)
        rov_obs = w / "rov.obs"
        subprocess.run(
            [cal.get_convbin(), "-r", "rtcm3", "-tr", dt_obj.strftime("%Y/%m/%d"), "12:00:00",
             "-ro", "-TADJ=1.0", "-o", str(rov_obs), str(args.rtcm)],
            check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        rh = ppk_studio.parse_rinex_header(rov_obs)
        rov_ref = tuple(rh.get("approx_xyz") or (0.0, 0.0, 0.0))
        if sum(v * v for v in rov_ref) < 1e12:
            rov_ref = (2449171.55, 1003048.73, 5783689.10)

        specs = [
            (f"{dt_obj.year}_{doy:03d}_0LUL00SWE", "LULE.0 (2.6km)", [("G_12", "l1+l2", "G"), ("E_12", "l1+l2", "E"), ("GE_12", "l1+l2", "G,E")]),
            (f"{dt_obj.year}_{doy:03d}_0BEN00SWE", "BENA.0 (8.5km)", [("GE_12", "l1+l2", "G,E"), ("G_15", "l1+l2+l5", "G"), ("E_15", "l1+l2+l5", "E"), ("GE_15", "l1+l2+l5", "G,E")]),
            (f"{dt_obj.year}_{doy:03d}_0EMA00SWE", "EMAK.0 (102km)", [("GE_12", "l1+l2", "G,E"), ("GE_15", "l1+l2+l5", "G,E")]),
            (f"{dt_obj.year}_{doy:03d}_1BOT00SWE", "BOTE.1 (348km)", [("GE_12", "l1+l2", "G,E"), ("GE_15", "l1+l2+l5", "G,E")]),
        ]
        jobs = []
        active_specs = []
        for sdir, slbl, modes in specs:
            ddir = args.swepos_dir / sdir
            mos = sorted(ddir.glob("*_MO.rnx"))
            if not mos:
                print(f"SKIP {slbl}: missing {ddir}")
                continue
            active_specs.append((slbl, modes))
            mo = mos[0]
            navs = sorted(ddir.glob("*_GN.rnx")) + sorted(ddir.glob("*_EN.rnx"))
            bh = ppk_studio.parse_rinex_header(mo)
            arp_sw = ppk_studio.apply_enu_offset_to_ecef(*bh["approx_xyz"], bh["delta_hen"][1], bh["delta_hen"][2], bh["delta_hen"][0])
            ref_itrf = ppk_studio._transform_xyz_points_nkg([arp_sw], "SWEREF99", True, epoch)[0]
            raw_ant = str(bh.get("antenna") or "").strip()
            ant = (raw_ant[:16].strip().ljust(16) + "NONE") if raw_ant else "LEIAR20         NONE"
            vmf_f = w / f"vmf_{sdir}.dat"
            vmf_ok = ppk_studio.write_vmf3_station_file(vmf_f, t0, t1, rov_ref, ref_itrf)
            vmf_p = pathlib.Path(vmf_ok) if vmf_ok else None
            for mlbl, freq, sstr in modes:
                c = w / f"{sdir}_{mlbl}.conf"
                o = w / f"{sdir}_{mlbl}.pos"
                write_long_conf(c, ref_itrf, ant, args.atx, freq, vmf_p, sateph="precise" if args.sp3.is_file() else "brdc")
                jobs.append((slbl, mlbl, c, o, mo, navs, ref_itrf, sstr))

        res = {}
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
            futs = {
                pool.submit(run_long_job, c, o, rov_obs, mo, navs, args.sp3 if args.sp3.is_file() else None, ref_itrf, sstr): (slbl, mlbl)
                for slbl, mlbl, c, o, mo, navs, ref_itrf, sstr in jobs
            }
            for fut in concurrent.futures.as_completed(futs):
                res[futs[fut]] = fut.result()

        print(f"=== VERIFICATION WITH {args.atx} ({args.date}) ===")
        for slbl, modes in active_specs:
            parts = []
            for mlbl, _freq, _sstr in modes:
                rep, q1, n = res[(slbl, mlbl)]
                if rep is None:
                    parts.append(f"{mlbl}: NONE")
                    continue
                sw = ppk_studio._transform_xyz_points_nkg([(rep["x"], rep["y"], rep["z"])], "SWEREF99", False, epoch)[0]
                llh = ppk_studio.ecef_to_llh(*sw)
                parts.append(f"{mlbl}: {llh[2]:.4f}m ({100*q1/max(n,1):.1f}%)")
            print(f"  {slbl:15s} | " + " | ".join(parts))


if __name__ == "__main__":
    main()
