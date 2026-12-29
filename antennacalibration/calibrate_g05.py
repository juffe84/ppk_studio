#!/usr/bin/env python3
"""Calibrate rover G05 (L5 / E5a) PCO relative to G01 using SWEPOS stations with full G05 ANTEX data."""
import argparse
import concurrent.futures
import datetime as dt
import glob
import pathlib
import statistics
import subprocess
import sys
import tempfile
from typing import List, Tuple

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR.parent))
sys.path.insert(0, str(SCRIPT_DIR))
import ppk_studio  # noqa: E402
import calibrate_antenna as cal  # noqa: E402
import verify_calibration as ver  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser(description="Calibrate G05 (L5/E5a) PCO against G05-calibrated igs20.atx base stations")
    ap.add_argument("--rtcm", type=pathlib.Path, default=cal.DEFAULT_LOGS_DIR / "LULEA_20261219.rtcm3")
    ap.add_argument("--date", default="2026-12-19", help="Date YYYY-MM-DD of --rtcm")
    ap.add_argument("--swepos-dir", type=pathlib.Path, default=cal.DEFAULT_SWEPOS_DIR)
    ap.add_argument("--sp3", type=pathlib.Path, default=ppk_studio.WORK_DIR / "products/2026353_rapid/COD0OPSRAP_20263530000_01D_05M_ORB.SP3")
    ap.add_argument("--g02", type=float, nargs=3, default=(-2.48, 1.26, -24.27), metavar=("N", "E", "U"))
    ap.add_argument("--pcv-json", type=pathlib.Path, help="Optional Pass 2 JSON for G01/G02 NOAZI PCV")
    ap.add_argument("--refine-json", type=pathlib.Path, help="Optional Pass 3 JSON for G01/G02 NOAZI refinement")
    ap.add_argument("--stations", nargs="+", default=["0BEN00SWE", "1SAV00SWE", "0VID00SWE"], help="Base stations with G05 in igs20.atx")
    args = ap.parse_args()

    dt_obj = dt.datetime.strptime(args.date, "%Y-%m-%d")
    doy = dt_obj.timetuple().tm_yday
    epoch = dt_obj.year + (doy - 0.5) / 365.25
    t0 = dt.datetime(dt_obj.year, dt_obj.month, dt_obj.day, 0, 0, 0)
    t1 = t0 + dt.timedelta(days=1)

    ant_freqs = ppk_studio._atx_antennas_freqs(cal.get_igs20_atx())
    g05_ants = {ant for ant, freqs in ant_freqs.items() if "G05" in freqs}

    rov_ref = (2449171.55, 1003048.73, 5783689.10)
    cands: List[Tuple[float, str, str, pathlib.Path, dict]] = []
    target_dirs = {f"{dt_obj.year}_{doy:03d}_{st}" for st in args.stations}
    for d in sorted(glob.glob(str(args.swepos_dir / f"{dt_obj.year}_{doy:03d}_*"))):
        dp = pathlib.Path(d)
        if dp.name not in target_dirs:
            continue
        mos = sorted(dp.glob("*_MO.rnx"))
        if not mos:
            continue
        bh = ppk_studio.parse_rinex_header(mos[0])
        ax = bh["approx_xyz"]
        dist = sum((ax[i] - rov_ref[i]) ** 2 for i in range(3)) ** 0.5 / 1000.0
        raw = str(bh.get("antenna") or "").strip()
        norm_none = f"{raw[:16].strip()} NONE"
        if norm_none in g05_ants:
            base_ant = raw[:16].strip().ljust(16) + "NONE"
            cands.append((dist, dp.name, base_ant, mos[0], bh))
        else:
            print(f"SKIP {dp.name}: antenna '{norm_none}' has no G05 calibration in igs20.atx")

    cands.sort()
    print(f"Selected stations WITH G05 in igs20.atx ({len(cands)}):")
    for dist, name, ant, _, _ in cands:
        print(f"  {name:20s} {dist:6.2f} km  {ant}")
    if not cands:
        raise RuntimeError("No matching stations with G05 calibration found.")

    g01_pcv = [0.0] * 19
    g02_pcv = [0.0] * 19
    if args.pcv_json and args.pcv_json.is_file():
        g01_pcv, g02_pcv, _ = cal.pcv_from_res_json(args.pcv_json, scale=-1.0)
        if args.refine_json and args.refine_json.is_file():
            d1, d2, _ = cal.pcv_from_res_json(args.refine_json, scale=-0.6)
            g01_pcv = [round(a + b, 2) for a, b in zip(g01_pcv, d1)]
            g02_pcv = [round(a + b, 2) for a, b in zip(g02_pcv, d2)]

    with tempfile.TemporaryDirectory(prefix="cal_g05_") as td:
        w = pathlib.Path(td)
        rov_obs = w / "rov.obs"
        subprocess.run(
            [cal.get_convbin(), "-r", "rtcm3", "-tr", dt_obj.strftime("%Y/%m/%d"), "12:00:00",
             "-ro", "-TADJ=1.0", "-o", str(rov_obs), str(args.rtcm)],
            check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        atx_g05zero = cal.make_atx(
            w / "g05zero.atx", g02_neu=tuple(args.g02), g05_neu=(0.0, 0.0, 0.0),
            g01_pcv=g01_pcv, g02_pcv=g02_pcv, g05_pcv=[0.0] * 19,
        )
        jobs = []
        for dist, name, ant, mo, bh in cands:
            navs = sorted(mo.parent.glob("*_GN.rnx")) + sorted(mo.parent.glob("*_EN.rnx"))
            arp_sw = ppk_studio.apply_enu_offset_to_ecef(*bh["approx_xyz"], bh["delta_hen"][1], bh["delta_hen"][2], bh["delta_hen"][0])
            ref_itrf = ppk_studio._transform_xyz_points_nkg([arp_sw], "SWEREF99", True, epoch)[0]
            vmf_f = w / f"vmf_{name}.dat"
            vmf_ok = ppk_studio.write_vmf3_station_file(vmf_f, t0, t1, rov_ref, ref_itrf)
            vmf_p = pathlib.Path(vmf_ok) if vmf_ok else None
            for mode, freq, sstr in [("GE_12", "l1+l2", "G,E"), ("G_15", "l1+l2+l5", "G"), ("E_15", "l1+l2+l5", "E"), ("GE_15", "l1+l2+l5", "G,E")]:
                c = w / f"{name}_{mode}.conf"
                o = w / f"{name}_{mode}.pos"
                ver.write_long_conf(c, ref_itrf, ant, atx_g05zero, freq, vmf_p, sateph="precise" if args.sp3.is_file() else "brdc")
                jobs.append((name, mode, c, o, mo, navs, ref_itrf, sstr))

        res = {}
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
            futs = {
                pool.submit(ver.run_long_job, c, o, rov_obs, mo, navs, args.sp3 if args.sp3.is_file() else None, ref_itrf, sstr): (name, mode)
                for name, mode, c, o, mo, navs, ref_itrf, sstr in jobs
            }
            for fut in concurrent.futures.as_completed(futs):
                res[futs[fut]] = fut.result()

        gamma15 = 115.0 ** 2 / (154.0 ** 2 - 115.0 ** 2)
        ns, es, us = [], [], []
        for dist, name, _ant, _, _ in cands:
            vals = {}
            for mode in ("GE_12", "G_15", "E_15", "GE_15"):
                rep, _q1, _n = res[(name, mode)]
                sw = ppk_studio._transform_xyz_points_nkg([(rep["x"], rep["y"], rep["z"])], "SWEREF99", False, epoch)[0]
                llh = ppk_studio.ecef_to_llh(*sw)
                vals[mode] = (rep, llh[2])
            r0 = vals["GE_12"][0]
            pco15 = {}
            for mode in ("G_15", "E_15", "GE_15"):
                r1 = vals[mode][0]
                de, dn, du = ppk_studio.ecef_diff_to_enu(r0["x"], r0["y"], r0["z"], r1["x"], r1["y"], r1["z"])
                pco15[mode] = (round(-dn * 1000 / gamma15, 2), round(-de * 1000 / gamma15, 2), round(-du * 1000 / gamma15, 2))
            ns.append(pco15["GE_15"][0])
            es.append(pco15["GE_15"][1])
            us.append(pco15["GE_15"][2])
            print(
                f"{name} ({dist:.1f}km): GE12={vals['GE_12'][1]:.4f} | "
                f"G15={vals['G_15'][1]:.4f} PCO={pco15['G_15']} | "
                f"E15={vals['E_15'][1]:.4f} PCO={pco15['E_15']} | "
                f"GE15={vals['GE_15'][1]:.4f} PCO={pco15['GE_15']}"
            )
        if len(us) >= 2:
            print(f"MEAN G05 (N, E, U mm across {len(cands)} stations): N={statistics.mean(ns):+.2f}±{statistics.stdev(ns):.2f} E={statistics.mean(es):+.2f}±{statistics.stdev(es):.2f} U={statistics.mean(us):+.2f}±{statistics.stdev(us):.2f}")
        elif us:
            print(f"MEAN G05 (N, E, U mm): N={ns[0]:+.2f} E={es[0]:+.2f} U={us[0]:+.2f}")


if __name__ == "__main__":
    main()
