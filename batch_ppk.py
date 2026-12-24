#!/usr/bin/env python3
"""
Batch PPK solver for multiple .rtcm3 files with automatic SWEPOS FTP download.
Reuses credentials, station, and PPK settings from ~/gnss_ppk_studio/config.json.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import pathlib
import re
import statistics
import sys
from typing import Any, Dict, List, Optional, Tuple

import ppk_studio as ppk


def _infer_date_from_filename(path: pathlib.Path) -> Optional[dt.date]:
    """Extract YYYYMMDD date from a filename like LULEA_20261217.rtcm3."""
    m = re.search(r"(20\d{2})(0[1-9]|1[0-2])(0[1-9]|[12]\d|3[01])", path.stem)
    if not m:
        return None
    try:
        return dt.date(int(m.group(1)), int(m.group(2)), int(m.group(3)))
    except ValueError:
        return None


def _get_or_download_swepos(
    cfg: Dict[str, Any],
    station: str,
    year: int,
    doy: str,
) -> Dict[str, List[str]]:
    """Return cached SWEPOS obs/nav files for (year, doy, station) or download via FTP."""
    dest = ppk.WORK_DIR / "swepos" / f"{year}_{doy}_{station}"
    if dest.is_dir():
        obs_files: List[str] = []
        nav_files: List[str] = []
        for p in sorted(dest.iterdir()):
            if not p.is_file() or p.suffix.lower() in (".gz", ".crx"):
                continue
            if ppk.is_ignored_file(p):
                continue
            if ppk.is_nav_file(p):
                nav_files.append(str(p))
            elif p.suffix.lower() in (".rnx", ".obs", ".rxo"):
                obs_files.append(str(p))
        if obs_files and nav_files:
            print(f"  [SWEPOS] Käytetään välimuistia: {dest}")
            return {"obs_files": obs_files, "nav_files": nav_files}

    print(f"  [SWEPOS] Ladataan {station} {year}/{doy} FTP:ltä...")
    res = ppk.swepos_download_day(
        cfg["ftp_host"],
        cfg["ftp_user"],
        cfg["ftp_pass"],
        year,
        doy,
        station,
        dest,
    )
    return {"obs_files": res["obs_files"], "nav_files": res["nav_files"]}


def _collect_rtcm3_files(inputs: List[str]) -> List[pathlib.Path]:
    files: List[pathlib.Path] = []
    for raw in inputs:
        p = pathlib.Path(raw).expanduser().resolve()
        if p.is_dir():
            files.extend(sorted(p.glob("*.rtcm3")))
        elif p.is_file():
            files.append(p)
    return files


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Eräajo usealle .rtcm3-tiedostolle + automaattinen SWEPOS-haku."
    )
    parser.add_argument(
        "inputs",
        nargs="+",
        help="Kansio tai .rtcm3-tiedostot (esim. /home/juha/gnss_logs/testi4)",
    )
    parser.add_argument(
        "--station",
        default="",
        help="SWEPOS-asema (oletus: config.json ftp_station)",
    )
    parser.add_argument(
        "--out-csv",
        default="",
        help="Tulostaulukon CSV-polku (oletus: <kansio>/batch_results.csv)",
    )
    parser.add_argument(
        "--atmo",
        default="",
        help="Atmosfäärimalli (esim. 'Lyhyt (brdc + saas)', 'Auto')",
    )
    args = parser.parse_args()

    cfg = ppk.load_config()
    station = args.station.strip() or str(cfg.get("ftp_station") or "0LUL00SWE").strip()
    if not cfg.get("ftp_user") or not cfg.get("ftp_pass"):
        print("Virhe: SWEPOS FTP-tunnus tai salasana puuttuu tiedostosta ~/gnss_ppk_studio/config.json")
        return 1

    files = _collect_rtcm3_files(args.inputs)
    if not files:
        print("Ei löytynyt yhtään .rtcm3-tiedostoa.")
        return 1

    out_csv = (
        pathlib.Path(args.out_csv).expanduser()
        if args.out_csv
        else files[0].parent / "batch_results.csv"
    )

    print(f"Löydettiin {len(files)} .rtcm3-tiedostoa. SWEPOS-asema: {station}")
    results: List[Dict[str, Any]] = []

    for idx, fpath in enumerate(files, start=1):
        print(f"\n[{idx}/{len(files)}] Käsitellään: {fpath.name}")
        fdate = _infer_date_from_filename(fpath)
        if fdate is not None:
            tr_hint = f"{fdate.strftime('%Y/%m/%d')} 12:00:00"
            days_needed: List[Tuple[int, str]] = [
                (fdate.year, f"{fdate.timetuple().tm_yday:03d}")
            ]
        else:
            tr_hint = str(cfg.get("ppk_tr") or "").strip()
            hdr = ppk.inspect_gnss_file(fpath, tr_hint)
            first_obs = hdr.get("first_obs")
            last_obs = hdr.get("last_obs") or first_obs
            if not first_obs:
                print(f"  [OHITETAAN] Aikaleimaa ei voitu lukea tiedostosta {fpath.name}")
                continue
            d1 = dt.datetime.strptime(first_obs, "%Y-%m-%d %H:%M:%S").date()
            d2 = dt.datetime.strptime(last_obs, "%Y-%m-%d %H:%M:%S").date()
            days_needed = []
            cur = d1
            while cur <= d2:
                days_needed.append((cur.year, f"{cur.timetuple().tm_yday:03d}"))
                cur += dt.timedelta(days=1)

        base_obs_all: List[str] = []
        nav_all: List[str] = []
        missing_day = False
        for yr, doy in days_needed:
            try:
                sw = _get_or_download_swepos(cfg, station, yr, doy)
                base_obs_all.extend(sw["obs_files"])
                nav_all.extend(sw["nav_files"])
            except Exception as exc:
                print(f"  [OHITETAAN] SWEPOS-dataa ei saatavilla ({yr}/{doy}): {exc}")
                missing_day = True
                break
        if missing_day:
            continue

        params = {
            "rover_path": str(fpath),
            "base_paths": base_obs_all,
            "nav_paths": nav_all,
            "systems": cfg.get("ppk_systems") or "G,E",
            "atmo_mode": args.atmo.strip() or cfg.get("ppk_atmo") or "Auto",
            "cores_mode": cfg.get("ppk_cores") or "Auto (moniydin)",
            "elev_mask": cfg.get("ppk_mask") or "15",
            "extra_delta_h": float(cfg.get("ppk_extra_dh") or 0.0),
            "rtcm_time": tr_hint,
            "apply_delta_h": bool(cfg.get("ppk_delta_h", True)),
            "atx_path": cfg.get("ppk_atx_path") or "",
        }

        try:
            res = ppk.run_ppk_job(
                params,
                log_cb=lambda line: print(f"  {line}")
                if ("valmis" in line.lower() or "suoritetaan" in line.lower() or "virhe" in line.lower())
                else None,
            )
            sol = res["solution"]
            row = {
                "file": fpath.name,
                "date": fdate.isoformat() if fdate else "",
                "station": station,
                "fix_pct": res["fix_pct"],
                "fix_epochs": res["fix_epochs"],
                "total_epochs": res["total_epochs"],
                "lat": sol["lat"],
                "lon": sol["lon"],
                "height": sol["height"],
                "x": sol["x"],
                "y": sol["y"],
                "z": sol["z"],
                "sdn_m": sol["sdn_m"],
                "sde_m": sol["sde_m"],
                "sdu_m": sol["sdu_m"],
                "baseline_km": res["baseline_km"],
                "elapsed_s": res["elapsed_s"],
                "job_dir": res["job_dir"],
            }
            results.append(row)
            print(
                f"  -> FIX {row['fix_pct']:.2f}% | "
                f"LLH: {row['lat']:.9f}, {row['lon']:.9f}, {row['height']:.4f} | "
                f"XYZ: {row['x']:.4f}, {row['y']:.4f}, {row['z']:.4f}"
            )
        except Exception as exc:
            print(f"  [VIRHE] Laskenta epäonnistui ({fpath.name}): {exc}")

    if not results:
        print("\nYhtään laskentaa ei valmistunut.")
        return 1

    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        writer.writeheader()
        writer.writerows(results)
    print(f"\nTulokset tallennettu: {out_csv}")

    good = [r for r in results if r["fix_pct"] >= 50.0] or results
    mx = statistics.mean(r["x"] for r in good)
    my = statistics.mean(r["y"] for r in good)
    mz = statistics.mean(r["z"] for r in good)
    mlat, mlon, mh = ppk.ecef_to_llh(mx, my, mz)
    print(f"\n=== Yhdistetty keskiarvo ({len(good)}/{len(results)} päivää) ===")
    print(f"ECEF XYZ: {mx:.4f}  {my:.4f}  {mz:.4f}")
    print(f"GPS LLH : {mlat:.9f}, {mlon:.9f}, {mh:.4f}")
    if len(good) > 1:
        spread_x = (max(r["x"] for r in good) - min(r["x"] for r in good)) * 1000.0
        spread_y = (max(r["y"] for r in good) - min(r["y"] for r in good)) * 1000.0
        spread_z = (max(r["z"] for r in good) - min(r["z"] for r in good)) * 1000.0
        print(f"Päivien välinen hajonta (max-min): dX={spread_x:.1f} mm, dY={spread_y:.1f} mm, dZ={spread_z:.1f} mm")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
