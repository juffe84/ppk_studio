# RTKLIB `demo5` Upstream Patch Package

This directory contains clean, verified `git diff` patches generated against `rtklibexplorer/RTKLIB` (`main` / `demo5`, base commit `c89aadd8`), adding three modular capabilities for long-baseline and multi-GNSS PPK processing:

1. **`01_mw_iflc_ar.patch`** — Melbourne–Wübbena Wide-Lane (`L5`) + Narrow-Lane (`L3`) Integer Ambiguity Resolution for `IONOOPT_IFLC` (`pos1-ionoopt=dual-freq`).
2. **`02_vmf3_v3gr_tropo.patch`** — External station-specific TU Wien `VMF3 / V3GR` Numerical Weather Model troposphere table support (`file-vmffile`), including true degree/order-12 `VMF3` spherical-harmonic mapping (`src/vmf3_coeffs.h`), dynamic table storage/validation, and Chen & Herring (1997) N/E gradients.
3. **`03_galileo_rec_antex.patch`** — Galileo receiver ANTEX PCO/PCV support (`E01`, `E07`→E5b slot 1, `E05`, `E06`→slot 3 when `NFREQ >= 4`) via `antmodel_sys()` with clean fallback to GPS `G01/G02/G05`.
4. **`all_rtklib_changes.patch`** — Combined diff of all three features across `src/`.

All patches have been verified to apply cleanly on commit `c89aadd8` (both standalone `all_rtklib_changes.patch` and sequentially `01` → `02` → `03`) via `git apply --check`.

---

## Patch 1: Melbourne–Wübbena WL + NL AR for `IONOOPT_IFLC` (`01_mw_iflc_ar.patch`)

**Modified file:** `src/rtkpos.c`

### Problem Addressed
In standard `demo5`, `pos1-ionoopt=dual-freq` (`IONOOPT_IFLC`) leaves phase-bias states in meters without decomposing the ionosphere-free ambiguity into wide-lane and narrow-lane integer cycles, making integer ambiguity resolution ineffective on medium and long baselines (40–400+ km).

### Implementation Summary
- **`udbias()`** (`src/rtkpos.c`):
  - Reuses the existing `rtk->ambc[sat-1]` structure without altering `ssat_t` or `prcopt_t` ABI (`LC[0]`: mean MW cycles, `LC[1..2]`: $f_1, f_2$, `LC[3]`: elevation-dependent physical code-noise model floor, `LCv[0]`: Welford accumulator, `n[0]`: sample count, `epoch[0..2]`: rover/base observation timestamps).
  - Computes per-epoch MW observable from `cp1`, `cp2` (carrier cycles) and `pr1`, `pr2` (pseudoranges in meters) when both frequencies match base/rover and $|f_1 - f_2| \ge 1\text{ Hz}$:
    $$\text{MW} = (\phi_1 - \phi_2) - \frac{f_1 - f_2}{c} \cdot \frac{f_1 P_1 + f_2 P_2}{f_1 + f_2}$$
  - Uses physical elevation-dependent dual-frequency code noise (`SQR(0.25) * (0.5 + 0.5 / SQR(sin(el)))`) rather than Kalman `eratio` downweighting so standard `eratio=300` configs work properly.
  - Handles multi-satellite phase-code clock jumps (restarts old history safely), per-satellite jumps (`> 4.0` cycles), >120 s gaps, outage resets, frequency/SNR/half-cycle checks, repeated base epoch skipping (`< DTTOL`), and cycle slips (`LLI_SLIP` / `rejc >= 2`) while preserving slip-free MW history across epochs in `ARMODE_INST`.
- **`ddidx()`, `ar_sat_ok()`, `mw_meanvar()`, `mw_pair()`** (`src/rtkpos.c`):
  - Excludes FDMA GLONASS (`m == 1`) from IFLC WL/NL AR (`nofix = 1`) due to inter-frequency channel bias.
  - Requires `n[0] >= 10` and `>= 120 s` arc span, caps effective independent sample count at `min(n, 1 + span/30)`, and verifies `(0.5 - frac) > 3 * sqrt(va + vb)` with `frac <= 0.25` cycles before locking integer WL.
  - Selects the reference satellite per constellation/frequency maximizing valid pairs.
- **`restamb()`, `holdamb()`, `valpos()`, `relpos()`** (`src/rtkpos.c`):
  - `restamb()` uses the actual `ix[]` pairs selected by `ddidx()` so non-first references reconstruct fixed phase biases accurately.
  - `holdamb()` scales IFLC hold innovations/design rows into narrow-lane cycles (`(f1+f2)/CLIGHT`) matching `varholdamb`, and disables cycle-based GLO/SBAS `icbias` residual shifts under `IONOOPT_IFLC`.
  - `valpos()` rejects empty/non-finite/invalid-variance updates (allowing zero variance only on exact baseline constraints, `type == 3`) and warns on large finite float residuals without stalling the filter, while enforcing the residual threshold on fixed solutions (`strict=1`); `relpos()` stores `ph`/`pt` phase history across all `opt->nf` frequencies so second-frequency Doppler slip checks work under `IONOOPT_IFLC`.
- **`resamb_LAMBDA()`** (`src/rtkpos.c`):
  - Converts each double-differenced IFLC float ambiguity $y_i$ (m) into narrow-lane cycles using the fixed integer wide-lane $N_{\text{WL},i} = \text{round}(\text{LC}[0]_{\text{ref}} - \text{LC}[0]_j)$:
    $$\lambda_{\text{NL}} = \frac{c}{f_1 + f_2}, \qquad \alpha_{\text{WL}} = \frac{c \, f_2}{f_1^2 - f_2^2}, \qquad y_{\text{NL},i} = \frac{y_i - \alpha_{\text{WL},i} N_{\text{WL},i}}{\lambda_{\text{NL},i}}$$
  - Scales `Qb` and `Qab` consistently (`Qb[i,j] /= (lam_nl[i] * lam_nl[j])`, `Qab[i,j] /= lam_nl[j]`) before calling `lambda()`.
  - Reconstructs integer-fixed IFLC bias in meters for `restamb()`:
    $$\text{bias}_i = \lambda_{\text{NL},i} \, b_i + \alpha_{\text{WL},i} \, N_{\text{WL},i}$$

### Notes for Reviewers
- Tested primarily with GPS + Galileo (`-sys G,E`), `pos1-frequency=l1+l2`, `pos1-ionoopt=dual-freq`, and `pos2-armode=continuous`.
- Behavior with `pos2-armode=fix-and-hold` (`holdamb()`) has not been tuned separately for `IONOOPT_IFLC`.

---

## Patch 2: External `VMF3 / V3GR` Weather-Grid Troposphere Table (`02_vmf3_v3gr_tropo.patch`)

**Modified/added files:** `src/rtklib.h`, `src/options.c`, `src/postpos.c`, `src/rtkpos.c`, `src/vmf3_coeffs.h`

### Problem Addressed
On long baselines (>100 km), `pos1-tropopt=saas` applies only a standard-atmosphere hydrostatic delay without wet delay or horizontal weather gradients, while freely estimating ZTD on a single baseline (`est-ztd`) strongly correlates with receiver height (inducing 60–100+ mm height errors on sub-daily or single-baseline solutions). Pre-evaluating TU Wien's open operational `V3GR` (`1°×1°`, 6-hourly ECMWF) weather grids per station provides real atmospheric ZHD, ZWD, mapping coefficients, and N/E gradients without consuming vertical degrees of freedom.

### Implementation Summary
- **`src/rtklib.h` & `src/vmf3_coeffs.h`**:
  - Added dynamic `nvmf[2]` and `const vmf_t *vmf[2]` (`mjd, zhd, zwd, ah, aw, gnh, geh, gnw, gew`) to `prcopt_t` for rover (`0`) and base (`1`), plus `char vmf[MAXSTRPATH]` to `filopt_t`.
  - Embedded TU Wien's degree/order-12 `VMF3` spherical-harmonic empirical `b_h, c_h, b_w, c_w` table (`vmf3_ht.f90`).
- **`src/options.c`**:
  - Added config key `file-vmffile` mapped to `filopt_.vmf` and cleared it in `resetsysopts()`.
- **`src/postpos.c`**:
  - Added `readvmf()`, `freevmf()`, and `vmf_covers_obs()` invoked in `execses()` when `*fopt->vmf`: enforces relative positioning modes only, validates finite/physical ranges, strictly increasing UTC MJD (`<= 6h` gaps), complete coverage of both stations' observations, and propagates nonzero error status.
- **`src/rtkpos.c`**:
  - Added `vmf_eval()` evaluating TU Wien `VMF3` spherical harmonics (`vmf3_bc`), continued-fraction `mfh` (with Niell hydrostatic height correction) and `mfw`, and Chen & Herring (1997) N/E gradients (`C_h = 0.0031`, `C_w = 0.0007`), returning `0` cleanly if inputs are out of range or nonfinite.
  - Updated `zdres()` and `prectrop()` to use `vmf_eval()` (`mfh * zhd + grad_o` when `tropopt >= TROPOPT_EST`, or `mfh * zhd + mfw * zwd + grad_o` otherwise).

### `file-vmffile` ASCII Table Format
Lines beginning with `#` or `%` are comments. Station blocks start with `STA 0` (rover) or `STA 1` (base), followed by dynamically resized synoptic rows (up to 524,288 per station, strictly increasing UTC MJD, `<= 6h` gaps):
```text
# TU Wien V3GR/VMF3 (MJD zhd_m zwd_m ah aw Gn_h_mm Ge_h_mm Gn_w_mm Ge_w_mm)
STA 0 65.556507 22.271363 32.680
61391.000000 2.288120 0.041230 0.00116446 0.00060598 -0.2070 0.1780 0.0010 -0.0010
61391.250000 2.290410 0.039810 0.00116510 0.00060412 -0.1950 0.1620 0.0020 -0.0010
...
STA 1 64.501200 21.189400 94.120
61391.000000 2.271900 0.038900 0.00116390 0.00060510 -0.1980 0.1710 0.0010 -0.0010
...
```
Reference source: TU Wien VMF Data Server (`https://vmf.geo.tuwien.ac.at/trop_products/GRID/1x1/V3GR/V3GR_OP/{YYYY}/V3GR_{YYYYMMDD}.H{00,06,12,18}` + `https://vmf.geo.tuwien.ac.at/station_coord_files/orography_ell_1x1` with Kouba (2008) vertical reduction).

---

## Patch 3: Galileo Receiver ANTEX PCO/PCV Support (`03_galileo_rec_antex.patch`)

**Modified files:** `src/rtklib.h`, `src/rtkcmn.c`, `src/rtkpos.c`, `src/ppp.c`

### Problem Addressed
In standard `demo5`, `readantex()` skips non-GPS receiver frequency blocks (`if (!pcv.sat && buff[3] != 'G') continue;`), forcing Galileo `E1/E5b/E5a/E6` observations on both rover and reference antennas to reuse GPS `G01/G02/G05` PCO/PCV values. On multi-GNSS choke-ring/survey antennas where `E07` differs from `G02` (or custom-calibrated antennas), this introduces systematic Galileo vs. GPS height biases (~4–7 mm on `E5b` / `E12` combinations).

### Implementation Summary
- **`src/rtklib.h`**: Added `off_gal[NFREQ][3]`, `var_gal[NFREQ][19]`, and `has_gal[NFREQ]` (`bit0`: PCO valid, `bit1`: PCV valid) to `pcv_t`, plus exported `antmodel_sys()`.
- **`src/rtkcmn.c`**:
  - Extended `readantex()` to parse Galileo receiver blocks (`buff[3] == 'E'`), mapping `E01`→slot `0`, `E07` (E5b)→slot `1`, `E05` (E5a)→slot `2`, and `E06`→slot `3` (when `NFREQ >= 4`), resetting `freq`/`is_gal` at each `START OF ANTENNA`, `START OF FREQUENCY`, and `END OF FREQUENCY`.
  - Added `antmodel_sys(pcv, del, azel, opt, sys, dant)` selecting `off_gal`/`var_gal` per frequency when `sys == SYS_GAL` and the corresponding bit is set, otherwise falling back cleanly to GPS `off`/`var`. Kept `antmodel()` as a backwards-compatible wrapper (`sys = 0`).
- **`src/rtkpos.c` & `src/ppp.c`**: Switched receiver antenna model calls in `zdres()` and `ppp_res()` to `antmodel_sys()`.

---

## Observed Validation Results (`rnx2rtkp` Static PPK, 24 h, `G,E`, `l1+l2`, `Rapid` `.sp3` + `VMF3`)

24 h continuous static PPK across 12 baselines (`8.5–1037.4 km`, `86,131` epochs per baseline, `pos1-ionoopt=dual-freq`, `pos2-armode=continuous`, `stats-eratio1=300`, `stats-eratio2=300`, `pos1-elmask=15`, `pos1-tidecorr=solid`, `pos1-posopt1=on`, `pos1-posopt2=on`, `igs20.atx`, `custom` rover L1/L2 PCO+PCV calibration, `V3GR/VMF3` 6 h table, and `NKG2020` `SWEREF99 <-> ITRF2020 [IGC20]` frame alignment). Offsets `dE`, `dN`, and `dH` are in meters relative to the `8.5 km` reference baseline:

| Baseline (km) | dE (m) | dN (m) | dH (m) | FIX (%) |
|---:|---:|---:|---:|---:|
| 8.5 | 0.0000 | 0.0000 | 0.0000 | 100.00% |
| 36.4 | -0.0039 | -0.0023 | +0.0053 | 100.00% |
| 60.4 | -0.0021 | -0.0040 | -0.0102 | 100.00% |
| 123.4 | -0.0036 | -0.0045 | -0.0073 | 100.00% |
| 228.5 | -0.0063 | -0.0067 | -0.0056 | 100.00% |
| 365.6 | -0.0046 | -0.0082 | +0.0045 | 100.00% |
| 448.0 | -0.0010 | -0.0067 | -0.0111 | 100.00% |
| 496.4 | -0.0038 | -0.0053 | -0.0123 | 99.99% |
| 577.8 | -0.0055 | -0.0089 | +0.0035 | 99.99% |
| 664.8 | -0.0003 | -0.0049 | +0.0077 | 100.00% |
| 799.3 | -0.0043 | -0.0102 | +0.0010 | 100.00% |
| 1037.4 | +0.0010 | -0.0062 | -0.0036 | 100.00% |

- **Total spread (min–max):** dE `0.0073 m` · dN `0.0102 m` · dH `0.0200 m`
- **Std. deviation:** dE `0.0022 m` · dN `0.0027 m` · dH `0.0067 m`

---

## How to Apply & Build on Clean `demo5`

```bash
git clone https://github.com/rtklibexplorer/RTKLIB.git
cd RTKLIB

# Apply either combined:
git apply /path/to/ppk_studio/rtklib_demo5_pr/all_rtklib_changes.patch

# Or individually as three separate PRs (apply in order):
git apply /path/to/ppk_studio/rtklib_demo5_pr/01_mw_iflc_ar.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/02_vmf3_v3gr_tropo.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/03_galileo_rec_antex.patch

# Build rnx2rtkp
cd app/consapp/rnx2rtkp/gcc
make LDLIBS="-lm -lpthread" -j4
```

*(Note: Build verification above compiled `rnx2rtkp` cleanly with zero warnings in modified files; the upstream `test1..test25` dataset regression target in the `makefile` was not executed separately.)*
