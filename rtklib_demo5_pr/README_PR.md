# RTKLIB `demo5` Upstream Patch Package

This directory contains clean, verified `git diff` patches generated against `rtklibexplorer/RTKLIB` (`main` / `demo5`, base commit `c89aadd8`), adding seven modular capabilities for long-baseline and multi-GNSS PPK processing:

1. **`01_mw_iflc_ar.patch`** — Melbourne–Wübbena Wide-Lane (`L5`) + Narrow-Lane (`L3`) Integer Ambiguity Resolution for `IONOOPT_IFLC` (`pos1-ionoopt=dual-freq`).
2. **`02_vmf3_v3gr_tropo.patch`** — External station-specific TU Wien `VMF3 / V3GR` Numerical Weather Model troposphere table support (`file-vmffile`), including true degree/order-12 `VMF3` spherical-harmonic mapping (`src/vmf3_coeffs.h`), dynamic table storage/validation, and Chen & Herring (1997) N/E gradients.
3. **`03_galileo_rec_antex.patch`** — Galileo receiver ANTEX PCO/PCV support (`E01`, `E07`→E5b slot 1, `E05`, `E06`→slot 3 when `NFREQ >= 4`) via `antmodel_sys()` with clean fallback to GPS `G01/G02/G05`.
4. **`04_azel_per_rcv.patch`** — Separate rover and base elevation handling inside `src/rtkpos.c` (`varerr()`, `udion()`, MW `udbias()` gate/SNR/`codevar`, `ar_sat_ok()`, `holdamb()`, `manage_amb_LAMBDA()`) without altering `ssat_t` ABI (inspired by `ourairquality/RTKLIB` commit `195e5527`).
5. **`05_orbex_attitude.patch`** — ORBEX (`%=ORBEX`, `.obx`/`.OBX`) precise satellite attitude quaternion reader, bug-free epoch merger, SLERP interpolator, and integration directly into `satantoff()` with nominal yaw-steering fallback (inspired by `ourairquality/RTKLIB` commit `bbfeab47`, fixing its `combpatt()` out-of-bounds index bug and wiring `pephatt()` into `satantoff()`).
6. **`06_fix_consistency.patch`** — Honest fixed-position covariance scaling (`rtk->Pa[0..2,0..2]`) from ambiguity misfit (`dot(y, db) / nb`) and 3D fix–float position NIS (`χ²(3, 0.999) = 16.266`) without altering ABI or adding hard false rejections (inspired by `rsasaki0109/gnssplusplus-library` `rtk_fix_consistency.cpp`).
7. **`07_ar_leave_out.patch`** — Systematic single-satellite leave-one-out partial AR fallback (`resamb_leave_one_out()`) with `5 cm` subset-disagreement and `dt`-scaled `1.0 s` confirmation guards (inspired by `rsasaki0109/gnssplusplus-library` `rtk_ar_leave_out.cpp`).
8. **`08_mw_triple_freq.patch`** — Triple-frequency Melbourne–Wübbena (`L1/L2/L5` / `E1/E5b/E5a`) canonical minimum-variance ionosphere-free WL code combination + Extra-Wide-Lane (`L2−L5` / `E5b−E5a`) validation + elevation-aware `GFIF` (`IF_12(φ) − IF_15(φ)`) carrier-phase closure (separating code multipath spikes from true cycle slips and isolating `L5/E5a`-only slips) + thread-local `obs->code[0..2]` tracking-code consistency + calibrated-antenna-gated `IF_125` triple-frequency ionosphere-free carrier phase (with exact `λ_NL/α_WL/α_EWL` LAMBDA decomposition and automatic safe fallback to `IF_12` + 3f MW when either antenna lacks `G05`/`E05` calibration) + disjoint DD stars under `pos1-ionoopt=dual-freq` and `pos1-frequency=l1+l2+l5`.
9. **`all_rtklib_changes.patch`** — Combined diff of all eight features across `src/`.

All patches have been verified to apply cleanly on commit `c89aadd8` (both standalone `all_rtklib_changes.patch` and sequentially `01` → `02` → `03` → `04` → `05` → `06` → `07` → `08`) via `git apply --check`.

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

## Patch 4: Per-Receiver Elevation Handling in `rtkpos.c` (`04_azel_per_rcv.patch`)

**Modified file:** `src/rtkpos.c` *(inspired by `ourairquality/RTKLIB` commit `195e5527`, implemented minimally without changing `ssat_t` ABI or GUI apps)*

### Problem Addressed
On long baselines (500–5,000+ km), Earth curvature changes a satellite's elevation significantly between rover and base (~9° per 1,000 km). Previously, `src/rtkpos.c` used only the rover's elevation in `varerr()` (doubling `1/sin²(el_u)`), `udion()`, the `IONOOPT_IFLC` Melbourne–Wübbena `udbias()` elevation gate / base SNR test / code variance, `ar_sat_ok()`, `holdamb()`, and `manage_amb_LAMBDA()`.

### Implementation Summary
- **`relpos()`**: Tracks base-station elevations in a local thread-safe `double el_base[MAXSAT]` array (initialized to sentinel `-99.0`, populated from `zdres(1, ...)` using `azel[1+(nu+i)*2]` so even negative elevations are distinguished from unset slots).
- **`varerr()` / `ddres()`**: Accepts `el_u` and `el_r` separately and computes `b² * (1/sin²(el_u) + 1/sin²(el_r))` (clamping `sin(el) >= 0.05`; algebraically identical to `2*b²/sin²(el)` when `el_u == el_r`).
- **`udion()`**: Uses `min(el_u, el_r)` for ionospheric process noise scaling.
- **`udbias()` (MW `IONOOPT_IFLC`)**: Requires both `el_u` and `el_r` to pass `MAX(elmin, elmaskar)`, tests each receiver's SNR against its own elevation, and uses `0.25/sin²(el_u) + 0.25/sin²(el_r)` in the MW code-noise floor.
- **`ar_sat_ok()`, `holdamb()`, `manage_amb_LAMBDA()`**: Enforce `elmaskar`, `elmaskhold`, and `elmin` against both rover and base elevations.

### A/B Validation (`01+02+03` vs. `01+02+03+04`, identical `ppk.conf`)
| Baseline | km | FIX% (old → new) | Mean ratio (old → new) | `stdH` (old → new) | `dE / dN / dU` (new − old) |
|---|---:|---:|---:|---:|---:|
| `BENA` | 8.5 | 100.00% → 100.00% | 10.9 → 10.9 | — | +0.00 / +0.00 / +0.01 mm |
| `TRDS` | 623.1 | 100.00% → 100.00% | 5.2 → 5.1 | — | +0.08 / +0.07 / +0.09 mm |
| `OSLS` | 887.3 | 100.00% → 100.00% | 7.8 → 7.7 | — | −0.05 / −0.08 / +0.02 mm |
| `SULD` | 1175.6 | 100.00% → 100.00% | 5.6 → 5.4 | — | −0.01 / +0.16 / +0.28 mm |
| `BUDP` | 1212.5 | 100.00% → 100.00% | 5.02 → 4.86 | 10.84 → 10.83 mm | −0.12 / +0.35 / −0.45 mm |
| `ZARA` | 3003.7 | 99.99% → 99.83% | 5.61 → 5.96 | 26.62 → 25.51 mm | +2.37 / +1.91 / −2.29 mm |
| `TONM` | 3253.6 | 90.87% → 95.69% | 5.50 → 5.52 | 13.76 → 9.80 mm | −2.86 / +0.98 / −2.48 mm |
| `IZAN` | 4807.7 | 100.00% → 96.64% | 7.96 → 6.94 | 10.75 → 8.76 mm | +0.81 / +0.85 / +6.10 mm |

---

## Patch 5: ORBEX Precise Satellite Attitude Support (`05_orbex_attitude.patch`)

**Modified files:** `src/rtklib.h`, `src/rtkcmn.c`, `src/preceph.c`, `src/postpos.c` *(inspired by `ourairquality/RTKLIB` commit `bbfeab47`, with fixes and active `satantoff()` integration)*

### Problem Addressed & Improvements Over Upstream Reference
- Reads standard `%=ORBEX` (`.obx`/`.OBX`) attitude quaternion files (`TIME_SYSTEM` `GPS`/`UTC`, `FRAME_TYPE` `ECEF`), validating finite unit quaternions and rejecting gaps `> 120 s`.
- **Fixes `combpatt()` out-of-bounds bug** present in `ourairquality/RTKLIB` `bbfeab47` (`nav->patt[i].q[j][1]` / `nav->patt[i].q[k][2]`) by indexing `nav->patt[j].q[k][0..3]`.
- **Wires `pephatt()` into `satantoff()`** (which `oaq` did not yet call in `satantoff()`): uses measured SLERP-interpolated body axes (columns of `R(q)` verified against SP3 nadir to `1.000000000000000`) when available, falling back cleanly to `sunmoonpos()` yaw-steering otherwise.
- Verified with `AddressSanitizer` + `UndefinedBehaviorSanitizer` on real `25 MB` CODE `COD0OPSRAP_20263600000_01D_30S_ATT.OBX` (`2881` epochs, duplicate merge, orthonormality, non-`ECEF` rejection, gap rejection, `freenav(0x80)` leak-free cleanup).
- Note: CODE Rapid `.OBX` files are served uncompressed (`COD0OPSRAP_{YYYYDDD}0000_01D_30S_ATT.OBX`), whereas Final files are `.OBX.gz`.

### A/B Validation (`01..04` vs. `01..05` + CODE Rapid `.OBX`, `2026-12-26`)
| Baseline | km | FIX% (old → new) | `stdH` (old → new) | `dE / dN / dU` (new+OBX − old) |
|---|---:|---:|---:|---:|
| `BUDP` | 1212.5 | 100.00% → 100.00% | 10.83 → 11.23 mm | +0.03 / +0.19 / +0.28 mm |
| `ZARA` | 3003.7 | 99.83% → 99.85% | 25.51 → 25.57 mm | +0.12 / +0.08 / +0.02 mm |
| `TONM` | 3253.6 | 95.69% → 94.56% | 9.80 → 9.72 mm | −0.48 / −0.12 / +0.02 mm |
| `IZAN` | 4807.7 | 96.64% → 96.89% | 8.76 → 8.79 mm | +0.29 / +0.34 / −0.11 mm |

*(Without `.OBX`, output matches `01..04` bit-exact.)*

---

## Patch 6: Fix–Float Covariance Consistency (`06_fix_consistency.patch`)

**Modified file:** `src/rtkpos.c` *(inspired by `rsasaki0109/gnssplusplus-library` `rtk_fix_consistency.cpp`, zero ABI change)*

### Problem Addressed
When unmodeled biases (e.g., broadcast ionosphere/ephemeris errors or degraded troposphere) slip past LAMBDA ratio testing, `rtk->Pa = rtk->P - Qab*Qb^-1*Qab'` still reports sub-millimeter formal uncertainty — causing `combres()` and Multibase `1/σ²` weighting to heavily trust bad baselines (e.g., `MRAI` `brdc` reporting `0.56 mm` `sdU` despite a `−26.1 mm` error).

### Implementation Summary
- Adds `ldlt3_solve()` (pure C99, zero heap alloc, `1e-14` pivot floor) and `apply_fix_cov_consistency()` called in `resamb_LAMBDA()` right after `rtk->Pa` is computed.
- Computes `misfit = dot(y, db) / nb` (fallback `s[0]/nb`), 3D `jump = rtk->xa[0..2] - rtk->x[0..2]`, `dcov = Qab3 * Qb^-1 * Qab3'`, and `position_nis = jump' * dcov^-1 * jump`.
- Symmetrizes only the 3×3 position block `rtk->Pa[0..2, 0..2]`, scales by `max(1.0, misfit)`, and adds `jump * jump'` when `position_nis > 16.266` (`χ²(3, 0.999)`). Does **not** alter `rtk->P`, `rtk->xa`, GLONASS `icbias` states, or fix acceptance.
- Hard rejection thresholds (`misfit > 4.0`, `NIS > 16.27`) were benchmarked and intentionally **omitted** from defaults because they destroy valid `brdc` and `IFLC+Saas` fixes (`VAA_BRDC_MRAI` `64.7% → 0.0%`, `0SOV_IFSAAS_BURT` `74.6% → 24.5%`, `0SOV_IFVMF_KLIN` `100% → 98.5%`).

### Key A/B Results (`01..05` → `01..06`)
| Case | Actual error | `sdE/N/U` (`01..05` → `01..06`) | Note |
|---|---|---|---|
| `0SOV_ZTD_BLKS_25km` | `0.0 mm` | `2.10/1.39/4.93` → `2.10/1.39/4.93 mm` | Unchanged on clean `est-ztd` |
| `0SOV_IFVMF_BURT_798k` | `−8.2 mm U` | `1.98/1.42/2.21` → `3.41/2.73/4.42 mm` | Honest 2× inflation |
| `0SOV_BRDC_BLKS_25km` | `+10.4/+6.1/−6.1 mm` | `0.40/0.23/0.36` → `11.70/3.23/5.20 mm` | Matches true error |
| `VAA_BRDC_MRAI_23km` | `−14.6/+13.6/−26.1 mm` | `0.39/0.32/0.56` → `6.72/6.40/5.82 mm` | ~120× lower Multibase weight |
| `KIN_VAA_BRDC_VAA2_13k` | `rms3D 30.1 mm` | `sdU 11.36` → `32.02 mm` | 3σ coverage `89.5% → 100.0%` |

---

## Patch 7: Leave-One-Out Partial AR (`07_ar_leave_out.patch`)

**Modified file:** `src/rtkpos.c` *(inspired by `rsasaki0109/gnssplusplus-library` `rtk_ar_leave_out.cpp`, zero ABI change)*

### Problem Addressed & Implementation Summary
- Supersedes `demo5`'s blind round-robin `excsat` (which tests only one satellite per epoch and can take minutes on 30 s data) with same-epoch systematic single-satellite leave-one-out (`resamb_leave_one_out()`) invoked only when full AR + `arfilter` fail.
- Enforces two safety guards:
  1. **Subset agreement:** refuses to fix if two passing leave-one-out subsets disagree by `> 0.05 m` in 3D.
  2. **`dt`-scaled confirmation window:** requires consistent correction (`<= 0.05 m`) across `confirm_s = 1.0 s` with `max_gap = max(1.5, 1.5 * |rtk->tt|)`, using `THREADLOCAL` state keyed to `(rtk, mode, epoch)`. (Testing showed `confirm_s = 0` admitted a `124.4 mm` wrong fix on `KIN_VAA_IFSAAS_VAA2`, eliminated by `confirm_s = 1.0 s`.)
- Leave-2-out was benchmarked and omitted because it added CPU cost without improving FIX% or accuracy over leave-1-out.

### Key A/B Results (`01..05` → `01..07`)
| Case | FIX% (`01..05` → `01..07`) | Error / 3σ (`01..05` → `01..07`) |
|---|---|---|
| `0SOV_ZTD_BLKS_25km` | `100.00% → 100.00%` | `0.0 → 0.0 mm` |
| `0SOV_IFVMF_BURT_798k` | `99.55% → 100.00%` | `d3 11.1 → 11.1 mm` |
| `0SOV_BRDC_BLKS_25km` | `66.81% → 68.26%` | `d3 13.5 → 13.5 mm` (`sdE/N/U 11.7/3.2/5.2`) |
| `LUL_IFVMF_WUTH_1295k` | `83.32% → 84.82%` | `d3 5.3 → 5.3 mm` (`4` disagreements blocked) |
| `KIN_VAA_IFSAAS_VAA2` | `99.86% → 100.00%` | `max3D 61.4 → 61.4 mm`, `w10 = 0` |
| `KIN_VAA_BRDC_VAA2_13k` | `78.85% → 78.22%` | `rms3D 30.1 → 29.5 mm`, `max3D 122.3 → 102.2`, `w5 94 → 87`, `w10 2 → 1`, `3σ 89.5% → 100.0%` |

---

## Code-Review Fixes (2026-12-31)

Fixes applied after independent review of patches `01`–`07` and `ppk_studio.py`:

- **`01_mw_iflc_ar.patch`**:
  - `valpos()` now applies a `1e-3 m` residual tolerance to zero-variance exact baseline constraints (`type == 3`) instead of accepting arbitrary residuals (e.g., `42 m`).
  - `relpos()` snapshots `rejc[MAXSAT][NFREQ]` before the fixed `ddres()` call and rejects the fixed candidate if any `fix[f] == 2` locked phase observation was dropped (`!vsat[f]`), outlier-rejected (`rejc > rejc_bak`), or if `n_lk == 0` (blocks the `0759/3040` `rejphase=0.12` `00:13:30` `Q=1 -> Q=2` case and synthetic `2.10 m` outliers).
- **`02_vmf3_v3gr_tropo.patch` / `04_azel_per_rcv.patch`**:
  - Added MW staleness check `fabs(timediff(rtk->sol.time, a->epoch[0])) > 120.0` to `ar_sat_ok()` (carried through `04` context).
- **`05_orbex_attitude.patch`**:
  - `pephatt()` now allows `natt >= 1`, rejects timestamps outside `[patt[0].time - DTTOL, patt[natt-1].time + DTTOL]` (instead of `±900 s`), returns exact samples within `DTTOL` even if an adjacent epoch is missing, and interpolates only across bracketing intervals `0 < dt <= 120 s` with `0 <= u <= 1`.
- **`06_fix_consistency.patch`**:
  - Added pure C99 symmetric 3×3 Jacobi projection `clamp_psd3(pa_tmp, 1e-10)` (`0.01 mm` std floor) before scaling so negative/indefinite pre-existing `rtk->Pa` blocks cannot yield zero/negative variances (demo5 `test7`: `85/114` zero-SD FIX rows and `17/114` all-zero rows reduced to `0/114`). Already-PD blocks are preserved unchanged up to symmetrization.
  - Added `comb_clamp_psd3()` and `comb_smooth3()` in `postpos.c` (`combres()`, both position `qr` and velocity `qv`) with floor `max(1e-8, 1e-6 * max_diag)` on `Qf`/`Qb` before `smoother()` (protecting against `float` `qr` truncation noise `~1.2e-7 * max_diag`) and `1e-8` (`0.1 mm`) floor on `Qs` afterward (demo5 `test18`: `55/119` zero-SD FIX rows and `46/119` all-zero rows reduced to `0/119`).
- **`07_ar_leave_out.patch`**:
  - Enforces `mindropsats` (`nc >= mindropsats`) and post-drop `minfixsats` (`nc - 1 >= minfixsats`) before attempting leave-one-out.
  - Checks all pairs `(pi, pj)` of passing subsets against `disagree_m = 0.05 m` (blocks `73.75 mm` extreme-pair disagreement).
  - Tracks nominal step interval `nom_dt` via a 7-sample rolling median (updated only on `0 < |dt_step| <= 60 s`, never inflated by gaps or latched to a single `1 s` glitch), resets `g_lo_confirm` on `rtkinit()`, pointer/mode/direction change, `epoch <= last_epoch`, gaps `> max(1.5, 1.5 * nom_dt)`, skip/failure paths, and full-AR success.
  - Removed trailing whitespace on the disabled `excsat` guard line.
- **`ppk_studio.py`**:
  - Respects `rnx2rtkp`'s `MAXFILE = 16` input limit by capping broadcast nav files first (`max(0, 16 - 2 - len(precise_navs))`) so `SP3`/`INX`/`OBX` products are not silently dropped; logs via `emit(...)` in `_prepare_ppk_inputs()`.

### Known Remaining Items (Unchanged / Upstream)
- `02` VMF3 table reduction still uses the rover RINEX header height (sensitive if the header height is far off or the rover moves vertically).
- `postpos.c` static `combined` mode upstream in `demo5` merges forward and backward FIX solutions without calling `valcomb()`.
- `01` `restamb()` leaves non-locked ambiguities at their float estimates when `elmaskar > elmin` (kept conservative so unverified fixes are rejected).
- Unused Qt-RTKPOST `navi_post_opt.cpp` initialization is outside the CLI workflow.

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

---

## Patch 9: BeiDou `B1I/B3I`, `B1I/B2a`, `MW3`, and `C01/C02/C05/C06/C07` ANTEX (`09_bds_iflc_b3i_b2a.patch`)

**Modified files:** `src/rtklib.h`, `src/rtkcmn.c`, `src/rtkpos.c`

### Fixes
- **Dynamic per-satellite BeiDou IFLC pair (`iflc_sat_f2` / `iflc_sat_faux`):** prefers `B1I/B3I` (`C2I/C6I`, slot 3) when `opt->nf >= 4` (official MGEX clock pair, identical tracking code across both BDS-2 and BDS-3 and receivers lacking `C7D` B2b such as `VAA2`, `PIES`, `KRIK`), falling back to `B2I/B2b` (slot 1) then `B2a` (slot 2) when `opt->nf == 3`. Also selects `faux` (`B2a` > `B2I/B2b`) for 3-freq `MW3`/`EWL`/`GFIF`, splits `ddres`/`ddidx`/`holdamb`/`udbias` offsets cleanly by `(if_f2, if_faux)`, fixes `detslp_gf` to ignore unused bands (e.g., `E6` when `nf=4`), fixes `zdres_sat` `dant_if` indexing (`dant[f2]`, `dant[faux]`), and fixes the latent recursion in `iflc_f2`.
- **BeiDou receiver & satellite ANTEX (`readantex`, `antmodel_sys`):** adds `off_bds` / `var_bds` / `has_bds` to `pcv_t` and maps `C02→slot 0`, `C07→slot 1`, `C05→slot 2`, `C06→slot 3`, `C01→slot 4`, `C08→slot 5` (matching `code2freq_BDS`). Previously `C06` (`B3I`) had `dant[3]=0`, producing a `+205 mm` height bias on `B1I/B3I`; fallback for `B3I` now uses `G02` (`1227.6 MHz`) instead of `0`.
- **Restricts `IF_125` to `SYS_GPS` and `SYS_GAL`** in `mw3_has_l5_cal()` (preventing `SYS_CMP` from borrowing GPS `G05` calibration flags while keeping full `MW3`/`EWL`/`GFIF` active for BeiDou).


- **Total spread (min–max):** dE `0.0073 m` · dN `0.0102 m` · dH `0.0200 m`
- **Std. deviation:** dE `0.0022 m` · dN `0.0027 m` · dH `0.0067 m`

---

## Patch 10: BeiDou SPP Clock Fix, Analytical `BDS` IFLC Variance Scaling & MW Hub Tie-Break (`10_bds_spp_and_quality_gating.patch`)

**Modified files:** `src/pntpos.c`, `src/rtkpos.c`

### Root Cause & Fixes
1. **`src/pntpos.c` — relative-mode SPP clock mismatch & `SYS_CMP` `prange()` frequency bug:**
   - Upstream `pntpos()` switched `opt_.ionoopt = IONOOPT_BRDC` in relative modes while leaving `opt_.sateph = EPHOPT_PREC`, mixing `BRDC` `TGD_B1I` single-frequency pseudoranges with MGEX `SP3` clocks. On 2026-12-31 (`MRAI`, `SHA0MGXRAP.SP3`), this produced **65.8 m** median SPP error on `C` and **25.2 m** on `G,E,C` (`2.22 m` on `G,E`), causing `udpos()` + `pos2-rejphase=2` in kinematic mode to reject valid `G`, `E`, and `C` observations every epoch. Relative modes (`PMODE_DGPS..PMODE_MOVEB`, `PPP` untouched) now use `EPHOPT_BRDC` when `nav->n > 0` (`C`: `1.24 m`, `G,E,C`: `1.27 m`, `G,E`: `1.49 m`).
   - Standalone `prange()` for `SYS_CMP` under `IONOOPT_IFLC` previously hardcoded `FREQ2_CMP` (`B2b`) even when `seliflc()` returned slot `2` (`B2a`, `1176.45 MHz`). It now prefers `B1I/B3I` (`f2=3`, `TGD_B3I=0`) when `nf >= 4`, else `B1I/B2I/B2b` (`f2=1`, `TGD2`), and always computes `gamma` from `sat2freq()` (`C`: `44.5 → 2.13 m`, `G,E,C`: `16.6 → 1.20 m`).
2. **`src/rtkpos.c` — exact BeiDou `IFLC` variance scaling (`mw3_iflc_var_scale()`):**
   - Scales `Ri/Rj` in `ddres()` analytically relative to `varerr()`'s `SQR(3.0)=9.0` for `SYS_CMP` (`B1I/B3I`: `1.383`, `B1I/B2b`: `0.933`, `B1I/B2a`: `0.787`), leaving `GPS`/`GAL` `IF_12` (`1.0`) and `IF_125` (`0.72`) bit-for-bit unchanged.
3. **`src/rtkpos.c` — `mw_pair_margin()` hub tie-break in `ddidx()`:**
   - Breaks equal pair-count ties by `sum(0.5 - (frac + 3*sqrt(va+vb))) + 0.01*el_deg` with zero extra rejections.

### Ablation Summary (2026-12-31, 24 h, `-ti 30`, `pos2-rejphase=2`)
- **Effect of `pntpos.c` fix alone (`base`, calibrated `MRAI` 4-sta `G,E,C` kinematic):** `FIX` jumped from `84.7–89.0%` (`max3 = 42.6 cm`, `>10 cm: 218`) to `98.68–99.93%` (`max3 = 8.2 cm`, **`>10 cm: 0`**), outperforming `G,E` (`95.16–97.42%`, `>10 cm: 6`) on every station.
- **PAR layer ablation on top of fixed `pntpos.c`:**
  - *Kept:* `BDS` `IFLC` variance scaling (`>5 cm`: `MRAI 232→211`, `VAA_MSM7 476→426`, `>10 cm` unchanged) and `mw_pair_margin()` hub tie-break (`VAA_MSM7 >10 cm: 16→4 (-75%)`, `max3: 25.1→10.5 cm`, `MKOR >10 cm: 12→0`).
  - *Pruned:* `χ²_{nb,0.999}` gate (rejected good long-baseline fixes: `-3.1%` static, `-5.1%` kin, `>10 cm` rose `2→11` / `8→13`), bootstrap PAR (tripled `VAA_MSM7 MKOR >10 cm`: `12→36`), `G+E→+C` conditional fallback (redundant after `pntpos.c`, added a `14.7 cm` fix on `VAA_MSM7 VAA2`), `SNR >= 30 dB-Hz` gate (zero effect), and `GAL IF_125 0.72→0.699` (caused `MRAI-KRIK G,E kin >10 cm: 1→15`).

---

## Patch 11: BeiDou `IF_125` & `B1I/B2a` Standalone SPP Fallback (`11_bds_if125_and_b2a_spp.patch`)

**Modified files:** `src/pntpos.c`, `src/rtkpos.c`

### Changes
1. **BeiDou triple-frequency `IF_125` (`B1I/B3I/B2a` / `B1I/B3I/B2b`):**
   - Extends `mw3_has_l5_cal()` / `mw3_prepare_if125()` to accept `SYS_CMP` when both rover and base antennas carry exact receiver ANTEX calibration for all three bands (`has_bds[0]`, `has_bds[f2]`, `has_bds[faux]`). Uncalibrated antennas (e.g., `GPPNULLANTENNA`) remain safely on fallback.
   - Computes exact analytical `IF_125` variance scaling in `mw3_iflc_var_scale()` for `SYS_CMP` (`B1I/B3I/B2a`: `0.786` vs `B1I/B3I` `1.383`, `-43%` variance; `B1I/B3I/B2b`: `0.912`, `-34%`). Keeps `GPS`/`GAL` factors bit-for-bit unchanged.
   - Splits `ddres()` by `(if_mode, f2, faux)` for `SYS_CMP` so distinct triple-frequency combinations never mix in double differences, and widens `nb[]` from `NFREQ*NSYS*2+2` to `+16`.
2. **`B1I/B2a` standalone `dual-freq` SPP fallback (`bds_iflc_fallback_l1()` in `src/pntpos.c`):**
   - When `SYS_CMP` under `IONOOPT_IFLC` lacks both `B3I` (`nf >= 4`) and `B2I/B2b` (leaving only `B1I+B2a`, whose `TGD_B2a` is absent from RINEX 3.04 `BRDC`), falls back cleanly to single-frequency `B1I - TGD1` with `IONOOPT_BRDC` Klobuchar iono correction (`16.97 m → 1.30 m` median on synthetic `B1I/B2a`-only test).

### Verification (2026-12-31, 24 h, `-ti 30`, `pos2-rejphase=2`)
- **Calibrated `MRAI` 4-sta `G,E,C` kinematic (`p10 → p11`):**
  - `VAA2`: `FIX 97.67→99.86%`, `stdH 15.00→13.76 mm`, `rms3 1.83→1.70 cm`, `>5 cm: 13→6`, `>10 cm: 0`
  - `MKOR`: `rp10 10.6→18.3`, `stdH 14.12→13.20 mm`, `rms3 1.75→1.63 cm`, `>5 cm: 34→19`, `>10 cm: 0`
  - `PIES`: `stdH 14.31→13.36 mm`, `rms3 1.85→1.75 cm`, `max3 7.6→5.5 cm`, `>5 cm: 10→2`, `>10 cm: 0`
  - `KRIK`: `rmed 9.6→15.2`, `stdH 17.79→17.52 mm`, `rms3 2.43→2.33 cm`, `>5 cm: 190→188`, `>10 cm: 0`
- **Calibrated `MRAI` `static`:** `MKOR C-only`: `rmed 74.2→118.2`, `stdH 1.72→1.24 mm`, `max3 2.0→1.0 cm`; `VAA2 C-only`: `rmed 34.3→48.9`, `dh -7.3→-8.5 mm` (`Δ = -1.2 mm`).
- **Bit-for-bit unchanged safety checks:** `VAA_MSM7` (`GPPNULLANTENNA`) `MKOR/VAA2/KRIK` and `MRAI-VAA2 G,E kin`.

---

## How to Apply & Build on Clean `demo5`

```bash
git clone https://github.com/rtklibexplorer/RTKLIB.git
cd RTKLIB

# Apply either combined:
git apply /path/to/ppk_studio/rtklib_demo5_pr/all_rtklib_changes.patch

# Or individually as eleven separate PRs (apply in order):
git apply /path/to/ppk_studio/rtklib_demo5_pr/01_mw_iflc_ar.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/02_vmf3_v3gr_tropo.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/03_galileo_rec_antex.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/04_azel_per_rcv.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/05_orbex_attitude.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/06_fix_consistency.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/07_ar_leave_out.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/08_mw_triple_freq.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/09_bds_iflc_b3i_b2a.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/10_bds_spp_and_quality_gating.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/11_bds_if125_and_b2a_spp.patch

# Build rnx2rtkp (unified NFREQ=6 across Linux, macOS, and Windows)
sed -i.bak 's/-DNFREQ=4/-DNFREQ=6/g' app/consapp/*/gcc/makefile
cd app/consapp/rnx2rtkp/gcc
make LDLIBS="-lm -lpthread" -j4
```

*(Note: Build verification above compiled `rnx2rtkp` cleanly with zero warnings in modified files; the upstream `test1..test25` dataset regression target in the `makefile` was not executed separately.)*
