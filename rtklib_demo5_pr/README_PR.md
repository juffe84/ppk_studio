# RTKLIB `demo5` Upstream Patch Package

This directory contains clean, verified `git diff` patches generated against `rtklibexplorer/RTKLIB` (`main` / `demo5`, base commit `c89aadd8`), adding two modular capabilities for long-baseline PPK processing:

1. **`01_mw_iflc_ar.patch`** — Melbourne–Wübbena Wide-Lane (`L5`) + Narrow-Lane (`L3`) Integer Ambiguity Resolution for `IONOOPT_IFLC` (`pos1-ionoopt=dual-freq`).
2. **`02_vmf3_v3gr_tropo.patch`** — External station-specific TU Wien `VMF3 / V3GR` Numerical Weather Model troposphere table support (`file-vmffile`), including hydrostatic/wet zenith delays, VMF mapping functions, and Chen & Herring (1997) N/E horizontal weather gradients.
3. **`all_rtklib_changes.patch`** — Combined diff of both features across `src/`.

All three patches have been verified to apply cleanly on commit `c89aadd8` (both standalone and sequentially `01` → `02`) via `git apply --check`.

---

## Patch 1: Melbourne–Wübbena WL + NL AR for `IONOOPT_IFLC` (`01_mw_iflc_ar.patch`)

**Modified file:** `src/rtkpos.c`

### Problem Addressed
In standard `demo5`, `pos1-ionoopt=dual-freq` (`IONOOPT_IFLC`) leaves phase-bias states in meters without decomposing the ionosphere-free ambiguity into wide-lane and narrow-lane integer cycles, making integer ambiguity resolution ineffective on medium and long baselines (40–400+ km).

### Implementation Summary
- **`udbias()`** (`src/rtkpos.c`):
  - Reuses the existing `rtk->ambc[sat-1]` structure without altering `ssat_t` or `prcopt_t` ABI:
    - `LC[0]`: running mean of single-differenced Melbourne–Wübbena wide-lane bias (in wide-lane cycles)
    - `LCv[0]`: Welford accumulator
    - `n[0]`: observation count
    - `LC[1]`, `LC[2]`: carrier frequencies $f_1, f_2$ (Hz)
  - Computes per-epoch MW observable from `cp1`, `cp2` (carrier cycles) and `pr1`, `pr2` (pseudoranges in meters) when both frequencies are valid and $|f_1 - f_2| \ge 1\text{ Hz}$:
    $$\text{MW} = (\phi_1 - \phi_2) - \frac{f_1 - f_2}{c} \cdot \frac{f_1 P_1 + f_2 P_2}{f_1 + f_2}$$
  - Handles constellation-wide phase-code clock jumps (`> 2.0` cycles shift), per-satellite jumps (`|mw_ep - LC[0]| > 4.0` cycles), cycle slips, outage resets, and `ARMODE_INST` resets.
- **`ddidx()`** (`src/rtkpos.c`):
  - Excludes FDMA GLONASS (`m == 1`) from IFLC WL/NL AR (`nofix = 1`) due to inter-frequency channel bias.
  - Requires valid MW smoothing (`n[0] >= 3`, matching $f_1, f_2$ frequencies within `1.0 Hz`, no half-cycle slip on $f_2$) and a double-differenced MW fractional residual within `±0.28` cycles (`fabs(mw_dd - ROUND(mw_dd)) <= 0.28`).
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

**Modified files:** `src/rtklib.h`, `src/options.c`, `src/postpos.c`, `src/rtkpos.c`

### Problem Addressed
On long baselines (>100 km), `pos1-tropopt=saas` applies only a standard-atmosphere hydrostatic delay without wet delay or horizontal weather gradients, while freely estimating ZTD on a single baseline (`est-ztd`) strongly correlates with receiver height (inducing 60–100+ mm height errors on sub-daily or single-baseline solutions). Pre-evaluating TU Wien's open operational `V3GR` (`1°×1°`, 6-hourly ECMWF) weather grids per station provides real atmospheric ZHD, ZWD, mapping coefficients, and N/E gradients without consuming vertical degrees of freedom.

### Implementation Summary
- **`src/rtklib.h`**:
  - Added `nvmf[2]` and `vmf[2][16]` (`mjd, zhd, zwd, ah, aw, gnh, geh, gnw, gew`) to `prcopt_t` for rover (`0`) and base (`1`).
  - Added `char vmf[MAXSTRPATH]` to `filopt_t`.
- **`src/options.c`**:
  - Added config key `file-vmffile` mapped to `filopt_.vmf` and cleared it in `resetsysopts()`.
- **`src/postpos.c`**:
  - Added `readvmf(prcopt_t *popt, const char *file)` invoked in `execses()` right after `readotl()` when `popt_.mode > PMODE_SINGLE && *fopt->vmf`.
- **`src/rtkpos.c`**:
  - Added `vmf_eval()` which linearly interpolates station parameters in UTC MJD, evaluates VMF continued-fraction mapping functions `mfh` (including Niell hydrostatic height correction) and `mfw`, and evaluates Chen & Herring (1997) azimuthal gradients (`C_h = 0.0031`, `C_w = 0.0007`, inputs in mm scaled to m).
  - Updated `zdres()`: when `vmf_eval()` is active, applies `mfh * zhd + grad_o` (if `tropopt >= TROPOPT_EST`, leaving residual wet delay to the filter) or `mfh * zhd + mfw * zwd + grad_o` (if `tropopt < TROPOPT_EST`, e.g. `saas`).
  - Updated `prectrop()`: uses VMF `mfw` instead of NMF `tropmapf()` when `vmf_eval()` is active.

### `file-vmffile` ASCII Table Format
Lines beginning with `#` or `%` are comments. Station blocks start with `STA 0` (rover) or `STA 1` (base), followed by up to 16 synoptic rows sorted by UTC MJD:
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

## Observed Validation Results (`rnx2rtkp` Static PPK, 24h Continuous `G,E` `l1+l2`, `Rapid` `.sp3`)

Compared against a 7-day 2.59 km `0LUL00SWE` SWEPOS ground-truth reference (`H = 32.6801 m`, after custom rover L1/L2 PCO calibration and `NKG2020` `SWEREF99 <-> ITRF2020` frame alignment):

- **Baseline `0BAS00SWE` (`134.98 km`, DOY 2026-351):**
  - `dual-freq + saas` (with MW AR): `FIX = 96.35%`, `dE = +6.9 mm`, `dN = -10.1 mm`, `dU = +39.2 mm` (`H = 32.7194 m`)
  - `dual-freq + VMF3` (with MW AR + V3GR): `FIX = 86.46%`, `dE = +4.3 mm`, `dN = -13.1 mm`, `dU = +16.5 mm` (`H = 32.6966 m`)
- **Baseline `0ALE00SWE` (`433.61 km`, DOY 2026-351):**
  - `dual-freq + saas` (with MW AR): `FIX = 92.86%`, `dE = +10.8 mm`, `dN = -1.2 mm`, `dU = +42.0 mm` (`H = 32.7222 m`)
  - `dual-freq + VMF3` (with MW AR + V3GR): `FIX = 94.02%`, `dE = +2.2 mm`, `dN = -9.2 mm`, `dU = +38.3 mm` (`H = 32.7184 m`)
- **3-Station Network (`LULEA_20261219`, DOY 2026-353, `dual-freq + VMF3`):**
  - `PISO.0` (`46.43 km`): `FIX = 99.35%`, `H = 32.6889 m`
  - `GUNN.0` (`63.00 km`): `FIX = 91.67%`, `H = 32.6380 m`
  - `BEBY.0` (`108.58 km`): `FIX = 95.33%`, `H = 32.6751 m`
  - Weighted mean: `H = 32.6731 m` (`-7.0 mm` vs 7-day 2.59 km reference), horizontal station spread `13.2 mm E / 11.05 mm N`.

---

## How to Apply & Build on Clean `demo5`

```bash
git clone https://github.com/rtklibexplorer/RTKLIB.git
cd RTKLIB

# Apply either combined:
git apply /path/to/ppk_studio/rtklib_demo5_pr/all_rtklib_changes.patch

# Or individually as two separate PRs:
git apply /path/to/ppk_studio/rtklib_demo5_pr/01_mw_iflc_ar.patch
git apply /path/to/ppk_studio/rtklib_demo5_pr/02_vmf3_v3gr_tropo.patch

# Build rnx2rtkp (use LDLIBS=-lm if libgfortran symlink is not installed on Linux)
cd app/consapp/rnx2rtkp/gcc
make LDLIBS=-lm -j4
```

*(Note: Build verification above compiled `rnx2rtkp` cleanly with zero warnings in modified files; the upstream `test1..test25` dataset regression target in the `makefile` was not executed separately.)*
