# GNSS-antennin PCO + NOAZI PCV -kalibrointityökalut

Tämän kansion työkaluilla voi toistaa usean vuorokauden GPS (`L1/L2`, `L1/L5`) ja Galileo (`E1/E5b`, `E1/E5a`) -suhteellisen antennikalibroinnin ja tuottaa täyden IGS20-pohjaisen `.atx`-tiedoston (`custom_rover.atx`).

## Tiedostot
- `calibrate_antenna.py` — monen vuorokauden `G01`/`G02` PCO- ja `$SAT`-pohjainen `NOAZI` PCV -kalibrointi lähiasemaa vastaan (esim. `0LUL00SWE`, 2,59 km). Käyttää automaattisesti `-GL2W`-valitsinta SWEPOSin `C2P`/`C2W`-otsikoille.
- `calibrate_g05.py` — roverin `G05` (`L5`/`E5a`) PCO-kalibrointi sellaisten asemien vastaan, joilla `G05` on oikeasti mukana `igs20.atx`:ssä (esim. `0BEN00SWE` `LEIAR20`, `1SAV00SWE` `TRM59800.00`, `0VID00SWE` `JAVRINGANT_DM`). *Huom: `JNSCR_C146-22-1 NONE` (`0LUL00SWE`) puuttuu `igs20.atx`:stä `G05`-taajuudelta.*
- `verify_calibration.py` — varmistaa valmiin `.atx`-tiedoston lyhyillä (`2,6–8,5 km`) ja pitkillä (`102–348 km`) kantaväleillä.

## Vaiheittainen ajo-ohje

```bash
# 1. Vaihe 1: Nollakorjauksella PCO-erot usealta päivältä
python3 -u antennacalibration/calibrate_antenna.py --out-json pass1.json

# 2. Vaihe 2: Ota vaiheen 1 G02 (GE12) -PCO käyttöön ja kerää $SAT-residuaalit NOAZI-PCV:lle
python3 -u antennacalibration/calibrate_antenna.py \
  --g02 -2.64 1.05 -23.42 \
  --res --out-json pass2.json

# 3. Vaihe 3: Tarkistus + PCV-hienosäätö
python3 -u antennacalibration/calibrate_antenna.py \
  --g02 -2.75 1.13 -24.23 \
  --pcv-json pass2.json --pcv-scale -1.0 \
  --res --out-json pass3.json

# Automaattinen 4-vaiheinen kalibrointi (suositeltu: VMF3 + erilliset G/E-käyrät + automaattinen PCO-uudelleensovitus NOAZI:n kanssa)
python3 -u antennacalibration/calibrate_antenna.py \
  --base-station 0BEN00SWE --vmf3 --split-ge --auto-converge \
  --out-json cal_final.json --write-atx ~/gnss_ppk_studio/custom_rover.atx

# Tai vaiheittain (tärkeää: Pass 3:n jälkeen PCO on aina sovitettava uudelleen lopullisen NOAZI:n kanssa,
# jotta PCO + NOAZI eivät tuplalaske! Käytä --apply-residual-json pass3.json):
python3 -u antennacalibration/calibrate_antenna.py \
  --g02 -2.75 1.13 -24.23 \
  --pcv-json pass2.json --pcv-scale -1.0 \
  --apply-residual-json pass3.json \
  --write-atx ~/gnss_ppk_studio/custom_rover.atx

# 4. G05 (L5/E5a) PCO -kalibrointi kolmea G05-kalibroitua asemaa vastaan
python3 -u antennacalibration/calibrate_g05.py \
  --g02 -2.48 1.26 -24.27 \
  --pcv-json pass2.json --refine-json pass3.json

# 5. Verifiointi lyhyellä ja pitkällä kantavälillä (vaadi |IF - L1| <= 1.5 mm)
python3 -u antennacalibration/verify_calibration.py --atx ~/gnss_ppk_studio/custom_rover.atx
```
