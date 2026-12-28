# GNSS PPK Studio

Moderni, käyttöjärjestelmäriippumaton (**Windows / Linux / macOS**) työpöytäsovellus GNSS-tukiaseman jälkilaskentaan (**RTKLIB**), SWEPOS FTP -lataukseen, Suomen MML `.zip` / RINEX -datan käsittelyyn sekä NTRIP-tallennukseen (`str2str`).

## Käyttö (valmis paketti — ei vaadi Pythonia)
Lataa käyttöjärjestelmällesi sopiva paketti [Releases](../../releases)-sivulta, pura ja kaksoisklikkaa `PPKStudio` (`PPKStudio.exe` Windowsissa, `PPKStudio.app` macOS:ssä, `PPKStudio` Linuxissa).

Tai aja suoraan lähdekoodista (`Python 3.8+`, `PyQt6` ja `pyproj`):
```bash
pip install PyQt6 pyproj
python3 ppk_studio.py
```

## Ominaisuudet
1. **1 · NTRIP-tallennin & Mountpoint-selain (`str2str`):**
   - Hakee casterin mountpointit haettavaksi/suodatettavaksi taulukoksi ja siirtää tallenteen pysäytyksessä suoraan laskentaan.
2. **2 · Tukiaseman data (MML `.zip` / SWEPOS Open FTP):**
   - Tukee suoraan MML:n `.zip`-paketteja (raahaa & pudota tai valitse natiivilla tiedostoselaimella; purkaa `.rxo`/`.obs` ja `.rxn/.rxg/.rxl/.rxf/.rxp` efemeridit automaattisesti).
   - Lataa SWEPOS-asemat FTP:ltä ja purkaa `.crx.gz → .rnx` automaattisesti.
3. **3 · Jälkilaskenta (RTKLIB `rnx2rtkp` + `convbin`):**
   - Tarkistaa automaattisesti Rover- ja Tukiasema-datan päällekkäisen aikavälin ennen laskentaa.
   - Näyttää FIX-asteen, keskihajonnat ja suoraan kopioitavat **ECEF XYZ** ja **LLH** -koordinaatit.
4. **Paikallinen asetusten tallennus:**
   - Syötetyt osoitteet, tunnukset ja viimeksi käytetyt polut muistetaan automaattisesti koneesi paikallisessa `~/gnss_ppk_studio/config.json`-tiedostossa.
