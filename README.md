# GNSS PPK Studio

Yksinkertainen, käyttöjärjestelmäriippumaton (**Windows / Linux / macOS**) työpöytäsovellus GNSS-tukiaseman jälkilaskentaan (**RTKLIB**), SWEPOS FTP -lataukseen, Suomen MML RINEX -datan käsittelyyn sekä sisäänrakennetulla NTRIP-tallentimella (`str2str`).

## Käyttö (valmis paketti)
Lataa käyttöjärjestelmällesi sopiva paketti [Releases](../../releases)-sivulta, pura ja käynnistä `PPKStudio` (`PPKStudio.exe` Windowsissa, `PPKStudio.app` macOS:ssä, `PPKStudio` Linuxissa).

Tai aja suoraan Pythonilla (`Python 3.8+` ja `tkinter`):
```bash
python3 ppk_studio.py
```

## Ominaisuudet
1. **Tukiasema (SWEPOS Open FTP tai Suomen MML / FINPOS):**
   - Lataa SWEPOS-aseman päiväkohtaiset RINEX-tiedostot FTP:ltä ja purkaa `.crx.gz` → `.rnx` automaattisesti ilman ulkoisia apuohjelmia.
   - Tukee suoraan paikallisia `.obs`, `.rnx`, `.crx`, `.crx.gz` ja `.zip` -tiedostoja natiivilla tiedostoselaimella.
2. **Staattinen PPK-laskenta (RTKLIB `rnx2rtkp` + `convbin`):**
   - Muuntaa `.rtcm3`-tiedostot automaattisesti RINEX-muotoon (`convbin`).
   - Huomioi halutessa tukiaseman `ANTENNA: DELTA H` -korjauksen ja laskee ENU-eron millimetreinä omaan positioon verrattuna.
3. **Sisäänrakennettu NTRIP-tallennin (`str2str`):**
   - Tallentaa caster-striimin yhteen tiedostoon tai UTC-vuorokausikierrolla automaattisella uudelleenyhdistämisellä.
