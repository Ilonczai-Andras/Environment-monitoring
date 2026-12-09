# Környezeti monitorozó

STM32 mikrovezérlőre épülő környezeti adatgyűjtő és naplózó rendszer valós idejű OLED kijelzéssel, áramtalanítás után is megmaradó külső flash adattárolással és Python alapú grafikus (PC-s) vezérlőprogrammal.

## Főbb funkciók

- **Környezeti szenzorok mérése** (X-NUCLEO-IKS01A3, *one-shot* módban, TIM2 időzítővel ütemezve):
  - **Hőmérséklet (°C):** a HTS221, LPS22HH és STTS751 szenzorok értékeinek átlaga
  - **Relatív páratartalom (%rH):** HTS221 (gyári kalibrációs pontok közötti interpolációval)
  - **Légnyomás (hPa):** LPS22HH (24 bites felbontás)
- **Valós idejű OLED kijelzés:** 128×64-es SSD1306 kijelzőn az aktuális RTC idő, mérési állapot (`RUN`/`STOP`) és a mért mennyiségek megjelenítése.
- **Megbízható adatnaplózás külső flash memóriába (AT45DB021B):**
  - 1024 × 264 bájtos lapstruktúra, laponként 20 mintával (**összesen 20 480 minta**, 1 s-os mintavétellel ~5 óra 40 perc)
  - Kettős RAM-puffer a nem blokkoló íráshoz
  - RTC-alapú valós dátum- és időbélyeg minden méréshez
  - Hardveres CRC-32 integritás-ellenőrzés és írás utáni hardveres visszaellenőrzés
  - Választható telítettségi mód: **STOP** (mérés leállítása) vagy **Felülírás** (gyűrűs tárolás)
  - Áramtalanítás után is megmaradó, utólag bármikor kiolvasható adatok
- **PC-s grafikus alkalmazás (`PySide6` + `pyqtgraph`):**
  - Mérni kívánt mennyiségek, időtartam, mintavételi időköz (min. 200 ms) és flash mód beállítása
  - Valós idejű grafikonok valós időtengellyel (külön szálon futó soros port olvasással)
  - Flash tartalom letöltése CRC-ellenőrzéssel és hibás lapok automatikus újrakérésével
  - Flash törlése és mérési adatok exportálása CSV fájlba

## Hardver felépítés

| Komponens | Típus / Specifikáció | Interfész / Periféria |
| --- | --- | --- |
| Mikrovezérlő | STM32 NUCLEO-L452RE (80 MHz) | TIM2, RTC, hardveres CRC-32 |
| Szenzorkártya | X-NUCLEO-IKS01A3 (HTS221, LPS22HH, STTS751) | I2C1 (400 kHz – PB8, PB9) |
| Kijelző | SSD1306 OLED (128 × 64) | I2C1 (400 kHz – PB8, PB9) |
| Külső flash | AT45DB021B (2 Mbit, 1024 × 264 bájt) | SPI1 (5 MHz – PA1, PA6, PA7, CS: PB6) |
| PC kommunikáció | ST-LINK Virtual COM Port | USART2 (115200 baud) |

## Projektstruktúra

```text
Environment-monitoring/
├── doc/                                # Dokumentációk és bemutató anyagok
│   ├── AI használat.docx
│   ├── Környezeti monitorozó - bemutató - ver2.pptx
│   ├── Környezeti monitorozó - bemutató - ver2.pptx.pdf
│   ├── Környezeti monitorozó - leírás - rövidebb.docx
│   └── Környezeti monitorozó - leírás -ver2.docx
├── firmware/
│   └── environment-monitoring/         # STM32CubeIDE projekt (NUCLEO-L452RE)
├── gui/
│   ├── gui-ver6.py                     # PySide6 alapú PC-s grafikus felület
│   └── requirements.txt                # Python függőségek
└── README.md
```

## Használat

### 1. Firmware (STM32CubeIDE)

1. Nyisd meg az **STM32CubeIDE**-t, majd importáld a `firmware/environment-monitoring` mappát (*File → Open Projects from File System...*).
2. Fordítsd le a projektet, és töltsd fel a **NUCLEO-L452RE** kártyára.

### 2. PC-s grafikus program (Python GUI)

Python 3.10+ ajánlott. A függőségek telepítése és az alkalmazás indítása:

```bash
pip install -r gui/requirements.txt
python gui/gui-ver6.py
```

Csatlakozás után a program automatikusan szinkronizálja a mikrovezérlő RTC óráját a PC helyi idejével (`TIME` parancs), majd elindítható a mérés vagy lekérhető a flash memória tartalma.

## Soros kommunikációs parancsok (USART2, 115200 baud)

| Parancs | Feladat | Válasz |
| --- | --- | --- |
| `TIME <s>` | RTC óra beállítása (helyi epoch másodperc) | `OK` |
| `START <maszk> <ms> <s> <mód>` | Mérés indítása (mennyiségmaszk, időköz, időtartam, flash mód) | `OK`, `D,...`, `END` |
| `STOP` | Futó mérés leállítása | `END` |
| `INFO` | Külső flash állapotának lekérdezése | `FINFO,...` |
| `DUMP` / `PAGE <i>` | Teljes flash napló / adott lap kiolvasása | `FBEGIN`, `P,...`, `FEND` |
| `ERASE` | Külső flash törlése | `EPROG,...`, `ERASED` |

## Dokumentáció

A részletes leírások és a bemutató diák a [`doc/`](doc/) mappában találhatók:

- [Környezeti monitorozó - leírás - ver2.docx](<doc/Környezeti monitorozó - leírás -ver2.docx>)
- [Környezeti monitorozó - leírás - rövidebb.docx](<doc/Környezeti monitorozó - leírás - rövidebb.docx>)
- [Környezeti monitorozó - bemutató - ver2.pptx.pdf](<doc/Környezeti monitorozó - bemutató - ver2.pptx.pdf>)
- [Környezeti monitorozó - bemutató - ver2.pptx](<doc/Környezeti monitorozó - bemutató - ver2.pptx>)
- [AI használat.docx](<doc/AI használat.docx>)

## Fejlesztők

<!-- Írd át a neveket és a GitHub felhasználóneveket a saját adataitokra! -->
- **Bánhidi Dominik**    – [@github-felhasznalonev1]
- **Ilonczai András**    – 
- **Nagy Kristóf Antal** – [@github-felhasznalonev3](https://github.com/Kristof1273)
- **Soczó Levente**      – [@github-felhasznalonev4]
