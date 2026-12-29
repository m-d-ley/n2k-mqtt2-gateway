# NMEA2000 Gateway (ESP32)

Firmware fuer ESP32 mit CAN-Transceiver VP230 (SN65HVD230, 3,3 V, nicht isoliert).

## Funktionen

- Passiver CAN-Empfang (250 kbit/s, Listen-Only), Fast-Packet-Reassemblierung
- Alle PGNs als JSON (Rohdaten als Hex), typisierte Dekodierung gaengiger PGNs
- MQTT und MQTTS (CA-Zertifikat oder unsicher ohne Pruefung)
- SD-Log als CSV ueber SPI, Download im Webinterface
- GPIO: digital_in, digital_out, analog_in (mV), pulse (Hz), ds18b20 (1-Wire)
- CAN- und SD-Pins sowie Sensorpins im Webinterface, mit Validierung und Pinuebersicht
- Access-Point-Fallback zur Erstkonfiguration

## Erstkonfiguration

1. Nach dem Start versucht das Gateway 30 Sekunden lang, sich mit dem konfigurierten WLAN zu verbinden.
2. Gelingt das nicht, startet ein Access Point:
   - SSID: `N2K-Gateway-XXXX` (XXXX = letzte 4 Stellen der MAC)
   - Passwort: `n2k-setup` (in `AP_PASS` in `src/main.cpp` aenderbar)
   - Webinterface: `http://192.168.4.1/`
3. Nach dem Speichern startet das Gateway neu. Verbindet es sich mit dem WLAN, wird der Access Point beendet.

Der Access Point ist bewusst ein Fallback. Sobald das WLAN verbunden ist, ist er aus.

## Flashen

Build mit `pio run`. Dabei entsteht zusaetzlich ein Gesamtabbild:

- `.pio/build/esp32dev/merged-firmware.bin`: alle Teile fuer Flash bei Adresse 0x0
- Einzeldateien: Bootloader (0x1000), Partitionstabelle (0x8000), boot_app0 (0xe000), Firmware (0x10000)

Flashen mit PlatformIO: `pio run -t upload`

Flashen mit esptool (ohne PlatformIO):

    esptool.py --chip esp32 --port <PORT> write_flash 0x0 merged-firmware.bin

Die Partitionstabelle `partitions.csv` enthaelt eine 3 MB grosse App und eine 960 KB grosse LittleFS-Partition fuer die Konfiguration. Ein Gesamtabbild ist nur mit dieser Tabelle lauffaehig.

## Verdrahtung Standard

| Funktion | ESP32 |
|---|---|
| VP230 TXD (CTX) | GPIO 21 |
| VP230 RXD (CRX) | GPIO 22 |
| VP230 VCC | 3V3 |
| VP230 GND | GND |
| VP230 Rs | GND |
| VP230 CANH / CANL | NMEA2000-Bus |
| SD CS | GPIO 5 |
| SD SCK | GPIO 18 |
| SD MISO | GPIO 19 |
| SD MOSI | GPIO 23 |

## MQTT-Topics (Praefix standardmaessig `n2k`)

| Topic | Inhalt |
|---|---|
| `n2k/status` | `online` / `offline` (retained, Last-Will) |
| `n2k/pgn/<PGN>/<Quelle>` | JSON mit `fields` oder `raw` |
| `n2k/sensor/<Name>` | JSON mit `value`, `unit`, `ts` |
| `n2k/out/<Name>/set` | Eingang: `1`/`0`, `on`/`off`, `true`/`false` |
| `n2k/out/<Name>/state` | Ausgangszustand (retained) |

## Hinweise

- Analogeingaenge: GPIO 32 bis 36 und 39 (ADC1), bei aktivem WLAN.
- DS18B20: 4,7 kOhm Pull-up an der Datenleitung.
- Die Web-Oberflaeche hat keine Anmeldung. Access Point und Webinterface nur in vertrauenswuerdigen Umgebungen betreiben.
- Die Firmware ist nicht am Geraet getestet. Vor dem Anschluss an ein Bordnetz zuerst nur den CAN-Empfang pruefen.
