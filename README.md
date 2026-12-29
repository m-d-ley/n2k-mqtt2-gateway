# NMEA2000 Gateway (ESP32)

Firmware fuer ESP32 mit CAN-Transceiver VP230 (SN65HVD230, 3,3 V, nicht isoliert).

## Funktionen

- Passiver CAN-Empfang (250 kbit/s, Listen-Only), Fast-Packet-Reassemblierung
- Alle PGNs als JSON (Rohdaten als Hex), typisierte Dekodierung fuer gaengige PGNs
- MQTT und MQTTS (CA-Zertifikat oder unsicher ohne Pruefung)
- SD-Log als CSV ueber SPI, Download im Webinterface
- GPIO: digital_in, digital_out (Ausgang, per Web/REST/MQTT), analog_in (mV), pulse (Hz), ds18b20 (1-Wire)
- Pinbelegung von CAN, SD und Sensoren im Webinterface, mit Validierung und Pinuebersicht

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

## Build und Upload

1. PlatformIO installieren, Projektordner oeffnen.
2. `pio run -t upload`
3. Seriellen Monitor (115200 Baud) oeffnen, IP-Adresse ablesen.
4. Webinterface unter `http://<IP>/` aufrufen, WLAN und MQTT eintragen, Pins pruefen, speichern.

Beim ersten Start ohne WLAN-Zugangsdaten laeuft das Gateway nur mit CAN und Sensoren; Konfiguration ueber das Webinterface ist nach WLAN-Verbindung moeglich.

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
- Die Web-Oberflaeche hat keine Anmeldung. Nur in vertrauenswuerdigen Netzen betreiben.
- Die Firmware ist nicht am Geraet getestet. Vor dem Anschluss an ein Bordnetz zuerst nur den CAN-Empfang pruefen.
