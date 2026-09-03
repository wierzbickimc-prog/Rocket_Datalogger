# Rocket Datalogger PCB

Lightweight carrier PCB for an Estes egg-rocket datalogger.

## Hardware

- Arduino Nano 33 BLE Sense Rev2
- Adafruit RFM95W LoRa breakout, Product 3072
- Goouuu Tech GT-U7 GPS
- Pololu D24V10F5 5 V / 1 A buck regulator
- 7.4 V 400 mAh 2S LiPo with 3-pin JST-XH balance connector
- ~78 mm wire whip antenna for 915 MHz LoRa

## Electrical connections

### RFM95W → Nano

- NSS / CS → D10
- MOSI → D11
- MISO → D12
- SCK → D13
- RST → D9
- DIO0 / G0 → D2
- VIN → 5 V buck output
- GND → GND

### GT-U7 → Nano

- TXD → D0 / Serial1 RX
- RXD → D1 / Serial1 TX
- VCC → Nano 3.3 V
- GND → GND
- PPS → not connected

### Power

- 2S battery BAT+ → Nano VIN and buck VIN
- 2S battery GND → common GND
- Battery center balance tap → not connected on the carrier PCB
- Buck 5 V output → RFM95W VIN

## PCB

- 2 layers
- 0.8 mm FR-4
- 1 oz copper
- Shaped lightweight outline
- ~31 mm maximum width × ~110 mm length
- Socketed/removable Nano, LoRa, GPS, and regulator modules

## Revision status

### Rev 5 — current fabrication candidate
Rev 5 corrects the physical footprint for the Adafruit RFM95W Product 3072 breakout using Adafruit's official EagleCAD board geometry. The actual breakout has a 9-pin row (VIN, GND, EN, G0, SCK, MISO, MOSI, CS, RST) and a separate 5-pin G1–G5 row. The 5-pin row is electrically unused in this project and is optional for mechanical retention.

Rev 5 custom geometric preflight: 0 modeled copper/edge violations and 0 modeled unconnected used pads. **KiCad native DRC must still be run before Rev 5 Gerber release.**

### Rev 4.3 — OBSOLETE / DO NOT RE-FABRICATE
Rev 4.3 passed electrical DRC but used an incorrect physical RFM95W carrier footprint (two side rows rather than the actual Adafruit header geometry). The five Rev 4.3 prototype PCBs are therefore not suitable for direct plug-in mounting of the actual RFM95W breakout.

The `hardware/` folder contains editable KiCad sources. The `docs/` folder contains BOM and validation documentation.
