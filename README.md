# Rocket Datalogger PCB

Lightweight carrier PCB for an Estes egg-rocket datalogger.

## Hardware

- Arduino Nano 33 BLE Sense Rev2
- Adafruit RFM95W LoRa breakout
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
- DIO0 → D2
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

## Manufacturing status

Rev 4.3 was released to JLCPCB for a 5-piece prototype build after KiCad DRC reached 0 errors and 0 unconnected pads. The remaining DRC findings were non-electrical custom-footprint/silkscreen warnings.

The `manufacturing/` folder contains the Gerber + drill package used for fabrication. The `hardware/` folder contains the editable KiCad PCB source. The `docs/` folder contains the BOM and final DRC report.
