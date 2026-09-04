# Rocket Logger Rev 5 — Assembly BOM

## Modules
- 1 × Arduino Nano 33 BLE Sense Rev2
- 1 × Adafruit RFM95W LoRa breakout, Product 3072
- 1 × Goouuu Tech GT-U7 GPS
- 1 × Pololu D24V10F5 5 V / 1 A buck regulator
- 1 × 7.4 V 400 mAh 2S LiPo

## Carrier-board connectors
- 2 × 1×15, 2.54 mm low-profile female socket strips — Nano
- 1 × 1×9, 2.54 mm low-profile female socket strip — RFM95W VIN..RST row (required)
- 1 × 1×5, 2.54 mm low-profile female socket strip — RFM95W G1..G5 row (optional mechanical support only)
- 1 × 1×5, 2.54 mm low-profile female socket strip — GT-U7
- 1 × 1×5, 2.54 mm low-profile female socket strip — Pololu regulator
- 1 × JST XH 3-pin vertical through-hole PCB header (B3B-XH-A or compatible)

## Other
- ~78 mm lightweight wire for the 915 MHz LoRa whip antenna
- Male 2.54 mm breakaway header only where a module does not already have pins installed

## RFM95W note
All electrically required RFM95W pins are on the 9-pin row:
VIN, GND, EN, G0, SCK, MISO, MOSI, CS, RST.
EN is unused. G1-G5 are unused electrically.
