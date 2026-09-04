# Rocket Logger Rev 5.2

Rev 5.2 adds assembly-oriented silkscreen annotations to Rev 5 without changing the electrical routing.

Front/module side labels identify:
- LoRa location and antenna end
- LoRa upper unused GPIO row and lower pin order
- Arduino location and USB/nose orientation
- GPS location, header orientation, and pin order
- Battery/tail orientation

Back side labels identify the Pololu 5 V regulator mounting area and pin order.

Run KiCad DRC before fabrication. Any new findings should be silkscreen-only; copper was not intentionally changed.
