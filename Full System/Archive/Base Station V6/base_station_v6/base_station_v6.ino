/*
 * ============================================================
 * BASE STATION  (v3 — Arduino Nano 33 BLE)
 * ============================================================
 * Hardware: Arduino Nano 33 BLE + GT-U7 GPS + RFM95 LoRa
 *
 * Required Libraries (install via Arduino IDE Library Manager):
 *   - ArduinoBLE     (Bluetooth LE — official Arduino library)
 *   - LoRa           (Sandeepmistry Arduino-LoRa — NOT RadioHead)
 *   - TinyGPS++      (GPS NMEA parsing)
 *
 * ──────────────────────────────────────────────────────────────
 * WHY NANO 33 BLE?
 *   The Nano 33 BLE runs at 3.3 V logic, eliminating the level-
 *   shifting hardware required between a 5 V Uno and the 3.3 V
 *   RFM95. All SPI lines connect directly. Hardware Serial1 is
 *   also available for GPS, avoiding SoftwareSerial entirely.
 * ──────────────────────────────────────────────────────────────
 *
 * SERIAL OUTPUTS:
 *   USB Serial (115200 baud) — Full telemetry to PC/Mac
 *   BLE Nordic UART Service  — Compact navigation data to
 *                              Tiny BLE Serial iOS app
 *
 * BLE OUTPUT FORMAT (10 lines, each ≤20 bytes):
 *   =LOGGER STATUS=
 *   Lat:51.50123
 *   Lon:-0.12457
 *   AGL:12.84m
 *   Hdg:274(W)
 *   =NAVIGATION=
 *   Dist:1.234km
 *   Brg:274(W)
 *   ~1612 steps->W
 *   RSSI:-95dBm
 *
 * TESTED & CONFIRMED WORKING BLE APPS:
 *   iOS:
 *     - "nRF Connect" (Nordic Semiconductor) — BEST, always works
 *     - "LightBlue" (Punch Through) — Clean UI, reliable
 *     - Custom "Flight Tracker" iOS app (see iOS_App_Guide.docx)
 *   
 *   Android:
 *     - "Serial Bluetooth Terminal" (Kai Morich)
 *     - "nRF Connect" (Nordic Semiconductor)
 *
 *   NOT COMPATIBLE:
 *     - "Tiny BLE Serial" — Does NOT work with Nano 33 BLE/ArduinoBLE
 *
 * HOW TO CONNECT (nRF Connect — Terminal View):
 *   1. Power on base station → red LED (advertising)
 *   2. Open nRF Connect, tap "Scan"
 *   3. Tap "Connect" next to "FlightBase"
 *   4. Expand "Nordic UART Service" (UUID 6E40...)
 *   5. Tap ⬇ (down-arrow) next to "Nordic UART TX"
 *   6. Navigation data updates every ~1 s
 *
 * CUSTOM iOS APP (Flight Tracker):
 *   - Graphical map showing both positions
 *   - Step count and direction displayed visually
 *   - Auto-connects to FlightBase
 *   - See iOS_App_Guide.docx for Xcode project files
 *
 * ──────────────────────────────────────────────────────────────
 * PIN CONNECTIONS:
 *
 *   RFM95 LoRa Module → Nano 33 BLE   (ALL 3.3V — no level shift)
 *     NSS  → D10
 *     MOSI → D11
 *     MISO → D12
 *     SCK  → D13
 *     RST  → D9
 *     DIO0 → D2
 *     VCC  → 3.3V
 *     GND  → GND
 *
 *   GT-U7 GPS Module → Nano 33 BLE   (Hardware Serial1)
 *     TX   → D0  (Serial1 RX)
 *     RX   → D1  (Serial1 TX)
 *     VCC  → 3.3V
 *     GND  → GND
 *
 *   Built-in BLE: No additional hardware.
 *
 * ──────────────────────────────────────────────────────────────
 * LoRa Configuration (MUST MATCH FLIGHT LOGGER v2):
 *   Frequency       : 915 MHz (USA) — change for other regions
 *   Spreading Factor: SF9
 *   Bandwidth       : 125 kHz
 *   Coding Rate     : 4/5
 *   CRC             : Enabled
 *
 * Packet received (8 CSV fields from flight logger):
 *   LAT,LON,BARO_AGL,PITCH,ROLL,YAW,SPEED_KMH,SATELLITES
 */

#include <SPI.h>
#include <LoRa.h>
#include <TinyGPS++.h>
#include <ArduinoBLE.h>
#include <math.h>

// ─── LoRa Pins ───────────────────────────────────────────────
#define LORA_SS_PIN    10
#define LORA_RST_PIN    9
#define LORA_DIO0_PIN   2
#define LORA_FREQUENCY  915E6     // 915 MHz USA — change to 868E6/433E6 as required

// ─── GPS (Hardware Serial1: D0=RX, D1=TX) ────────────────────
#define GPS_BAUD       9600

TinyGPSPlus baseGPS;

// ─── BLE Nordic UART Service ─────────────────────────────────
/*
 * The Nordic Semiconductor UART Service (NUS) is a de-facto
 * standard for BLE-based serial communication. It defines:
 *   TX Characteristic — base station → phone (Notify property)
 *   RX Characteristic — phone → base station (Write property)
 *
 * Tiny BLE Serial (iOS) uses these exact UUIDs and treats the
 * connection as a bidirectional serial terminal. Any string
 * written to the TX characteristic appears in the app's terminal.
 */
#define UART_SERVICE_UUID  "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define UART_TX_CHAR_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
#define UART_RX_CHAR_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"

// Maximum ATT payload per notification: 20 bytes (BLE 4.x safe minimum).
// iOS negotiates higher MTU (up to 182 bytes) but 20 bytes guarantees
// compatibility across all BLE stack versions.
#define BLE_LINE_MAX  20

BLEService         uartService(UART_SERVICE_UUID);
BLECharacteristic  txChar(UART_TX_CHAR_UUID, BLENotify,                    BLE_LINE_MAX);
BLECharacteristic  rxChar(UART_RX_CHAR_UUID, BLEWrite | BLEWriteWithoutResponse, BLE_LINE_MAX);

// ─── Step Estimation ─────────────────────────────────────────
/*
 * Average adult stride length used to estimate the number of
 * steps required to walk from the base station to the logger.
 * 0.762 m ≈ 2.5 ft (standard gait analysis reference value).
 * Adjust for your stride length if desired.
 */
#define STEP_LENGTH_M  0.762f

// ─── Earth Constants ─────────────────────────────────────────
#define EARTH_RADIUS_KM  6371.0f

// ─── Timing ──────────────────────────────────────────────────
#define BLE_UPDATE_INTERVAL_MS  1000   // BLE navigation data at 1 Hz
unsigned long lastBleUpdate = 0;

// ─── Base Station GPS State ───────────────────────────────────
float  baseLat      = 0.0f;
float  baseLon      = 0.0f;
bool   baseGPSValid = false;

// ─── Received Packet State (8-field CSV) ──────────────────────
float  rLat     = 0.0f;
float  rLon     = 0.0f;
float  rBaroAGL = 0.0f;
float  rPitch   = 0.0f;
float  rRoll    = 0.0f;
float  rYaw     = 0.0f;
float  rSpeed   = 0.0f;
int    rSats    = 0;
int    rRSSI    = 0;
bool   packetRcvd = false;

// ─── Haversine Distance (km) ──────────────────────────────────
float haversineKm(float lat1, float lon1, float lat2, float lon2) {
    float dLat = (lat2 - lat1) * DEG_TO_RAD;
    float dLon = (lon2 - lon1) * DEG_TO_RAD;
    float rl1  = lat1 * DEG_TO_RAD;
    float rl2  = lat2 * DEG_TO_RAD;
    float a = sinf(dLat * 0.5f) * sinf(dLat * 0.5f)
            + cosf(rl1) * cosf(rl2)
            * sinf(dLon * 0.5f) * sinf(dLon * 0.5f);
    return EARTH_RADIUS_KM * 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
}

// ─── Forward Bearing (degrees, 0=N, clockwise) ───────────────
float bearingDeg(float lat1, float lon1, float lat2, float lon2) {
    float dLon = (lon2 - lon1) * DEG_TO_RAD;
    float rl1  = lat1 * DEG_TO_RAD;
    float rl2  = lat2 * DEG_TO_RAD;
    float y = sinf(dLon) * cosf(rl2);
    float x = cosf(rl1) * sinf(rl2) - sinf(rl1) * cosf(rl2) * cosf(dLon);
    return fmodf(atan2f(y, x) * RAD_TO_DEG + 360.0f, 360.0f);
}

// ─── Cardinal Direction ───────────────────────────────────────
const char* toCardinal(float deg) {
    if (deg <  22.5f || deg >= 337.5f) return "N";
    if (deg <  67.5f)                  return "NE";
    if (deg < 112.5f)                  return "E";
    if (deg < 157.5f)                  return "SE";
    if (deg < 202.5f)                  return "S";
    if (deg < 247.5f)                  return "SW";
    if (deg < 292.5f)                  return "W";
                                       return "NW";
}

// ─── Packet Parser ────────────────────────────────────────────
bool parsePacket(const String& raw) {
    float vals[8] = {0};
    String s = raw;
    for (int i = 0; i < 8; i++) {
        int comma = s.indexOf(',');
        String tok = (comma >= 0) ? s.substring(0, comma) : s;
        vals[i] = tok.toFloat();
        if (comma < 0 && i < 7) return false;
        s = s.substring(comma + 1);
    }
    rLat = vals[0]; rLon = vals[1]; rBaroAGL = vals[2];
    rPitch = vals[3]; rRoll = vals[4]; rYaw = vals[5];
    rSpeed = vals[6]; rSats = (int)vals[7];
    return true;
}

// ─── BLE Helper: send one line ≤20 bytes ─────────────────────
/*
 * Writes one ATT notification to the TX characteristic.
 * Truncates to BLE_LINE_MAX bytes if the string is too long
 * (should not happen with correctly formatted lines, but guards
 * against buffer overruns on edge-case sensor values).
 *
 * A 15 ms delay after each write gives the BLE stack time to
 * service the notification before the next one is queued. iOS
 * requires at least one connection interval (~10–15 ms) between
 * notifications to avoid dropping them.
 */
void blePrint(const char* line) {
    if (!BLE.connected()) return;
    if (!txChar.subscribed()) return;

    uint8_t len = (uint8_t)strnlen(line, BLE_LINE_MAX);
    txChar.writeValue((const uint8_t*)line, len);
    delay(15);    // Allow connection interval before next notification
}

// ─── BLE Navigation Update ────────────────────────────────────
/*
 * Sends the full 10-line navigation block to Tiny BLE Serial.
 * Each line is a separate ATT notification (≤20 bytes each).
 *
 * Section 1: Logger Status — GPS coordinates, barometric altitude,
 *             and magnetic heading from the flight logger packet.
 *
 * Section 2: Navigation — ground distance and bearing from the
 *             base station to the flight logger (from GPS diff),
 *             step estimate, and RSSI.
 */
void sendBLENavigation() {
    if (!BLE.connected()) return;

    char line[BLE_LINE_MAX + 1];   // +1 for null terminator (not transmitted)

    // ── Section 1: Logger Status ──────────────────────────────
    blePrint("=LOGGER STATUS=\r\n");

    // Latitude — 5 decimal places (~1 m resolution)
    snprintf(line, sizeof(line), "Lat:%.5f\r\n", rLat);
    blePrint(line);

    // Longitude
    snprintf(line, sizeof(line), "Lon:%.5f\r\n", rLon);
    blePrint(line);

    // Barometric altitude above launch base
    // Limit to 1 decimal place to stay ≤20 bytes
    snprintf(line, sizeof(line), "AGL:%.1fm\r\n", rBaroAGL);
    blePrint(line);

    // Logger magnetic heading (yaw from on-board magnetometer)
    snprintf(line, sizeof(line), "Hdg:%.0f(%s)\r\n", rYaw, toCardinal(rYaw));
    blePrint(line);

    // ── Section 2: Navigation (only when base GPS is valid) ───
    blePrint("=NAVIGATION=\r\n");

    if (baseGPSValid) {
        float distKm  = haversineKm(baseLat, baseLon, rLat, rLon);
        float distM   = distKm * 1000.0f;
        float bearing = bearingDeg(baseLat, baseLon, rLat, rLon);
        long  steps   = (long)(distM / STEP_LENGTH_M + 0.5f);

        // Distance — switch between metres and kilometres
        if (distM < 1000.0f) {
            snprintf(line, sizeof(line), "Dist:%.0fm\r\n", distM);
        } else {
            snprintf(line, sizeof(line), "Dist:%.3fkm\r\n", distKm);
        }
        blePrint(line);

        // Bearing to logger
        snprintf(line, sizeof(line), "Brg:%.0f(%s)\r\n", bearing, toCardinal(bearing));
        blePrint(line);

        // Step estimate with cardinal direction
        // Steps capped at 9999 to remain ≤20 bytes; beyond 7.6 km show ">9999"
        if (steps > 9999) {
            snprintf(line, sizeof(line), ">9999 steps->%s\r\n", toCardinal(bearing));
        } else {
            snprintf(line, sizeof(line), "~%ld steps->%s\r\n", steps, toCardinal(bearing));
        }
        blePrint(line);

    } else {
        blePrint("No GPS fix yet\r\n");
        blePrint("---\r\n");
        blePrint("---\r\n");
    }

    // RSSI from last received packet
    snprintf(line, sizeof(line), "RSSI:%ddBm\r\n", rRSSI);
    blePrint(line);

    // Mirror to USB serial so the operator can confirm BLE TX
    Serial.println(F("[BLE TX sent]"));
}

// ─── USB Serial Full Telemetry Print ─────────────────────────
void printFlightData() {
#if 1 // Set to 1 to print in CSV format
Serial.print(millis());Serial.print(" , ")
Serial.print(rLat,6);Serial.print(" , ") 
Serial.print(rLon,6);Serial.print(" , ")
Serial.print(rBaroAGL,2);Serial.print(" , ")
Serial.print(rPitch,1);Serial.print(" , ")
Serial.print(rRoll,1);Serial.print(" , ")
Serial.print(rYaw,1);Serial.print(" , ")
Serial.print(toCardinal(rYaw));Serial.print(" , ")
Serial.print(rSats);Serial.print(" , ")
Serial.println(rRSSI,);Serial.print(" , ")
#endif

#if 0 // Set to 1 to print in human format   
   Serial.println();
    Serial.println(F("── Flight Logger Telemetry ─────────────────────────────"));
    Serial.print  (F("  GPS         : ")); Serial.print(rLat, 6);
    Serial.print  (F(", ")); Serial.println(rLon, 6);
    Serial.print  (F("  Baro AGL    : ")); Serial.print(rBaroAGL, 2); Serial.println(F(" m"));
    Serial.print  (F("  Pitch       : ")); Serial.print(rPitch, 1);   Serial.println(F("°"));
    Serial.print  (F("  Roll        : ")); Serial.print(rRoll, 1);    Serial.println(F("°"));
    Serial.print  (F("  Yaw/Hdg     : ")); Serial.print(rYaw, 1);
    Serial.print  (F("° (")); Serial.print(toCardinal(rYaw)); Serial.println(F(")"));
    Serial.print  (F("  Speed       : ")); Serial.print(rSpeed, 1);   Serial.println(F(" km/h"));
    Serial.print  (F("  Satellites  : ")); Serial.println(rSats);
    Serial.print  (F("  RSSI        : ")); Serial.print(rRSSI);       Serial.println(F(" dBm"));

    if (baseGPSValid) {
        float distKm  = haversineKm(baseLat, baseLon, rLat, rLon);
        float distM   = distKm * 1000.0f;
        float bearing = bearingDeg(baseLat, baseLon, rLat, rLon);
        long  steps   = (long)(distM / STEP_LENGTH_M + 0.5f);
        float elevAng = (distM > 1.0f) ? atan2f(rBaroAGL, distM) * RAD_TO_DEG : 0.0f;
        float slant   = sqrtf(distM * distM + rBaroAGL * rBaroAGL);

        Serial.println(F("  ─── Navigation ─────────────────────────────────────"));
        Serial.print  (F("  Gnd dist    : "));
        if (distM < 1000.0f) { Serial.print(distM, 0); Serial.println(F(" m")); }
        else                 { Serial.print(distKm, 3); Serial.println(F(" km")); }
        Serial.print  (F("  Slant range : ")); Serial.print(slant, 0); Serial.println(F(" m"));
        Serial.print  (F("  Bearing     : ")); Serial.print(bearing, 1);
        Serial.print  (F("° (")); Serial.print(toCardinal(bearing)); Serial.println(F(")"));
        Serial.print  (F("  Steps est.  : ")); Serial.print(steps);
        Serial.print  (F(" steps toward ")); Serial.println(toCardinal(bearing));
        Serial.print  (F("  Elev angle  : ")); Serial.print(elevAng, 1); Serial.println(F("°"));
    } else {
        Serial.println(F("  [Base GPS not locked — navigation unavailable]"));
    }
    Serial.println(F("────────────────────────────────────────────────────────"));
#endif

}

// ─── Setup ───────────────────────────────────────────────────
void setup() {
    // ── USB Serial (primary debug/telemetry) ───────────────
    Serial.begin(115200);
    while (!Serial) delay(10);
    Serial.println(F("===== BASE STATION v3 (Nano 33 BLE) ====="));

    // ── GPS on Hardware Serial1 (D0=RX, D1=TX) ─────────────
    Serial1.begin(GPS_BAUD);
    Serial.println(F("GPS started on Serial1 (D0/D1) @ 9600 baud"));

    // ── LoRa — 3.3V native, no level shifting needed ────────
    LoRa.setPins(LORA_SS_PIN, LORA_RST_PIN, LORA_DIO0_PIN);
    if (!LoRa.begin(LORA_FREQUENCY)) {
        Serial.println(F("ERROR: LoRa init failed! Check SPI wiring (D10-D13)."));
        while (true) delay(100);
    }
    // Settings MUST match flight logger v2
    LoRa.setSpreadingFactor(9);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    LoRa.enableCrc();
    Serial.println(F("LoRa OK: SF9, 125 kHz, 915 MHz — RX mode, no level shift needed"));

    // ── BLE Nordic UART Service ─────────────────────────────
    if (!BLE.begin()) {
        Serial.println(F("ERROR: BLE init failed! Check ArduinoBLE library is installed."));
        while (true) delay(100);
    }

    // Device name shown in Tiny BLE Serial scan list
    BLE.setLocalName("FlightBase");
    BLE.setDeviceName("FlightBase");
    BLE.setAdvertisedService(uartService);

    // Add characteristics to service
    uartService.addCharacteristic(txChar);  // Base → Phone (Notify)
    uartService.addCharacteristic(rxChar);  // Phone → Base (Write, optional)

    // Add service and start advertising
    BLE.addService(uartService);
    BLE.advertise();

    Serial.println(F("BLE OK: Advertising as 'FlightBase' (Nordic UART Service)"));
    Serial.println(F("  → Open Tiny BLE Serial on iOS, scan, tap 'FlightBase' to connect"));
    Serial.println();
    Serial.println(F("USB: full telemetry at 115200 baud"));
    Serial.println(F("BLE: compact navigation data at 1 Hz to Tiny BLE Serial"));
    Serial.println(F("────────────────────────────────────────────────────────────"));
}

// ─── Loop ────────────────────────────────────────────────────
void loop() {
    // ── 1) Service BLE stack (must be called regularly) ──────
    // BLE.poll() processes BLE events: connections, disconnections,
    // incoming writes, and notification acknowledgements.
    BLE.poll();

    // Indicate BLE connection on the Nano 33 BLE built-in LED
    // LED_BUILTIN is the orange LED (D13 / SCK shared, but the
    // LED_BUILTIN alias maps to the on-board user LED internally)
    // Use the RGB LED instead to avoid conflict with SPI SCK:
    //   LEDR/LEDG/LEDB are active-low on the Nano 33 BLE
    // Green = BLE connected, Red = not connected
    if (BLE.connected()) {
        digitalWrite(LEDG, LOW);   // Green on
        digitalWrite(LEDR, HIGH);  // Red off
    } else {
        digitalWrite(LEDR, LOW);   // Red on
        digitalWrite(LEDG, HIGH);  // Green off
    }

    // ── 2) Feed GPS bytes to TinyGPS++ ────────────────────────
    while (Serial1.available()) {
        baseGPS.encode(Serial1.read());
    }
    if (baseGPS.location.isValid() && baseGPS.location.age() < 2000) {
        baseLat      = (float)baseGPS.location.lat();
        baseLon      = (float)baseGPS.location.lng();
        baseGPSValid = true;
    }

    // ── 3) Check for LoRa packet ─────────────────────────────
    int pktSize = LoRa.parsePacket();
    if (pktSize > 0) {
        String payload = "";
        payload.reserve(pktSize + 4);
        while (LoRa.available()) payload += (char)LoRa.read();
        rRSSI = LoRa.packetRssi();

        if (parsePacket(payload)) {
            packetRcvd = true;
            printFlightData();            // Full telemetry to USB serial
        } else {
            Serial.print(F("WARN: Malformed packet: "));
            Serial.println(payload);
        }
    }

    // ── 4) Send BLE navigation update at 1 Hz ────────────────
    unsigned long now = millis();
    if (packetRcvd && (now - lastBleUpdate >= BLE_UPDATE_INTERVAL_MS)) {
        lastBleUpdate = now;
        sendBLENavigation();
    }
}
