/*
 * ============================================================
 * BASE STATION  (v7 — Arduino Nano 33 BLE)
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
 *   The Nano 33 BLE runs at 3.3 V logic, eliminating level-
 *   shifting hardware required between a 5 V Uno and the 3.3 V
 *   RFM95. All SPI lines connect directly. Hardware Serial1 is
 *   also available for GPS, avoiding SoftwareSerial entirely.
 * ──────────────────────────────────────────────────────────────
 *
 * BLE ARCHITECTURE — CUSTOM CHARACTERISTIC (not Nordic UART):
 *   This firmware uses a dedicated Flight Navigation BLE Service
 *   with a single notify+read characteristic. Data is packed as
 *   a comma-separated UTF-8 string, easily decoded by nRF Connect
 *   (UTF-8 view) and the Flight Tracker iOS app.
 *
 *   Service UUID  : A1B2C3D4-0000-1000-8000-00805F9B3401
 *   Nav Char UUID : A1B2C3D4-0000-1000-8000-00805F9B3402
 *
 *   Characteristic value format (CSV, ~80 bytes):
 *     baseLat,baseLon,logLat,logLon,distMetres,bearingDeg,steps,cardinal,AGL,logHdg,RSSI
 *
 *   Example:
 *     37.774900,-122.419400,37.775900,-122.418800,134.5,47.2,176,NE,18.3,274.0,-95
 *
 * HOW TO READ IN nRF Connect:
 *   1. Power on base station → red LED (advertising)
 *   2. Open nRF Connect → Scan → tap "FlightBase" → Connect
 *   3. Expand "Unknown Service" (UUID A1B2C3D4…3401)
 *   4. Tap the down-arrow ⬇ next to the characteristic (…3402)
 *      to enable notifications
 *   5. Tap the three-dot menu on the characteristic → select
 *      "Show as UTF-8" to see human-readable CSV
 *   6. Value updates every 1 second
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

// ─── BLE Custom Flight Navigation Service ─────────────────────
/*
 * A custom 128-bit UUID service with one notify+read characteristic.
 * The characteristic holds a comma-separated UTF-8 string that can
 * be read by nRF Connect ("Show as UTF-8" option) and parsed by the
 * Flight Tracker iOS app.
 *
 * No Nordic UART Service is used — the UART NUS pattern requires a
 * serial-terminal app and sends fragmented 20-byte chunks. Using a
 * single larger characteristic is simpler, more reliable, and allows
 * the iOS MTU negotiation to deliver the full payload in one ATT PDU.
 */
#define FLIGHT_SERVICE_UUID  "A1B2C3D4-0000-1000-8000-00805F9B3401"
#define NAV_CHAR_UUID        "A1B2C3D4-0000-1000-8000-00805F9B3402"

// 128 bytes is sufficient for the full CSV; iOS negotiates ~182-byte MTU,
// so the entire payload arrives in a single notification packet.
#define NAV_CHAR_MAX  128

BLEService        flightService(FLIGHT_SERVICE_UUID);
BLECharacteristic navChar(NAV_CHAR_UUID, BLERead | BLENotify, NAV_CHAR_MAX);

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

// ─── BLE Navigation Update ────────────────────────────────────
/*
 * Builds a single CSV string containing all telemetry and navigation
 * data, then writes it to the navChar characteristic as one atomic
 * BLE notification. iOS Core Bluetooth delivers this in a single
 * didUpdateValueFor callback — no reassembly needed.
 *
 * CSV field order:
 *   [0]  baseLat     — base station latitude  (6 decimal places)
 *   [1]  baseLon     — base station longitude (6 decimal places)
 *   [2]  logLat      — logger latitude        (6 decimal places)
 *   [3]  logLon      — logger longitude       (6 decimal places)
 *   [4]  distMetres  — ground distance in metres
 *   [5]  bearingDeg  — bearing base→logger (0-360°)
 *   [6]  steps       — estimated walking steps
 *   [7]  cardinal    — 8-point cardinal direction string
 *   [8]  AGL         — barometric altitude above ground (metres)
 *   [9]  logHdg      — logger magnetic heading (degrees)
 *   [10] RSSI        — last LoRa packet RSSI (dBm, negative integer)
 */
void sendBLENavigation() {
    if (!BLE.connected()) return;

    char csv[NAV_CHAR_MAX];

    if (baseGPSValid && packetRcvd) {
        float distKm  = haversineKm(baseLat, baseLon, rLat, rLon);
        float distM   = distKm * 1000.0f;
        float bearing = bearingDeg(baseLat, baseLon, rLat, rLon);
        long  steps   = (long)(distM / STEP_LENGTH_M + 0.5f);

        snprintf(csv, sizeof(csv),
            "%.6f,%.6f,%.6f,%.6f,%.1f,%.1f,%ld,%s,%.1f,%.1f,%d",
            (double)baseLat, (double)baseLon,
            (double)rLat,    (double)rLon,
            (double)distM,   (double)bearing,
            steps,           toCardinal(bearing),
            (double)rBaroAGL,(double)rYaw,
            rRSSI);
    } else {
        // Send what we have — zeros for unavailable fields
        snprintf(csv, sizeof(csv),
            "%.6f,%.6f,%.6f,%.6f,0.0,0.0,0,N,0.0,0.0,%d",
            (double)baseLat, (double)baseLon,
            (double)rLat,    (double)rLon,
            rRSSI);
    }

    navChar.writeValue((const uint8_t*)csv, strlen(csv));
    Serial.println(F("[BLE TX sent]"));
}

// ─── USB Serial Full Telemetry Print ─────────────────────────
void printFlightData() {
#if 0 // Set to 1 to print in CSV format
Serial.print(millis());Serial.print(" , ");
Serial.print(rLat,6);Serial.print(" , "); 
Serial.print(rLon,6);Serial.print(" , ");
Serial.print(rBaroAGL,2);Serial.print(" , ");
Serial.print(rPitch,1);Serial.print(" , ");
Serial.print(rRoll,1);Serial.print(" , ");
Serial.print(rYaw,1);Serial.print(" , ");
Serial.print(toCardinal(rYaw));Serial.print(" , ");
Serial.print(rSats);Serial.print(" , ");
Serial.println(rRSSI);
#endif

#if 1 // Set to 1 to print in human format   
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
    Serial.println(F("===== BASE STATION v7 (Nano 33 BLE) ====="));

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

    // ── BLE Custom Flight Navigation Service ────────────────
    if (!BLE.begin()) {
        Serial.println(F("ERROR: BLE init failed! Check ArduinoBLE library is installed."));
        while (true) delay(100);
    }

    BLE.setLocalName("FlightBase");
    BLE.setDeviceName("FlightBase");
    BLE.setAdvertisedService(flightService);

    // Add navigation characteristic to service
    flightService.addCharacteristic(navChar);

    // Register service and start advertising
    BLE.addService(flightService);
    BLE.advertise();

    Serial.println(F("BLE OK: Advertising as 'FlightBase'"));
    Serial.println(F("  Service UUID : A1B2C3D4-0000-1000-8000-00805F9B3401"));
    Serial.println(F("  Nav Char UUID: A1B2C3D4-0000-1000-8000-00805F9B3402"));
    Serial.println(F("  nRF Connect : connect → expand service → enable notify → Show as UTF-8"));
    Serial.println(F("  Flight Tracker iOS app auto-discovers and parses characteristic"));
    Serial.println();
    Serial.println(F("USB: full telemetry at 115200 baud"));
    Serial.println(F("BLE: CSV navigation characteristic at 1 Hz"));
    Serial.println(F("────────────────────────────────────────────────────────────"));
}

// ─── Loop ────────────────────────────────────────────────────
void loop() {
    // ── 1) Service BLE stack (must be called regularly) ──────
    // BLE.poll() processes BLE events: connections, disconnections,
    // incoming central reads, and notification acknowledgements.
    BLE.poll();

    // Indicate BLE connection status on the Nano 33 BLE RGB LED.
    // LEDR/LEDG/LEDB are active-low (LOW = on, HIGH = off).
    // Green = BLE connected, Red = advertising/not connected.
    // Note: LED_BUILTIN (D13) shares the SCK line used by SPI/LoRa;
    // always use the RGB LEDs on the Nano 33 BLE to avoid conflict.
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
