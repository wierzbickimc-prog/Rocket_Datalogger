/*
 * ============================================================
 * BASE STATION  (v2 — SF9, Barometric Altitude Telemetry)
 * Hardware: Arduino Uno R3 + GT-U7 GPS + RFM95 LoRa
 * ============================================================
 *
 * Required Libraries (install via Arduino Library Manager):
 *   - TinyGPS++     (GPS NMEA parsing)
 *   - LoRa          (Sandeepmistry Arduino-LoRa — NOT RadioHead)
 *
 * ──────────────────────────────────────────────────────────────
 * SERIAL OUTPUTS
 *
 *  PRIMARY   — USB Serial (Serial) at 115200 baud
 *              Displays all received flight logger telemetry.
 *              Open Arduino Serial Monitor and set to 115200 baud.
 *
 *  SECONDARY — SoftwareSerial pin D7 (TX) at 4800 baud
 *              Displays ground distance, slant range, bearing,
 *              and altitude above base reported by the logger.
 *              Connect a USB-to-TTL adapter RX to Uno D7 and open
 *              a second terminal at 4800 baud.
 * ──────────────────────────────────────────────────────────────
 *
 * Pin Connections:
 *   RFM95 LoRa:
 *     NSS  -> D10  (LEVEL SHIFT: 5V→3.3V required)
 *     MOSI -> D11  (LEVEL SHIFT: 5V→3.3V required)
 *     MISO -> D12  (3.3V output from RFM95, safe for Uno input)
 *     SCK  -> D13  (LEVEL SHIFT: 5V→3.3V required)
 *     RST  -> D9   (LEVEL SHIFT: 5V→3.3V required)
 *     DIO0 -> D2   (3.3V output from RFM95, safe for Uno input)
 *     VCC  -> 3.3V (External 3.3V LDO recommended — see guide)
 *     GND  -> GND
 *
 *   GT-U7 GPS:
 *     TX   -> D4   (SoftwareSerial GPS_RX — 3.3V safe)
 *     RX   -> D5   (SoftwareSerial GPS_TX — add 1k series resistor)
 *     VCC  -> 5V
 *     GND  -> GND
 *
 *   Secondary serial output:
 *     D7 (TX) -> USB-TTL adapter RX (open at 4800 baud)
 *     D6 (RX) -> unused, leave unconnected
 *
 * LoRa Configuration (MUST MATCH FLIGHT LOGGER):
 *   Frequency       : 915 MHz (USA)
 *   Spreading Factor: SF9
 *   Bandwidth       : 125 kHz
 *   Coding Rate     : 4/5
 *   CRC             : Enabled
 *
 * Received Packet Format (8 CSV fields from flight logger):
 *   LAT,LON,BARO_AGL,PITCH,ROLL,YAW,SPEED_KMH,SATELLITES
 *
 * Where BARO_AGL = barometric altitude above launch base (metres),
 * derived from the LPS22HB sensor on the Nano 33 BLE Sense.
 * GPS altitude is NOT included in the telemetry.
 */

#include <SPI.h>
#include <LoRa.h>
#include <TinyGPS++.h>
#include <SoftwareSerial.h>
#include <math.h>

// ─── LoRa Pins ───────────────────────────────────────────────
#define LORA_SS_PIN    10
#define LORA_RST_PIN    9
#define LORA_DIO0_PIN   2
#define LORA_FREQUENCY  915E6   // Must match flight logger

// ─── GPS SoftwareSerial ──────────────────────────────────────
#define GPS_RX_PIN   4   // Connect to GT-U7 TX
#define GPS_TX_PIN   5   // Connect to GT-U7 RX
#define GPS_BAUD     9600
SoftwareSerial gpsSerial(GPS_RX_PIN, GPS_TX_PIN);
TinyGPSPlus    baseGPS;

// ─── Secondary Serial (distance/bearing output at 4800 baud) ─
// D6 = RX (not used as input, leave unconnected)
// D7 = TX → connect to USB-TTL RX
#define SEC_RX_PIN  6
#define SEC_TX_PIN  7
#define SEC_BAUD    4800
SoftwareSerial secSerial(SEC_RX_PIN, SEC_TX_PIN);

// ─── Base Station State ───────────────────────────────────────
float  baseLat      = 0.0f;
float  baseLon      = 0.0f;
float  baseAltMSL   = 0.0f;   // GPS altitude of base station (metres)
bool   baseGPSValid = false;

// ─── Received Packet State ────────────────────────────────────
// Packet: LAT,LON,BARO_AGL,PITCH,ROLL,YAW,SPEED,SATS  (8 fields)
float  rLat     = 0.0f;
float  rLon     = 0.0f;
float  rBaroAGL = 0.0f;   // Altitude above logger's launch base (m), from LPS22HB
float  rPitch   = 0.0f;
float  rRoll    = 0.0f;
float  rYaw     = 0.0f;
float  rSpeed   = 0.0f;
int    rSats    = 0;
int    rRSSI    = 0;
bool   packetRcvd = false;
unsigned long lastPacketMs = 0;

// ─── Timing ──────────────────────────────────────────────────
// Report distance/bearing at 1 Hz (less often than 2 Hz packet rate).
// The secondary SoftwareSerial is slow at 4800 baud; 1 Hz keeps its
// transmit time well within budget.
#define SECONDARY_INTERVAL_MS  1000
unsigned long lastSecondaryTx = 0;

// ─── Earth Constants ─────────────────────────────────────────
#define EARTH_RADIUS_KM  6371.0f

// ─── Haversine Distance ───────────────────────────────────────
/*
 * Great-circle distance between two WGS-84 lat/lon pairs (kilometres).
 *
 *   a = sin²(Δlat/2) + cos(lat1)·cos(lat2)·sin²(Δlon/2)
 *   c = 2·atan2(√a, √(1−a))
 *   d = R · c
 *
 * The atan2 form (vs. asin) provides numerical stability at all distances.
 */
float haversineKm(float lat1, float lon1, float lat2, float lon2) {
    float dLat = (lat2 - lat1) * DEG_TO_RAD;
    float dLon = (lon2 - lon1) * DEG_TO_RAD;
    float rl1  = lat1 * DEG_TO_RAD;
    float rl2  = lat2 * DEG_TO_RAD;

    float a = sinf(dLat * 0.5f) * sinf(dLat * 0.5f)
            + cosf(rl1) * cosf(rl2)
            * sinf(dLon * 0.5f) * sinf(dLon * 0.5f);
    float c = 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
    return EARTH_RADIUS_KM * c;
}

// ─── Forward Azimuth (Bearing) ────────────────────────────────
/*
 * Compass bearing from point 1 to point 2, clockwise from true north.
 *
 *   y = sin(Δlon)·cos(lat2)
 *   x = cos(lat1)·sin(lat2) − sin(lat1)·cos(lat2)·cos(Δlon)
 *   θ = atan2(y, x)  → normalised to [0, 360°)
 */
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

// ─── CSV Packet Parser ────────────────────────────────────────
/*
 * Parses the 8-field CSV from the flight logger:
 *   LAT,LON,BARO_AGL,PITCH,ROLL,YAW,SPEED,SATS
 * Returns true if all 8 fields were successfully parsed.
 */
bool parsePacket(const String& raw) {
    float vals[8] = {0};
    String s = raw;

    for (int i = 0; i < 8; i++) {
        int comma = s.indexOf(',');
        String token = (comma >= 0) ? s.substring(0, comma) : s;
        vals[i] = token.toFloat();
        if (comma < 0 && i < 7) return false; // fewer than 8 fields
        s = s.substring(comma + 1);
    }

    rLat     = vals[0];
    rLon     = vals[1];
    rBaroAGL = vals[2];
    rPitch   = vals[3];
    rRoll    = vals[4];
    rYaw     = vals[5];
    rSpeed   = vals[6];
    rSats    = (int)vals[7];
    return true;
}

// ─── Setup ───────────────────────────────────────────────────
void setup() {
    // Primary: USB serial at 115200 baud for full telemetry display
    Serial.begin(115200);
    while (!Serial) delay(10);

    Serial.println(F("===== BASE STATION v2 ====="));
    Serial.println(F("Primary   (USB Serial)  : 115200 baud — flight logger telemetry"));
    Serial.println(F("Secondary (D7 → TTL RX) :   4800 baud — distance/bearing"));
    Serial.println(F("LoRa: SF9, 125 kHz, 915 MHz — expecting ~2 pkt/s from logger"));
    Serial.println();

    // Secondary: distance/bearing channel at 4800 baud
    secSerial.begin(SEC_BAUD);
    secSerial.println(F("BASE STATION — Distance/Bearing output @ 4800 baud"));
    secSerial.println(F("Waiting for GPS fix and first LoRa packet..."));

    // GPS on SoftwareSerial D4/D5
    gpsSerial.begin(GPS_BAUD);

    // LoRa — settings must exactly match flight logger
    LoRa.setPins(LORA_SS_PIN, LORA_RST_PIN, LORA_DIO0_PIN);
    if (!LoRa.begin(LORA_FREQUENCY)) {
        Serial.println(F("ERROR: LoRa init failed! Check SPI wiring and level shifting."));
        while (true) delay(100);
    }

    LoRa.setSpreadingFactor(9);    // Must match flight logger (SF9)
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    LoRa.enableCrc();

    Serial.println(F("LoRa OK: SF9, 125 kHz, 915 MHz — listening..."));
    Serial.println();
    Serial.println(F("Fields: LAT | LON | BARO_AGL(m) | PITCH | ROLL | YAW | SPEED(km/h) | SATS | RSSI | Age(ms)"));
    Serial.println(F("────────────────────────────────────────────────────────────────────────────────────────────"));
}

// ─── Loop ────────────────────────────────────────────────────
void loop() {
    // ── 1) Feed GPS to TinyGPS++ ────────────────────────────
    // SoftwareSerial can only receive on one port at a time.
    // Poll in small bursts so LoRa checking is not blocked.
    if (gpsSerial.available()) {
        while (gpsSerial.available()) {
            baseGPS.encode(gpsSerial.read());
        }
    }

    if (baseGPS.location.isValid() && baseGPS.location.age() < 2000) {
        baseLat      = (float)baseGPS.location.lat();
        baseLon      = (float)baseGPS.location.lng();
        baseGPSValid = true;
        if (baseGPS.altitude.isValid()) {
            baseAltMSL = (float)baseGPS.altitude.meters();
        }
    }

    // ── 2) Check for incoming LoRa packet ────────────────────
    int packetSize = LoRa.parsePacket();
    if (packetSize > 0) {
        String payload = "";
        payload.reserve(packetSize + 4);
        while (LoRa.available()) {
            payload += (char)LoRa.read();
        }
        rRSSI = LoRa.packetRssi();

        if (parsePacket(payload)) {
            packetRcvd  = true;
            lastPacketMs = millis();
            printFlightData();
        } else {
            Serial.print(F("WARN: Malformed packet ("));
            Serial.print(payload.length());
            Serial.print(F(" bytes): "));
            Serial.println(payload);
        }
    }

    // ── 3) Output distance/bearing on secondary serial ───────
    unsigned long now = millis();
    if (packetRcvd && baseGPSValid && (now - lastSecondaryTx >= SECONDARY_INTERVAL_MS)) {
        lastSecondaryTx = now;
        printDistanceBearing();
    }
}

// ─── Print Telemetry on Primary Serial (115200 baud) ─────────
void printFlightData() {
    unsigned long age = millis() - lastPacketMs;

    Serial.println();
    Serial.println(F("── Flight Logger Telemetry ──────────────────────────────────────"));
    Serial.print  (F("  GPS Position  : "));
    Serial.print  (rLat, 6); Serial.print(F("°  "));
    Serial.print  (rLon, 6); Serial.println(F("°"));

    Serial.print  (F("  Baro AGL      : ")); Serial.print(rBaroAGL, 2); Serial.println(F(" m (above launch base)"));

    Serial.print  (F("  Pitch         : ")); Serial.print(rPitch, 1);   Serial.println(F("°"));
    Serial.print  (F("  Roll          : ")); Serial.print(rRoll, 1);    Serial.println(F("°"));
    Serial.print  (F("  Yaw/Heading   : ")); Serial.print(rYaw, 1);
    Serial.print  (F("° (")); Serial.print(toCardinal(rYaw)); Serial.println(F(")"));

    Serial.print  (F("  GPS Speed     : ")); Serial.print(rSpeed, 1);   Serial.println(F(" km/h"));
    Serial.print  (F("  Satellites    : ")); Serial.println(rSats);
    Serial.print  (F("  RSSI          : ")); Serial.print(rRSSI);       Serial.println(F(" dBm"));
    Serial.print  (F("  Packet age    : ")); Serial.print(age);         Serial.println(F(" ms"));

    if (!baseGPSValid) {
        Serial.println(F("  [Base GPS not yet locked — distance/bearing unavailable]"));
    }
    Serial.println(F("─────────────────────────────────────────────────────────────────"));
}

// ─── Print Distance & Bearing on Secondary Serial (4800 baud) ─
void printDistanceBearing() {
    float distKm  = haversineKm(baseLat, baseLon, rLat, rLon);
    float bearing = bearingDeg (baseLat, baseLon, rLat, rLon);
    float distM   = distKm * 1000.0f;

    // 3-D slant range (horizontal distance + vertical component from Baro AGL)
    // Note: rBaroAGL is AGL above the LOGGER'S launch site, not the base station.
    // For slant range we use it as an approximation of the relative height.
    float slantRangeM = sqrtf(distM * distM + rBaroAGL * rBaroAGL);

    // Elevation angle from base station to aircraft (degrees above horizon)
    float elevAngle = (distM > 1.0f) ? atan2f(rBaroAGL, distM) * RAD_TO_DEG : 0.0f;

    secSerial.println();
    secSerial.println(F("== DISTANCE & BEARING (base → flight logger) =="));

    secSerial.print  (F("  Base GPS      : "));
    secSerial.print  (baseLat, 5); secSerial.print(F(","));
    secSerial.println(baseLon, 5);

    secSerial.print  (F("  Logger GPS    : "));
    secSerial.print  (rLat, 5); secSerial.print(F(","));
    secSerial.println(rLon, 5);

    secSerial.print  (F("  Ground dist   : "));
    if (distKm < 1.0f) {
        secSerial.print(distM, 0); secSerial.println(F(" m"));
    } else {
        secSerial.print(distKm, 3); secSerial.println(F(" km"));
    }

    secSerial.print  (F("  Slant range   : "));
    secSerial.print  (slantRangeM, 0); secSerial.println(F(" m"));

    secSerial.print  (F("  Bearing       : "));
    secSerial.print  (bearing, 1); secSerial.print(F("° ("));
    secSerial.print  (toCardinal(bearing)); secSerial.println(F(")"));

    secSerial.print  (F("  Baro AGL      : "));
    secSerial.print  (rBaroAGL, 1); secSerial.println(F(" m"));

    secSerial.print  (F("  Elevation ang : "));
    secSerial.print  (elevAngle, 1); secSerial.println(F("°"));

    secSerial.println(F("================================================"));

    // Mirror compact summary to primary serial
    Serial.print(F("[DIST] "));
    Serial.print(distKm < 1.0f ? distM : distKm, 1);
    Serial.print(distKm < 1.0f ? F(" m") : F(" km"));
    Serial.print(F("  BRG "));
    Serial.print(bearing, 0); Serial.print(F("° (")); Serial.print(toCardinal(bearing)); Serial.print(F(")"));
    Serial.print(F("  AGL "));    Serial.print(rBaroAGL, 1); Serial.print(F(" m"));
    Serial.print(F("  Elev "));   Serial.print(elevAngle, 1); Serial.println(F("°"));
}
