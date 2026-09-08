/*
 * ============================================================
 * FLIGHT LOGGER  (v2 — Barometric Altitude + 2 Hz LoRa)
 * Hardware: Arduino Nano 33 BLE Sense + GT-U7 GPS + RFM95 LoRa
 * ============================================================
 *
 * Required Libraries (install via Arduino Library Manager):
 *   - Arduino_LSM9DS1    (IMU: accel, gyro, mag  — built-in on Nano 33 BLE Sense)
 *   - Arduino_LPS22HB    (Barometric pressure    — built-in on Nano 33 BLE Sense)
 *   - TinyGPS++          (GPS NMEA parsing)
 *   - LoRa               (Sandeepmistry Arduino-LoRa — NOT RadioHead)
 *
 * NOTE: RadioHead is NOT compatible with the Nano 33 BLE Sense nRF52840.
 *       Always use the Sandeepmistry "LoRa" library.
 *
 * ──────────────────────────────────────────────────────────────
 * ALTITUDE SOURCE
 *   Altitude is derived entirely from the built-in LPS22HB
 *   barometric pressure sensor, NOT from GPS.
 *   - Base pressure is averaged from the first BARO_BASE_SAMPLES
 *     readings after power-on (approx. 2 seconds at 25 Hz ODR).
 *   - All altitude values are reported as metres ABOVE the launch
 *     point (AGL — Above Ground Level at the launch site).
 *   - A 1-Euro adaptive filter smooths the 25 Hz pressure-derived
 *     altitude before transmission.
 *   - GPS is still used for: latitude, longitude, ground speed,
 *     and satellite count.
 * ──────────────────────────────────────────────────────────────
 *
 * LoRa Configuration:
 *   Frequency      : 915 MHz (USA). Change LORA_FREQUENCY for other regions.
 *   Spreading Factor: SF9  — Time-on-Air ~370 ms @ 48-byte payload.
 *                            Max rate ~2.7 pkt/s; we transmit at 2.0 pkt/s (500 ms).
 *                            SF9 still provides ~15 dB more range than SF7.
 *   Bandwidth      : 125 kHz
 *   Coding Rate    : 4/5
 *   TX Power       : 20 dBm
 *
 * Data Packet Format (comma-separated ASCII, 8 fields):
 *   LAT,LON,BARO_AGL,PITCH,ROLL,YAW,SPEED_KMH,SATELLITES
 *
 * Example:
 *   51.501234,-0.124567,12.8,2.4,-1.1,274.5,15.3,8
 *
 * Pin Connections:
 *   RFM95 LoRa:   NSS→D10  MOSI→D11  MISO→D12  SCK→D13  RST→D9  DIO0→D2
 *                 VCC→3.3V  GND→GND
 *   GT-U7 GPS:    TX→D0(Serial1 RX)  RX→D1(Serial1 TX)  VCC→3.3V  GND→GND
 *   IMU + Baro:   Built into Nano 33 BLE Sense (no external wiring)
 *
 * EU Duty-Cycle Note:
 *   In 868 MHz EU regions the 1% duty-cycle rule limits SF9 (370 ms ToA) to
 *   one packet every ~37 seconds on a single channel. For EU use, revert to
 *   SF12 and a 2-second interval, or implement frequency-hopping.
 *   This sketch is configured for 915 MHz (USA, no duty-cycle restriction).
 */

#include <Arduino_LSM9DS1.h>
#include <Arduino_LPS22HB.h>
#include <LoRa.h>
#include <TinyGPS++.h>
#include <SPI.h>

// ─── LoRa Pin Definitions ───────────────────────────────────
#define LORA_SS_PIN       10
#define LORA_RST_PIN       9
#define LORA_DIO0_PIN      2
#define LORA_FREQUENCY     915E6   // 915 MHz (USA). Change to 868E6/433E6 for other regions.

// ─── GPS ─────────────────────────────────────────────────────
#define GPS_BAUD           9600
TinyGPSPlus gps;

// ─── Timing ──────────────────────────────────────────────────
// LoRa TX: 500 ms = 2 packets/second.
// SF9 Time-on-Air for ~48-byte payload ≈ 370 ms, giving ~130 ms processing headroom.
#define LORA_TX_INTERVAL_MS  500

// LPS22HB ODR is 25 Hz (new sample every 40 ms).
// We poll the sensor at this rate to feed the 1-Euro filter at full fidelity.
#define BARO_POLL_INTERVAL_MS 40

unsigned long lastTxTime   = 0;
unsigned long lastBaroTime = 0;
unsigned long lastImuTime  = 0;  // microseconds, for gyro integration dt

// ─── Barometric Base Pressure ────────────────────────────────
// Average the first N pressure samples to establish launch-site base pressure.
// At 25 Hz with N=50, calibration completes in approximately 2 seconds.
#define BARO_BASE_SAMPLES   50

bool    basePressureSet   = false;
float   basePressure      = 1013.25f; // hPa, updated during calibration
float   basePressureSum   = 0.0f;
uint8_t basePressureCount = 0;

// Current filtered altitude above launch base (metres, AGL)
float baroAGL = 0.0f;

// ─── Barometric Altitude Formula ─────────────────────────────
/*
 * Hypsometric / international barometric formula:
 *
 *   h = 44330 * ( 1 - (P / P_ref)^(1/5.255) )
 *     = 44330 * ( 1 - (P / P_ref)^0.1903 )
 *
 * When P_ref is the pressure measured at the launch site (basePressure),
 * h gives the altitude ABOVE THE LAUNCH POINT (AGL), eliminating any
 * need to know the true sea-level pressure or local QNH.
 *
 * Accuracy: ~0.1 m resolution for the LPS22HB's 1/4096 hPa LSB;
 * absolute accuracy limited by temperature compensation (±1 m typical
 * over a moderate temperature range).
 */
inline float pressureToAGL(float pressure_hPa) {
    return 44330.0f * (1.0f - powf(pressure_hPa / basePressure, 0.1903f));
}

// ─── 1-Euro Filter ───────────────────────────────────────────
/*
 * The 1-Euro filter is an adaptive low-pass filter.
 *
 * Key idea: adapt the cutoff frequency based on the speed of change
 * of the signal.
 *   - Signal slow (aircraft on ground, GPS jitter):
 *       low cutoff → heavy smoothing → stable AGL reading
 *   - Signal fast (aircraft climbing or diving quickly):
 *       high cutoff → minimal lag → altitude tracks the real motion
 *
 * Cutoff adaptation formula:
 *   cutoff = minCutoff + beta * |derivative|
 *
 * Parameters:
 *   minCutoff : minimum cutoff frequency (Hz) — controls smoothing at rest
 *   beta      : derivative gain — controls how quickly the cutoff rises
 *   dCutoff   : cutoff for the derivative low-pass filter (typically 1.0 Hz)
 */
class OneEuroFilter {
private:
    float _freq;
    float _minCutoff;
    float _beta;
    float _dCutoff;
    float _xPrev;
    float _dxPrev;
    bool  _initialized;

    float alpha(float cutoff) const {
        float te  = 1.0f / _freq;
        float tau = 1.0f / (2.0f * PI * cutoff);
        return 1.0f / (1.0f + tau / te);
    }

    float lowpass(float x, float xPrev, float a) const {
        return a * x + (1.0f - a) * xPrev;
    }

public:
    OneEuroFilter(float freq, float minCutoff = 0.5f,
                  float beta = 0.0f, float dCutoff = 1.0f)
        : _freq(freq), _minCutoff(minCutoff), _beta(beta),
          _dCutoff(dCutoff), _xPrev(0.0f), _dxPrev(0.0f),
          _initialized(false) {}

    /*
     * filter(x, dt)
     *   x  : new raw sample
     *   dt : elapsed time since last sample in seconds (-1 uses stored _freq)
     * Returns the filtered value.
     */
    float filter(float x, float dt = -1.0f) {
        if (dt > 0.0f && dt < 10.0f) _freq = 1.0f / dt;

        if (!_initialized) {
            _xPrev  = x;
            _dxPrev = 0.0f;
            _initialized = true;
            return x;
        }

        // Estimate derivative (speed of signal change)
        float dx = (x - _xPrev) * _freq;

        // Low-pass the derivative to avoid reacting to single-sample spikes
        float edx = lowpass(dx, _dxPrev, alpha(_dCutoff));

        // Adaptive cutoff: rises proportionally to the signal speed
        float cutoff = _minCutoff + _beta * fabsf(edx);

        // Filter the signal with the adaptive cutoff
        float result = lowpass(x, _xPrev, alpha(cutoff));

        _xPrev  = result;
        _dxPrev = edx;

        return result;
    }

    void reset() { _initialized = false; }
};

/*
 * 1-Euro filter tuned for LPS22HB barometric altitude at 25 Hz:
 *   freq      = 25 Hz  (LPS22HB ODR)
 *   minCutoff = 0.5 Hz  → smooth static reading; reduces ~0.1 m jitter to <0.02 m
 *   beta      = 0.2     → 1 m/s climb rate raises cutoff to ~0.7 Hz (responsive)
 *   dCutoff   = 1.0 Hz  → standard derivative filter
 */
OneEuroFilter baroAltFilter(25.0f, 0.5f, 0.2f, 1.0f);

// ─── Kalman Filter (Orientation) ─────────────────────────────
/*
 * Two-state Kalman filter for pitch and roll:
 *   State: [angle (deg), gyro_bias (deg/s)]
 *
 * PREDICT: Integrate gyroscope (fast, drifts over time)
 * UPDATE:  Correct with accelerometer-derived angle (noisy but absolute)
 *
 * This combination eliminates gyro drift while ignoring short-duration
 * vibration noise in the accelerometer.
 */
class KalmanFilter {
public:
    float Q_angle   = 0.001f;  // How much the true angle can change per second
    float Q_bias    = 0.003f;  // How much the gyro bias can change per second
    float R_measure = 0.03f;   // Noise in the accelerometer-derived angle

    float angle = 0.0f;
    float bias  = 0.0f;
    float P[2][2] = {{0, 0}, {0, 0}};

    float update(float newAngle, float newRate, float dt) {
        // ── PREDICT ──────────────────────────────────────────
        float rate = newRate - bias;
        angle += dt * rate;

        P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
        P[0][1] -= dt * P[1][1];
        P[1][0] -= dt * P[1][1];
        P[1][1] += Q_bias * dt;

        // ── UPDATE ────────────────────────────────────────────
        float S  = P[0][0] + R_measure;
        float K0 = P[0][0] / S;
        float K1 = P[1][0] / S;
        float y  = newAngle - angle;

        angle += K0 * y;
        bias  += K1 * y;

        float P00 = P[0][0], P01 = P[0][1];
        P[0][0] -= K0 * P00;
        P[0][1] -= K0 * P01;
        P[1][0] -= K1 * P00;
        P[1][1] -= K1 * P01;

        return angle;
    }
};

KalmanFilter kalmanPitch;
KalmanFilter kalmanRoll;

// Simple scalar Kalman for magnetometer yaw
class ScalarKalman {
public:
    float Q = 0.1f, R = 0.5f, P = 1.0f, x = 0.0f;
    bool  init = false;

    float update(float z) {
        if (!init) { x = z; init = true; return x; }
        P += Q;
        float K = P / (P + R);
        x += K * (z - x);
        P = (1.0f - K) * P;
        return x;
    }
};

ScalarKalman kalmanYaw;

// ─── Orientation & GPS State ─────────────────────────────────
float pitch = 0.0f, roll  = 0.0f, yaw = 0.0f;
float latDeg = 0.0f, lonDeg = 0.0f;
float speedKmh = 0.0f;
int   satellites = 0;

// ─── Setup ───────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    Serial.println(F("Flight Logger v2 — Barometric Altitude + SF9 + 2 Hz"));

    // ── IMU ────────────────────────────────────────────────
    if (!IMU.begin()) {
        Serial.println(F("ERROR: LSM9DS1 IMU init failed! Check board selection."));
        while (true) delay(100);
    }
    Serial.print(F("IMU OK. Accel rate: "));
    Serial.print(IMU.accelerationSampleRate());
    Serial.println(F(" Hz"));

    // ── Barometric Pressure Sensor ─────────────────────────
    // LPS22HB is built into the Nano 33 BLE Sense.
    // Default ODR after begin() is 25 Hz (one new sample every 40 ms).
    if (!BARO.begin()) {
        Serial.println(F("ERROR: LPS22HB barometer init failed! Check board selection."));
        while (true) delay(100);
    }
    Serial.println(F("Barometer OK. LPS22HB @ 25 Hz ODR"));
    Serial.print  (F("Collecting "));
    Serial.print  (BARO_BASE_SAMPLES);
    Serial.println(F(" base-pressure samples (~2 s)..."));

    // ── LoRa ───────────────────────────────────────────────
    LoRa.setPins(LORA_SS_PIN, LORA_RST_PIN, LORA_DIO0_PIN);
    if (!LoRa.begin(LORA_FREQUENCY)) {
        Serial.println(F("ERROR: LoRa init failed! Check SPI wiring."));
        while (true) delay(100);
    }

    // SF9: Time-on-Air ~370 ms for 48-byte payload → supports 2 Hz TX rate.
    // Provides ~15 dB link-budget advantage over SF7.
    LoRa.setSpreadingFactor(9);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    LoRa.setTxPower(20);
    LoRa.enableCrc();
    Serial.println(F("LoRa OK. SF9, 125 kHz BW, 915 MHz, 20 dBm"));

    // ── GPS ────────────────────────────────────────────────
    Serial1.begin(GPS_BAUD);
    Serial.println(F("GPS serial started (Serial1, D0/D1, 9600 baud)"));
    Serial.println(F(""));
    Serial.println(F("Packet: LAT,LON,BARO_AGL,PITCH,ROLL,YAW,SPEED,SATS"));
    Serial.println(F("─────────────────────────────────────────────────────"));

    lastImuTime  = micros();
    lastBaroTime = millis();
}

// ─── Loop ────────────────────────────────────────────────────
void loop() {
    // ── 1) Feed GPS UART to TinyGPS++ ──────────────────────
    while (Serial1.available()) {
        gps.encode(Serial1.read());
    }
    if (gps.location.isValid() && gps.location.age() < 2000) {
        latDeg     = (float)gps.location.lat();
        lonDeg     = (float)gps.location.lng();
        speedKmh   = (float)gps.speed.kmph();
        satellites = gps.satellites.value();
    }

    // ── 2) Update IMU orientation (runs as fast as data is available) ──
    updateOrientation();

    // ── 3) Poll barometer at 25 Hz ──────────────────────────
    unsigned long now = millis();
    if (now - lastBaroTime >= BARO_POLL_INTERVAL_MS) {
        float dt_baro = (now - lastBaroTime) / 1000.0f;
        lastBaroTime  = now;
        updateBaroAltitude(dt_baro);
    }

    // ── 4) Transmit LoRa packet at 2 Hz (every 500 ms) ──────
    now = millis();
    if (basePressureSet && (now - lastTxTime >= LORA_TX_INTERVAL_MS)) {
        lastTxTime = now;
        sendLoRaPacket();
    }
}

// ─── Barometric Altitude Update ──────────────────────────────
void updateBaroAltitude(float dt) {
    float pressure = BARO.readPressure(); // hPa
    if (pressure <= 0.0f) return;         // Sensor not ready yet

    if (!basePressureSet) {
        // ── Accumulate base-pressure average ──────────────
        basePressureSum += pressure;
        basePressureCount++;

        if (basePressureCount >= BARO_BASE_SAMPLES) {
            basePressure    = basePressureSum / (float)BARO_BASE_SAMPLES;
            basePressureSet = true;
            baroAltFilter.reset(); // Start 1-Euro filter fresh at launch altitude
            Serial.print  (F("Base pressure set: "));
            Serial.print  (basePressure, 4);
            Serial.println(F(" hPa  →  AGL zero locked. Transmitting."));
        } else {
            Serial.print(basePressureCount);
            Serial.print(F("/"));
            Serial.println(BARO_BASE_SAMPLES);
        }
    } else {
        // ── Compute and filter altitude above base ─────────
        float rawAGL = pressureToAGL(pressure);
        baroAGL      = baroAltFilter.filter(rawAGL, dt);
    }
}

// ─── IMU Orientation Update (Kalman-filtered) ────────────────
void updateOrientation() {
    if (!IMU.accelerationAvailable() || !IMU.gyroscopeAvailable()) return;

    unsigned long nowUs = micros();
    float dt = (nowUs - lastImuTime) / 1e6f;
    lastImuTime = nowUs;
    if (dt <= 0.0f || dt > 0.5f) return;

    float ax, ay, az, gx, gy, gz, mx, my, mz;
    IMU.readAcceleration(ax, ay, az); // g
    IMU.readGyroscope(gx, gy, gz);    // deg/s

    // Accelerometer-derived angles (absolute reference, noisy)
    float accelPitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * RAD_TO_DEG;
    float accelRoll  = atan2f( ay, az)                   * RAD_TO_DEG;

    // Kalman fusion: accel angle as measurement, gyro rate as predictor
    pitch = kalmanPitch.update(accelPitch, gy, dt);
    roll  = kalmanRoll.update(accelRoll,  gx, dt);

    // Tilt-compensated magnetometer → yaw
    if (IMU.magneticFieldAvailable()) {
        IMU.readMagneticField(mx, my, mz);

        float cosPitch = cosf(pitch * DEG_TO_RAD);
        float sinPitch = sinf(pitch * DEG_TO_RAD);
        float cosRoll  = cosf(roll  * DEG_TO_RAD);
        float sinRoll  = sinf(roll  * DEG_TO_RAD);

        float Mx = mx * cosPitch + mz * sinPitch;
        float My = mx * sinRoll * sinPitch + my * cosRoll - mz * sinRoll * cosPitch;

        float rawYaw = atan2f(-My, Mx) * RAD_TO_DEG;
        if (rawYaw < 0.0f) rawYaw += 360.0f;

        yaw = kalmanYaw.update(rawYaw);
    }
}

// ─── Send LoRa Packet ────────────────────────────────────────
void sendLoRaPacket() {
    // 8-field CSV: LAT,LON,BARO_AGL,PITCH,ROLL,YAW,SPEED,SATS
    char buf[80];
    snprintf(buf, sizeof(buf),
             "%.6f,%.6f,%.2f,%.1f,%.1f,%.1f,%.1f,%d",
             latDeg, lonDeg,
             baroAGL,
             pitch, roll, yaw,
             speedKmh,
             satellites);

    LoRa.beginPacket();
    LoRa.print(buf);
    LoRa.endPacket(false); // blocking: waits until packet is fully transmitted

    // Mirror to USB serial for bench debugging
    Serial.print(F("TX >> "));
    Serial.println(buf);
}
