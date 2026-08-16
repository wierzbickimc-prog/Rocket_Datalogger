/*
Adafruit RFM9X - NANO
VCC - 3.3V
GND - GND
SCK - D13
MISO - D12
MOSI - D11
CS - D10
RST - D9

GT-U7 TXD - RX0 Nano33
GT-U7 RXD - TX1 Nano33
 */

#include <Wire.h>
#include <Kalman.h>  // Source: https://github.com/TKJElectronics/KalmanFilter
#include "Arduino_BMI270_BMM150.h"
#include <Arduino_LPS22HB.h>
#include "1euroFilter.h"  //1euroFilter by Gery Casiez v1.0.0
#include <SPI.h>
#include <LoRa.h>          //LoRa by Sandrrp Mistry v0.8.0
#include <Adafruit_GPS.h>  // Adafruit V1.7.5

#define RESTRICT_PITCH  // Comment out to restrict roll to ±90deg instead - please read: http://www.freescale.com/files/sensors/doc/app_note/AN3461.pdf
#define GPSSerial Serial1
Adafruit_GPS GPS(&GPSSerial);
#define GPSECHO false

//uint32_t timer = millis(); See what happens related to GPS

Kalman kalmanX;  // Create the Kalman instances
Kalman kalmanY;

/* IMU Data */

int16_t tempRaw;

double gyroXangle, gyroYangle;  // Angle calculate using the gyro only
double compAngleX, compAngleY;  // Calculated angle using a complementary filter
double kalAngleX, kalAngleY;    // Calculated angle using a Kalman filter
float BasePressure = 0;
uint32_t timer;
static OneEuroFilter f;  // not enabled yet, setup has to be called later
float sensorValue = 0;
float sum = 0;

// Frequency of your incoming noisy data
// If you are able to provide timestamps, the frequency is automatically determined
#define FREQUENCY 60     // [Hz]
#define MINCUTOFF 0.008  // [Hz] needs to be tuned according to your application
#define BETA 0.005       // needs to be tuned according to your application

unsigned long start_time;


// TODO: Make calibration routine

void setup() {
  Serial.begin(9600);

  // Starting the ACC and GYRO
  if (!IMU.begin()) {
    Serial.println("Failed to initialize IMU!");
    while (1)
      ;
  }

  // Starting the GPS unit
  Serial.println("Adafruit GPS library basic parsing test!");
  delay(10);
  GPS.begin(9600);
  // uncomment this line to turn on RMC (recommended minimum) and GGA (fix data) including altitude
  GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
  GPS.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ);  // 1 Hz update rate
  GPS.sendCommand(PGCMD_ANTENNA);
  delay(1000);
  GPSSerial.println(PMTK_Q_RELEASE);

  // LoRa unit start-up
  Serial.println("LoRa Sender Start");
  if (!LoRa.begin(915E6)) {
    Serial.println("Starting LoRa failed!");
    while (1)
      ;
  }
  LoRa.setSpreadingFactor(7);

  // Setting 1eruo filter parameters
  Serial.println("1Euro start");
  f.begin(FREQUENCY, MINCUTOFF, BETA);  // Setup for the 1 Euro Filter method.
  start_time = micros();                // used int eh 1 Euro Filter method.
  delay(100);                           // Wait for sensor to stabilize

  // Set kalman and gyro starting angle
  float accX, accY, accZ;
  float gyroX, gyroY, gyroZ;
  Serial.println("IMU Start");
  if (IMU.gyroscopeAvailable()) {
    IMU.readGyroscope(gyroX, gyroY, gyroZ);
  }
  if (IMU.accelerationAvailable()) {
    IMU.readAcceleration(accX, accY, accZ);
  }
  if (!BARO.begin()) {
    Serial.println("Failed to initialize pressure sensor!");
    while (1)
      ;
  }

  // Source: http://www.freescale.com/files/sensors/doc/app_note/AN3461.pdf eq. 25 and eq. 26
  // atan2 outputs the value of -π to π (radians) - see http://en.wikipedia.org/wiki/Atan2
  // It is then converted from radians to degrees
#ifdef RESTRICT_PITCH  // Eq. 25 and 26
  double roll = atan2(accY, accZ) * RAD_TO_DEG;
  double pitch = atan(-accX / sqrt(accY * accY + accZ * accZ)) * RAD_TO_DEG;
#else  // Eq. 28 and 29
  double roll = atan(accY / sqrt(accX * accX + accZ * accZ)) * RAD_TO_DEG;
  double pitch = atan2(-accX, accZ) * RAD_TO_DEG;
#endif

  kalmanX.setAngle(roll);  // Set starting angle
  kalmanY.setAngle(pitch);
  gyroXangle = roll;
  gyroYangle = pitch;
  compAngleX = roll;
  compAngleY = pitch;
  timer = micros();

  // Stabilizing and reading Baseline pressure, 1000 reads
  Serial.println("Baro Baseline start");
  for (int i = 0; i < 1000; i++) {
    sensorValue = BARO.readPressure() * 1000;
    sum += sensorValue;
    delay(10);
  }
  BasePressure = sum / 1000;  // Average over sample period, divide by "I" value
  Serial.println("Baro Baseline Complete");
}
//______________________________
void loop() {
  /* Update all the values */
  float accX, accY, accZ;
  float gyroX, gyroY, gyroZ;


  if (IMU.gyroscopeAvailable()) {
    IMU.readGyroscope(gyroX, gyroY, gyroZ);
  }
  if (IMU.accelerationAvailable()) {
    IMU.readAcceleration(accX, accY, accZ);
  }

  double dt = (double)(micros() - timer) / 1000000;  // Calculate delta time
  timer = micros();

  // Source: http://www.freescale.com/files/sensors/doc/app_note/AN3461.pdf eq. 25 and eq. 26
  // atan2 outputs the value of -π to π (radians) - see http://en.wikipedia.org/wiki/Atan2
  // It is then converted from radians to degrees
#ifdef RESTRICT_PITCH  // Eq. 25 and 26
  double roll = atan2(accY, accZ) * RAD_TO_DEG;
  double pitch = atan(-accX / sqrt(accY * accY + accZ * accZ)) * RAD_TO_DEG;
#else  // Eq. 28 and 29
  double roll = atan(accY / sqrt(accX * accX + accZ * accZ)) * RAD_TO_DEG;
  double pitch = atan2(-accX, accZ) * RAD_TO_DEG;
#endif

  double gyroXrate = gyroX / 131.0;  // Convert to deg/s
  double gyroYrate = gyroY / 131.0;  // Convert to deg/s

#ifdef RESTRICT_PITCH
  // This fixes the transition problem when the accelerometer angle jumps between -180 and 180 degrees
  if ((roll < -90 && kalAngleX > 90) || (roll > 90 && kalAngleX < -90)) {
    kalmanX.setAngle(roll);
    compAngleX = roll;
    kalAngleX = roll;
    gyroXangle = roll;
  } else
    kalAngleX = kalmanX.getAngle(roll, gyroXrate, dt);  // Calculate the angle using a Kalman filter

  if (abs(kalAngleX) > 90)
    gyroYrate = -gyroYrate;  // Invert rate, so it fits the restriced accelerometer reading
  kalAngleY = kalmanY.getAngle(pitch, gyroYrate, dt);
#else
  // This fixes the transition problem when the accelerometer angle jumps between -180 and 180 degrees
  if ((pitch < -90 && kalAngleY > 90) || (pitch > 90 && kalAngleY < -90)) {
    kalmanY.setAngle(pitch);
    compAngleY = pitch;
    kalAngleY = pitch;
    gyroYangle = pitch;
  } else
    kalAngleY = kalmanY.getAngle(pitch, gyroYrate, dt);  // Calculate the angle using a Kalman filter

  if (abs(kalAngleY) > 90)
    gyroXrate = -gyroXrate;                           // Invert rate, so it fits the restriced accelerometer reading
  kalAngleX = kalmanX.getAngle(roll, gyroXrate, dt);  // Calculate the angle using a Kalman filter
#endif

  gyroXangle += gyroXrate * dt;  // Calculate gyro angle without any filter
  gyroYangle += gyroYrate * dt;
  //gyroXangle += kalmanX.getRate() * dt; // Calculate gyro angle using the unbiased rate
  //gyroYangle += kalmanY.getRate() * dt;

  compAngleX = 0.93 * (compAngleX + gyroXrate * dt) + 0.07 * roll;  // Calculate the angle using a Complimentary filter
  compAngleY = 0.93 * (compAngleY + gyroYrate * dt) + 0.07 * pitch;

  // Reset the gyro angle when it has drifted too much
  if (gyroXangle < -180 || gyroXangle > 180)
    gyroXangle = kalAngleX;
  if (gyroYangle < -180 || gyroYangle > 180)
    gyroYangle = kalAngleY;

  //Pressure Section
  float elapsed_time = 1E-6 * (micros() - start_time);  // in seconds
  float CurrentPressure = BARO.readPressure() * 1000;
  float Filtered_Pressure = f.filter(CurrentPressure, elapsed_time);
  float dirty_dP = CurrentPressure / BasePressure;
  float dP = Filtered_Pressure / BasePressure;
  float exp = 1 / 5.255;
  float elevation = 44330 * (1 - pow(dP, exp));
  float dirty_elevation = 44330 * (1 - pow(dirty_dP, exp));

  // GPS Section
  char c = GPS.read();
  if (GPSECHO)
    if (c) Serial.print(c);
  if (GPS.newNMEAreceived()) {
    Serial.print(GPS.lastNMEA());    // this also sets the newNMEAreceived() flag to false
    if (!GPS.parse(GPS.lastNMEA()))  // this also sets the newNMEAreceived() flag to false
      return;                        // we can fail to parse a sentence in which case we should just wait for another
  }

  //  if (GPS.fix) {

  Serial.print("Satellites: ");
  Serial.print((int)GPS.satellites);
  Serial.print(" ");
  Serial.print(GPS.latitudeDegrees, 6);
  Serial.print(" ");
  Serial.print(GPS.longitudeDegrees, 6);
  Serial.print(" ");
  //  }

  /* Print Data */
  Serial.print("Elevation ");
  Serial.print(elevation);
  Serial.print("\t");
  Serial.print("AccX");
  Serial.print(accX);
  Serial.print("\t");
  Serial.print("AngleX ");
  Serial.print(kalAngleX);
  Serial.print("\t");
  Serial.print("AngleY ");
  Serial.print(kalAngleY);
  Serial.print("\t");

#if 0  // Set to 1 to activate
 // Serial.print(CurrentPressure); Serial.print("\t");
 // Serial.print(BasePressure); Serial.print("\t");
//  Serial.print(accY); Serial.print("\t");
//  Serial.print(accZ); Serial.print("\t");
//  Serial.print(gyroX); Serial.print("\t");
//  Serial.print(gyroY); Serial.print("\t");
//  Serial.print(gyroZ); Serial.print("\t");
//  Serial.print(pitch); Serial.print("\t");
//  Serial.print(gyroYangle); Serial.print("\t");
//  Serial.print(compAngleY); Serial.print("\t");
//  Serial.print(roll); Serial.print("\t");
//  Serial.print(gyroXangle); Serial.print("\t");
//  Serial.print(compAngleX); Serial.print("\t");
#endif


  // LoRa sending section
  LoRa.beginPacket();
  LoRa.print("elevation, ");
  LoRa.print(elevation);
  LoRa.print(", ");
  LoRa.print("accX, ");
  LoRa.print(accX);
  LoRa.print(", ");
  LoRa.print("kalAngleX, ");
  LoRa.print(kalAngleX);
  LoRa.print(", ");
  LoRa.print("kalAngleY ");
  LoRa.print(kalAngleY);
  LoRa.print(", ");
  LoRa.print("Satellites: ");
  LoRa.print((int)GPS.satellites);
  LoRa.print(", ");
  LoRa.print(GPS.latitudeDegrees, 6);
  LoRa.print(", ");
  LoRa.print(GPS.longitudeDegrees, 6);
  LoRa.endPacket();
  //delay(50);

#if 0  // Set to 1 to print the temperature
  Serial.print("\t");

  double temperature = (double)tempRaw / 340.0 + 36.53;
  Serial.print(temperature); Serial.print("\t");
#endif

  Serial.print("\r\n");
  delay(2);
}
