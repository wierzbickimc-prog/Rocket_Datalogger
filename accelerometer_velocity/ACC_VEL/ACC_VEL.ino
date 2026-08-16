/*
  Arduino BMI270 - Simple Accelerometer

  This example reads the acceleration values from the BMI270
  sensor and continuously prints them to the Serial Monitor
  or Serial Plotter.

  The circuit:
  - Arduino Nano 33 BLE Sense Rev2

  created 10 Jul 2019
  by Riccardo Rizzo

  This example code is in the public domain.
*/

#include "Arduino_BMI270_BMM150.h"
#include "1euroFilter.h" //1euroFilter by Gery Casiez v1.0.0

double deltaT = 0;
double oldMillis = 0;
double accX = 0;
double accY = 0;
double accZ = 0;
double velX = 0;
double velY = 0;
double velZ = 0;
double gravity = 9.80665;
double accXoffset = 0;
double OffsetSumAccX = 0;
double OffsetX = 0;
double ActualX = 0;
double newVelX = 0;
double oldVelX = 0;
double posX = 0;
double newPosX = 0;
double oldPosX = 0;


unsigned long start_time;

void setup() {
  Serial.begin(9600);
  while (!Serial);
  Serial.println("Started");



  if (!IMU.begin()) {
    Serial.println("Failed to initialize IMU!");
    while (1);
  }
//Setting X Correction
   float x, y, z; 

// Take 1000 readings and average them to determine an offset in the X direction.
      for(int i = 0; i < 1000; i++)
       {
            IMU.readAcceleration(x, y, z);
            accXoffset = x; // Read A1 bits
            OffsetSumAccX += accXoffset;
            delay(10);
       }
            OffsetX = OffsetSumAccX / 1000; // Average stationary X acceleration at rest.


  Serial.print("Accelerometer sample rate = ");
  Serial.print(IMU.accelerationSampleRate());
  Serial.println(" Hz");
  Serial.println();
  oldMillis = millis();
}

void loop() {


     deltaT = (millis() - oldMillis)/1000; // elapsed time since last read in seconds.

    float x, y, z;  
    IMU.readAcceleration(x, y, z); // read acceleration
        ActualX = x - OffsetX ; // normalize for the stationary state.
        accX = ActualX * gravity; // convert from G to m/s2
 //     accY = y * gravity;
 //     accZ = z * gravity;
        velX = accX * deltaT; // calculate velocity change.
        newVelX = oldVelX + velX; // add velocity change to existing velocity.

 //     velY = accY * deltaT;
 //     velZ = accZ * deltaT;

 posX = newVelX * deltaT;
 newPosX = oldPosX + posX;
      
 

    Serial.print("X: ");
    Serial.print(x);
    Serial.print(' ');
    Serial.print("OffsetX: ");
    Serial.print(OffsetX);
    Serial.print(' ');

  //  Serial.print("deltaT: ");
  //  Serial.print(deltaT);
  //  Serial.print(' ');

    Serial.print("AccX ");
    Serial.print(accX);
    Serial.print(' ');
    Serial.print("deltaVelX ");
    Serial.print(velX);
    Serial.print("  ");
    Serial.print("newVelX: ");
    Serial.print(newVelX);

    Serial.print(" deltavelX ");
    Serial.print(posX);
    Serial.print("  ");
    Serial.print("newPosX ");
    Serial.println(newPosX);
   
   
   
         oldVelX = newVelX; // establish new "exiting velocity"
         oldPosX = newPosX;
         oldMillis = millis(); // reset timer
         delay(10);


}
