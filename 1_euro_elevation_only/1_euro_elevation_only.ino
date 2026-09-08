#include "1euroFilter.h" //1euroFilter by Gery Casiez v1.0.0
#include "Arduino_BMI270_BMM150.h"
#include <Arduino_LPS22HB.h>


static OneEuroFilter f; // not enabled yet, setup has to be called later
// Frequency of your incoming noisy data
// If you are able to provide timestamps, the frequency is automatically determined
#define FREQUENCY   60   // [Hz] 
#define MINCUTOFF   0.0008   // [Hz] needs to be tuned according to your application
#define BETA        0.005   // needs to be tuned according to your application

unsigned long start_time;
float BasePressure;


void setup() {
    Serial.begin(9600);

    if (!BARO.begin()) {
        Serial.println("Failed to initialize pressure sensor!");
          while (1);
      }
  BasePressure = BARO.readPressure()*1000;
      f.begin(FREQUENCY, MINCUTOFF, BETA); // Setup for the 1 Euro Filter method.
      start_time = micros(); // used int eh 1 Euro Filter method.
}

void loop() {
//Pressure Section

    float elapsed_time = 1E-6 * (micros() - start_time); // in seconds
    float CurrentPressure = BARO.readPressure()*1000;
    float Filtered_Pressure = f.filter(CurrentPressure, elapsed_time);
    float dirty_dP = CurrentPressure / BasePressure;
    float dP = Filtered_Pressure / BasePressure;
  //  float filt_dP = f.filter(dP, elapsed_time) ;
    float exp = 1/5.255;
    float elevation = 44300 * (1 -pow(dP,exp));
    float dirty_elevation = 44300 * (1 -pow(dirty_dP,exp));

//Serial.print(micros()); Serial.print("\t");
//Serial.print(start_time); Serial.print("\t");
Serial.print(CurrentPressure); Serial.print("\t");
Serial.print(Filtered_Pressure); Serial.print("\t");
Serial.print(elevation); Serial.print("\t");
Serial.print(dirty_elevation); Serial.println("\t");
delay(50);
}
