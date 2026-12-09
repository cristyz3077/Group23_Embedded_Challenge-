
#include <Arduino.h>
#include "Adafruit_TinyUSB.h"
#include <Wire.h>
#include <LSM6DS3.h>
#include <arduinoFFT.h>

// FFT parameters
const uint16_t SAMPLES = 256;
const float SAMPLING_FREQ = 100.0f;

// IMU configuration
LSM6DS3 myIMU(I2C_MODE, 0x6A);

// FFT arrays
float vReal[SAMPLES];
float vImag[SAMPLES];

// FFT object
ArduinoFFT<float> FFT(vReal, vImag, SAMPLES, SAMPLING_FREQ);

void setup() {

    Serial.begin(115200);

    while (!Serial) {
        delay(10);
    }

    Serial.println("XIAO nRF52840 Sense - IMU FFT");

    // Configure accelerometer Does not seem needed ------------------------------ 
    // myIMU.settings.accelEnabled = 1;
    // myIMU.settings.accelRange = 2;
    // myIMU.settings.accelSampleRate = 104;
    // myIMU.settings.accelBandWidth = 100;

    // // Disable gyroscope (not needed)
    // myIMU.settings.gyroEnabled = 0;

    // Initialize IMU
    if (myIMU.begin() != 0) {
        Serial.println("IMU initialization failed!");
        while (1) {
            delay(1000);
        }
    }

    Serial.println("IMU initialized successfully!");
}

void DataAcquire() {
  
  // 1. Acquire 256 X-axis acceleration samples

  uint32_t startTime = micros();

  for (uint16_t i = 0; i < SAMPLES; i++) {

      // Maintain approximately uniform sampling intervals
      uint32_t targetTime =
          startTime + (uint32_t)((uint64_t)i * 1000000ULL
                                  / (uint32_t)SAMPLING_FREQ);

      while ((int32_t)(micros() - targetTime) < 0) {
          // Wait for sampling time
      }

      // Read X-axis acceleration (in g)
      vReal[i] = myIMU.readFloatAccelX();

      // Imaginary component initially zero
      vImag[i] = 0.0f;
  }
}


void loop() {
    DataAcquire();

    // 2. Calculate mean acceleration (DC component)

    float meanX = 0.0f;

    for (uint16_t i = 0; i < SAMPLES; i++) {
        meanX += vReal[i];
    }

    meanX /= SAMPLES;

    // 3. Remove DC component

    for (uint16_t i = 0; i < SAMPLES; i++) {
        vReal[i] -= meanX;
    }

    // 4. Apply Hamming window

    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);

    // 5. Compute FFT

    FFT.compute(FFTDirection::Forward);

    // 6. Convert complex FFT values to magnitudes

    FFT.complexToMagnitude();

    // 7. Find dominant frequency and magnitude

    float peakFreq;
    float peakMag;

    FFT.majorPeakParabola(&peakFreq, &peakMag);

    // 8. Display results

    Serial.println("----------------------------");

    Serial.print("Mean X acceleration: ");
    Serial.print(meanX, 4);
    Serial.println(" g");

    Serial.print("Dominant frequency: ");
    Serial.print(peakFreq, 2);
    Serial.println(" Hz");

    Serial.print("Magnitude: ");
    Serial.println(peakMag, 4);

    delay(500);
}
