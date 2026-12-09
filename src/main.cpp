#include <Arduino.h>
#include "Adafruit_TinyUSB.h"
#include <Wire.h>
#include <LSM6DS3.h>
#include <math.h>
#include <arduinoFFT.h>

#define WINDOW_SIZE 256
#define SAMPLE_INTERVAL 10000 // 10ms

const float SAMPLING_FREQ = 100.0f;

unsigned long LastSampleTime = 0;

float MagBuffer[WINDOW_SIZE];
float XBuffer[WINDOW_SIZE];
int SampleIndex = 0;

float vReal[WINDOW_SIZE];
float vImag[WINDOW_SIZE];

ArduinoFFT<float> FFT(vReal, vImag, WINDOW_SIZE, SAMPLING_FREQ);

LSM6DS3 imu(I2C_MODE, 0x6A);

float AccelMag(float ax, float ay, float az) {
  return sqrt(ax * ax + ay * ay + az * az);
}

float PeakToPeak() {
  float Max = MagBuffer[0];
  float Min = MagBuffer[0];

  for (int i = 1; i < WINDOW_SIZE; i++) {
    if (MagBuffer[i] > Max) {
      Max = MagBuffer[i];
    }
    if (MagBuffer[i] < Min) {
      Min = MagBuffer[i];
    }
  }
  return Max - Min;
}

void CalculateFFT(float &PeakFreq, float &PeakMag) {
  float MeanX = 0.0f;

  for (int i = 0; i < WINDOW_SIZE; i++) {
    vReal[i] = XBuffer[i];
    vImag[i] = 0.0f;
    MeanX += vReal[i];
  }

  MeanX /= WINDOW_SIZE;

  for (int i = 0; i < WINDOW_SIZE; i++) {
    vReal[i] -= MeanX;
  }

  FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();
  FFT.majorPeakParabola(&PeakFreq, &PeakMag);
}

void ShiftWindow() {
  for (int i = 0; i < WINDOW_SIZE / 2; i++) {
    MagBuffer[i] = MagBuffer[i + WINDOW_SIZE / 2];
    XBuffer[i] = XBuffer[i + WINDOW_SIZE / 2];
  }
  SampleIndex = WINDOW_SIZE / 2;
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  if (imu.begin() != 0) {
    Serial.println("Failed to initialize IMU");
    while (1) {}
  }
  Serial.println("IMU initialized");
}

void loop() {
  unsigned long CurrentTime = micros();

  if (CurrentTime - LastSampleTime < SAMPLE_INTERVAL) {
    return;
  }
  LastSampleTime = CurrentTime;

  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();

  float gx = imu.readFloatGyroX();
  float gy = imu.readFloatGyroY();
  float gz = imu.readFloatGyroZ();

  float tempC = imu.readTempC();

  float Mag = AccelMag(ax, ay, az);

  MagBuffer[SampleIndex] = Mag;
  XBuffer[SampleIndex] = ax;
  SampleIndex++;

  if (SampleIndex == WINDOW_SIZE) {
    float Amplitude = PeakToPeak();

    float PeakFreq;
    float PeakMag;

    CalculateFFT(PeakFreq, PeakMag);

    Serial.printf("Accel (g): %.2f, %.2f, %.2f | ", ax, ay, az);
    Serial.printf("Gyro (dps): %.2f, %.2f, %.2f | ", gx, gy, gz);
    Serial.printf("Temp (C): %.2f\n", tempC);
    Serial.printf("Amplitude (g): %.2f\n", Amplitude);
    Serial.printf("Dominant Frequency (Hz): %.2f\n", PeakFreq);
    Serial.printf("FFT Magnitude: %.4f\n\n", PeakMag);

    ShiftWindow();
  }
}