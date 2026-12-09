#include <Arduino.h>
#include "Adafruit_TinyUSB.h"
#include <Wire.h>
#include <LSM6DS3.h>
#include <math.h>
#include <arduinoFFT.h>
#include <nrf.h>

#define WINDOW_SIZE 256
#define SAMPLE_INTERVAL 10000 // 10ms
#define MIN_POWER_RATIO 0.50f

volatile uint32_t SampleTicks = 0;
uint32_t LastTick = 0;
const float SAMPLING_FREQ = 100.0f;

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

float PowerRatio() {
  float TotalPower = 0.0f;
  float BandPower = 0.0f;

  for (int i = 1; i < WINDOW_SIZE / 2; i++) {
    float Frequency = i * SAMPLING_FREQ / WINDOW_SIZE;
    float Power = vReal[i] * vReal[i];

    TotalPower += Power;

    if (Frequency >= 4.0f && Frequency <= 8.0f) {
      BandPower += Power;
    }
  }

  if (TotalPower == 0.0f) {
    return 0.0f;
  }

  return BandPower / TotalPower;
}

void ShiftWindow() {
  for (int i = 0; i < WINDOW_SIZE / 2; i++) {
    MagBuffer[i] = MagBuffer[i + WINDOW_SIZE / 2];
    XBuffer[i] = XBuffer[i + WINDOW_SIZE / 2];
  }
  SampleIndex = WINDOW_SIZE / 2;
}

void SetupTimer() {
  NRF_TIMER3->TASKS_STOP = 1;
  NRF_TIMER3->MODE = 0b00000000;
  NRF_TIMER3->BITMODE = 0b00000011;
  NRF_TIMER3->PRESCALER = 0b00000100;
  NRF_TIMER3->CC[0] = 10000;
  NRF_TIMER3->SHORTS = 0b00000001;
  NRF_TIMER3->EVENTS_COMPARE[0] = 0;
  NRF_TIMER3->INTENSET = 0b00000000000000010000000000000000;

  NVIC_SetPriority(TIMER3_IRQn, 6);
  NVIC_ClearPendingIRQ(TIMER3_IRQn);
  NVIC_EnableIRQ(TIMER3_IRQn);

  NRF_TIMER3->TASKS_CLEAR = 1;
  NRF_TIMER3->TASKS_START = 1;
}

extern "C" void TIMER3_IRQHandler() {
  if (NRF_TIMER3->EVENTS_COMPARE[0]) {
    NRF_TIMER3->EVENTS_COMPARE[0] = 0;
    SampleTicks++;
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  if (imu.begin() != 0) {
    Serial.println("Failed to initialize IMU");
    while (1) {}
  }

  Serial.println("IMU initialized");
  SetupTimer();
}

void loop() {
  uint32_t CurrentTick = SampleTicks;

  if (CurrentTick == LastTick) {
    return;
  }

  if (CurrentTick - LastTick > 1) {
    SampleIndex = 0;
  }

  LastTick = CurrentTick;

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

    float Ratio = PowerRatio();

    Serial.printf("Accel (g): %.2f, %.2f, %.2f | ", ax, ay, az);
    Serial.printf("Gyro (dps): %.2f, %.2f, %.2f | ", gx, gy, gz);
    Serial.printf("Temp (C): %.2f\n", tempC);
    Serial.printf("Amplitude (g): %.2f\n", Amplitude);
    Serial.printf("Dominant Frequency (Hz): %.2f\n", PeakFreq);
    Serial.printf("FFT Magnitude: %.4f\n", PeakMag);
    Serial.printf("Power Ratio: %.2f%%\n", Ratio * 100);

    if (Amplitude >= 1.88f &&
        PeakFreq >= 4.0f &&
        PeakFreq <= 8.0f &&
        Ratio >= MIN_POWER_RATIO) {
      Serial.println("Motion Candidate");
    }
    else {
      Serial.println("Motion Criteria Not Met");
    }

    Serial.println();
    ShiftWindow();
  }
}