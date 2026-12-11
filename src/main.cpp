
#include <Arduino.h>
#include "Adafruit_TinyUSB.h"
#include <Wire.h>
#include <LSM6DS3.h>
#include <math.h>
#include <arduinoFFT.h>
#include <nrf.h>
#include "detection.h"
#include "ble_alert.h"

#define WINDOW_SIZE 256
#define SAMPLE_INTERVAL 10000 // 10ms

volatile uint32_t SampleTicks = 0;
uint32_t LastTick = 0;
const float SAMPLING_FREQ = 100.0f;

float MagBuffer[WINDOW_SIZE];
float GyroBuffer[WINDOW_SIZE];
int SampleIndex = 0;

float vReal[WINDOW_SIZE];
float vImag[WINDOW_SIZE];

ArduinoFFT<float> FFT(vReal, vImag, WINDOW_SIZE, SAMPLING_FREQ);

LSM6DS3 imu(I2C_MODE, 0x6A);

float AccelMag(float ax, float ay, float az) {
  return sqrt(ax * ax + ay * ay + az * az);
}

float GyroMag(float gx, float gy, float gz) {
  return sqrt(gx * gx + gy * gy + gz * gz);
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

float GyroPeakToPeak() {
  float Max = GyroBuffer[0];
  float Min = GyroBuffer[0];

  for (int i = 1; i < WINDOW_SIZE; i++) {
    if (GyroBuffer[i] > Max) {
      Max = GyroBuffer[i];
    }
    if (GyroBuffer[i] < Min) {
      Min = GyroBuffer[i];
    }
  }

  return Max - Min;
}

void CalculateFFT(float &PeakFreq, float &PeakMag) {
  float MeanMag = 0.0f;

  for (int i = 0; i < WINDOW_SIZE; i++) {
    vReal[i] = MagBuffer[i];
    vImag[i] = 0.0f;
    MeanMag += vReal[i];
  }

  MeanMag /= WINDOW_SIZE;

  for (int i = 0; i < WINDOW_SIZE; i++) {
    vReal[i] -= MeanMag;
  }

  FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();

  float MaxMagnitude = 0.0f;

  for (int i = 1; i < WINDOW_SIZE / 2; i++) {
    if (vReal[i] > MaxMagnitude) {
      MaxMagnitude = vReal[i];
    }
  }

  if (MaxMagnitude == 0.0f) {
    PeakFreq = 0.0f;
    PeakMag = 0.0f;
    return;
  }

  FFT.majorPeakParabola(&PeakFreq, &PeakMag);

  // Reject invalid frequency estimates
  if (!isfinite(PeakFreq) ||
      PeakFreq < 0.0f ||
      PeakFreq > SAMPLING_FREQ / 2.0f) {
    PeakFreq = 0.0f;
    PeakMag = 0.0f;
  }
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
    GyroBuffer[i] = GyroBuffer[i + WINDOW_SIZE / 2];
  }

  SampleIndex = WINDOW_SIZE / 2;
}

void SetupTimer() {
  NRF_TIMER3->TASKS_STOP = 1;
  NRF_TIMER3->MODE = 0b00000000;
  NRF_TIMER3->BITMODE = 0b00000011;
  NRF_TIMER3->PRESCALER = 0b00000100;
  NRF_TIMER3->CC[0] = SAMPLE_INTERVAL;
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

  if (imu.begin() != 0) {
    Serial.println("Failed to initialize IMU");
    while (1) {}
  }

  Serial.println("IMU initialized");

  setupDetection();
  setupBLE();
  SetupTimer();
}

void loop() {
  updateLED();

  uint32_t CurrentTick = SampleTicks;

  if (CurrentTick == LastTick) {
    return;
  }

  if (CurrentTick - LastTick > 1) {
    SampleIndex = 0;
    updateDetection(0.0f, 0.0f, 0.0f, 0.0f, false);
  }

  LastTick = CurrentTick;

  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();

  float gx = imu.readFloatGyroX();
  float gy = imu.readFloatGyroY();
  float gz = imu.readFloatGyroZ();

  float Mag = AccelMag(ax, ay, az);
  float GMag = GyroMag(gx, gy, gz);

  MagBuffer[SampleIndex] = Mag;
  GyroBuffer[SampleIndex] = GMag;
  SampleIndex++;

  if (SampleIndex == WINDOW_SIZE) {
    float Amplitude = PeakToPeak();
    float GyroAmplitude = GyroPeakToPeak();

    float PeakFreq = 0.0f;
    float PeakMag = 0.0f;

    CalculateFFT(PeakFreq, PeakMag);

    float Ratio = PowerRatio();

    DetectionState State = updateDetection(
      PeakFreq, Amplitude, Ratio, GyroAmplitude, true
    );

    if (Serial) {
      Serial.printf("Acceleration Amplitude (g): %.2f\n", Amplitude);
      Serial.printf("Gyroscope Amplitude (dps): %.2f\n", GyroAmplitude);
      Serial.printf("Dominant Frequency (Hz): %.2f\n", PeakFreq);
      Serial.printf("Spectral Power Ratio: %.2f%%\n", Ratio * 100);

      if (State == NORMAL) {
        Serial.println("Detection State: NORMAL");
      }
      else if (State == CANDIDATE) {
        Serial.println("Detection State: POSSIBLE SEIZURE");
      }
      else if (State == CONFIRMED) {
        Serial.println("Detection State: SEIZURE-LIKE MOTION DETECTED");
      }

      Serial.println();
    }

    ShiftWindow();
  }
}
