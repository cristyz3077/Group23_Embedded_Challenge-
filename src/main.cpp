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
#define SAMPLE_INTERVAL 10000 // 10 ms

volatile uint32_t SampleTicks = 0;
uint32_t LastTick = 0;
const float SAMPLING_FREQ = 100.0f;

// Buffers for storing 2.56 seconds of IMU data
float MagBuffer[WINDOW_SIZE];
float GyroBuffer[WINDOW_SIZE];
int SampleIndex = 0;

// Real and imaginary components for FFT
float vReal[WINDOW_SIZE];
float vImag[WINDOW_SIZE];

ArduinoFFT<float> FFT(vReal, vImag, WINDOW_SIZE, SAMPLING_FREQ);

LSM6DS3 imu(I2C_MODE, 0x6A);

// Calculate the net acceleration from all three axes
float AccelMag(float ax, float ay, float az) {
  return sqrt(ax * ax + ay * ay + az * az);
}

// Calculate the net angular velocity from all three axes
float GyroMag(float gx, float gy, float gz) {
  return sqrt(gx * gx + gy * gy + gz * gz);
}

// Calculate acceleration peak-to-peak amplitude in g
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

// Calculate gyroscope peak-to-peak amplitude in degrees per second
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

// Determine the dominant frequency of wrist movements
void CalculateFFT(float &PeakFreq, float &PeakMag) {
  float MeanMag = 0.0f;

  // Copy acceleration magnitudes and calculate their mean
  for (int i = 0; i < WINDOW_SIZE; i++) {
    vReal[i] = MagBuffer[i];
    vImag[i] = 0.0f;
    MeanMag += vReal[i];
  }

  MeanMag /= WINDOW_SIZE;

  // Remove the DC offset from each sample
  for (int i = 0; i < WINDOW_SIZE; i++) {
    vReal[i] -= MeanMag;
  }

  // Apply windowing to reduce spectral leakage before FFT
  FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();

  float MaxMagnitude = 0.0f;

  // Search the positive-frequency bins, excluding DC and Nyquist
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

  // Estimate the dominant frequency using parabolic interpolation
  FFT.majorPeakParabola(&PeakFreq, &PeakMag);

  // Reject invalid frequency estimates
  if (!isfinite(PeakFreq) ||
      PeakFreq < 0.0f ||
      PeakFreq > SAMPLING_FREQ / 2.0f) {
    PeakFreq = 0.0f;
    PeakMag = 0.0f;
  }
}

// Calculate the fraction of spectral power within 4-8 Hz
float PowerRatio() {
  float TotalPower = 0.0f;
  float BandPower = 0.0f;

  // Exclude the DC component, Nyquist frequency, and mirrored half
  for (int i = 1; i < WINDOW_SIZE / 2; i++) {
    float Frequency = i * SAMPLING_FREQ / WINDOW_SIZE;
    float Power = vReal[i] * vReal[i];

    TotalPower += Power;

    // Accumulate spectral power within the target frequency range
    if (Frequency >= 4.0f && Frequency <= 8.0f) {
      BandPower += Power;
    }
  }

  // Prevent division by zero
  if (TotalPower == 0.0f) {
    return 0.0f;
  }

  return BandPower / TotalPower;
}

// Implement 50% overlap by retaining the last 128 samples
void ShiftWindow() {
  for (int i = 0; i < WINDOW_SIZE / 2; i++) {
    MagBuffer[i] = MagBuffer[i + WINDOW_SIZE / 2];
    GyroBuffer[i] = GyroBuffer[i + WINDOW_SIZE / 2];
  }

  SampleIndex = WINDOW_SIZE / 2;
}

// Configure Timer 3 to generate an interrupt every 10 ms
void SetupTimer() {
  NRF_TIMER3->TASKS_STOP = 1;
  NRF_TIMER3->MODE = 0b00000000; // Timer mode
  NRF_TIMER3->BITMODE = 0b00000011; // 32-bit mode
  // Timer frequency = 16 MHz / 2^4 = 1 MHz
  NRF_TIMER3->PRESCALER = 0b00000100;
  NRF_TIMER3->CC[0] = SAMPLE_INTERVAL; // 10000 counts = 10 ms
  NRF_TIMER3->SHORTS = 0b00000001; // Clear timer on COMPARE0
  NRF_TIMER3->EVENTS_COMPARE[0] = 0;
  NRF_TIMER3->INTENSET = 0b00000000000000010000000000000000; // Enable COMPARE0 interrupt

  NVIC_SetPriority(TIMER3_IRQn, 6);
  NVIC_ClearPendingIRQ(TIMER3_IRQn);
  NVIC_EnableIRQ(TIMER3_IRQn);

  NRF_TIMER3->TASKS_CLEAR = 1;
  NRF_TIMER3->TASKS_START = 1;
}

// ISR signals the main loop to collect a new sample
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

  // Only collect a sample when a new timer tick occurs
  if (CurrentTick == LastTick) {
    return;
  }

  // Discard the incomplete window if a sampling interval is missed
  if (CurrentTick - LastTick > 1) {
    SampleIndex = 0;
    updateDetection(0.0f, 0.0f, 0.0f, 0.0f, false);
  }

  LastTick = CurrentTick;

  // Collect acceleration and angular velocity along all three axes
  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();

  float gx = imu.readFloatGyroX();
  float gy = imu.readFloatGyroY();
  float gz = imu.readFloatGyroZ();

  // Calculate and store the net magnitudes
  float Mag = AccelMag(ax, ay, az);
  float GMag = GyroMag(gx, gy, gz);

  MagBuffer[SampleIndex] = Mag;
  GyroBuffer[SampleIndex] = GMag;
  SampleIndex++;

  // Perform amplitude and frequency analysis on a complete window
  if (SampleIndex == WINDOW_SIZE) {
    float Amplitude = PeakToPeak();
    float GyroAmplitude = GyroPeakToPeak();

    float PeakFreq = 0.0f;
    float PeakMag = 0.0f;

    CalculateFFT(PeakFreq, PeakMag);

    float Ratio = PowerRatio();

    // Evaluate all four detection conditions
    // Acceleration >= 1.88 g, gyroscope >= 50 dps,
    // dominant frequency 4-8 Hz, and power ratio >= 50%
    DetectionState State = updateDetection(
      PeakFreq, Amplitude, Ratio, GyroAmplitude, true
    );

    // Display measurements and detection state for testing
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

    // Retain half of the window for the next analysis in 1.28 seconds
    ShiftWindow();
  }
}
