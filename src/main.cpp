#include <Arduino.h>
#include <Wire.h>
#include <LSM6DS3.h>

LSM6DS3 imu(I2C_MODE, 0x6A);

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
  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();

  float gx = imu.readFloatGyroX();
  float gy = imu.readFloatGyroY();
  float gz = imu.readFloatGyroZ();

  float tempC = imu.readTempC();

  Serial.printf("Accel (g): %.2f, %.2f, %.2f | ", ax, ay, az);
  Serial.printf("Gyro (dps): %.2f, %.2f, %.2f | ", gx, gy, gz);
  Serial.printf("Temp (C): %.2f\n", tempC);

  delay(200);
}
