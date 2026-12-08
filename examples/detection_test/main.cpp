
#include <Arduino.h>
#include "ble_alert.h"
#include "detection.h"

unsigned long testStart = 0;
unsigned long lastSample = 0;

bool testRunning = false;

void setup()
{
    Serial.begin(115200);

    setupBLE();
    setupDetection();

    Serial.println("SynapSense detection test ready");
}

void loop()
{
    updateLED();

    // Wait for phone connection
    if (!isBLEConnected())
    {
        testRunning = false;
        updateDetection(0, 0, false);
        return;
    }

    unsigned long now = millis();

    if (!testRunning)
    {
        testRunning = true;
        testStart = now;
        lastSample = now;
    }

    // Simulate new measurements every second
    if (now - lastSample >= 1000)
    {
        lastSample = now;

        unsigned long elapsed =
            (now - testStart) % 30000;

        float frequencyHz;
        float amplitudeG;

        if (elapsed < 5000)
        {
            // Weak movement
            frequencyHz = 6.0;
            amplitudeG = 0.5;
        }
        else if (elapsed < 9000)
        {
            // Short abnormal movement
            frequencyHz = 6.0;
            amplitudeG = 2.5;
        }
        else if (elapsed < 13000)
        {
            // Normal movement
            frequencyHz = 2.0;
            amplitudeG = 0.5;
        }
        else if (elapsed < 26000)
        {
            // Sustained abnormal movement
            frequencyHz = 6.0;
            amplitudeG = 2.5;
        }
        else
        {
            // Frequency outside target range
            frequencyHz = 10.0;
            amplitudeG = 3.0;
        }

        DetectionState state =
            updateDetection(frequencyHz, amplitudeG);

        Serial.print("Frequency: ");
        Serial.print(frequencyHz);

        Serial.print(" Hz | Amplitude: ");
        Serial.print(amplitudeG);

        Serial.print(" g | State: ");

        if (state == NORMAL)
            Serial.println("NORMAL");
        else if (state == CANDIDATE)
            Serial.println("CANDIDATE");
        else if (state == CONFIRMED)
            Serial.println("CONFIRMED");
    }
}
