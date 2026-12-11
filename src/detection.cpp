
#include <Arduino.h>
#include <cmath>
#include "detection.h"
#include "ble_alert.h"

// Detection thresholds
const float MIN_FREQ = 4.0;
const float MAX_FREQ = 8.0;
const float MIN_AMP = 0.5;
const float MAX_AMP = 1.88;
const float MIN_POWER_RATIO = 0.50;
const float MIN_GYRO = 50.0;

// Timing in milliseconds
const unsigned long REQUIRED_DURATION = 7000;
const unsigned long RECOVERY_DURATION = 5000;
const unsigned long MAX_UPDATE_GAP = 1500;

// LED settings
const unsigned long BLINK_INTERVAL = 250;

// Detection tracking variables
static unsigned long startTime = 0;
static unsigned long lastUpdate = 0;
static unsigned long recoveryStart = 0;
static unsigned long eventTime = 0;

static bool tracking = false;
static bool confirmed = false;
static bool alertSent = false;
static bool recovering = false;

// LED tracking variables
static bool blinking = false;
static bool ledState = false;

static unsigned long lastBlink = 0;

// Initialize onboard LED
void setupDetection()
{
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);
}

// Start LED warning
static void startLED()
{
    blinking = true;
    ledState = true;

    lastBlink = millis();

    digitalWrite(LED_BUILTIN, LOW);
}

// Stop LED warning
static void stopLED()
{
    blinking = false;
    ledState = false;

    digitalWrite(LED_BUILTIN, HIGH);
}

// Blink LED without blocking sensor sampling
void updateLED()
{
    if (!blinking)
        return;

    unsigned long now = millis();

    if (now - lastBlink >= BLINK_INTERVAL)
    {
        lastBlink = now;
        ledState = !ledState;

        digitalWrite(LED_BUILTIN,
                     ledState ? LOW : HIGH);
    }
}

// Reset detection variables
static void resetDetection()
{
    tracking = false;
    confirmed = false;
    alertSent = false;
    recovering = false;

    startTime = 0;
    recoveryStart = 0;
    eventTime = 0;

    stopLED();
}

// Evaluate frequency, amplitude, power ratio,
// gyroscope amplitude and duration
DetectionState updateDetection(float frequencyHz,
                               float amplitudeG,
                               float powerRatio,
                               float gyroAmplitude,
                               bool valid)
{
    unsigned long now = millis();

    // Check for interrupted measurements
    if (tracking &&
        now - lastUpdate > MAX_UPDATE_GAP)
    {
        recovering = false;
        recoveryStart = 0;

        if (!confirmed)
        {
            resetDetection();
        }
    }

    lastUpdate = now;

    // Check measurement validity
    if (!valid ||
        !std::isfinite(frequencyHz) ||
        !std::isfinite(amplitudeG) ||
        !std::isfinite(powerRatio) ||
        !std::isfinite(gyroAmplitude) ||
        gyroAmplitude < 0.0f ||
        powerRatio < 0.0f ||
        powerRatio > 1.0f)
    {
        recovering = false;
        recoveryStart = 0;

        if (confirmed)
        {
            return CONFIRMED;
        }

        resetDetection();
        return NORMAL;
    }

    // Check frequency
    bool frequencyOK =
        frequencyHz >= MIN_FREQ &&
        frequencyHz <= MAX_FREQ;

    // Check amplitude
    bool amplitudeOK =
        (amplitudeG <= MAX_AMP) && (amplitudeG >= MIN_AMP);

    // Check spectral power ratio
    bool powerRatioOK =
        powerRatio >= MIN_POWER_RATIO;

    // Check gyroscope amplitude
    bool gyroOK =
        gyroAmplitude >= MIN_GYRO;

    bool motionOK =
        frequencyOK &&
        amplitudeOK &&
        powerRatioOK &&
        gyroOK;

    // Handle confirmed movement
    if (confirmed)
    {
        if (motionOK)
        {
            recovering = false;
            recoveryStart = 0;
        }
        else
        {
            // Start recovery timer
            if (!recovering)
            {
                recovering = true;
                recoveryStart = now;

                Serial.println("Recovery started");
            }

            // Reset after 5 seconds of recovery
            if (now - recoveryStart >= RECOVERY_DURATION)
            {
                Serial.println("Motion warning ended");

                sendRecovery();

                resetDetection();
                return NORMAL;
            }
        }

        // Retry Bluetooth alert if not successfully sent
        if (!alertSent)
        {
            alertSent = sendAlert();
        }

        return CONFIRMED;
    }

    // Reset candidate if conditions fail
    if (!motionOK)
    {
        resetDetection();
        return NORMAL;
    }

    // Start timing candidate movement
    if (!tracking)
    {
        tracking = true;
        startTime = now;

        Serial.println("Possible seizure-like movement detected");

        return CANDIDATE;
    }

    // Check if conditions persist for 7 seconds
    if (now - startTime >= REQUIRED_DURATION)
    {
        confirmed = true;
        eventTime = now;

        Serial.println("Seizure-like motion detected");
        Serial.printf("Event timestamp: %.2f seconds\n",
                      eventTime / 1000.0f);

        startLED();

        alertSent = sendAlert();

        return CONFIRMED;
    }

    return CANDIDATE;
}
