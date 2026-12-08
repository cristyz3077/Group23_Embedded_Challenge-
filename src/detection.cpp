
#include <Arduino.h>
#include <cmath>
#include "detection.h"
#include "ble_alert.h"

// Detection thresholds
const float MIN_FREQ = 4.0;
const float MAX_FREQ = 8.0;
const float MIN_AMP = 1.88;

// Timing in milliseconds
const unsigned long REQUIRED_DURATION = 7000;
const unsigned long MAX_UPDATE_GAP = 1500;

// LED settings
const unsigned long BLINK_INTERVAL = 250;
const unsigned long BLINK_DURATION = 3000;

// Detection tracking variables
static unsigned long startTime = 0;
static unsigned long lastUpdate = 0;

static bool tracking = false;
static bool confirmed = false;
static bool alertSent = false;

// LED tracking variables
static bool blinking = false;
static bool ledState = false;

static unsigned long blinkStart = 0;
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

    blinkStart = millis();
    lastBlink = millis();

    digitalWrite(LED_BUILTIN, LOW);
}

// Blink LED without blocking sensor sampling
void updateLED()
{
    if (!blinking)
        return;

    unsigned long now = millis();

    if (now - blinkStart >= BLINK_DURATION)
    {
        blinking = false;
        ledState = false;

        digitalWrite(LED_BUILTIN, HIGH);
        return;
    }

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
    startTime = 0;
}

// Evaluate frequency, amplitude and duration
DetectionState updateDetection(float frequencyHz,
                               float amplitudeG,
                               bool valid)
{
    unsigned long now = millis();

    // Reset if measurement updates were interrupted
    if (tracking &&
        now - lastUpdate > MAX_UPDATE_GAP)
    {
        resetDetection();
    }

    lastUpdate = now;

    // Check frequency
    bool frequencyOK =
        frequencyHz >= MIN_FREQ &&
        frequencyHz <= MAX_FREQ;

    // Check amplitude
    bool amplitudeOK =
        amplitudeG >= MIN_AMP;

    // Reset if either condition fails
    if (!valid ||
        !std::isfinite(frequencyHz) ||
        !std::isfinite(amplitudeG) ||
        !frequencyOK ||
        !amplitudeOK)
    {
        resetDetection();
        return NORMAL;
    }

    // Start timing candidate movement
    if (!tracking)
    {
        tracking = true;
        startTime = now;

        Serial.println("Candidate movement detected");

        return CANDIDATE;
    }

    // Check if conditions persist for 7 seconds
    if (now - startTime >= REQUIRED_DURATION)
    {
        // Trigger LED once per event
        if (!confirmed)
        {
            confirmed = true;

            Serial.println("Motion pattern confirmed");

            startLED();
        }

        // Send Bluetooth alert
        if (!alertSent)
        {
            alertSent = sendAlert();
        }

        return CONFIRMED;
    }

    return CANDIDATE;
}
