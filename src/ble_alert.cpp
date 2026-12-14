
#include <Arduino.h>
#include <bluefruit.h>
#include "ble_alert.h"

static BLEUart bleuart;

// Callback functions for Bluetooth connection and disconnection
static void connect_callback(uint16_t conn_handle)
{
    Serial.println("BLE connected!");
}

static void disconnect_callback(uint16_t conn_handle,
                                uint8_t reason)
{
    Serial.println("BLE disconnected!");
}

// Initialize Bluetooth Low Energy communication
void setupBLE()
{
    Bluefruit.begin();

    // Reserve the onboard LED for our motion warning
    Bluefruit.autoConnLed(false);

    // Set transmission power to 4 dBm and assign the device name
    Bluefruit.setTxPower(4);
    Bluefruit.setName("SynapSense");

    // Initialize the Nordic UART Service for sending messages
    bleuart.begin();

    Bluefruit.Periph.setConnectCallback(connect_callback);
    Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

    // Allow the device to be discovered by nearby smartphones
    Bluefruit.Advertising.addFlags(
        BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE
    );

    Bluefruit.Advertising.addTxPower();
    Bluefruit.Advertising.addService(bleuart);
    Bluefruit.ScanResponse.addName();

    // Resume advertising automatically when the phone disconnects
    Bluefruit.Advertising.restartOnDisconnect(true);
    // Fast advertising interval: 20 ms
    // Slow advertising interval: 152.5 ms
    Bluefruit.Advertising.setInterval(32, 244);
    // Switch to slow advertising after 30 seconds to reduce power usage
    Bluefruit.Advertising.setFastTimeout(30);
    // Continue advertising until a connection is established
    Bluefruit.Advertising.start(0);

    Serial.println("BLE advertising started");
}

bool isBLEConnected()
{
    return Bluefruit.connected();
}

// Send a notification when seizure-like movement is confirmed
bool sendAlert()
{
    // Ensure the phone is connected and notifications are enabled
    if (Bluefruit.connected() && bleuart.notifyEnabled())
    {
        const char message[] = "SEIZURE DETECTED";

        size_t sent = bleuart.print(message);

        // Check that all message bytes were sent, excluding the null terminator
        if (sent == sizeof(message) - 1)
        {
            Serial.println("Alert sent!");
            return true;
        }
    }

    return false;
}

// Notify the user when the device resumes normal monitoring
bool sendRecovery()
{
    if (Bluefruit.connected() && bleuart.notifyEnabled())
    {
        const char message[] = "BACK TO NORMAL";

        size_t sent = bleuart.print(message);

        // Check that the complete recovery message was sent
        if (sent == sizeof(message) - 1)
        {
            Serial.println("Recovery message sent!");
            return true;
        }
    }

    return false;
}
