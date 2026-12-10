
#include <Arduino.h>
#include <bluefruit.h>
#include "ble_alert.h"

static BLEUart bleuart;

static void connect_callback(uint16_t conn_handle)
{
    Serial.println("BLE connected!");
}

static void disconnect_callback(uint16_t conn_handle,
                                uint8_t reason)
{
    Serial.println("BLE disconnected!");
}

void setupBLE()
{
    Bluefruit.begin();

    // Reserve the onboard LED for our motion warning
    Bluefruit.autoConnLed(false);

    Bluefruit.setTxPower(4);
    Bluefruit.setName("SynapSense");

    bleuart.begin();

    Bluefruit.Periph.setConnectCallback(connect_callback);
    Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

    Bluefruit.Advertising.addFlags(
        BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE
    );

    Bluefruit.Advertising.addTxPower();
    Bluefruit.Advertising.addService(bleuart);
    Bluefruit.ScanResponse.addName();

    Bluefruit.Advertising.restartOnDisconnect(true);
    Bluefruit.Advertising.setInterval(32, 244);
    Bluefruit.Advertising.setFastTimeout(30);
    Bluefruit.Advertising.start(0);

    Serial.println("BLE advertising started");
}

bool isBLEConnected()
{
    return Bluefruit.connected();
}

bool sendAlert()
{
    if (Bluefruit.connected() && bleuart.notifyEnabled())
    {
        const char message[] = "SEIZURE DETECTED";

        size_t sent = bleuart.print(message);

        if (sent == sizeof(message) - 1)
        {
            Serial.println("Alert sent!");
            return true;
        }
    }

    return false;
}

bool sendRecovery()
{
    if (Bluefruit.connected() && bleuart.notifyEnabled())
    {
        const char message[] = "BACK TO NORMAL";

        size_t sent = bleuart.print(message);

        if (sent == sizeof(message) - 1)
        {
            Serial.println("Recovery message sent!");
            return true;
        }
    }

    return false;
}
