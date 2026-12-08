
#include <Arduino.h>
#include <bluefruit.h>

// Bluetooth UART service
BLEUart bleuart;

// Timer for simulated alerts
unsigned long lastAlert = 0;

// Bluetooth connection callback
void connect_callback(uint16_t conn_handle)
{
    Serial.println("BLE connected!");
}

// Bluetooth disconnection callback
void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
    Serial.println("BLE disconnected!");
}

// Send alert to phone
void sendAlert()
{
    if (Bluefruit.connected() && bleuart.notifyEnabled())
    {
        bleuart.print("TEST MOTION ALERT");
        Serial.println("Alert sent!");
    }
}

void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println("Starting SynapSense BLE...");

    // Initialize Bluetooth
    Bluefruit.begin();
    Bluefruit.setTxPower(4);
    Bluefruit.setName("SynapSense");

    // Initialize UART service
    bleuart.begin();

    // Connection callbacks
    Bluefruit.Periph.setConnectCallback(connect_callback);
    Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

    // Configure Bluetooth advertising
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

    Serial.println("Advertising started");
}

void loop()
{
    // Simulate a motion detection event every 5 seconds
    if (millis() - lastAlert >= 5000)
    {
        lastAlert = millis();
        sendAlert();
    }

    delay(1);
}
