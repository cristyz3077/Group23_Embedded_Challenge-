#ifndef BLE_ALERT_H
#define BLE_ALERT_H

// Initialize Bluetooth
void setupBLE();

// Check Bluetooth connection
bool isBLEConnected();

// Send a motion pattern alert
bool sendAlert();

#endif
