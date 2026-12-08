# SynapSense Bluetooth Module

## Hardware
- Seeed Studio XIAO nRF52840 Sense
- Adafruit Bluefruit BLE library
- nRF Connect for Mobile

## Integration

Include the Bluetooth header in main.cpp:

```cpp
#include "ble_alert.h"
```

Inside the existing setup():

```cpp
setupBLE();
```

When the motion detection algorithm confirms a target pattern:

```cpp
sendAlert();
```

Connection status can be checked using:

```cpp
isBLEConnected();
```

## Testing
1. Upload the demonstration firmware.
2. Open nRF Connect.
3. Connect to SynapSense.
4. Enable notifications on the UART TX characteristic.
5. Observe TEST MOTION ALERT every five seconds.

## Status
- BLE advertising: Passed
- Smartphone connection: Passed
- Two-way communication: Passed
- Simulated alert transmission: Passed
- Battery-powered operation: Pending
- Reusable module compilation and algorithm integration: Pending

Educational prototype only. Not a medical device.
