# ESP32-S3 N16R8 / ST7735S button build

Experimental IceNav adaptation: 256x320 UI reduced to 128x160. Small text is a physical display limitation. Five buttons drive a yellow cursor; Select clicks, hold Select and move to drag. Landscape rotation is disabled.

Disconnect power when wiring. GPIO numbers are board labels. Each button connects its GPIO to GND; firmware enables internal pull-ups. Do not connect buttons to 5V. Potentiometers are not used.

| Component | Pin | ESP32 GPIO |
|---|---|---|
| Button Up | signal | 4 |
| Button Down | signal | 5 |
| Button Left | signal | 7 |
| Button Right | signal | 15 |
| Button Select | signal | 16 |
| ST7735S | SCL / SCK | 12 |
| ST7735S | SDA / MOSI | 11 |
| ST7735S | CS | 10 |
| ST7735S | DC / A0 | 9 |
| ST7735S | RES / RST | 6 |
| SD | CLK | 12 |
| SD | MOSI | 11 |
| SD | MISO | 13 |
| SD | CS | 21 |
| MPU9250 | SDA | 38 |
| MPU9250 | SCL | 39 |
| MPU9250 | AD0 | GND |
| MPU9250 | NCS if exposed | 3.3V |
| NEO-6M | TX | 18 |
| NEO-6M | RX | 17 |

All grounds connect to ESP32 GND. MPU9250 power: 3.3V. Display VCC and BL: use the module's rated supply/backlight circuit; GPIO45 is unused. SD and GPS supply voltage depends on the breakout regulator; ESP32 signal levels must remain 3.3V. The display DC changed from upstream GPIO3 to GPIO9.

This target uses the CH343 UART USB port, with native USB CDC disabled. Close serial monitors before uploading.

```powershell
$env:PYTHONUTF8 = "1"
$env:PYTHONIOENCODING = "utf-8"
py -3.11 -m platformio run -e ESP32S3_N16R8
py -3.11 -m platformio run -e ESP32S3_N16R8 -t upload --upload-port COM10
py -3.11 -m platformio run -e ESP32S3_N16R8 -t uploadfs --upload-port COM10
py -3.11 -m platformio device monitor --port COM10 --baud 115200
```

Copy maps to SD using the upstream SD Card File Structure guide. GPS is generic NMEA with automatic baud detection; AT6558D commands remain disabled. Press Select while moving to scroll or drag. Actual colors/offsets can depend on the ST7735S panel variant and need on-device checking.

A full pre-install flash backup is saved as `original-com10-16mb.bin` in this folder.

Build output is at `D:/CodexBuild/IceNav/build/ESP32S3_N16R8`. PlatformIO tools and packages were moved to `D:/CodexBuild/IceNav/` to resolve a full C: drive; the original `.platformio` paths are directory junctions. This target uses precompiled SDK libraries because the optional custom SDK dependency fetch failed. The MPU9250 startup and sensor-task guards were corrected.

Validation: firmware and LittleFS uploads passed esptool hash verification. A 30-second reset/boot capture reached the IceNav prompt with one boot and no panic. MPU9250/AK8963 I2C communication errors were observed; check its wiring and power before using compass readings. Display appearance and physical button operation need on-device confirmation. Boot log: `boot-check.log`.
