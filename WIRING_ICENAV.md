# Current ICENAV_BOARD wiring

This target uses the 2.8-inch 240x320 ILI9341 SPI display with XPT2046
resistive touch, its integrated SD slot, and the CH343 serial console.
The ST7735S wiring in WIRING_BUTTONS.md belongs to the older ESP32S3_N16R8 target.

| GPS module pin | ESP32 pin |
| --- | --- |
| TX | GPIO18 (GPS UART RX) |
| RX | GPIO17 (GPS UART TX) |
| GND | GND |

Keep the existing module power supply. Disconnect power before changing wires.
GPIO43/44 are reserved for COM10's UART0 console; do not connect GPS there.
The NEO-6M link uses 9600 baud, 8N1. AT6558D/PCAS commands are disabled.

Display and SD SPI signals: SCK42, MOSI2, MISO41. IMU SDA38, SCL39.
Touch uses separate GPIOs to keep its T_DO output off the SD MISO line.

The display header is labeled VCC, GND, CS, RESET, DC, SDI(MOSI), SCK,
LED, SDO(MISO), T_CLK, T_CS, T_DIN, T_DO, T_IRQ. Wire it as follows:

| Module pin | ESP32-S3 pin |
| --- | --- |
| VCC, GND, LED | Keep existing power and backlight wiring |
| CS | GPIO10 |
| RESET | GPIO6 |
| DC | GPIO9 |
| SDI(MOSI) | GPIO2 |
| SCK | GPIO42 |
| SDO(MISO) | Leave disconnected; the display does not need reads |
| T_CLK | GPIO5 |
| T_CS | GPIO40 |
| T_DIN | GPIO7 |
| T_DO | GPIO4 |
| T_IRQ | Leave disconnected; touch is polled |

The card slot uses its own four-pin header on the opposite edge of the board.
Connect the pins by their printed labels: SD_CS to GPIO1, SD_MOSI to GPIO2,
SD_MISO to GPIO41, and SD_SCK to GPIO42. Touch has its own clock, data-in,
data-out, and chip-select wires. The display SDO(MISO) remains disconnected.

On the first touch-enabled boot, tap the screen within 15 seconds to start
calibration, tap the targets in order, then tap once to continue. If touch is
not connected yet, the device continues booting and offers calibration again
on its next boot. Calibration is saved in LittleFS.

Firmware starts in REAL mode. The map status shows REAL FIX, SEARCHING,
NO GPS DATA, STALE, or FAKE, plus satellites, SD mount state, and live readings.
Fixes expire after three seconds without a valid position. The age beside
REAL FIX/STALE is seconds since the last valid position. Display refresh is
200 ms; new measurements arrive at the receiver's configured update rate.

Serial diagnostics at 115200 baud: `gps` reports UART counters, fix age,
coordinates, speed, UTC and display values; `gpsraw` prints recent sentences.
`fake` enables the indoor position; `real` waits for a new real position.
