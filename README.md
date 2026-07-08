# LinkX Dual Control Robot — BLE + WiFi Simultaneous Control

## Objective
Drive the same rover from either the WiFi web dashboard or any generic BLE-UART phone app at the same time, with the dashboard showing which source is currently "in control" and letting you lock BLE out on demand.

## Real-World Applications
Hybrid remote-control products (app + web), redundant control links for field robots, classroom demos of BLE vs WiFi control latency/range.

## Hardware & Pin Mapping
Uses only the board's built-in motor driver, RGB, and buzzer — no extra sensors wired for this project. BLE runs on the ESP32-S3's onboard radio, no extra hardware.

## BLE Protocol
Service: Nordic UART Service (`6E400001-B5A3-F393-E0A9-E50E24DCCA9E`) — compatible with most generic "BLE UART/Serial" apps (e.g. "Serial Bluetooth Terminal" BLE mode, nRF Connect, LightBlue).
- Write single ASCII bytes to the RX characteristic (`6E400002-...`): `F`, `B`, `L`, `R`, `S`
- No custom app required to test — nRF Connect's "write" panel is enough

## Dashboard
- WiFi WebSocket connection dot + BLE connection dot (grey=advertising, blue=device connected)
- **Active Control Source** badge — updates live to whichever source (WiFi dashboard or BLE app) sent the most recent command
- **Control Lock** toggle: "Both Enabled" vs "WiFi Only" (locks out BLE commands entirely)
- Standard drive D-pad (WiFi side) + event log with CSV download

## RGB / Buzzer Logic
- Green = WiFi is the active control source
- Blue = BLE is the active control source
- Purple = boot/OTA
- 2 beeps on BLE device connect, click on each command, standard boot chime

## Automation Rules
- **Dead-man safety**: motors auto-stop if no command (from either source) refreshes within 800ms
- **Lock rule**: when "WiFi Only" is active, BLE writes are silently ignored (but BLE stays connected/advertising so it can be re-enabled without re-pairing)

## Data Logging & OTA
Same LittleFS `/log.csv` + `ArduinoOTA` pattern as the other projects (hostname `linkx-dualbot`). BLE connect/disconnect and every command source are logged.

## Power Notes
Running WiFi AP + BLE simultaneously on ESP32-S3 shares the single radio — expect slightly higher idle current and occasional minor latency under heavy simultaneous traffic on both links; fine for manual driving, not recommended for high-frequency telemetry on both at once.

## Testing Procedure
1. Flash + upload `/data`, power on — confirm dashboard connects and BLE shows "advertising"
2. Pair with nRF Connect (or similar), connect to `LinkX-DualBot-BLE`, write `F` to the RX characteristic — confirm motors move, dashboard badge flips to "BLE", RGB turns blue
3. Drive from the dashboard D-pad — confirm badge flips back to "WiFi", RGB turns green
4. Enable "WiFi Only" lock, send a BLE command — confirm it's ignored and logged as such
5. Let it sit mid-drive without sending commands — confirm dead-man auto-stop after ~800ms

## Folder Structure
```
ble_wifi_robot/
├── dual_control_robot.ino
├── data/
│   └── index.html
└── README.md
```

## Libraries
`ESPAsyncWebServer`, `AsyncTCP`, `ArduinoJson`, `LittleFS`, `ArduinoOTA` (bundled), and the ESP32 core's built-in `BLEDevice`/`BLEServer`/`BLEUtils`/`BLE2902` (no separate install needed — part of the `esp32` board package).

## Future Improvements
- Add a BLE TX notification stream so a phone app can also *display* live status (characteristic is already created and ready — just call `txChar->setValue(...); txChar->notify();`)
- Add per-source command rate limiting to prevent one link from starving the other
- Build a minimal custom BLE companion app instead of relying on generic UART terminal apps
