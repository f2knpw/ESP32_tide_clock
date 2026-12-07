# ESP32_tide_clock
A water based tide clock

This code run on an ESP32 lolin 32 lite and activates water peristaltic pumps to fill/drain a water tank. It follows exactly the tides at your local place and time.

The full project is described on my hackaday's pages : https://hackaday.io/project/206721-a-water-based-tide-clock

PCB and 3d models are accessible on PCBWay shared project : https://www.pcbway.com/project/shareproject/A_water_based_tide_clock_b2e9104c.html

All this is open source open hardware

source code is here : https://github.com/f2knpw/ESP32_tide_clock/blob/master/ESP32_tideClock.ino

See video on Youtube:
[![](https://img.youtube.com/vi/6TPn3TAGhwE/0.jpg)](https://www.youtube.com/watch?v=6TPn3TAGhwE)


# ESP32_tideClock technical description

ESP32 firmware that drives two stepper motors and two LEDs to reflect tide water levels using data from `api-maree.fr`.

## What the Project Does

- Fetches time via NTP (`pool.ntp.org`, `time.nist.gov`) with timezone `CET-1CEST,M3.5.0,M10.5.0/3`.
- Queries `api-maree.fr` (`/tide-extrema` and `/water-levels`) for choosen site `boucau-bayonne-biarritz`.
- Computes height scale per rung (`TOTAL_RUNGS = 24`, mid-tide fixed to `MEAN_LEVEL_RUNG_INDEX = 6.5`).
- Drives two stepper motors in parallel via `FastAccelStepper` (`DIR1_PIN=14`, `STEP1_PIN=12`, `DIR2_PIN=33`, `STEP2_PIN=25`, `ENABLE_PIN=13`).
- Updates the target level every `10` minutes (`TIDE_UPDATE_MINUTES = 10UL`) in normal mode (`STATE_NORMAL`).
- Drives two PWM LEDs (`FLOOD_TIDE_PIN=26` on rising tide, `EBB_TIDE_PIN=27` on falling tide) and one status LED (`LED_PIN=22`).
- Exposes a web server (via `web_server.h`), mDNS name `http://tide.local`, and NetBIOS name `http://tide`.
- Persists per-rung calibration in Flash (`Preferences`, namespace `tideClock`).

## Installation

1. Install the Arduino ESP32 core (code comment: `Espressif Lolin32 lite v3.3.12`).
2. Install the libraries used by `ESP32_tideClock.ino`:
   - `WiFiManager` (tzapu)
   - `ArduinoJson` (v7 required, using `JsonDocument`)
   - `FastAccelStepper` (gin66)
   - ESP32 built-in libraries: `WiFi`, `DNSServer`, `WebServer`, `Ticker`, `HTTPClient`, `WiFiClientSecure`, `ESPmDNS`, `NetBIOS`, `Preferences`, `time.h`.
3. Place `web_server.h` and web_server.cpp in the same directory as `ESP32_tideClock.ino`.
4. Compile and upload `ESP32_tideClock.ino` to the ESP32.

## Running

1. Open the serial monitor at `115200` baud.
2. On first boot without saved Wi-Fi credentials, connect to access point `tide clock config` (timeout `180` seconds) to configure Wi-Fi.
3. Once connected to Wi-Fi, the system boots into `STATE_NORMAL` (`isSynced = false`) and applies a theoretical position as soon as NTP and `api-maree.fr` respond.
4. Open the web UI via `http://tide.local`, `http://tide`, or the ESP32 IP address to send control commands (`SYS:HOME`, `CALIB:BEGIN_STEPS`, `CALIB:NEXT`, `CALIB:END`, `PUMP:UP`, `PUMP:DOWN`, `PUMP:STOP`, `SYS:START_NORMAL`, etc.).

## Technical Choices and parameters
- **Motor control:** Two stepper motors driven through `FastAccelStepper` with manual enable pin handling (`setAutoEnable(false)`, `ENABLE_PIN` active `LOW`).
- **Motor direction:** `#define STEPPER_REVERSE` is defined (if the pumps rotate in the reverse direction !); `applyDirectionSign()` flips step signs between logical values and `FastAccelStepper` calls.
- **Fill vs drain asymmetry:** Draining scales step counts by `DRAIN_STEP_FACTOR = 0.7f` relative to filling steps (if your pumps do not have a symetrical behavior between filling and draining.
- **Tide scaling mode:** `HIGH_COEFF = true` maps daily amplitude between `0` (daily low tide) and `maxTargetRungCoef120` (daily high tide), ignoring actual coefficient value. When `HIGH_COEFF = false`, position scales proportionally to daily tide coefficient around `MEAN_LEVEL_RUNG_INDEX = 6.5`.
- **Motion scheduling:** In `STATE_NORMAL`, a target is computed every `10` minutes (`TIDE_UPDATE_MINUTES`), with speed sized to complete the move in `66%` of the interval (`UPDATE_PERCENT = 66.0f`), clamped between `100` and `9000` steps/s (`ABSOLUTE_MAX_SPEED`).
- **Persistence:**
  - `24`-rung calibration (`rung_1` to `rung_24`) stored in Flash via `Preferences` (default value: `5142857` steps/rung when unset).
- **Networking and resilience:** Triggers `ESP.restart()` if Wi-Fi is disconnected during a `30`-second check (`WIFI_CHECK_INTERVAL_MS`), and retries failed API refreshes every `10` minutes.
- **TLS verification:** `secureClient.setInsecure()` disables SSL certificate validation for `https://api-maree.fr`.
