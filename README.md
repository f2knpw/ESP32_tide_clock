# ESP32_tide_clock
Maregraphe : A water based tide clock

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
- Updates the target level every `4` minutes (`TIDE_UPDATE_MINUTES = 4UL`) in normal mode (`STATE_NORMAL`).
- Drives two PWM LEDs (`FLOOD_TIDE_PIN=26` on rising tide, `EBB_TIDE_PIN=27` on falling tide).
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
4. Open the web UI via `http://tide.local`, `http://tide`, or the ESP32 IP address to send control commands.
   
## Technical Choices and parameters
- **Motor control:** Two stepper motors driven through `FastAccelStepper` with manual enable pin handling (`setAutoEnable(false)`, `ENABLE_PIN` active `LOW`).
- **Motor direction:** `#define STEPPER_REVERSE` is defined (if the pumps rotate in the reverse direction !); `applyDirectionSign()` flips step signs between logical values and `FastAccelStepper` calls.
- **Fill vs drain asymmetry:** Draining scales step counts by `DRAIN_STEP_FACTOR = 0.7f` relative to filling steps (if your pumps do not have a symetrical behavior between filling and draining).
- **Tide scaling mode:** `HIGH_COEFF = true` maps daily amplitude between `0` (daily low tide) and `maxTargetRungCoef120` (daily high tide), ignoring actual coefficient value. When `HIGH_COEFF = false`, position scales proportionally to daily tide coefficient around `MEAN_LEVEL_RUNG_INDEX = 6.5`.
- **Motion scheduling:** In `STATE_NORMAL`, a target is computed every `4` minutes (`TIDE_UPDATE_MINUTES`), with speed sized to complete the move in `75%` of the interval (`UPDATE_PERCENT = 75.0f`), clamped between `100` and `9000` steps/s (`ABSOLUTE_MAX_SPEED`).
- **Persistence:**
  - `24`-rung calibration (`rung_1` to `rung_24`) stored in Flash via `Preferences` (default value: `5142857` steps/rung when unset).
- **Networking and resilience:** Triggers `ESP.restart()` if Wi-Fi is disconnected during a `30`-second check (`WIFI_CHECK_INTERVAL_MS`), and retries failed API refreshes every `10` minutes.
- **TLS verification:** `secureClient.setInsecure()` disables SSL certificate validation for `https://api-maree.fr`.


  # Changing Tide Stations (France, United States & Worldwide)

This guide explains how to change the active tide station in `ESP32_tideClock.ino` across all three supported providers:

* **France (`api-maree.fr`):** French coastal stations with real tide coefficients.
* **United States (`NOAA CO-OPS`):** US coastal stations by 7-digit station ID.
* **Worldwide / China (`Open Waters`):** Global harmonic stations by GPS coordinates (including China, where no public open national API is available).

## 1. Select the Tide Provider

Open `ESP32_tideClock.ino` and locate the **Tide API Providers** configuration block near the top of the file:

```cpp
enum TideProvider {
  TIDE_PROVIDER_FR_API_MAREE,
  TIDE_PROVIDER_US_NOAA,
  TIDE_PROVIDER_OPENWATERS
};

TideProvider activeTideProvider = TIDE_PROVIDER_FR_API_MAREE;
```

Set `activeTideProvider` according to your target source:

* **France:** `TideProvider activeTideProvider = TIDE_PROVIDER_FR_API_MAREE;`
* **United States:** `TIDE_PROVIDER_US_NOAA`
* **Worldwide / China:** `TIDE_PROVIDER_OPENWATERS`

## 2. Configure the Station Identifier or Coordinates

### Option A: French Station (`api-maree.fr`)

Update `siteId` (and `apiKey` if needed) in the French configuration block:

```cpp
// Config FR (api-maree.fr)
const char* apiKey = "0ae_YOUR_API_KEY_9aaf";
const char* siteId = "boucau-bayonne-biarritz";
const char* frTzParam = "Europe/Paris";
```

* Replace `"boucau-bayonne-biarritz"` with the slug of your French port (e.g., `"la-rochelle-pallice"`, `"brest"`, `"saint-malo"`).
* Keep `frTzParam = "Europe/Paris"`.

### Option B: US Station (`NOAA CO-OPS`)

Update `noaaStationId` in the US configuration block:

```cpp
// Config US (NOAA CO-OPS)
const char* noaaStationId = "8518750";
const char* noaaDatum = "MLLW";
const char* noaaTzParam = "lst_ldt";
```

* Replace `"8518750"` with the **7-digit NOAA station ID** of your chosen harbor:
  * **The Battery, NY:** `"8518750"`
  * **Boston, MA:** `"8443970"`
  * **Virginia Key (Miami), FL:** `"8723214"`
  * **Galveston Pier 21, TX:** `"8771450"`
  * **San Francisco, CA:** `"9414290"`
  * **Seattle, WA:** `"9447130"`
* You can look up any official NOAA harmonic station ID at [tidesandcurrents.noaa.gov](https://tidesandcurrents.noaa.gov/).
* Keep `noaaDatum = "MLLW"` (Mean Lower Low Water) and `noaaTzParam = "lst_ldt"` (Local Standard / Local Daylight Time).

### Option C: Worldwide / China (`Open Waters`)

Update `openWatersLat` and `openWatersLon` in the Open Waters configuration block:

```cpp
// Config World (Open Waters api.openwaters.io by coordinates, ex. Shanghai = 31.2304, 121.4737)
const char* openWatersLat = "31.2304";
const char* openWatersLon = "121.4737";
```

* Set `openWatersLat` and `openWatersLon` to the GPS coordinates near your target coast or harbor (for example, Shanghai `31.2304`, `121.4737`, or Qingdao `36.0671`, `120.3826`).
* Open Waters automatically selects the nearest supported harmonic gauge (such as TICON-4 stations) and requires no API key.

## 3. Match the NTP Timezone in `setup()`

Each provider returns tide timestamps in a specific reference timezone, so the ESP32 internal clock (`configTzTime`) must stay aligned:

* **`TIDE_PROVIDER_OPENWATERS`:** timestamps are returned in **UTC (`Z`)**, so `setup()` sets `"UTC0"`.
* **`TIDE_PROVIDER_US_NOAA`:** timestamps are returned in the station's local time (`lst_ldt`). Adjust the POSIX timezone string in `setup()` if your US station is outside Eastern Time.
* **`TIDE_PROVIDER_FR_API_MAREE`:** timestamps are returned in `"Europe/Paris"`, so `setup()` sets `"CET-1CEST,M3.5.0,M10.5.0/3"`.

In `setup()`, locate the provider timezone block:

```cpp
// NTP time aligned with active provider's response timezone
if (activeTideProvider == TIDE_PROVIDER_OPENWATERS) {
  configTzTime("UTC0", "pool.ntp.org", "time.nist.gov");
} else if (activeTideProvider == TIDE_PROVIDER_US_NOAA) {
  configTzTime("EST5EDT,M3.2.0,M11.1.0", "pool.ntp.org", "time.nist.gov");
} else {
  configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "pool.ntp.org", "time.nist.gov");
}
```

Reference POSIX timezone strings:

| Region / Timezone | POSIX Timezone String |
| :--- | :--- |
| **UTC (Open Waters default)** | `"UTC0"` |
| **France (CET / CEST)** | `"CET-1CEST,M3.5.0,M10.5.0/3"` |
| **US Eastern (EST / EDT)** | `"EST5EDT,M3.2.0,M11.1.0"` |
| **US Central (CST / CDT)** | `"CST6CDT,M3.2.0,M11.1.0"` |
| **US Mountain (MST / MDT)** | `"MST7MDT,M3.2.0,M11.1.0"` |
| **US Pacific (PST / PDT)** | `"PST8PDT,M3.2.0,M11.1.0"` |
| **US Alaska (AKST / AKDT)** | `"AKST9AKDT,M3.2.0,M11.1.0"` |
| **US Hawaii (HST, no DST)** | `"HST10"` |

## 4. Compile, Upload, and Verify

1. **Compile & Upload** `ESP32_tideClock.ino` to your ESP32 board (keep `web_server.cpp` and `web_server.h` in the same sketch folder).
2. **Open the Serial Monitor** (`115200 baud`) after reboot and verify:
   * NTP prints the expected date and time matching the active provider's timezone.
   * The API request returns `200 OK` and prints the tide table update confirmation (`[API] Tide data updated successfully.` or `[OPENWATERS] Today's tide time table recorded successfully`).
   * All 25 hourly slots (`Slot 00` through `Slot 00 (J+1)`) display valid heights and rung targets.
3. **Check the Web Interface** (`http://tide.local` or the device IP):
   * Confirm the displayed high/low tide times, current water height, trend arrow (`▲` / `▼`), and target rung match your selected station.
