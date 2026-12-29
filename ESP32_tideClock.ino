#include <WiFi.h>          //https://github.com/esp8266/Arduino

#include "web_server.h"   //tideClock webserver

//needed for library
#include <DNSServer.h>
#include <WebServer.h>
#include <WiFiManager.h>          //https://github.com/tzapu/WiFiManager

//for LED status
#include <Ticker.h>
Ticker ticker;

#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>   // ArduinoJson v7 requis (JsonDocument)
#include <ESPmDNS.h>
#include <NetBIOS.h>       // Network request for Windows
#include <Preferences.h>
#include <time.h>

// library for stepper motor : board Espressif Lolin32 lite v3.3.12
#include "FastAccelStepper.h" //https://github.com/gin66/FastAccelStepper/tree/master

// Décommenter pour inverser le sens de rotation des moteurs pas à pas
#define STEPPER_REVERSE


// -------------------------------------------------------------------------
// RAM RTC
// RTC_NOINIT_ATTR : survives software reset, watchdog, esp_restart() and deep sleep.
// (RTC_DATA_ATTR is re-initialised on every reset except deep-sleep wake-up.)
// Content is random at power-on -> the magic number is mandatory.
// -------------------------------------------------------------------------
#define RTC_MAGIC_KEY 0xCAFE1234
RTC_NOINIT_ATTR uint32_t rtcMagicNumber;
RTC_NOINIT_ATTR long     rtcStepper1Pos;
RTC_NOINIT_ATTR long     rtcStepper2Pos;
RTC_NOINIT_ATTR uint32_t rtcWasNormal;   // 1 = system was in NORMAL mode before reset
long logStepperPosition = 0;

// --- Signalisation ---
#define LED_PIN 22
unsigned long lastLedToggle = 0;

// --- Wi-Fi Configuration ---
const unsigned long WIFI_CHECK_INTERVAL_MS = 30000UL;
unsigned long lastWifiCheck = 0;

// --- Tide API Providers (FR api-maree.fr + US NOAA CO-OPS + World Open Waters) ---
enum TideProvider {
  TIDE_PROVIDER_FR_API_MAREE,
  TIDE_PROVIDER_US_NOAA,
  TIDE_PROVIDER_OPENWATERS
};

TideProvider activeTideProvider = TIDE_PROVIDER_FR_API_MAREE;

// Config FR (api-maree.fr)
const char* apiKey = "0ae3_YOUR_API_KEY_aaf"; //https://api-maree.fr/ --> for French Atlantic tides
const char* siteId = "boucau-bayonne-biarritz";
const char* frTzParam = "Europe/Paris";
//attribution : Données de marée fournies par api-maree.fr sous licence CC BY, calculées à partir de composantes harmoniques Ifremer / PREVIMER, elles-mêmes sous licence CC BY.

// Config US (NOAA CO-OPS station ID, ex. "8518750" = The Battery NY, "9414290" = San Francisco)
const char* noaaStationId = "8518750";
const char* noaaDatum = "MLLW";
const char* noaaTzParam = "lst_ldt";

// Config World (Open Waters api.openwaters.io by coordinates, ex. Shanghai = 31.2304, 121.4737)
const char* openWatersLat = "31.2304";
const char* openWatersLon = "121.4737";

const unsigned long API_RETRY_INTERVAL_MS = 10UL * 60UL * 1000UL; // retry every 10 min on failure
unsigned long lastApiAttempt = 0;

// --- Steppers pins ---
#define DIR1_PIN 14
#define STEP1_PIN 12
#define DIR2_PIN 33
#define STEP2_PIN 25
#define ENABLE_PIN 13

//Leds pins
#define EBB_TIDE_PIN 27
#define FLOOD_TIDE_PIN 26
// Configuration PWM LEDC (Compatible ESP32 Core v3.x)
const int LEDC_FREQ = 5000;     // 5 kHz
const int LEDC_RES = 8;         // Résolution 8 bits (0 - 255)
const int LED_BRIGHTNESS = 255;  // Intensity  (~100% de 255)

// --- Instances FastAccelStepper ---
FastAccelStepperEngine engine;
FastAccelStepper *stepper1 = NULL;
FastAccelStepper *stepper2 = NULL;

// --- Speeds & Tide Update Timing ---
const uint32_t ABSOLUTE_MAX_SPEED     = 9000;
const uint32_t DRAIN_SPEED            = 8000; //almost 3h to fully drain the rock
const uint32_t CALIB_SPEED            = 8000; // 1 rung needs 3300 steps/s speed
const uint32_t MOTOR_ACCEL            = 3000;
const unsigned long TIDE_UPDATE_MINUTES = 4UL; // update interval (minutes)
const float UPDATE_PERCENT            = 75.0f; // % of this interval to fill (needed to compute speed)
const float DRAIN_STEP_FACTOR         = 0.3f ; //factor to multiply steps when draining (to balance difference between filling and draiing)
bool isDraining = false;

bool HIGH_COEFF = true; // true = tide is always at coeff 120 (low tide -> rung 0, high tide -> maxTargetRungCoef120)
                        // false = tide is proportionnal to current tide coefficient
const unsigned long HIGH_COEFF_AUTO_SYNC_MINUTES = 15UL * 60UL; // 15h max FR (set 18h for USA and to 25h max for a global daytime regime)
unsigned long highCoeffCycleStartMillis = 0;
bool highCoeffCycleTimerActive = false;

// Facteur de lissage de l'échelle au changement de jour (0.0 = pas de saut, 1.0 = remplacement immédiat)
const float DAILY_SCALE_BLEND_ALPHA = 0.25f;
bool hasPreviousDayScale = false;

// --- state machine and Calibration ---
enum SystemState {
  STATE_IDLE,           // Waiting
  STATE_NORMAL,         // normal tide Mode
  STATE_DRAINING_ZERO,  // draining the water tank (homing physical zero)
  STATE_CALIBRATING     // calibration step by step (using ladder rungs visually)
};

SystemState currentState = STATE_IDLE;
bool isHomed = false;                  // true only when the physical zero or theoretical start is known
bool isSynced = false;                 // false after reboot until homing, calibration or manual rung
bool pendingTheoreticalInit = false;   // true if API/NTP was not ready during setup()

// --- physical ladder on the 3d model ---
const int TOTAL_RUNGS = 24;
const float MEAN_LEVEL_RUNG_INDEX = 6.5;                     // mid tide fixed to rung 6.5
int maxTargetRungCoef120 = 2 * MEAN_LEVEL_RUNG_INDEX;     // high tide coef 120 = rung 13 (exact by construction)
float meanWaterLevelHeight = 0.0f;                        // today's mid tide level (m)
float stepHeightPerRung     = 0.0f;                       // height per rung (m)
bool  scaleValid            = false;
float dailyLowTideHeight    = 0.0f;
float dailyHighTideHeight   = 0.0f;

long rungRelativeSteps[TOTAL_RUNGS]; // recorded motor steps for each rung
int currentCalibrationRung = 0;

// Variables for non blocking emergency draining
long drainTargetSteps = 0;
long drainStartPos = 0;

// --- Clock & System ---
bool isTimeAvailable = false;
int lastFetchedDay = -1;
unsigned long lastUpdateMinutesKey = 0xFFFFFFFFUL;

Preferences preferences;
WiFiClientSecure secureClient;

// Tide time table: index 0..23 = today 00h..23h, index 24 = tomorrow 00h, index 25 = tomorrow 01h
const int LEVEL_SLOTS = 26;
float hourlyWaterLevels[LEVEL_SLOTS];
bool hourlyLevelsValid = false;




TideExtremum dailyExtrema[MAX_DAILY_EXTREMA];
int dailyExtremaCount = 0;
bool dailyExtremaValid = false;

// --- functions Declarations ---
long applyDirectionSign(long steps);
long getLogicalMotorPosition();
void setLogicalMotorPosition(long logicalSteps);
void moveLogicalMotorTo(long logicalSteps);
void runLogicalMotorsForward();
void runLogicalMotorsBackward();
long getEffectiveRungSteps(int rungIdx, bool forEmptying);
void logCurrentSteppersStatus(const char* actionLabel);
float getCurrentTideTargetRung();
void setDriversEnabled(bool enabled);
void stopDualPumps();
void processCalibrationCommand(String command);
void startEmptyingProcess();
void stopEmptyingProcess();
void confirmPhysicalZero();
void finishCalibration();
void saveRelativeRung(int rungIndex, long steps);
void loadCalibrationFromFlash();
void savePositionsToRTC();
bool restorePositionsFromRTC();
bool applyTheoreticalPositionFromNow();
bool waitForNtp(unsigned long timeoutMs);
bool refreshTideData();
void resetDailyExtremaBuffer();
bool parseDateOffsetAndHourMinute(const String& dtStr, const String& todayStr, const String& tomorrowStr,
                                  int& outDayOffset, int& outHour, int& outMinute);
bool parseHourMinuteFromText(const String& dtStr, int& outHour, int& outMinute);
bool fetchFrMareeExtremaWindow(const String& site, const String& fromDate, const String& toDate,
                                const String& tz, const String& todayStr, const String& tomorrowStr,
                                int fallbackDayOffset, float& lowestTideHeight, float& highestTideHeight,
                                int& currentCoefficient);
bool getFrMareeExtremaAndComputeScale(const struct tm& day, bool blendWithPrevious);
bool getFrMareeWaterLevels(const struct tm& day);
bool getNoaaExtremaAndComputeScale(const struct tm& day, bool blendWithPrevious);
bool getNoaaWaterLevels(const struct tm& day);
bool getOpenWatersExtremaAndComputeScale(const struct tm& day, bool blendWithPrevious);
bool getOpenWatersWaterLevels(const struct tm& day);
bool getTideExtremaAndComputeScale(const struct tm& day, bool blendWithPrevious);
bool getWaterLevels(const struct tm& day);
bool httpGetJson(const String& url, JsonDocument& doc);
void printLocalTime();
bool calculateScaleFromTides(float highTideHeight, float lowTideHeight, int coefficient, bool blendWithPrevious);
float getExtremumRungTarget(const TideExtremum& ext);
bool getActiveExtremaBracket(float totalMinutes, TideExtremum& outPrev, TideExtremum& outNext);
float convertHeightToRungIndex(float height);
float convertHeightToRungIndexAtMinutes(float height, float totalMinutes);
long convertFractionalRungToAbsoluteSteps(float fractionalRung, bool forEmptying);
long convertRungToAbsoluteSteps(int targetRung, bool forEmptying);
bool interpolateFromDailyExtrema(float totalMinutes, float& outHeight);
float getInterpolatedWaterLevelAtMinutes(float totalMinutes);
void updateCurrentTideLevel();
void handleTideSchedule();
unsigned long getHighCoeffAutoSyncMinutes();
unsigned long getDynamicHighCoeffAutoSyncMinutes();
void handleHighCoeffAutoSync();
void handleWifi();
void handleLedBlink();
float getFractionalRungFromPosition(bool forEmptying);
void setFractionalRungPosition(float targetRung);

long applyDirectionSign(long steps) {
#ifdef STEPPER_REVERSE
  return -steps;
#else
  return steps;
#endif
}

long getLogicalMotorPosition() {
  if (!stepper1) {
    return 0;
  }
  return applyDirectionSign(stepper1->getCurrentPosition());
}

void setLogicalMotorPosition(long logicalSteps) {
  long rawSteps = applyDirectionSign(logicalSteps);
  if (stepper1) {
    stepper1->setCurrentPosition(rawSteps);
  }
  if (stepper2) {
    stepper2->setCurrentPosition(rawSteps);
  }
}

void moveLogicalMotorTo(long logicalSteps) {
  long rawSteps = applyDirectionSign(logicalSteps);
  if (stepper1) {
    stepper1->moveTo(rawSteps);
  }
  if (stepper2) {
    stepper2->moveTo(rawSteps);
  }
}

void runLogicalMotorsForward() {
#ifdef STEPPER_REVERSE
  if (stepper1) {
    stepper1->runBackward();
  }
  if (stepper2) {
    stepper2->runBackward();
  }
#else
  if (stepper1) {
    stepper1->runForward();
  }
  if (stepper2) {
    stepper2->runForward();
  }
#endif
}

void runLogicalMotorsBackward() {
#ifdef STEPPER_REVERSE
  if (stepper1) {
    stepper1->runForward();
  }
  if (stepper2) {
    stepper2->runForward();
  }
#else
  if (stepper1) {
    stepper1->runBackward();
  }
  if (stepper2) {
    stepper2->runBackward();
  }
#endif
}

long getEffectiveRungSteps(int rungIdx, bool forEmptying) {
  if (rungIdx < 0) {
    return 0;
  }
  if (rungIdx >= TOTAL_RUNGS) {
    return 0;
  }
  long baseSteps = rungRelativeSteps[rungIdx];
  if (forEmptying) {
    long scaledSteps = lroundf(static_cast<float>(baseSteps) * DRAIN_STEP_FACTOR);
    if (scaledSteps < 1) {
      scaledSteps = 1;
    }
    return scaledSteps;
  }
  return baseSteps;
}

void logCurrentSteppersStatus(const char* actionLabel) {
  long pos1Logical = 0;
  long pos2Logical = 0;
  long pos1Raw = 0;
  long pos2Raw = 0;

  if (stepper1) {
    pos1Raw = stepper1->getCurrentPosition();
    pos1Logical = applyDirectionSign(pos1Raw);
  }
  if (stepper2) {
    pos2Raw = stepper2->getCurrentPosition();
    pos2Logical = applyDirectionSign(pos2Raw);
  }

  float currentRung = getFractionalRungFromPosition(false);
  Serial.printf("[PUMP %s] Rung : %.2f | Stepper1 : %ld steps (raw %ld) | Stepper2 : %ld steps (raw %ld)\n",
                actionLabel, currentRung, pos1Logical, pos1Raw, pos2Logical, pos2Raw);
}

void tick() {
  int state = digitalRead(LED_PIN);
  digitalWrite(LED_PIN, !state);
}

//gets called when WiFiManager enters configuration mode
void configModeCallback(WiFiManager *myWiFiManager) {
  Serial.println("Entered config mode");
  Serial.println(WiFi.softAPIP());
  Serial.println(myWiFiManager->getConfigPortalSSID());
  ticker.attach(0.2, tick);
}

// =========================================================================
// SETUP
// =========================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // Attach LEDC with frequency and resolution (Compatible ESP32 Core v3.x)
  ledcAttach(FLOOD_TIDE_PIN, LEDC_FREQ, LEDC_RES);
  ledcAttach(EBB_TIDE_PIN, LEDC_FREQ, LEDC_RES);

  // dimmed at startup
  ledcWrite(FLOOD_TIDE_PIN, 0);
  ledcWrite(EBB_TIDE_PIN, 0);

  // Steppers Initialisation via FastAccelStepper Engine
  pinMode(ENABLE_PIN, OUTPUT);
  setDriversEnabled(false); // Disabled at startup until a motion is requested

  engine.init();
  stepper1 = engine.stepperConnectToPin(STEP1_PIN);
  stepper2 = engine.stepperConnectToPin(STEP2_PIN);

  if (stepper1) {
    stepper1->setDirectionPin(DIR1_PIN);
    stepper1->setAutoEnable(false);
    stepper1->setAcceleration(MOTOR_ACCEL);
  }
  if (stepper2) {
    stepper2->setDirectionPin(DIR2_PIN);
    stepper2->setAutoEnable(false);
    stepper2->setAcceleration(MOTOR_ACCEL);
  }

  preferences.begin("tideClock", false);

  loadCalibrationFromFlash();

  // Read steppers position from RAM RTC if available (without triggering homing)
  bool restored = restorePositionsFromRTC();

  // 1. Configure host name for Box / DHCP
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("tide");
  WiFi.setAutoReconnect(true);

  // 2. Connection to Wi-Fi
  ticker.attach(0.6, tick);

  WiFiManager wifiManager;
  wifiManager.setAPCallback(configModeCallback);
  wifiManager.setConfigPortalTimeout(180);

  if (!wifiManager.autoConnect("tide clock config")) {
    Serial.println("failed to connect and hit timeout");
    ESP.restart();
    delay(1000);
  }

  Serial.print("connected to wifi: ");
  Serial.println(WiFi.SSID());
  Serial.println(" ");
  ticker.detach();

  // 3. DNS local mDNS (http://tide.local)
  if (MDNS.begin("tide")) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("mDNS server started : http://tide.local");
  } else {
    Serial.println("Error while starting mDNS");
  }

  // 4. NetBIOS for Windows (http://tide)
  NBNS.begin("tide");

  // web server start
  setupWebServer();

  secureClient.setInsecure();

  // NTP time aligned with active provider's response timezone
  if (activeTideProvider == TIDE_PROVIDER_OPENWATERS) {
    configTzTime("UTC0", "pool.ntp.org", "time.nist.gov");
  } else if (activeTideProvider == TIDE_PROVIDER_US_NOAA) {
    configTzTime("EST5EDT,M3.2.0,M11.1.0", "pool.ntp.org", "time.nist.gov");
  } else {
    configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "pool.ntp.org", "time.nist.gov");
  }

  if (waitForNtp(10000)) {
    refreshTideData();
  }

  // Boot directly into RUNNING mode with isSynced = false
  isSynced = false;
  currentState = STATE_NORMAL;
  lastUpdateMinutesKey = 0xFFFFFFFFUL;

  if (!applyTheoreticalPositionFromNow()) {
    if (restored) {
      isHomed = true;
      setLogicalMotorPosition(rtcStepper1Pos);
    } else {
      isHomed = true;
      setLogicalMotorPosition(0);
    }
    pendingTheoreticalInit = true;
    Serial.println("[BOOT] Started in RUNNING (isSynced = false), waiting for NTP/API for theoretical position.");
  }

  logStepperPosition = millis();
}

// =========================================================================
// LOOP
// =========================================================================
void loop() {
  handleWebServer();
  handleWifi();

  // handle LED blinking during draining (homing lost / security draining)
  if (currentState == STATE_DRAINING_ZERO) {
    handleLedBlink();
  } else {
    digitalWrite(LED_PIN, HIGH);
  }

  // Vérification de la fin du vidage d'urgence (géré de manière non bloquante en arrière-plan)
  if (currentState == STATE_DRAINING_ZERO) {
    if (labs(getLogicalMotorPosition() - drainStartPos) >= drainTargetSteps) {
      confirmPhysicalZero();
      currentState = STATE_NORMAL;
      lastUpdateMinutesKey = 0xFFFFFFFFUL; // force a tide update
      Serial.println("[SYSTEM] Emergency draining finished. Homing/Zero calibrated -> Switch to NORMAL MODE.");
    }
  }

  // save position to RAM RTC (only when the zero is known) et log toutes les 60s
  if (currentState != STATE_DRAINING_ZERO) {
    savePositionsToRTC();
  }

  // tide data refresh + periodic update (no blocking HTTP while pumps are in manual motion)
  if (currentState == STATE_NORMAL || currentState == STATE_IDLE) {
    handleTideSchedule();
    handleHighCoeffAutoSync();
  }

  bool motorsMoving = false;
  if ((stepper1 && stepper1->isRunning()) || (stepper2 && stepper2->isRunning())) {
    motorsMoving = true;
  }

  if (currentState == STATE_IDLE) {
    setDriversEnabled(false);
  } else if (currentState == STATE_NORMAL && !motorsMoving) {
    setDriversEnabled(false);
  }
}

void setDriversEnabled(bool enabled) {
  if (enabled) {
    digitalWrite(ENABLE_PIN, LOW);
  } else {
    digitalWrite(ENABLE_PIN, HIGH);
  }
}

void handleLedBlink() {
  if (millis() - lastLedToggle >= 250) {
    lastLedToggle = millis();
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }
}

void handleWifi() {
  if (millis() - lastWifiCheck < WIFI_CHECK_INTERVAL_MS) {
    return;
  }
  lastWifiCheck = millis();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WIFI] Disconnected -> reconnecting...");
    ESP.restart();
  }
}

void handleTideSchedule() {
  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 0)) {
    return;   // non blocking
  }
  isTimeAvailable = true;

  // New day (or data never fetched): refresh, with retry interval on failure
  if (timeInfo.tm_mday != lastFetchedDay) {
    if (lastApiAttempt == 0 || millis() - lastApiAttempt >= API_RETRY_INTERVAL_MS) {
      Serial.println("\n[NTP] New day / missing data : tide API --> update tides.");
      if (refreshTideData()) {
        lastUpdateMinutesKey = 0xFFFFFFFFUL; // force an update with the new data
        if (!isSynced && pendingTheoreticalInit) {
          applyTheoreticalPositionFromNow();
        }
      }
    }
  }

  unsigned long minutesSinceMidnight = static_cast<unsigned long>(timeInfo.tm_hour) * 60UL + static_cast<unsigned long>(timeInfo.tm_min);
  unsigned long currentSlotKey = ((static_cast<unsigned long>(timeInfo.tm_yday) * 1440UL) + minutesSinceMidnight) / TIDE_UPDATE_MINUTES;

  if (currentState == STATE_NORMAL && currentSlotKey != lastUpdateMinutesKey) {
    lastUpdateMinutesKey = currentSlotKey;
    updateCurrentTideLevel();
  }
}

// -------------------------------------------------------------------------
// RAM RTC & Periodic Logging
// -------------------------------------------------------------------------
void savePositionsToRTC() {
  if (!isHomed) {
    return;
  }

  long p1 = getLogicalMotorPosition();
  long p2 = getLogicalMotorPosition();

  // During calibration the motor position is relative to the last validated rung
  if (currentState == STATE_CALIBRATING) {
    long base = convertRungToAbsoluteSteps(currentCalibrationRung, false);
    p1 = p1 + base;
    p2 = p2 + base;
  }

  rtcStepper1Pos = p1;
  rtcStepper2Pos = p2;
  if (currentState == STATE_NORMAL) {
    rtcWasNormal = 1;
  } else {
    rtcWasNormal = 0;
  }
  rtcMagicNumber = RTC_MAGIC_KEY;

  // Log toutes les 60 secondes de la position absolue des steppers
  if ((millis() - logStepperPosition) > 60000) {
    float currentRung = getFractionalRungFromPosition(false);
    char timeBuffer[6] = "--:--";
    struct tm timeinfo;
    if (getLocalTime(&timeinfo)) {
      strftime(timeBuffer, sizeof(timeBuffer), "%H:%M", &timeinfo);
    }

    float speedStepsPerSec = 0.0f;

    if (stepper1 && stepper1->isRunning()) {
      int32_t speedMilliHz = stepper1->getSpeedInMilliHz();
      speedStepsPerSec = fabsf(static_cast<float>(speedMilliHz)) / 1000.0f;
    }

    Serial.printf(
      "[LOG] [%s] Steppers (Abs) : %ld steps  | Rung : %.2f | Speed : %.1f steps/s | draining : %d \n",
      timeBuffer,
      p1,
      currentRung,
      speedStepsPerSec,
      isDraining
    );

    logStepperPosition = millis();
  }
}

bool restorePositionsFromRTC() {
  if (rtcMagicNumber == RTC_MAGIC_KEY) {
    setLogicalMotorPosition(rtcStepper1Pos);

    Serial.println("==========================================");
    Serial.println("[RTC] Positions read after reset :");
    Serial.printf("[RTC] stepper 1 : %ld steps | stepper 2 : %ld steps\n", rtcStepper1Pos, rtcStepper2Pos);
    Serial.println("==========================================");
    return true;
  }

  Serial.println("==========================================");
  Serial.println("[RTC] Magic Number invalid -> will use theoretical position at boot.");
  Serial.println("==========================================");
  rtcWasNormal = 0;
  return false;
}

bool applyTheoreticalPositionFromNow() {
  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 0)) {
    return false;
  }
  if (!scaleValid || !hourlyLevelsValid) {
    return false;
  }

  float nowMinutes = static_cast<float>(timeInfo.tm_hour * 60 + timeInfo.tm_min) + (static_cast<float>(timeInfo.tm_sec) / 60.0f);
  float currentHeight = getInterpolatedWaterLevelAtMinutes(nowMinutes);
  float fractionalRung = convertHeightToRungIndexAtMinutes(currentHeight, nowMinutes);
  long targetSteps = convertFractionalRungToAbsoluteSteps(fractionalRung, false);

  setLogicalMotorPosition(targetSteps);

  isHomed = true;
  pendingTheoreticalInit = false;
  savePositionsToRTC();

  Serial.println("==========================================");
  Serial.println("[BOOT] Theoretical start position applied (isSynced = false)");
  Serial.printf("[BOOT] Height : %.3f m | Rung : %.2f | Steps : %ld\n", currentHeight, fractionalRung, targetSteps);
  Serial.println("==========================================");
  return true;
}

// -------------------------------------------------------------------------
// Motors & Conversions
// -------------------------------------------------------------------------
long convertRungToAbsoluteSteps(int targetRung, bool forEmptying) {
  if (targetRung <= 0) {
    return 0;
  }
  if (targetRung > TOTAL_RUNGS) {
    targetRung = TOTAL_RUNGS;
  }

  long totalSteps = 0;
  for (int i = 0; i < targetRung; i = i + 1) {
    totalSteps = totalSteps + getEffectiveRungSteps(i, forEmptying);
  }
  return totalSteps;
}

long convertFractionalRungToAbsoluteSteps(float fractionalRung, bool forEmptying) {
  if (isnan(fractionalRung) || fractionalRung <= 0.0f) {
    return 0;
  }
  if (fractionalRung >= static_cast<float>(TOTAL_RUNGS)) {
    return convertRungToAbsoluteSteps(TOTAL_RUNGS, forEmptying);
  }

  int baseRung = static_cast<int>(floorf(fractionalRung));
  if (baseRung < 0) {
    baseRung = 0;
  }
  if (baseRung > TOTAL_RUNGS - 1) {
    baseRung = TOTAL_RUNGS - 1;
  }
  float fraction = fractionalRung - static_cast<float>(baseRung);

  long baseSteps = convertRungToAbsoluteSteps(baseRung, forEmptying);
  long currentRungSteps = getEffectiveRungSteps(baseRung, forEmptying);

  return baseSteps + lroundf(fraction * static_cast<float>(currentRungSteps));
}

float getExtremumRungTarget(const TideExtremum& ext) {
  if (ext.isHigh) {
    return static_cast<float>(maxTargetRungCoef120);
  }
  return 0.0f;
}

bool getActiveExtremaBracket(float totalMinutes, TideExtremum& outPrev, TideExtremum& outNext) {
  if (!dailyExtremaValid || dailyExtremaCount < 2) {
    return false;
  }

  float prevMinutes = -99999.0f;
  float nextMinutes = 999999.0f;
  bool hasPrev = false;
  bool hasNext = false;

  for (int i = 0; i < dailyExtremaCount; i = i + 1) {
    if (!dailyExtrema[i].valid) {
      continue;
    }
    if (dailyExtrema[i].hour < 0 || dailyExtrema[i].hour > 23 ||
        dailyExtrema[i].minute < 0 || dailyExtrema[i].minute > 59) {
      continue;
    }

    float extMinutes = static_cast<float>(dailyExtrema[i].dayOffset * 1440 +
                                          dailyExtrema[i].hour * 60 +
                                          dailyExtrema[i].minute);

    if (extMinutes <= totalMinutes) {
      if (!hasPrev || extMinutes > prevMinutes) {
        prevMinutes = extMinutes;
        outPrev = dailyExtrema[i];
        hasPrev = true;
      }
    } else {
      if (!hasNext || extMinutes < nextMinutes) {
        nextMinutes = extMinutes;
        outNext = dailyExtrema[i];
        hasNext = true;
      }
    }
  }

  if (hasPrev && hasNext && nextMinutes > prevMinutes) {
    return true;
  }
  return false;
}

bool interpolateFromDailyExtrema(float totalMinutes, float& outHeight) {
  TideExtremum prevExt;
  TideExtremum nextExt;
  if (!getActiveExtremaBracket(totalMinutes, prevExt, nextExt)) {
    return false;
  }

  float prevMinutes = static_cast<float>(prevExt.dayOffset * 1440 + prevExt.hour * 60 + prevExt.minute);
  float nextMinutes = static_cast<float>(nextExt.dayOffset * 1440 + nextExt.hour * 60 + nextExt.minute);

  if (nextMinutes <= prevMinutes) {
    outHeight = nextExt.height;
    return true;
  }

  float ratio = (totalMinutes - prevMinutes) / (nextMinutes - prevMinutes);
  if (ratio < 0.0f) {
    ratio = 0.0f;
  }
  if (ratio > 1.0f) {
    ratio = 1.0f;
  }

  outHeight = prevExt.height + (nextExt.height - prevExt.height) * ratio;
  return true;
}

float getInterpolatedWaterLevelAtMinutes(float totalMinutes) {
  if (HIGH_COEFF) {
    float extremaHeight = 0.0f;
    if (interpolateFromDailyExtrema(totalMinutes, extremaHeight)) {
      return extremaHeight;
    }
  }

  if (!hourlyLevelsValid) {
    return meanWaterLevelHeight;
  }

  const float maxMinutes = static_cast<float>(LEVEL_SLOTS - 1) * 60.0f;
  if (totalMinutes <= 0.0f) {
    return hourlyWaterLevels[0];
  }
  if (totalMinutes >= maxMinutes) {
    return hourlyWaterLevels[LEVEL_SLOTS - 1];
  }

  float hourFloat = totalMinutes / 60.0f;
  int idx0 = static_cast<int>(floorf(hourFloat));
  if (idx0 < 0) {
    idx0 = 0;
  }
  if (idx0 >= LEVEL_SLOTS - 1) {
    idx0 = LEVEL_SLOTS - 2;
  }

  float frac = hourFloat - static_cast<float>(idx0);
  return hourlyWaterLevels[idx0] + (hourlyWaterLevels[idx0 + 1] - hourlyWaterLevels[idx0]) * frac;
}

void updateCurrentTideLevel() {
  if (!isHomed || !scaleValid || !hourlyLevelsValid) {
    Serial.println("[NORMAL MODE] Update skipped (position unknown or tide data missing).");
    return;
  }

  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 0)) {
    return;
  }

  float nowMinutes = static_cast<float>(timeInfo.tm_hour * 60 + timeInfo.tm_min) + (static_cast<float>(timeInfo.tm_sec) / 60.0f);
  float targetMinutes = nowMinutes + static_cast<float>(TIDE_UPDATE_MINUTES);

  float currentHeight = getInterpolatedWaterLevelAtMinutes(nowMinutes);
  float nextHeight = getInterpolatedWaterLevelAtMinutes(targetMinutes);

  // --- LEDs following tide ---
  if (nextHeight > currentHeight) {
    ledcWrite(FLOOD_TIDE_PIN, LED_BRIGHTNESS);
    ledcWrite(EBB_TIDE_PIN, 0);
  } else if (nextHeight < currentHeight) {
    ledcWrite(FLOOD_TIDE_PIN, 0);
    ledcWrite(EBB_TIDE_PIN, LED_BRIGHTNESS);
  } else {
    ledcWrite(FLOOD_TIDE_PIN, 0);
    ledcWrite(EBB_TIDE_PIN, 0);
  }

  float nextFractionalRung = convertHeightToRungIndexAtMinutes(nextHeight, targetMinutes);
  long targetStepsUpScale = convertFractionalRungToAbsoluteSteps(nextFractionalRung, false);
  long currentPosition = getLogicalMotorPosition();

  long rawDeltaSteps = targetStepsUpScale - currentPosition;
  long effectiveDeltaSteps = rawDeltaSteps;
  isDraining = false;
  if (rawDeltaSteps < 0) {
    isDraining = true;
    effectiveDeltaSteps = lroundf(static_cast<float>(rawDeltaSteps) * DRAIN_STEP_FACTOR);
  }
  long commandedTargetSteps = currentPosition + effectiveDeltaSteps;

  long totalMoveDeltaSteps = commandedTargetSteps - currentPosition;

  float moveDurationSeconds = (static_cast<float>(TIDE_UPDATE_MINUTES) * 60.0f) * (UPDATE_PERCENT / 100.0f);
  if (moveDurationSeconds < 1.0f) {
    moveDurationSeconds = 1.0f;
  }

  float moveSpeed = fabsf(static_cast<float>(totalMoveDeltaSteps) / moveDurationSeconds);
  if (moveSpeed < 10.0f) {
    moveSpeed = 10.0f;
  }
  if (moveSpeed > ABSOLUTE_MAX_SPEED) {
    moveSpeed = ABSOLUTE_MAX_SPEED;
  }

  char targetTimeBuffer[6] = "--:--";
  struct tm timeinfo;
  if (getLocalTime(&timeinfo)) {
    timeinfo.tm_min = timeinfo.tm_min + static_cast<int>(TIDE_UPDATE_MINUTES);
    mktime(&timeinfo);
    strftime(targetTimeBuffer, sizeof(targetTimeBuffer), "%H:%M", &timeinfo);
  }

  const char* modeLabel = "STD";
  if (HIGH_COEFF) {
    modeLabel = "HIGH_COEFF";
  }

  Serial.printf("\n[NORMAL MODE - %s] +%lu min | Target at %s | %.3f m (Rung %.2f)\n",
                modeLabel, TIDE_UPDATE_MINUTES, targetTimeBuffer, nextHeight, nextFractionalRung);
  Serial.printf("Position : %ld steps | Target (ref) : %ld steps | Command : %ld steps | Speed : %.4f steps/sec\n",
                currentPosition, targetStepsUpScale, commandedTargetSteps, moveSpeed);

  setDriversEnabled(true);
  if (stepper1) {
    stepper1->setSpeedInHz(static_cast<uint32_t>(moveSpeed));
  }
  if (stepper2) {
    stepper2->setSpeedInHz(static_cast<uint32_t>(moveSpeed));
  }
  moveLogicalMotorTo(commandedTargetSteps);
}



void stopDualPumps() {
  if (stepper1) {
    stepper1->stopMove();
  }
  if (stepper2) {
    stepper2->stopMove();
  }
}

// -------------------------------------------------------------------------
// Calibration & Commands handling
// -------------------------------------------------------------------------
void startEmptyingProcess() {
  isHomed = false;
  isSynced = false;
  highCoeffCycleTimerActive = false;
  rtcMagicNumber = 0;
  rtcWasNormal = 0;

  currentState = STATE_DRAINING_ZERO;
  drainStartPos = getLogicalMotorPosition();

  drainTargetSteps = convertRungToAbsoluteSteps(TOTAL_RUNGS, true);
  if (drainTargetSteps <= 0) {
    drainTargetSteps = 24000;
  }

  setDriversEnabled(true);
  if (stepper1) {
    stepper1->setSpeedInHz(DRAIN_SPEED);
  }
  if (stepper2) {
    stepper2->setSpeedInHz(DRAIN_SPEED);
  }
  moveLogicalMotorTo(drainStartPos - drainTargetSteps);

  Serial.printf("\n[HOMING] draining during %ld steps.\n", drainTargetSteps);
}

void stopEmptyingProcess() {
  stopDualPumps();
  digitalWrite(LED_PIN, LOW);
  currentState = STATE_IDLE;
  Serial.println("[HOMING] Draining interrupted via Web command. Switching to IDLE.");
  Serial.println("[HOMING] WARNING : zero unknown. Send EMPTY_OK if the tank is empty, or SYS:HOME to drain again.");
}

void confirmPhysicalZero() {
  if (stepper1) {
    stepper1->forceStopAndNewPosition(0);
  }
  if (stepper2) {
    stepper2->forceStopAndNewPosition(0);
  }

  digitalWrite(LED_PIN, LOW);
  isHomed = true;
  isSynced = true;

  savePositionsToRTC();
  Serial.println("[SYSTEM] Zero physique confirmé et verrouillé à 0 pas (isSynced = true).");
}

void processCalibrationCommand(String command) {
  command.trim();

  // 1. security draining
  if (command == "CALIB:START" || command == "SYS:HOME") {
    startEmptyingProcess();
  }

  // explicit web stop of draining
  else if (command == "SYS:STOP_DRAIN") {
    if (currentState == STATE_DRAINING_ZERO) {
      stopEmptyingProcess();
    }
  }

  // 2. Homing Validation -> switch to IDLE (also allowed after an interrupted draining)
  else if (command == "NO_WATER" || command == "EMPTY_OK") {
    if (currentState == STATE_DRAINING_ZERO || (currentState == STATE_IDLE && !isHomed)) {
      confirmPhysicalZero();
      currentState = STATE_IDLE;
      Serial.println("[SYSTEM] Physical zero confirmed. System IDLE.");
    }
  }

  // 3. switch to Normal Mode (only from IDLE, with a known zero)
  else if (command == "SYS:START_NORMAL") {
    if (currentState == STATE_IDLE) {
      if (!isHomed) {
        Serial.println("[SYSTEM] Refused : zero unknown. Send SYS:HOME first.");
        return;
      }
      stopDualPumps();
      currentState = STATE_NORMAL;
      lastUpdateMinutesKey = 0xFFFFFFFFUL;
      Serial.println("[SYSTEM] Switch to Normal MODE.");
    }
  }

  // 4. launch step by step calibration (from IDLE or NORMAL, starting from current rung)
  else if (command == "CALIB:BEGIN_STEPS") {
    if (currentState == STATE_IDLE || currentState == STATE_NORMAL) {
      if (!isHomed) {
        Serial.println("[CALIB] Refused : position unknown (set rung first).");
        return;
      }

      int startRung = static_cast<int>(lroundf(getFractionalRungFromPosition(false)));
      if (startRung < 0) {
        startRung = 0;
      }
      if (startRung >= maxTargetRungCoef120) {
        Serial.printf("[CALIB] Refused : already at or above target rung %d.\n", maxTargetRungCoef120);
        return;
      }

      stopDualPumps();
      setLogicalMotorPosition(0);

      currentCalibrationRung = startRung;
      currentState = STATE_CALIBRATING;
      Serial.printf("[CALIB] Calibration started from rung %d. Target high tide Coef 120 : rung %d/%d\n",
                    currentCalibrationRung, maxTargetRungCoef120, TOTAL_RUNGS);

      setDriversEnabled(true);
      if (stepper1) {
        stepper1->setSpeedInHz(CALIB_SPEED);
      }
      if (stepper2) {
        stepper2->setSpeedInHz(CALIB_SPEED);
      }
      runLogicalMotorsForward();
    }
  }

  // 5. manual control of pumps
  else if (command == "PUMP:UP") {
    if (currentState == STATE_CALIBRATING) {
      setDriversEnabled(true);
      if (stepper1) {
        stepper1->setSpeedInHz(CALIB_SPEED);
      }
      if (stepper2) {
        stepper2->setSpeedInHz(CALIB_SPEED);
      }
      runLogicalMotorsForward();
      logCurrentSteppersStatus("FILL / UP");
    }
  }
  else if (command == "PUMP:DOWN") {
    if (currentState == STATE_CALIBRATING) {
      setDriversEnabled(true);
      if (stepper1) {
        stepper1->setSpeedInHz(CALIB_SPEED);
      }
      if (stepper2) {
        stepper2->setSpeedInHz(CALIB_SPEED);
      }
      runLogicalMotorsBackward();
      logCurrentSteppersStatus("EMPTY / DOWN");
    }
  }
  else if (command == "PUMP:STOP") {
    if (currentState == STATE_DRAINING_ZERO) {
      stopEmptyingProcess();
      logCurrentSteppersStatus("STOP (DRAIN)");
    } else if (currentState == STATE_CALIBRATING) {
      stopDualPumps();
      logCurrentSteppersStatus("STOP");
    }
  }

  // 6. Validation of current rung index (water has reached the rung)
  else if (command == "CALIB:NEXT") {
    if (currentState != STATE_CALIBRATING) {
      return;
    }

    stopDualPumps();
    long stepsMade = getLogicalMotorPosition();

    if (stepsMade <= 0) {
      Serial.printf("[CALIB] Refused : %ld steps since last rung (must be > 0). Use PUMP:UP.\n", stepsMade);
      return;
    }

    if (currentCalibrationRung < maxTargetRungCoef120) {
      currentCalibrationRung = currentCalibrationRung + 1;
      saveRelativeRung(currentCalibrationRung, stepsMade);

      long totalAccumulatedSteps = convertRungToAbsoluteSteps(currentCalibrationRung, false);

      Serial.println("==========================================");
      Serial.printf("[CALIB] Rung validated : %d / %d (Target Coef 120 : %d)\n",
                    currentCalibrationRung, TOTAL_RUNGS, maxTargetRungCoef120);
      Serial.printf("[CALIB] Steps measured for rung %d : %ld steps\n", currentCalibrationRung, stepsMade);
      Serial.printf("[CALIB] total steps recorded : %ld steps\n", totalAccumulatedSteps);
      Serial.println("==========================================");

      setLogicalMotorPosition(0);

      if (currentCalibrationRung >= maxTargetRungCoef120) {
        finishCalibration();
      } else {
        setDriversEnabled(true);
        if (stepper1) {
          stepper1->setSpeedInHz(CALIB_SPEED);
        }
        if (stepper2) {
          stepper2->setSpeedInHz(CALIB_SPEED);
        }
        runLogicalMotorsForward();
      }
    }
  }

  // 7. Stop calibration
  else if (command == "CALIB:END") {
    if (currentState == STATE_CALIBRATING) {
      stopDualPumps();

      long absolutePos = convertRungToAbsoluteSteps(currentCalibrationRung, false) + getLogicalMotorPosition();
      setLogicalMotorPosition(absolutePos);

      currentState = STATE_IDLE;
      savePositionsToRTC();

      Serial.println("==========================================");
      Serial.printf("[CALIB] Calibration stopped at rung %d/%d (position %ld steps). Go back to IDLE.\n",
                    currentCalibrationRung, maxTargetRungCoef120, absolutePos);
      Serial.println("==========================================");
    }
  }
}

void finishCalibration() {
  long lastValidStep = 1000;
  if (currentCalibrationRung > 0) {
    lastValidStep = rungRelativeSteps[currentCalibrationRung - 1];
  }

  for (int i = currentCalibrationRung; i < TOTAL_RUNGS; i = i + 1) {
    saveRelativeRung(i + 1, lastValidStep);
  }

  long totalStepsCurrent = convertRungToAbsoluteSteps(currentCalibrationRung, false);
  setLogicalMotorPosition(totalStepsCurrent);

  isSynced = true;
  currentState = STATE_IDLE;
  savePositionsToRTC();

  Serial.println("==========================================");
  Serial.printf("[CALIB] High tide Coef 120 reached at rung %d/%d.\n", currentCalibrationRung, maxTargetRungCoef120);
  Serial.printf("[CALIB] Total volume reached : %ld steps.\n", totalStepsCurrent);
  Serial.println("[CALIB] Saved to flash. Switch to IDLE (isSynced = true).");
  Serial.println("==========================================");
}

void saveRelativeRung(int rungIndex, long steps) {
  if (rungIndex < 1 || rungIndex > TOTAL_RUNGS) {
    return;
  }
  rungRelativeSteps[rungIndex - 1] = steps;

  String key = "rung_" + String(rungIndex);
  preferences.putLong(key.c_str(), steps);
}

void loadCalibrationFromFlash() {
  const long DEFAULT_RUNG_STEPS = 5142857;
  bool initializedFromDefault = false;

  for (int i = 1; i <= TOTAL_RUNGS; i = i + 1) {
    String key = "rung_" + String(i);
    if (!preferences.isKey(key.c_str())) {
      preferences.putLong(key.c_str(), DEFAULT_RUNG_STEPS);
      rungRelativeSteps[i - 1] = DEFAULT_RUNG_STEPS;
      initializedFromDefault = true;
    } else {
      long v = preferences.getLong(key.c_str(), DEFAULT_RUNG_STEPS);
      if (v > 0) {
        rungRelativeSteps[i - 1] = v;
      } else {
        rungRelativeSteps[i - 1] = DEFAULT_RUNG_STEPS;
      }
    }
  }

  if (initializedFromDefault) {
    Serial.printf("[SYSTEM] Prefs empty -> calibration initialized to %ld steps/rung and saved to Flash.\n", DEFAULT_RUNG_STEPS);
  } else {
    Serial.println("[SYSTEM] Calibration loaded from Flash.");
  }

  Serial.println("[LOG] Calibration values per rung :");
  for (int i = 1; i <= TOTAL_RUNGS; i = i + 1) {
    long absSteps = convertRungToAbsoluteSteps(i, false);
    Serial.printf("  - Rung %2d : relative = %ld steps | absolute = %ld steps\n",
                  i, rungRelativeSteps[i - 1], absSteps);
  }
}

// -------------------------------------------------------------------------
// Scale
// -------------------------------------------------------------------------
bool calculateScaleFromTides(float highTideHeight, float lowTideHeight, int coefficient, bool blendWithPrevious) {
  if (coefficient <= 0 || highTideHeight <= lowTideHeight) {
    Serial.println("[SCALE] Invalid data (coef or extrema), scale not updated.");
    return false;
  }

  float newMean = (highTideHeight + lowTideHeight) / 2.0f;
  float observedHalfRange = (highTideHeight - lowTideHeight) / 2.0f;
  float halfRange120      = observedHalfRange * (120.0f / static_cast<float>(coefficient));

  float newStep = halfRange120 / static_cast<float>(MEAN_LEVEL_RUNG_INDEX);
  if (newStep <= 0.0f) {
    return false;
  }

  if (blendWithPrevious && hasPreviousDayScale && scaleValid && !HIGH_COEFF) {
    float alpha = DAILY_SCALE_BLEND_ALPHA;
    dailyLowTideHeight   = dailyLowTideHeight   + alpha * (lowTideHeight  - dailyLowTideHeight);
    dailyHighTideHeight  = dailyHighTideHeight  + alpha * (highTideHeight - dailyHighTideHeight);
    meanWaterLevelHeight = meanWaterLevelHeight + alpha * (newMean        - meanWaterLevelHeight);
    stepHeightPerRung    = stepHeightPerRung    + alpha * (newStep        - stepHeightPerRung);
    Serial.printf("[SCALE] Blended with previous day (alpha=%.2f) -> Low=%.2f m, High=%.2f m\n",
                  alpha, dailyLowTideHeight, dailyHighTideHeight);
  } else {
    dailyLowTideHeight   = lowTideHeight;
    dailyHighTideHeight  = highTideHeight;
    meanWaterLevelHeight = newMean;
    stepHeightPerRung    = newStep;
    hasPreviousDayScale  = true;
  }

  scaleValid = true;
  maxTargetRungCoef120 = static_cast<int>(2.0f * MEAN_LEVEL_RUNG_INDEX);

  Serial.printf("[SCALE] Half tide (rung %f) : %.2f m | height/rung : %.3f m | Low tide Coef 120 (Rung 0) : %.2f m\n",
                MEAN_LEVEL_RUNG_INDEX, meanWaterLevelHeight, stepHeightPerRung, meanWaterLevelHeight - halfRange120);
  return true;
}

float convertHeightToRungIndex(float height) {
  if (!scaleValid || stepHeightPerRung <= 0.0f) {
    return static_cast<float>(MEAN_LEVEL_RUNG_INDEX);
  }

  float fractionalRung = 0.0f;

  if (HIGH_COEFF && (dailyHighTideHeight > dailyLowTideHeight)) {
    float span = dailyHighTideHeight - dailyLowTideHeight;
    float ratio = (height - dailyLowTideHeight) / span;
    if (ratio < 0.0f) {
      ratio = 0.0f;
    }
    if (ratio > 1.0f) {
      ratio = 1.0f;
    }
    fractionalRung = ratio * static_cast<float>(maxTargetRungCoef120);
  } else {
    float heightDifference = height - meanWaterLevelHeight;
    fractionalRung = static_cast<float>(MEAN_LEVEL_RUNG_INDEX) + (heightDifference / stepHeightPerRung);
    if (isnan(fractionalRung) || fractionalRung < 0.0f) {
      fractionalRung = 0.0f;
    }
    if (fractionalRung > static_cast<float>(TOTAL_RUNGS)) {
      fractionalRung = static_cast<float>(TOTAL_RUNGS);
    }
  }

  return fractionalRung;
}

float convertHeightToRungIndexAtMinutes(float height, float totalMinutes) {
  if (!scaleValid || stepHeightPerRung <= 0.0f) {
    return static_cast<float>(MEAN_LEVEL_RUNG_INDEX);
  }

  TideExtremum prevExt;
  TideExtremum nextExt;

  if (HIGH_COEFF && getActiveExtremaBracket(totalMinutes, prevExt, nextExt)) {
    float prevMinutes = static_cast<float>(prevExt.dayOffset * 1440 + prevExt.hour * 60 + prevExt.minute);
    float nextMinutes = static_cast<float>(nextExt.dayOffset * 1440 + nextExt.hour * 60 + nextExt.minute);

    float timeRatio = (totalMinutes - prevMinutes) / (nextMinutes - prevMinutes);
    if (timeRatio < 0.0f) {
      timeRatio = 0.0f;
    }
    if (timeRatio > 1.0f) {
      timeRatio = 1.0f;
    }

    float prevRung = getExtremumRungTarget(prevExt);
    float nextRung = getExtremumRungTarget(nextExt);
    return prevRung + (nextRung - prevRung) * timeRatio;
  }

  return convertHeightToRungIndex(height);
}

// -------------------------------------------------------------------------
// API & Network
// -------------------------------------------------------------------------
bool waitForNtp(unsigned long timeoutMs) {
  struct tm t;
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    if (getLocalTime(&t, 0)) {
      isTimeAvailable = true;
      printLocalTime();
      return true;
    }
    delay(200);
  }
  Serial.println("[NTP] Sync failed, will retry in loop.");
  return false;
}

bool refreshTideData() {
  lastApiAttempt = millis();
  if (lastApiAttempt == 0) {
    lastApiAttempt = 1;
  }

  struct tm today;
  if (!getLocalTime(&today, 0)) {
    return false;
  }

  bool isNewDay = (lastFetchedDay != -1 && today.tm_mday != lastFetchedDay);
  if (today.tm_mday != lastFetchedDay) {
    hourlyLevelsValid = false;
  }

  bool okScale = getTideExtremaAndComputeScale(today, isNewDay);
  delay(1000);
  bool okLevels = false;
  if (okScale) {
    okLevels = getWaterLevels(today);
  }

  if (okScale && okLevels) {
    lastFetchedDay = today.tm_mday;
    Serial.println("[API] Tide data updated successfully.");
    return true;
  }

  Serial.printf("[API] Tide data update FAILED, retry in %lu min.\n", API_RETRY_INTERVAL_MS / 60000UL);
  return false;
}

bool httpGetJson(const String& url, JsonDocument& doc) {
  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }

  for (int attempt = 1; attempt <= 2; attempt = attempt + 1) {
    HTTPClient http;
    http.setTimeout(15000);
    http.useHTTP10(true);
    bool ok = false;

    if (http.begin(secureClient, url)) {
      http.setUserAgent("ESP32-TideClock/1.0");
      int httpCode = http.GET();

      if (httpCode == HTTP_CODE_OK) {
        DeserializationError error = deserializeJson(doc, http.getStream());
        if (!error) {
          ok = true;
        } else {
          Serial.printf("[API] JSON error : %s (heap=%u)\n", error.c_str(), ESP.getFreeHeap());
        }
      } else {
        Serial.printf("[API] HTTP error %d (attempt %d)\n", httpCode, attempt);
      }
      http.end();
    }
    secureClient.stop();

    if (ok) {
      return true;
    }
    delay(1000);
  }
  return false;
}

void resetDailyExtremaBuffer() {
  for (int i = 0; i < MAX_DAILY_EXTREMA; i = i + 1) {
    dailyExtrema[i].valid = false;
    dailyExtrema[i].isHigh = false;
    dailyExtrema[i].dayOffset = 0;
    dailyExtrema[i].hour = -1;
    dailyExtrema[i].minute = -1;
    dailyExtrema[i].height = 0.0f;
  }
  dailyExtremaCount = 0;
  dailyExtremaValid = false;
}

bool parseDateOffsetAndHourMinute(const String& dtStr, const String& todayStr, const String& tomorrowStr,
                                  int& outDayOffset, int& outHour, int& outMinute) {
  outDayOffset = -1;
  outHour = -1;
  outMinute = -1;

  int sepIndex = dtStr.indexOf('T');
  if (sepIndex < 0) {
    sepIndex = dtStr.indexOf(' ');
  }

  if (sepIndex >= 10 && static_cast<int>(dtStr.length()) >= sepIndex + 6) {
    String datePart = dtStr.substring(0, 10);
    if (datePart == todayStr) {
      outDayOffset = 0;
    } else if (datePart == tomorrowStr) {
      outDayOffset = 1;
    } else {
      return false;
    }
    outHour = dtStr.substring(sepIndex + 1, sepIndex + 3).toInt();
    outMinute = dtStr.substring(sepIndex + 4, sepIndex + 6).toInt();
    if (outHour >= 0 && outHour <= 23 && outMinute >= 0 && outMinute <= 59) {
      return true;
    }
    return false;
  }

  return false;
}

bool parseHourMinuteFromText(const String& dtStr, int& outHour, int& outMinute) {
  outHour = -1;
  outMinute = -1;

  int sepIndex = dtStr.indexOf('T');
  if (sepIndex < 0) {
    sepIndex = dtStr.indexOf(' ');
  }

  if (sepIndex >= 0 && static_cast<int>(dtStr.length()) >= sepIndex + 6) {
    outHour = dtStr.substring(sepIndex + 1, sepIndex + 3).toInt();
    outMinute = dtStr.substring(sepIndex + 4, sepIndex + 6).toInt();
    if (outHour >= 0 && outHour <= 23 && outMinute >= 0 && outMinute <= 59) {
      return true;
    }
    return false;
  }

  if (dtStr.indexOf(':') >= 2 && static_cast<int>(dtStr.length()) >= 5) {
    outHour = dtStr.substring(0, 2).toInt();
    outMinute = dtStr.substring(3, 5).toInt();
    if (outHour >= 0 && outHour <= 23 && outMinute >= 0 && outMinute <= 59) {
      return true;
    }
    return false;
  }

  return false;
}

bool getOpenWatersExtremaAndComputeScale(const struct tm& day, bool blendWithPrevious) {
  char dateStr[11];
  strftime(dateStr, sizeof(dateStr), "%Y-%m-%d", &day);

  struct tm tomorrowInfo = day;
  tomorrowInfo.tm_mday = tomorrowInfo.tm_mday + 1;
  tomorrowInfo.tm_isdst = -1;
  mktime(&tomorrowInfo);

  char tomorrowStr[11];
  strftime(tomorrowStr, sizeof(tomorrowStr), "%Y-%m-%d", &tomorrowInfo);

  struct tm dayAfterInfo = tomorrowInfo;
  dayAfterInfo.tm_mday = dayAfterInfo.tm_mday + 1;
  dayAfterInfo.tm_isdst = -1;
  mktime(&dayAfterInfo);

  char dayAfterStr[11];
  strftime(dayAfterStr, sizeof(dayAfterStr), "%Y-%m-%d", &dayAfterInfo);

  String url = "https://api.openwaters.io/tides/extremes?";
  url = url + "latitude=" + String(openWatersLat);
  url = url + "&longitude=" + String(openWatersLon);
  url = url + "&start=" + String(dateStr) + "T00:00:00Z";
  url = url + "&end=" + String(dayAfterStr) + "T00:00:00Z";
  Serial.println(url);

  JsonDocument doc;
  if (!httpGetJson(url, doc)) {
    return false;
  }

  JsonArray items = doc["extremes"].as<JsonArray>();
  if (items.isNull() || items.size() == 0) {
    Serial.println("[OPENWATERS] Empty or missing extremes array.");
    return false;
  }

  resetDailyExtremaBuffer();

  float lowestTideHeight = 999.0f;
  float highestTideHeight = -999.0f;
  const int nominalCoef = 100;

  for (JsonObject item : items) {
    if (!item["level"].is<float>() && !item["level"].is<int>()) {
      continue;
    }
    float h = item["level"].as<float>();
    int parsedDayOffset = -1;
    int parsedHour = -1;
    int parsedMinute = -1;
    String dtStr = "";
    if (item["time"].is<const char*>()) {
      dtStr = String(item["time"].as<const char*>());
    }
    if (!parseDateOffsetAndHourMinute(dtStr, String(dateStr), String(tomorrowStr),
                                      parsedDayOffset, parsedHour, parsedMinute)) {
      continue;
    }

    if (parsedDayOffset == 0) {
      if (h < lowestTideHeight) {
        lowestTideHeight = h;
      }
      if (h > highestTideHeight) {
        highestTideHeight = h;
      }
    }

    if (dailyExtremaCount < MAX_DAILY_EXTREMA) {
      bool highFlag = false;
      if (item["high"].is<bool>()) {
        highFlag = item["high"].as<bool>();
      }

      dailyExtrema[dailyExtremaCount].valid = true;
      dailyExtrema[dailyExtremaCount].isHigh = highFlag;
      dailyExtrema[dailyExtremaCount].dayOffset = parsedDayOffset;
      dailyExtrema[dailyExtremaCount].hour = parsedHour;
      dailyExtrema[dailyExtremaCount].minute = parsedMinute;
      dailyExtrema[dailyExtremaCount].height = h;
      dailyExtremaCount = dailyExtremaCount + 1;
    }
  }

  if (dailyExtremaCount == 0 || highestTideHeight <= lowestTideHeight) {
    return false;
  }

  bool scaleOk = calculateScaleFromTides(highestTideHeight, lowestTideHeight, nominalCoef, blendWithPrevious);
  if (scaleOk) {
    dailyExtremaValid = true;
  }
  return scaleOk;
}

bool getOpenWatersWaterLevels(const struct tm& day) {
  char todayStr[11];
  strftime(todayStr, sizeof(todayStr), "%Y-%m-%d", &day);

  struct tm tomorrowInfo = day;
  tomorrowInfo.tm_mday = tomorrowInfo.tm_mday + 1;
  tomorrowInfo.tm_isdst = -1;
  mktime(&tomorrowInfo);

  char tomorrowStr[11];
  strftime(tomorrowStr, sizeof(tomorrowStr), "%Y-%m-%d", &tomorrowInfo);

  String url = "https://api.openwaters.io/tides/timeline?";
  url = url + "latitude=" + String(openWatersLat);
  url = url + "&longitude=" + String(openWatersLon);
  url = url + "&start=" + String(todayStr) + "T00:00:00Z";
  url = url + "&end=" + String(tomorrowStr) + "T02:00:00Z";
  url = url + "&interval=60";
  Serial.println(url);

  JsonDocument doc;
  if (!httpGetJson(url, doc)) {
    return false;
  }

  JsonArray items = doc["timeline"].as<JsonArray>();
  if (items.isNull()) {
    items = doc["data"].as<JsonArray>();
  }
  if (items.isNull()) {
    return false;
  }

  float levels[LEVEL_SLOTS];
  bool filled[LEVEL_SLOTS];
  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    levels[i] = 0.0f;
    filled[i] = false;
  }

  for (JsonObject item : items) {
    if (!item["level"].is<float>() && !item["level"].is<int>()) {
      continue;
    }
    if (!item["time"].is<const char*>()) {
      continue;
    }

    float h = item["level"].as<float>();
    String dtStr = String(item["time"].as<const char*>());
    if (static_cast<int>(dtStr.length()) < 13) {
      continue;
    }

    String datePart = dtStr.substring(0, 10);
    int hour = dtStr.substring(11, 13).toInt();
    if (hour < 0 || hour > 23) {
      continue;
    }

    int idx = -1;
    if (datePart == String(todayStr)) {
      idx = hour;
    } else if (datePart == String(tomorrowStr) && (hour == 0 || hour == 1)) {
      idx = 24 + hour;
    } else {
      continue;
    }

    if (filled[idx]) {
      continue;
    }

    levels[idx] = h;
    filled[idx] = true;
  }

  int count = 0;
  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    if (filled[i]) {
      count = count + 1;
    }
  }
  if (count < 21) {
    Serial.printf("[OPENWATERS] Not enough water levels received (%d/%d).\n", count, LEVEL_SLOTS);
    return false;
  }

  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    if (filled[i]) {
      continue;
    }
    int p = i - 1;
    while (p >= 0 && !filled[p]) {
      p = p - 1;
    }
    int n = i + 1;
    while (n < LEVEL_SLOTS && !filled[n]) {
      n = n + 1;
    }
    if (p >= 0 && n < LEVEL_SLOTS) {
      levels[i] = levels[p] + (levels[n] - levels[p]) * static_cast<float>(i - p) / static_cast<float>(n - p);
    } else if (p >= 0) {
      levels[i] = levels[p];
    } else {
      levels[i] = levels[n];
    }
  }

  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    hourlyWaterLevels[i] = levels[i];
    const char* suffix = "";
    if (i == 24 || i == 25) {
      suffix = " (J+1)";
    }
    Serial.printf("Slot %02d%s | Height : %.3f m --> Rung Index: %.2f\n",
                  i % 24, suffix, levels[i], convertHeightToRungIndex(levels[i]));
  }

  hourlyLevelsValid = true;
  Serial.println("[OPENWATERS] Today's tide time table recorded successfully");
  return true;
}

bool getNoaaExtremaAndComputeScale(const struct tm& day, bool blendWithPrevious) {
  char ymdStr[9];
  strftime(ymdStr, sizeof(ymdStr), "%Y%m%d", &day);

  struct tm tomorrowInfo = day;
  tomorrowInfo.tm_mday = tomorrowInfo.tm_mday + 1;
  tomorrowInfo.tm_isdst = -1;
  mktime(&tomorrowInfo);

  char endYmd[9];
  strftime(endYmd, sizeof(endYmd), "%Y%m%d", &tomorrowInfo);

  char todayIso[11];
  strftime(todayIso, sizeof(todayIso), "%Y-%m-%d", &day);

  char tomorrowIso[11];
  strftime(tomorrowIso, sizeof(tomorrowIso), "%Y-%m-%d", &tomorrowInfo);

  String url = "https://api.tidesandcurrents.noaa.gov/api/prod/datagetter?";
  url = url + "station=" + String(noaaStationId);
  url = url + "&begin_date=" + String(ymdStr);
  url = url + "&end_date=" + String(endYmd);
  url = url + "&product=predictions&interval=hilo";
  url = url + "&datum=" + String(noaaDatum);
  url = url + "&units=metric&time_zone=" + String(noaaTzParam) + "&format=json";
  Serial.println(url);

  JsonDocument doc;
  if (!httpGetJson(url, doc)) {
    return false;
  }

  JsonArray predArray = doc["predictions"].as<JsonArray>();
  if (predArray.isNull() || predArray.size() == 0) {
    Serial.println("[NOAA] Empty or missing predictions array.");
    return false;
  }

  resetDailyExtremaBuffer();

  float lowestTideHeight = 999.0f;
  float highestTideHeight = -999.0f;
  const int nominalNoaaCoef = 100;

  for (JsonObject item : predArray) {
    if (!item["v"].is<const char*>()) {
      continue;
    }
    float h = String(item["v"].as<const char*>()).toFloat();
    int parsedDayOffset = -1;
    int parsedHour = -1;
    int parsedMinute = -1;
    String tStr = "";
    if (item["t"].is<const char*>()) {
      tStr = String(item["t"].as<const char*>());
    }
    if (!parseDateOffsetAndHourMinute(tStr, String(todayIso), String(tomorrowIso),
                                      parsedDayOffset, parsedHour, parsedMinute)) {
      continue;
    }

    if (parsedDayOffset == 0) {
      if (h < lowestTideHeight) {
        lowestTideHeight = h;
      }
      if (h > highestTideHeight) {
        highestTideHeight = h;
      }
    }

    if (dailyExtremaCount < MAX_DAILY_EXTREMA) {
      bool highFlag = false;
      if (item["type"].is<const char*>()) {
        String typeStr = String(item["type"].as<const char*>());
        typeStr.toUpperCase();
        if (typeStr == "H" || typeStr == "HH") {
          highFlag = true;
        }
      }

      dailyExtrema[dailyExtremaCount].valid = true;
      dailyExtrema[dailyExtremaCount].isHigh = highFlag;
      dailyExtrema[dailyExtremaCount].dayOffset = parsedDayOffset;
      dailyExtrema[dailyExtremaCount].hour = parsedHour;
      dailyExtrema[dailyExtremaCount].minute = parsedMinute;
      dailyExtrema[dailyExtremaCount].height = h;
      dailyExtremaCount = dailyExtremaCount + 1;
    }
  }

  if (dailyExtremaCount == 0 || highestTideHeight <= lowestTideHeight) {
    return false;
  }

  bool scaleOk = calculateScaleFromTides(highestTideHeight, lowestTideHeight, nominalNoaaCoef, blendWithPrevious);
  if (scaleOk) {
    dailyExtremaValid = true;
  }
  return scaleOk;
}

bool getNoaaWaterLevels(const struct tm& day) {
  char todayIso[11];
  strftime(todayIso, sizeof(todayIso), "%Y-%m-%d", &day);

  char beginYmd[9];
  strftime(beginYmd, sizeof(beginYmd), "%Y%m%d", &day);

  struct tm tomorrowInfo = day;
  tomorrowInfo.tm_mday = tomorrowInfo.tm_mday + 1;
  tomorrowInfo.tm_isdst = -1;
  mktime(&tomorrowInfo);

  char tomorrowIso[11];
  strftime(tomorrowIso, sizeof(tomorrowIso), "%Y-%m-%d", &tomorrowInfo);

  char endYmd[9];
  strftime(endYmd, sizeof(endYmd), "%Y%m%d", &tomorrowInfo);

  String url = "https://api.tidesandcurrents.noaa.gov/api/prod/datagetter?";
  url = url + "station=" + String(noaaStationId);
  url = url + "&begin_date=" + String(beginYmd);
  url = url + "&end_date=" + String(endYmd);
  url = url + "&product=predictions&interval=60";
  url = url + "&datum=" + String(noaaDatum);
  url = url + "&units=metric&time_zone=" + String(noaaTzParam) + "&format=json";
  Serial.println(url);

  JsonDocument doc;
  if (!httpGetJson(url, doc)) {
    return false;
  }

  JsonArray predArray = doc["predictions"].as<JsonArray>();
  if (predArray.isNull()) {
    return false;
  }

  float levels[LEVEL_SLOTS];
  bool filled[LEVEL_SLOTS];
  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    levels[i] = 0.0f;
    filled[i] = false;
  }

  for (JsonObject item : predArray) {
    if (!item["t"].is<const char*>() || !item["v"].is<const char*>()) {
      continue;
    }
    String dtStr = String(item["t"].as<const char*>());
    if (static_cast<int>(dtStr.length()) < 13) {
      continue;
    }

    String datePart = dtStr.substring(0, 10);
    int hour = dtStr.substring(11, 13).toInt();
    if (hour < 0 || hour > 23) {
      continue;
    }

    int idx = -1;
    if (datePart == String(todayIso)) {
      idx = hour;
    } else if (datePart == String(tomorrowIso) && (hour == 0 || hour == 1)) {
      idx = 24 + hour;
    } else {
      continue;
    }

    if (filled[idx]) {
      continue;
    }

    levels[idx] = String(item["v"].as<const char*>()).toFloat();
    filled[idx] = true;
  }

  int count = 0;
  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    if (filled[i]) {
      count = count + 1;
    }
  }
  if (count < 21) {
    Serial.printf("[NOAA] Not enough water levels received (%d/%d).\n", count, LEVEL_SLOTS);
    return false;
  }

  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    if (filled[i]) {
      continue;
    }
    int p = i - 1;
    while (p >= 0 && !filled[p]) {
      p = p - 1;
    }
    int n = i + 1;
    while (n < LEVEL_SLOTS && !filled[n]) {
      n = n + 1;
    }
    if (p >= 0 && n < LEVEL_SLOTS) {
      levels[i] = levels[p] + (levels[n] - levels[p]) * static_cast<float>(i - p) / static_cast<float>(n - p);
    } else if (p >= 0) {
      levels[i] = levels[p];
    } else {
      levels[i] = levels[n];
    }
  }

  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    hourlyWaterLevels[i] = levels[i];
    const char* suffix = "";
    if (i == 24 || i == 25) {
      suffix = " (J+1)";
    }
    Serial.printf("Slot %02d%s | Height : %.3f m --> Rung Index: %.2f\n",
                  i % 24, suffix, levels[i], convertHeightToRungIndex(levels[i]));
  }

  hourlyLevelsValid = true;
  Serial.println("[NOAA] Today's tide time table recorded successfully");
  return true;
}

bool fetchFrMareeExtremaWindow(const String& site, const String& fromDate, const String& toDate,
                                const String& tz, const String& todayStr, const String& tomorrowStr,
                                int fallbackDayOffset, float& lowestTideHeight, float& highestTideHeight,
                                int& currentCoefficient) {
  String baseUrl = "https://api-maree.fr/tide-extrema?";
  baseUrl = baseUrl + "site=" + site;
  baseUrl = baseUrl + "&from=" + fromDate;
  baseUrl = baseUrl + "&to=" + toDate;
  baseUrl = baseUrl + "&tz=" + tz;
  Serial.println(baseUrl + "&key=***");

  JsonDocument doc;
  if (!httpGetJson(baseUrl + "&key=" + String(apiKey), doc)) {
    return false;
  }

  JsonArray dataArray = doc["data"].as<JsonArray>();
  if (dataArray.isNull() || dataArray.size() == 0) {
    return false;
  }

  for (JsonObject dayObj : dataArray) {
    int dayOffset = fallbackDayOffset;
    if (dayObj["date"].is<const char*>()) {
      String dayDate = String(dayObj["date"].as<const char*>());
      if (dayDate == todayStr) {
        dayOffset = 0;
      } else if (dayDate == tomorrowStr) {
        dayOffset = 1;
      } else {
        continue;
      }
    }

    JsonArray extremaArray = dayObj["extrema"].as<JsonArray>();
    if (extremaArray.isNull()) {
      continue;
    }

    for (JsonObject item : extremaArray) {
      if (!item["height"].is<float>() && !item["height"].is<int>()) {
        continue;
      }
      float h = item["height"].as<float>();

      String dtStr = "";
      if (item["datetime"].is<const char*>()) {
        dtStr = String(item["datetime"].as<const char*>());
      } else if (item["time"].is<const char*>()) {
        dtStr = String(item["time"].as<const char*>());
      }

      int parsedDayOffset = dayOffset;
      int parsedHour = -1;
      int parsedMinute = -1;
      int tmpOffset = -1;
      if (parseDateOffsetAndHourMinute(dtStr, todayStr, tomorrowStr, tmpOffset, parsedHour, parsedMinute)) {
        parsedDayOffset = tmpOffset;
      } else if (!parseHourMinuteFromText(dtStr, parsedHour, parsedMinute)) {
        continue;
      }

      if (parsedDayOffset == 0) {
        if (h < lowestTideHeight) {
          lowestTideHeight = h;
        }
        if (h > highestTideHeight) {
          highestTideHeight = h;
        }
        JsonVariant c = item["coef"];
        if (!c.isNull() && c.as<int>() > 0) {
          currentCoefficient = c.as<int>();
        }
      }

      if (dailyExtremaCount < MAX_DAILY_EXTREMA) {
        bool highFlag = false;
        if (item["type"].is<const char*>()) {
          String typeStr = String(item["type"].as<const char*>());
          typeStr.toUpperCase();
          if (typeStr.indexOf("PM") >= 0 || typeStr.indexOf("HIGH") >= 0 || typeStr.indexOf("HAUTE") >= 0) {
            highFlag = true;
          }
        }

        dailyExtrema[dailyExtremaCount].valid = true;
        dailyExtrema[dailyExtremaCount].isHigh = highFlag;
        dailyExtrema[dailyExtremaCount].dayOffset = parsedDayOffset;
        dailyExtrema[dailyExtremaCount].hour = parsedHour;
        dailyExtrema[dailyExtremaCount].minute = parsedMinute;
        dailyExtrema[dailyExtremaCount].height = h;
        Serial.printf("[EXTREMA] J+%d %02d:%02d | high=%d | %.2f m\n",
                      parsedDayOffset, parsedHour, parsedMinute, highFlag ? 1 : 0, h);
        dailyExtremaCount = dailyExtremaCount + 1;
      }
    }
  }

  return dailyExtremaCount > 0;
}

bool getFrMareeExtremaAndComputeScale(const struct tm& day, bool blendWithPrevious) {
  char dateStr[11];
  strftime(dateStr, sizeof(dateStr), "%Y-%m-%d", &day);

  struct tm tomorrowInfo = day;
  tomorrowInfo.tm_mday = tomorrowInfo.tm_mday + 1;
  tomorrowInfo.tm_isdst = -1;
  mktime(&tomorrowInfo);

  char tomorrowStr[11];
  strftime(tomorrowStr, sizeof(tomorrowStr), "%Y-%m-%d", &tomorrowInfo);

  resetDailyExtremaBuffer();

  float lowestTideHeight = 99.0f;
  float highestTideHeight = -99.0f;
  int currentCoefficient = 0;

  bool okWindow = fetchFrMareeExtremaWindow(String(siteId), String(dateStr), String(tomorrowStr),
                                            String(frTzParam), String(dateStr), String(tomorrowStr),
                                            0, lowestTideHeight, highestTideHeight, currentCoefficient);

  if (!okWindow) {
    Serial.println("[API] 2-day extrema query failed -> fallback to today only.");
    resetDailyExtremaBuffer();
    lowestTideHeight = 99.0f;
    highestTideHeight = -99.0f;
    currentCoefficient = 0;
    okWindow = fetchFrMareeExtremaWindow(String(siteId), String(dateStr), String(dateStr),
                                         String(frTzParam), String(dateStr), String(tomorrowStr),
                                         0, lowestTideHeight, highestTideHeight, currentCoefficient);
  }

  if (!okWindow || lowestTideHeight > highestTideHeight || dailyExtremaCount == 0) {
    return false;
  }
  if (currentCoefficient <= 0) {
    currentCoefficient = 100;
  }

  bool scaleOk = calculateScaleFromTides(highestTideHeight, lowestTideHeight, currentCoefficient, blendWithPrevious);
  if (scaleOk && dailyExtremaCount > 0) {
    dailyExtremaValid = true;
  }
  return scaleOk;
}

bool getFrMareeWaterLevels(const struct tm& day) {
  char todayStr[11];
  strftime(todayStr, sizeof(todayStr), "%Y-%m-%d", &day);

  char dateFrom[17];
  strftime(dateFrom, sizeof(dateFrom), "%Y-%m-%dT00:00", &day);

  struct tm tomorrowInfo = day;
  tomorrowInfo.tm_mday = tomorrowInfo.tm_mday + 1;
  tomorrowInfo.tm_isdst = -1;
  mktime(&tomorrowInfo);

  char tomorrowStr[11];
  strftime(tomorrowStr, sizeof(tomorrowStr), "%Y-%m-%d", &tomorrowInfo);

  char dateTo[17];
  strftime(dateTo, sizeof(dateTo), "%Y-%m-%dT01:00", &tomorrowInfo);

  String baseUrl = "https://api-maree.fr/water-levels?";
  baseUrl = baseUrl + "site=" + String(siteId);
  baseUrl = baseUrl + "&from=" + String(dateFrom);
  baseUrl = baseUrl + "&to=" + String(dateTo);
  baseUrl = baseUrl + "&step=60";
  baseUrl = baseUrl + "&tz=" + String(frTzParam);
  Serial.println(baseUrl + "&key=***");

  JsonDocument doc;
  if (!httpGetJson(baseUrl + "&key=" + String(apiKey), doc)) {
    return false;
  }

  JsonArray dataArray = doc["data"].as<JsonArray>();
  if (dataArray.isNull()) {
    return false;
  }

  float levels[LEVEL_SLOTS];
  bool filled[LEVEL_SLOTS];
  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    levels[i] = 0.0f;
    filled[i] = false;
  }

  for (JsonObject item : dataArray) {
    String dtStr;
    if (item["datetime"].is<const char*>()) {
      dtStr = item["datetime"].as<String>();
    } else {
      dtStr = item["time"].as<String>();
    }
    if (!item["height"].is<float>() && !item["height"].is<int>()) {
      continue;
    }

    int tIndex = dtStr.indexOf('T');
    if (tIndex < 10 || static_cast<int>(dtStr.length()) < tIndex + 3) {
      continue;
    }

    String datePart = dtStr.substring(0, tIndex);
    int hour = dtStr.substring(tIndex + 1, tIndex + 3).toInt();
    if (hour < 0 || hour > 23) {
      continue;
    }

    int idx;
    if (datePart == todayStr) {
      idx = hour;
    } else if (datePart == tomorrowStr && (hour == 0 || hour == 1)) {
      idx = 24 + hour;
    } else {
      continue;
    }

    if (filled[idx]) {
      continue;
    }

    levels[idx] = item["height"].as<float>();
    filled[idx] = true;
  }

  int count = 0;
  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    if (filled[i]) {
      count = count + 1;
    }
  }
  if (count < 21) {
    Serial.printf("[API] Not enough water levels received (%d/%d).\n", count, LEVEL_SLOTS);
    return false;
  }

  // Fill missing slots (DST day, missing values) by linear interpolation
  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    if (filled[i]) {
      continue;
    }
    int p = i - 1;
    while (p >= 0 && !filled[p]) {
      p = p - 1;
    }
    int n = i + 1;
    while (n < LEVEL_SLOTS && !filled[n]) {
      n = n + 1;
    }
    if (p >= 0 && n < LEVEL_SLOTS) {
      levels[i] = levels[p] + (levels[n] - levels[p]) * static_cast<float>(i - p) / static_cast<float>(n - p);
    } else if (p >= 0) {
      levels[i] = levels[p];
    } else {
      levels[i] = levels[n];
    }
  }

  for (int i = 0; i < LEVEL_SLOTS; i = i + 1) {
    hourlyWaterLevels[i] = levels[i];
    const char* suffix = "";
    if (i == 24 || i == 25) {
      suffix = " (J+1)";
    }
    Serial.printf("Slot %02d%s | Height : %.3f m --> Rung Index: %.2f\n",
                  i % 24, suffix, levels[i], convertHeightToRungIndex(levels[i]));
  }

  hourlyLevelsValid = true;
  Serial.println("[API] Today's tide time table recorded successfully");
  return true;
}

bool getTideExtremaAndComputeScale(const struct tm& day, bool blendWithPrevious) {
  if (activeTideProvider == TIDE_PROVIDER_US_NOAA) {
    return getNoaaExtremaAndComputeScale(day, blendWithPrevious);
  }
  if (activeTideProvider == TIDE_PROVIDER_OPENWATERS) {
    return getOpenWatersExtremaAndComputeScale(day, blendWithPrevious);
  }
  return getFrMareeExtremaAndComputeScale(day, blendWithPrevious);
}

bool getWaterLevels(const struct tm& day) {
  if (activeTideProvider == TIDE_PROVIDER_US_NOAA) {
    return getNoaaWaterLevels(day);
  }
  if (activeTideProvider == TIDE_PROVIDER_OPENWATERS) {
    return getOpenWatersWaterLevels(day);
  }
  return getFrMareeWaterLevels(day);
}

void printLocalTime() {
  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 0)) {
    Serial.println("Error Sync NTP");
    return;
  }
  Serial.println(&timeInfo, "%A %d %B %Y %H:%M:%S");
}


float getFractionalRungFromPosition(bool forEmptying) {
  if (currentState == STATE_CALIBRATING) {
    return static_cast<float>(currentCalibrationRung);
  }

  long currentPos = getLogicalMotorPosition();
  if (currentPos <= 0) {
    return 0.0f;
  }

  long previousSteps = 0;
  long accumulatedSteps = 0;

  for (int i = 0; i < TOTAL_RUNGS; i = i + 1) {
    long stepSpan = getEffectiveRungSteps(i, forEmptying);
    accumulatedSteps = previousSteps + stepSpan;

    if (currentPos < accumulatedSteps) {
      if (stepSpan <= 0) {
        return static_cast<float>(i);
      }
      float fraction = static_cast<float>(currentPos - previousSteps) / static_cast<float>(stepSpan);
      return static_cast<float>(i) + fraction;
    }

    previousSteps = accumulatedSteps;
  }

  return static_cast<float>(TOTAL_RUNGS);
}

void setFractionalRungPosition(float targetRung) {
  if (isnan(targetRung)) {
    targetRung = 0.0f;
  }
  if (targetRung < 0.0f) {
    targetRung = 0.0f;
  }
  if (targetRung > static_cast<float>(TOTAL_RUNGS)) {
    targetRung = static_cast<float>(TOTAL_RUNGS);
  }

  long targetSteps = convertFractionalRungToAbsoluteSteps(targetRung, false);

  setLogicalMotorPosition(targetSteps);

  isHomed = true;
  isSynced = true;

  if (currentState == STATE_DRAINING_ZERO) {
    stopDualPumps();
    digitalWrite(LED_PIN, LOW);
    currentState = STATE_NORMAL;
    Serial.println("[SYSTEM] Homing interrupted by manual rung selection -> Switch to NORMAL MODE.");
  }

  savePositionsToRTC();

  Serial.println("==========================================");
  Serial.printf("[SYSTEM] Position manually set to rung %.2f -> Target steps : %ld (isSynced = true)\n", targetRung, targetSteps);
  Serial.println("==========================================");

  if (currentState == STATE_NORMAL) {
    lastUpdateMinutesKey = 0xFFFFFFFFUL;
    updateCurrentTideLevel();
  }
}

float getCurrentTideTargetRung() {
  if (!scaleValid || !hourlyLevelsValid) {
    return -1.0f;
  }

  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 0)) {
    return -1.0f;
  }

  float nowMinutes = static_cast<float>(timeInfo.tm_hour * 60 + timeInfo.tm_min) + (static_cast<float>(timeInfo.tm_sec) / 60.0f);
  float currentHeight = getInterpolatedWaterLevelAtMinutes(nowMinutes);
  return convertHeightToRungIndexAtMinutes(currentHeight, nowMinutes);
}

unsigned long getHighCoeffAutoSyncMinutes() {
  if (activeTideProvider == TIDE_PROVIDER_US_NOAA) {
    return 18UL * 60UL;
  }
  if (activeTideProvider == TIDE_PROVIDER_OPENWATERS) {
    return 25UL * 60UL;
  }
  return HIGH_COEFF_AUTO_SYNC_MINUTES;
}

unsigned long getDynamicHighCoeffAutoSyncMinutes() {
  struct tm timeInfo;
  if (getLocalTime(&timeInfo, 0)) {
    float nowMinutes = static_cast<float>(timeInfo.tm_hour * 60 + timeInfo.tm_min) +
                       (static_cast<float>(timeInfo.tm_sec) / 60.0f);
    TideExtremum prevExt;
    TideExtremum nextExt;
    if (getActiveExtremaBracket(nowMinutes, prevExt, nextExt)) {
      long prevMinutes = prevExt.dayOffset * 1440 + prevExt.hour * 60 + prevExt.minute;
      long nextMinutes = nextExt.dayOffset * 1440 + nextExt.hour * 60 + nextExt.minute;
      long intervalMinutes = nextMinutes - prevMinutes;
      if (intervalMinutes > 0) {
        unsigned long computedMinutes = static_cast<unsigned long>(intervalMinutes) * 2UL;
        const unsigned long minMinutes = 6UL * 60UL;
        const unsigned long maxMinutes = 30UL * 60UL;
        if (computedMinutes < minMinutes) {
          computedMinutes = minMinutes;
        }
        if (computedMinutes > maxMinutes) {
          computedMinutes = maxMinutes;
        }
        return computedMinutes;
      }
    }
  }
  return getHighCoeffAutoSyncMinutes();
}

void handleHighCoeffAutoSync() {
  if (!HIGH_COEFF || currentState != STATE_NORMAL) {
    highCoeffCycleTimerActive = false;
    return;
  }

  if (isSynced) {
    highCoeffCycleTimerActive = false;
    return;
  }

  unsigned long nowMillis = millis();
  if (!highCoeffCycleTimerActive) {
    highCoeffCycleStartMillis = nowMillis;
    highCoeffCycleTimerActive = true;
    return;
  }

  unsigned long elapsedMillis = nowMillis - highCoeffCycleStartMillis;
  unsigned long thresholdMinutes = getDynamicHighCoeffAutoSyncMinutes();
  unsigned long thresholdMillis = thresholdMinutes * 60UL * 1000UL;

  if (elapsedMillis >= thresholdMillis) {
    isSynced = true;
    highCoeffCycleTimerActive = false;
    savePositionsToRTC();
    Serial.printf("[AUTO-SYNC] Cycle complet (%lu min) écoulé en HIGH_COEFF -> isSynced = true.\n",
                  thresholdMinutes);
  }
}