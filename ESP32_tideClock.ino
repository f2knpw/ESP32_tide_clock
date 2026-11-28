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

// --- API Maree ---
const char* apiKey = "0ae_your_API_KEY_49aaf"; //https://api-maree.fr/ --> for French Atlantic tides
const char* siteId = "boucau-bayonne-biarritz";
//attibution : Données de marée fournies par api-maree.fr sous licence CC BY, calculées à partir de composantes harmoniques Ifremer / PREVIMER, elles-mêmes sous licence CC BY.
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
const int LED_BRIGHTNESS = 200;  // Intensity  (~25% de 255)

// --- Instances FastAccelStepper ---
FastAccelStepperEngine engine;
FastAccelStepper *stepper1 = NULL;
FastAccelStepper *stepper2 = NULL;

// --- Speeds & Tide Update Timing ---
const uint32_t ABSOLUTE_MAX_SPEED     = 10000;
const uint32_t DRAIN_SPEED            = 10000; //almost 3h to fully drain the rock
const uint32_t CALIB_SPEED            = 10000; // 1 rung needs 3300 steps/s speed 
const uint32_t MOTOR_ACCEL            = 3000;
const unsigned long TIDE_UPDATE_MINUTES = 10UL; // update interval (minutes)
const float UPDATE_PERCENT            = 50.0f; // % of this interval to fill (needed to compute speed)

// --- state machine and Calibration ---
enum SystemState {
  STATE_IDLE,           // Waiting
  STATE_NORMAL,         // normal tide Mode
  STATE_DRAINING_ZERO,  // draining the water tank (homing physical zero)
  STATE_CALIBRATING     // calibration step by step (using ladder rungs visually)
};

SystemState currentState = STATE_IDLE;
bool isHomed = false;   // true only when the physical zero is known

// --- physical ladder on the 3d model ---
const int TOTAL_RUNGS = 24;
const int MEAN_LEVEL_RUNG_INDEX = 7;                     // mid tide fixed to rung 10
int maxTargetRungCoef120 = 2 * MEAN_LEVEL_RUNG_INDEX;     // high tide coef 120 = rung 20 (exact by construction)
float meanWaterLevelHeight = 0.0;                         // today's mid tide level (m)
float stepHeightPerRung     = 0.0;                        // height per rung (m)
bool  scaleValid            = false;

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

// Tide time table: index 0..23 = today 00h..23h, index 24 = tomorrow 00h
const int LEVEL_SLOTS = 25;
float hourlyWaterLevels[LEVEL_SLOTS];
bool hourlyLevelsValid = false;

// --- functions Declarations ---
void setDriversEnabled(bool enabled);
void setDualPumpsSpeed(uint32_t speed);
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
bool waitForNtp(unsigned long timeoutMs);
bool refreshTideData();
bool getTideExtremaAndComputeScale(const struct tm& day);
bool getWaterLevels(const struct tm& day);
bool httpGetJson(const String& url, JsonDocument& doc);
void printLocalTime();
bool calculateScaleFromTides(float highTideHeight, float lowTideHeight, int coefficient);
float convertHeightToRungIndex(float height);
long convertFractionalRungToAbsoluteSteps(float fractionalRung);
long convertRungToAbsoluteSteps(int targetRung);
float getInterpolatedWaterLevelAtMinutes(float totalMinutes);
void updateCurrentTideLevel();
void handleTideSchedule();
void handleWifi();
void handleLedBlink();
int getCurrentRungFromPosition();
void setRungPosition(int targetRung);

void tick()
{
  //toggle state
  int state = digitalRead(LED_PIN);  // get the current state of LED pin
  digitalWrite(LED_PIN, !state);     // set pin to the opposite state
}

//gets called when WiFiManager enters configuration mode
void configModeCallback (WiFiManager *myWiFiManager) {
  Serial.println("Entered config mode");
  Serial.println(WiFi.softAPIP());
  //if you used auto generated SSID, print it
  Serial.println(myWiFiManager->getConfigPortalSSID());
  //entered config mode, make led toggle faster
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
  //preferences.clear();

  loadCalibrationFromFlash();

  // get steppers position from RAM RTC
  // if magic number is invalid, a full tank drain is launched
  bool restored = restorePositionsFromRTC();

  // 1. Configure host name for Box / DHCP
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("tide");
  WiFi.setAutoReconnect(true);

  // 2. Connection to Wi-Fi
   // start ticker with 0.5 because we start in AP mode and try to connect
  ticker.attach(0.6, tick);

  //WiFiManager
  //Local intialization. Once its business is done, there is no need to keep it around
  WiFiManager wifiManager;
  //reset settings - for testing
  //wifiManager.resetSettings();

  //set callback that gets called when connecting to previous WiFi fails, and enters Access Point mode
  wifiManager.setAPCallback(configModeCallback);
  wifiManager.setConfigPortalTimeout(180);
  //fetches ssid and pass and tries to connect
  //if it does not connect it starts an access point with the specified name
  //here  "AutoConnectAP"
  //and goes into a blocking loop awaiting configuration
  if (!wifiManager.autoConnect("tide clock config")) {
    Serial.println("failed to connect and hit timeout");
    //reset and try again, or maybe put it to deep sleep
    ESP.restart();
    delay(1000);
  }

  //if you get here you have connected to the WiFi
  Serial.print("connected to wifi: ");
  Serial.println (WiFi.SSID());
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

  // No certificate check (acceptable for a hobby project).
  // Timeouts are handled by HTTPClient::setTimeout().
  secureClient.setInsecure();

  // NTP time (including summer/winter time)
  configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "pool.ntp.org", "time.nist.gov");
  if (waitForNtp(10000)) {
    refreshTideData();
  }

  // Resume NORMAL mode automatically if the system was running before the reset
  if (restored && rtcWasNormal == 1) {
    currentState = STATE_NORMAL;
    lastUpdateMinutesKey = 0xFFFFFFFFUL; // force a tide update on the first loop
    Serial.println("[SYSTEM] Resuming NORMAL mode after reset.");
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
    if (labs(stepper1->getCurrentPosition() - drainStartPos) >= drainTargetSteps) {
      confirmPhysicalZero();
      currentState = STATE_NORMAL;
      lastUpdateMinutesKey = 0xFFFFFFFFUL; // force a tide update
      Serial.println("[SYSTEM] Emergency draining finished. Homing/Zero calibrated -> Switch to NORMAL MODE.");
    }
  }

  // save position to RAM RTC (only when the zero is known) et log toutes les 10s
  if (currentState != STATE_DRAINING_ZERO) {
    savePositionsToRTC();
  }

  // tide data refresh + periodic update (no blocking HTTP while pumps are in manual motion)
  if (currentState == STATE_NORMAL || currentState == STATE_IDLE) {
    handleTideSchedule();
  }

  bool motorsMoving = (stepper1 && stepper1->isRunning()) || (stepper2 && stepper2->isRunning());

  if (currentState == STATE_IDLE) {
    setDriversEnabled(false);
  } else if (currentState == STATE_NORMAL && !motorsMoving) {
    setDriversEnabled(false);
  }
}

void setDriversEnabled(bool enabled) {
  digitalWrite(ENABLE_PIN, enabled ? LOW : HIGH);
}

void handleLedBlink() {
  if (millis() - lastLedToggle >= 250) {
    lastLedToggle = millis();
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }
}

void handleWifi() {
  if (millis() - lastWifiCheck < WIFI_CHECK_INTERVAL_MS) return;
  lastWifiCheck = millis();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WIFI] Disconnected -> reconnecting...");
    ESP.restart();
  }
}

void handleTideSchedule() {
  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 0)) return;   // non blocking
  isTimeAvailable = true;

  // New day (or data never fetched): refresh, with retry interval on failure
  if (timeInfo.tm_mday != lastFetchedDay) {
    if (lastApiAttempt == 0 || millis() - lastApiAttempt >= API_RETRY_INTERVAL_MS) {
      Serial.println("\n[NTP] New day / missing data : Api maree --> update tides.");
      if (refreshTideData()) {
        lastUpdateMinutesKey = 0xFFFFFFFFUL; // force an update with the new data
      }
    }
  }

  unsigned long minutesSinceMidnight = (unsigned long)timeInfo.tm_hour * 60UL + (unsigned long)timeInfo.tm_min;
  unsigned long currentSlotKey = ((unsigned long)timeInfo.tm_yday * 1440UL + minutesSinceMidnight) / TIDE_UPDATE_MINUTES;

  if (currentState == STATE_NORMAL && currentSlotKey != lastUpdateMinutesKey) {
    lastUpdateMinutesKey = currentSlotKey;
    updateCurrentTideLevel();
  }
}

// -------------------------------------------------------------------------
// RAM RTC & Periodic Logging
// -------------------------------------------------------------------------
void savePositionsToRTC() {
  if (!isHomed) return;

  long p1 = stepper1->getCurrentPosition();
  long p2 = stepper2->getCurrentPosition();

  // During calibration the motor position is relative to the last validated rung
  if (currentState == STATE_CALIBRATING) {
    long base = convertRungToAbsoluteSteps(currentCalibrationRung);
    p1 += base;
    p2 += base;
  }

  rtcStepper1Pos = p1;
  rtcStepper2Pos = p2;
  rtcWasNormal   = (currentState == STATE_NORMAL) ? 1 : 0;
  rtcMagicNumber = RTC_MAGIC_KEY;

  // Log toutes les 60 secondes de la position absolue des steppers
if ((millis() - logStepperPosition) > 60000) {
float currentRung = getFractionalRungFromPosition();
  char timeBuffer[6] = "--:--";
  struct tm timeinfo;
  if (getLocalTime(&timeinfo)) {
    strftime(timeBuffer, sizeof(timeBuffer), "%H:%M", &timeinfo);
  }

//[LOG] [17:12] Steppers (Abs) : 45854408 steps  | Rung : 8.92 | Enable : 1
  Serial.printf(
    "[LOG] [%s] Steppers (Abs) : %ld steps  | Rung : %.2f | Enable : %d\n",
    timeBuffer,
    p1,
    currentRung,
    !digitalRead(ENABLE_PIN)
  );

  logStepperPosition = millis();
}
}

bool restorePositionsFromRTC() {
  if (rtcMagicNumber == RTC_MAGIC_KEY) {
    stepper1->setCurrentPosition(rtcStepper1Pos);
    stepper2->setCurrentPosition(rtcStepper2Pos);
    isHomed = true;

    Serial.println("==========================================");
    Serial.println("[RTC] Positions restored after reset :");
    Serial.printf("[RTC] stepper 1 : %ld steps | stepper 2 : %ld steps\n", rtcStepper1Pos, rtcStepper2Pos);
    Serial.println("==========================================");
    return true;
  }

  Serial.println("==========================================");
  Serial.println("[RTC] Magic Number invalid / Homing lost !");
  Serial.println("[RTC] Launch emergency draining.");
  Serial.println("==========================================");

  rtcWasNormal = 0;
  stepper1->setCurrentPosition(0);
  stepper2->setCurrentPosition(0);
  startEmptyingProcess();
  return false;
}

// -------------------------------------------------------------------------
// Motors & Conversions
// -------------------------------------------------------------------------
long convertRungToAbsoluteSteps(int targetRung) {
  if (targetRung <= 0) return 0;
  if (targetRung > TOTAL_RUNGS) targetRung = TOTAL_RUNGS;

  long totalSteps = 0;
  for (int i = 0; i < targetRung; i++) {
    totalSteps += rungRelativeSteps[i];
  }
  return totalSteps;
}

long convertFractionalRungToAbsoluteSteps(float fractionalRung) {
  if (isnan(fractionalRung) || fractionalRung <= 0.0f) return 0;
  if (fractionalRung >= (float)TOTAL_RUNGS) return convertRungToAbsoluteSteps(TOTAL_RUNGS);

  int baseRung = (int)floorf(fractionalRung);
  if (baseRung < 0) baseRung = 0;
  if (baseRung > TOTAL_RUNGS - 1) baseRung = TOTAL_RUNGS - 1;
  float fraction = fractionalRung - (float)baseRung;

  long baseSteps = convertRungToAbsoluteSteps(baseRung);
  long currentRungSteps = rungRelativeSteps[baseRung];

  return baseSteps + lroundf(fraction * (float)currentRungSteps);
}

float getInterpolatedWaterLevelAtMinutes(float totalMinutes) {
  if (!hourlyLevelsValid) return meanWaterLevelHeight;

  if (totalMinutes <= 0.0f) return hourlyWaterLevels[0];
  if (totalMinutes >= 1440.0f) return hourlyWaterLevels[LEVEL_SLOTS - 1];

  float hourFloat = totalMinutes / 60.0f;
  int idx0 = (int)floorf(hourFloat);
  if (idx0 < 0) idx0 = 0;
  if (idx0 >= LEVEL_SLOTS - 1) idx0 = LEVEL_SLOTS - 2;

  float frac = hourFloat - (float)idx0;
  return hourlyWaterLevels[idx0] + (hourlyWaterLevels[idx0 + 1] - hourlyWaterLevels[idx0]) * frac;
}

void updateCurrentTideLevel() {
  if (!isHomed || !scaleValid || !hourlyLevelsValid) {
    Serial.println("[NORMAL MODE] Update skipped (zero unknown or tide data missing).");
    return;
  }

  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 0)) return;

  float nowMinutes = (float)(timeInfo.tm_hour * 60 + timeInfo.tm_min) + ((float)timeInfo.tm_sec / 60.0f);
  float targetMinutes = nowMinutes + (float)TIDE_UPDATE_MINUTES;

  float currentHeight = getInterpolatedWaterLevelAtMinutes(nowMinutes);
  float nextHeight = getInterpolatedWaterLevelAtMinutes(targetMinutes);

  // --- LEDs following tide ---
  if (nextHeight > currentHeight) {
    // Flood tide
    ledcWrite(FLOOD_TIDE_PIN, LED_BRIGHTNESS);
    ledcWrite(EBB_TIDE_PIN, 0);
  } else if (nextHeight < currentHeight) {
    // Ebb tide
    ledcWrite(FLOOD_TIDE_PIN, 0);
    ledcWrite(EBB_TIDE_PIN, LED_BRIGHTNESS);
  } else {
    // no tide
    ledcWrite(FLOOD_TIDE_PIN, 0);
    ledcWrite(EBB_TIDE_PIN, 0);
  }

  float nextFractionalRung = convertHeightToRungIndex(nextHeight);
  long targetSteps = convertFractionalRungToAbsoluteSteps(nextFractionalRung);

  long currentPosition = stepper1->getCurrentPosition();
  long deltaSteps = targetSteps - currentPosition;

  float moveDurationSeconds = ((float)TIDE_UPDATE_MINUTES * 60.0f) * (UPDATE_PERCENT / 100.0f);
  if (moveDurationSeconds < 1.0f) moveDurationSeconds = 1.0f;

  float moveSpeed = fabsf((float)deltaSteps / moveDurationSeconds);
  if (moveSpeed < 100.0f) moveSpeed = 100.0f;
  if (moveSpeed > ABSOLUTE_MAX_SPEED) moveSpeed = ABSOLUTE_MAX_SPEED;

  char targetTimeBuffer[6] = "--:--";
struct tm timeinfo;
if (getLocalTime(&timeinfo)) {
  timeinfo.tm_min += static_cast<int>(TIDE_UPDATE_MINUTES);
  mktime(&timeinfo);
  strftime(targetTimeBuffer, sizeof(targetTimeBuffer), "%H:%M", &timeinfo);
}

Serial.printf("\n[NORMAL MODE] +%lu min (%.1f s) | Target : %s | %.3f m (Rung %.2f)\n",
              TIDE_UPDATE_MINUTES, moveDurationSeconds, targetTimeBuffer, nextHeight, nextFractionalRung);
Serial.printf("Position : %ld steps | Target : %ld steps | Speed : %.4f steps/sec\n",
              currentPosition, targetSteps, moveSpeed);
              
  setDriversEnabled(true);
  stepper1->setSpeedInHz((uint32_t)moveSpeed);
  stepper2->setSpeedInHz((uint32_t)moveSpeed);
  stepper1->moveTo(targetSteps);
  stepper2->moveTo(targetSteps);
}

void setDualPumpsSpeed(uint32_t speed) {
  if (speed > ABSOLUTE_MAX_SPEED) speed = ABSOLUTE_MAX_SPEED;
  if (speed < 100) speed = 100;

  stepper1->setSpeedInHz(speed);
  stepper2->setSpeedInHz(speed);
}

void stopDualPumps() {
  if (stepper1) stepper1->stopMove();
  if (stepper2) stepper2->stopMove();
}

// -------------------------------------------------------------------------
// Calibration & Commands handling
// -------------------------------------------------------------------------
void startEmptyingProcess() {
  // Position becomes unknown as soon as draining starts
  isHomed = false;
  rtcMagicNumber = 0;
  rtcWasNormal = 0;

  currentState = STATE_DRAINING_ZERO;
  drainStartPos = stepper1->getCurrentPosition();

  // Total volume of the whole ladder (margin above coef 120 rung)
  drainTargetSteps = convertRungToAbsoluteSteps(TOTAL_RUNGS);
  if (drainTargetSteps <= 0) drainTargetSteps = 24000; // Security: calibration empty

  setDriversEnabled(true);
  stepper1->setSpeedInHz(DRAIN_SPEED);
  stepper2->setSpeedInHz(DRAIN_SPEED);
  stepper1->moveTo(drainStartPos - drainTargetSteps);
  stepper2->moveTo(drainStartPos - drainTargetSteps);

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
  // Stoppe net les moteurs et force la position à 0 sans dérive de décélération
  if (stepper1) stepper1->forceStopAndNewPosition(0);
  if (stepper2) stepper2->forceStopAndNewPosition(0);
  
  digitalWrite(LED_PIN, LOW);
  isHomed = true;

  savePositionsToRTC();
  Serial.println("[SYSTEM] Zero physique confirmé et verrouillé à 0 pas.");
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
      lastUpdateMinutesKey = 0xFFFFFFFFUL; // force a tide update on the next loop
      Serial.println("[SYSTEM] Switch to Normal MODE.");
    }
  }

  // 4. launch step by step calibration (only from IDLE, tank empty)
  else if (command == "CALIB:BEGIN_STEPS") {
    if (currentState == STATE_IDLE) {
      if (!isHomed || stepper1->getCurrentPosition() != 0) {
        Serial.println("[CALIB] Refused : tank must be empty (send SYS:HOME then EMPTY_OK).");
        return;
      }
      stopDualPumps();
      stepper1->setCurrentPosition(0);
      stepper2->setCurrentPosition(0);
      currentCalibrationRung = 0;
      currentState = STATE_CALIBRATING;
      Serial.printf("[CALIB] Calibration started. Target high tide Coef 120 : rung %d/%d\n",
                    maxTargetRungCoef120, TOTAL_RUNGS);

      setDriversEnabled(true);
      stepper1->setSpeedInHz(CALIB_SPEED);
      stepper2->setSpeedInHz(CALIB_SPEED);
      stepper1->runForward();
      stepper2->runForward();
    }
  }

  // 5. manual control of pumps
  else if (command == "PUMP:UP") {
    if (currentState == STATE_CALIBRATING) {
      setDriversEnabled(true);
      stepper1->setSpeedInHz(CALIB_SPEED);
      stepper2->setSpeedInHz(CALIB_SPEED);
      stepper1->runForward();
      stepper2->runForward();
    }
  }
  else if (command == "PUMP:DOWN") {
    if (currentState == STATE_CALIBRATING) {
      setDriversEnabled(true);
      stepper1->setSpeedInHz(CALIB_SPEED);
      stepper2->setSpeedInHz(CALIB_SPEED);
      stepper1->runBackward();
      stepper2->runBackward();
    }
  }
  else if (command == "PUMP:STOP") {
    if (currentState == STATE_DRAINING_ZERO) {
      stopEmptyingProcess();
    } else if (currentState == STATE_CALIBRATING) {
      stopDualPumps();
    }
  }

  // 6. Validation of current rung index (water has reached the rung)
  else if (command == "CALIB:NEXT") {
    if (currentState != STATE_CALIBRATING) return;

    stopDualPumps();
    long stepsMade = stepper1->getCurrentPosition();

    if (stepsMade <= 0) {
      Serial.printf("[CALIB] Refused : %ld steps since last rung (must be > 0). Use PUMP:UP.\n", stepsMade);
      return;
    }

    if (currentCalibrationRung < maxTargetRungCoef120) {
      currentCalibrationRung++;
      saveRelativeRung(currentCalibrationRung, stepsMade);

      long totalAccumulatedSteps = convertRungToAbsoluteSteps(currentCalibrationRung);

      Serial.println("==========================================");
      Serial.printf("[CALIB] Rung validated : %d / %d (Target Coef 120 : %d)\n",
                    currentCalibrationRung, TOTAL_RUNGS, maxTargetRungCoef120);
      Serial.printf("[CALIB] Steps measured for rung %d : %ld steps\n", currentCalibrationRung, stepsMade);
      Serial.printf("[CALIB] total steps recorded : %ld steps\n", totalAccumulatedSteps);
      Serial.println("==========================================");

      stepper1->setCurrentPosition(0);
      stepper2->setCurrentPosition(0);

      if (currentCalibrationRung >= maxTargetRungCoef120) {
        finishCalibration();
      } else {
        setDriversEnabled(true);
        stepper1->setSpeedInHz(CALIB_SPEED);
        stepper2->setSpeedInHz(CALIB_SPEED);
        stepper1->runForward();
        stepper2->runForward();
      }
    }
  }

  // 7. Stop calibration
  else if (command == "CALIB:END") {
    if (currentState == STATE_CALIBRATING) {
      stopDualPumps();

      // Restore the ABSOLUTE position (motor position was relative to the last rung)
      long absolutePos = convertRungToAbsoluteSteps(currentCalibrationRung) + stepper1->getCurrentPosition();
      stepper1->setCurrentPosition(absolutePos);
      stepper2->setCurrentPosition(absolutePos);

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
  long lastValidStep = (currentCalibrationRung > 0) ? rungRelativeSteps[currentCalibrationRung - 1] : 1000;

  // Extrapolate the rungs above the coef 120 target
  for (int i = currentCalibrationRung; i < TOTAL_RUNGS; i++) {
    saveRelativeRung(i + 1, lastValidStep);
  }

  long totalStepsCurrent = convertRungToAbsoluteSteps(currentCalibrationRung);
  stepper1->setCurrentPosition(totalStepsCurrent);
  stepper2->setCurrentPosition(totalStepsCurrent);

  currentState = STATE_IDLE;
  savePositionsToRTC();

  Serial.println("==========================================");
  Serial.printf("[CALIB] High tide Coef 120 reached at rung %d/%d.\n", currentCalibrationRung, maxTargetRungCoef120);
  Serial.printf("[CALIB] Total volume reached : %ld steps.\n", totalStepsCurrent);
  Serial.println("[CALIB] Saved to flash. Switch to IDLE.");
  Serial.println("==========================================");
}

void saveRelativeRung(int rungIndex, long steps) {
  if (rungIndex < 1 || rungIndex > TOTAL_RUNGS) return;
  rungRelativeSteps[rungIndex - 1] = steps;

  String key = "rung_" + String(rungIndex);
  preferences.putLong(key.c_str(), steps);
}

void loadCalibrationFromFlash() {
  const long DEFAULT_RUNG_STEPS = 5142857;
  bool initializedFromDefault = false;

  for (int i = 1; i <= TOTAL_RUNGS; i++) {
    String key = "rung_" + String(i);
    if (!preferences.isKey(key.c_str())) {
      preferences.putLong(key.c_str(), DEFAULT_RUNG_STEPS);
      rungRelativeSteps[i - 1] = DEFAULT_RUNG_STEPS;
      initializedFromDefault = true;
    } else {
      long v = preferences.getLong(key.c_str(), DEFAULT_RUNG_STEPS);
      rungRelativeSteps[i - 1] = (v > 0) ? v : DEFAULT_RUNG_STEPS;
    }
  }

  if (initializedFromDefault) {
    Serial.printf("[SYSTEM] Prefs empty -> calibration initialized to %ld steps/rung and saved to Flash.\n", DEFAULT_RUNG_STEPS);
  } else {
    Serial.println("[SYSTEM] Calibration loaded from Flash.");
  }
}

// -------------------------------------------------------------------------
// Scale
// -------------------------------------------------------------------------
bool calculateScaleFromTides(float highTideHeight, float lowTideHeight, int coefficient) {
  if (coefficient <= 0 || highTideHeight <= lowTideHeight) {
    Serial.println("[SCALE] Invalid data (coef or extrema), scale not updated.");
    return false;
  }

  // 1. today's mid tide (rung 10)
  float newMean = (highTideHeight + lowTideHeight) / 2.0f;

  // 2. half range extrapolated to coefficient 120
  float observedHalfRange = (highTideHeight - lowTideHeight) / 2.0f;
  float halfRange120      = observedHalfRange * (120.0f / (float)coefficient);

  // 3. half range coef 120 = exactly 10 rungs
  float newStep = halfRange120 / (float)MEAN_LEVEL_RUNG_INDEX;
  if (newStep <= 0.0f) return false;

  meanWaterLevelHeight = newMean;
  stepHeightPerRung    = newStep;
  scaleValid           = true;

  // 4. high tide coef 120 = rung 20 by construction (no float ceil() rounding issue)
  maxTargetRungCoef120 = 2 * MEAN_LEVEL_RUNG_INDEX;

  Serial.printf("[SCALE] Half tide (rung %i) : %.2f m | height/rung : %.3f m | Low tide Coef 120 (Rung 0) : %.2f m\n",
                MEAN_LEVEL_RUNG_INDEX, meanWaterLevelHeight, stepHeightPerRung, meanWaterLevelHeight - halfRange120);
  return true;
}

float convertHeightToRungIndex(float height) {
  // Protection against division by zero if the scale is not known yet
  if (!scaleValid || stepHeightPerRung <= 0.0f) return (float)MEAN_LEVEL_RUNG_INDEX;

  float heightDifference = height - meanWaterLevelHeight;

  // linear projection around rung 10
  float fractionalRung = (float)MEAN_LEVEL_RUNG_INDEX + (heightDifference / stepHeightPerRung);

  if (isnan(fractionalRung) || fractionalRung < 0.0f) return 0.0f;
  if (fractionalRung > (float)TOTAL_RUNGS) return (float)TOTAL_RUNGS;

  return fractionalRung;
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
  if (lastApiAttempt == 0) lastApiAttempt = 1; // 0 is reserved for "never tried"

  struct tm today;
  if (!getLocalTime(&today, 0)) return false;

  // Old data belongs to another day: do not use it any more
  if (today.tm_mday != lastFetchedDay) hourlyLevelsValid = false;

  bool okScale = getTideExtremaAndComputeScale(today);
  delay(1000);
  bool okLevels = okScale && getWaterLevels(today);

  if (okScale && okLevels) {
    lastFetchedDay = today.tm_mday;
    Serial.println("[API] Tide data updated successfully.");
    return true;
  }

  Serial.printf("[API] Tide data update FAILED, retry in %lu min.\n", API_RETRY_INTERVAL_MS / 60000UL);
  return false;
}

bool httpGetJson(const String& url, JsonDocument& doc) {
  if (WiFi.status() != WL_CONNECTED) return false;

  for (int attempt = 1; attempt <= 2; attempt++) {
    HTTPClient http;
    http.setTimeout(15000);
    http.useHTTP10(true);  // avoids chunked encoding, required for stream parsing
    bool ok = false;

    if (http.begin(secureClient, url)) {
      http.setUserAgent("ESP32-TideClock");
      int httpCode = http.GET();

      if (httpCode == HTTP_CODE_OK) {
        DeserializationError error = deserializeJson(doc, http.getStream());
        if (!error) {
          ok = true;
        } else {
          Serial.printf("[API] JSON error : %s\n", error.c_str());
        }
      } else {
        Serial.printf("[API] HTTP error %d (attempt %d)\n", httpCode, attempt);
      }
      http.end();
    }
    secureClient.stop();

    if (ok) return true;
    delay(1000);
  }
  return false;
}

bool getTideExtremaAndComputeScale(const struct tm& day) {
  char dateStr[11];
  strftime(dateStr, sizeof(dateStr), "%Y-%m-%d", &day);

  String baseUrl = "https://api-maree.fr/tide-extrema?";
  baseUrl += "site=" + String(siteId);
  baseUrl += "&from=" + String(dateStr);
  baseUrl += "&to=" + String(dateStr);
  baseUrl += "&tz=Europe/Paris";
  Serial.println(baseUrl + "&key=***");

  JsonDocument doc;
  if (!httpGetJson(baseUrl + "&key=" + String(apiKey), doc)) return false;

  JsonArray dataArray = doc["data"].as<JsonArray>();
  if (dataArray.isNull() || dataArray.size() == 0) return false;

  JsonArray extremaArray = dataArray[0]["extrema"].as<JsonArray>();
  if (extremaArray.isNull() || extremaArray.size() == 0) return false;

  float lowestTideHeight = 99.0;
  float highestTideHeight = -99.0;
  int currentCoefficient = 0;

  for (JsonObject item : extremaArray) {
    if (!item["height"].is<float>()) continue;
    float h = item["height"].as<float>();
    if (h < lowestTideHeight) lowestTideHeight = h;
    if (h > highestTideHeight) highestTideHeight = h;

    JsonVariant c = item["coef"];
    if (!c.isNull()) {
      int v = c.as<int>();
      if (v > 0) currentCoefficient = v;
    }
  }

  return calculateScaleFromTides(highestTideHeight, lowestTideHeight, currentCoefficient);
}

bool getWaterLevels(const struct tm& day) {
  char todayStr[11];
  strftime(todayStr, sizeof(todayStr), "%Y-%m-%d", &day);

  char dateFrom[17];
  strftime(dateFrom, sizeof(dateFrom), "%Y-%m-%dT00:00", &day);

  struct tm tomorrowInfo = day;
  tomorrowInfo.tm_mday += 1;
  tomorrowInfo.tm_isdst = -1;
  mktime(&tomorrowInfo);

  char dateTo[17];
  strftime(dateTo, sizeof(dateTo), "%Y-%m-%dT00:00", &tomorrowInfo);

  String baseUrl = "https://api-maree.fr/water-levels?";
  baseUrl += "site=" + String(siteId);
  baseUrl += "&from=" + String(dateFrom);
  baseUrl += "&to=" + String(dateTo);
  baseUrl += "&step=60";
  baseUrl += "&tz=Europe/Paris";
  Serial.println(baseUrl + "&key=***");

  JsonDocument doc;
  if (!httpGetJson(baseUrl + "&key=" + String(apiKey), doc)) return false;

  JsonArray dataArray = doc["data"].as<JsonArray>();
  if (dataArray.isNull()) return false;

  float levels[LEVEL_SLOTS];
  bool filled[LEVEL_SLOTS];
  for (int i = 0; i < LEVEL_SLOTS; i++) { levels[i] = 0.0f; filled[i] = false; }

  for (JsonObject item : dataArray) {
    String dtStr = item["datetime"].is<const char*>() ? item["datetime"].as<String>()
                                                       : item["time"].as<String>();
    if (!item["height"].is<float>()) continue;

    int tIndex = dtStr.indexOf('T');
    if (tIndex < 10 || (int)dtStr.length() < tIndex + 3) continue;

    String datePart = dtStr.substring(0, tIndex);
    int hour = dtStr.substring(tIndex + 1, tIndex + 3).toInt();
    if (hour < 0 || hour > 23) continue;

    int idx;
    if (datePart == todayStr) idx = hour;          // today 00h..23h
    else if (hour == 0)       idx = 24;            // tomorrow 00h
    else continue;

    if (filled[idx]) continue;                     // DST day: duplicated hour, keep the first one

    levels[idx] = item["height"].as<float>();
    filled[idx] = true;
  }

  int count = 0;
  for (int i = 0; i < LEVEL_SLOTS; i++) if (filled[i]) count++;
  if (count < 20) {
    Serial.printf("[API] Not enough water levels received (%d/%d).\n", count, LEVEL_SLOTS);
    return false;
  }

  // Fill missing slots (DST day, missing values) by linear interpolation
  for (int i = 0; i < LEVEL_SLOTS; i++) {
    if (filled[i]) continue;
    int p = i - 1; while (p >= 0 && !filled[p]) p--;
    int n = i + 1; while (n < LEVEL_SLOTS && !filled[n]) n++;
    if (p >= 0 && n < LEVEL_SLOTS) levels[i] = levels[p] + (levels[n] - levels[p]) * (float)(i - p) / (float)(n - p);
    else if (p >= 0)               levels[i] = levels[p];
    else                           levels[i] = levels[n];
  }

  for (int i = 0; i < LEVEL_SLOTS; i++) {
    hourlyWaterLevels[i] = levels[i];
    Serial.printf("Slot %02d%s | Height : %.3f m --> Rung Index: %.2f\n",
                  i % 24, (i == 24) ? " (J+1)" : "", levels[i], convertHeightToRungIndex(levels[i]));
  }

  hourlyLevelsValid = true;
  Serial.println("[API] Today's tide time table recorded successfully");
  return true;
}

void printLocalTime() {
  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 0)) {
    Serial.println("Error Sync NTP");
    return;
  }
  Serial.println(&timeInfo, "%A %d %B %Y %H:%M:%S");
}

int getCurrentRungFromPosition() {
  // if in calibration
  if (currentState == STATE_CALIBRATING) {
    return currentCalibrationRung;
  }

  long currentPos = stepper1->getCurrentPosition();
  if (currentPos <= 0) return 0;

  // read cumulated steps to determine current rung
  long accumulatedSteps = 0;
  for (int i = 0; i < TOTAL_RUNGS; i++) {
    accumulatedSteps += rungRelativeSteps[i];
    if (currentPos < accumulatedSteps) {
      return i; // will reach this rung
    }
  }

  return TOTAL_RUNGS;
}
float getFractionalRungFromPosition() {
  if (currentState == STATE_CALIBRATING) {
    return static_cast<float>(currentCalibrationRung);
  }

  long currentPos = stepper1->getCurrentPosition();
  if (currentPos <= 0) {
    return 0.0f;
  }

  long previousSteps = 0;
  long accumulatedSteps = 0;

  for (int i = 0; i < TOTAL_RUNGS; i++) {
    long stepSpan = rungRelativeSteps[i];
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
void setRungPosition(int targetRung) {
  if (targetRung < 0) targetRung = 0;
  if (targetRung > TOTAL_RUNGS) targetRung = TOTAL_RUNGS;

  long targetSteps = convertRungToAbsoluteSteps(targetRung);

  // Mettre à jour la position courante des moteurs
  stepper1->setCurrentPosition(targetSteps);
  stepper2->setCurrentPosition(targetSteps);
  
  isHomed = true;

  // Si le système est en cours de vidage (HOMING), on stoppe le vidage
  if (currentState == STATE_DRAINING_ZERO) {
    stopDualPumps();
    digitalWrite(LED_PIN, LOW);
    currentState = STATE_NORMAL;
    Serial.println("[SYSTEM] Homing interrupted by manual rung selection -> Switch to NORMAL MODE.");
  }

  // Sauvegarder les nouvelles positions dans la RAM RTC
  savePositionsToRTC();

  Serial.println("==========================================");
  Serial.printf("[SYSTEM] Position manually set to rung %d -> Target steps : %ld\n", targetRung, targetSteps);
  Serial.println("[LOG] Values for each rung :");
  for (int i = 1; i <= TOTAL_RUNGS; i++) {
    long absSteps = convertRungToAbsoluteSteps(i);
    Serial.printf("  - Rung %2d : relatif = %5ld steps | absolute = %6ld steps\n", 
                  i, rungRelativeSteps[i - 1], absSteps);
  }
  Serial.println("==========================================");

  // Si l'horloge est en mode normal, recalculer et relancer immédiatement le ciblage
  if (currentState == STATE_NORMAL) {
    lastUpdateMinutesKey = 0xFFFFFFFFUL; 
    updateCurrentTideLevel();
  }
}
