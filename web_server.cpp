#include "web_server.h"
#include <WiFi.h>
#include <time.h>

WebServer tideServer(80);

// Déclaration de l'énumération conforme
enum SystemState {
  STATE_IDLE,           // Attente
  STATE_NORMAL,         // Mode régulation horaire normale
  STATE_DRAINING_ZERO,  // En cours de vidage (recherche du zéro physique)
  STATE_CALIBRATING     // En cours de calibration étape par étape
};

struct TideExtremum {
  bool valid;
  bool isHigh;
  int hour;
  int minute;
  float height;
};

const int MAX_DAILY_EXTREMA = 6;

// Références aux variables et fonctions globales du .ino
extern SystemState currentState;
extern int currentCalibrationRung;
extern bool hourlyLevelsValid;
extern bool isSynced;
extern int maxTargetRungCoef120;
extern TideExtremum dailyExtrema[MAX_DAILY_EXTREMA];
extern int dailyExtremaCount;
extern bool dailyExtremaValid;
extern float getCurrentTideTargetRung();
extern float getInterpolatedWaterLevelAtMinutes(float minutes);
extern void processCalibrationCommand(String command);
extern void logCurrentSteppersStatus(const char* actionLabel);
extern void setRungPosition(int rung);
extern void setFractionalRungPosition(float rung);
extern float getFractionalRungFromPosition(bool forEmptying);

// Interface Web HTML
const char HTML_INTERFACE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="fr">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>tide clock control</title>
  <style>
    body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; background: #0f172a; color: #f8fafc; margin: 0; padding: 20px; text-align: center; }
    .card { background: #1e293b; max-width: 500px; margin: 0 auto 20px; padding: 20px; border-radius: 12px; box-shadow: 0 4px 6px -1px rgba(0,0,0,0.3); }
    h1 { font-size: 1.4rem; color: #38bdf8; margin-top: 0; }
    h2 { font-size: 1.1rem; color: #94a3b8; border-bottom: 1px solid #334155; padding-bottom: 8px; }
    .btn { background: #0284c7; color: white; border: none; padding: 12px 20px; margin: 6px; border-radius: 8px; font-size: 1rem; font-weight: bold; cursor: pointer; transition: background 0.2s; min-width: 130px; }
    .btn:hover { background: #0369a1; }
    .btn-danger { background: #dc2626; } .btn-danger:hover { background: #b91c1c; }
    .btn-success { background: #16a34a; } .btn-success:hover { background: #15803d; }
    .btn-warning { background: #d97706; } .btn-warning:hover { background: #b45309; }
    .status { font-weight: bold; padding: 6px 12px; border-radius: 6px; display: inline-block; background: #334155; color: #38bdf8; }
    .status-unsynced { background: #7f1d1d; color: #fca5a5; border: 1px solid #ef4444; }
    .trend-badge { font-weight: bold; padding: 6px 10px; border-radius: 6px; display: inline-block; margin-left: 6px; background: #334155; color: #cbd5e1; }
    .trend-up { background: #14532d; color: #86efac; }
    .trend-down { background: #1e3a8a; color: #93c5fd; }
    .input-rung { padding: 10px; width: 90px; border-radius: 8px; border: 1px solid #334155; background: #0f172a; color: white; text-align: center; font-size: 1rem; font-weight: bold; margin-right: 8px; }
  </style>
</head>
<body>
  <div class="card">
    <h1>tide clock</h1>
    <p>IP : <span id="ip-info" class="status">loading...</span></p>
    <p>status : <span id="sys-state" class="status">loading...</span></p>
    <p>current ladder rung : <span id="rung-info" class="status">-</span></p>
    <p>rung target : <span id="rung-target-info" class="status">-</span></p>
    <p>tide level : <span id="tide-level-info" class="status">-</span><span id="tide-trend-info" class="trend-badge" title="Tendance marée">-</span></p>
    <p><span id="nearest-tide-1" class="status">-</span></p>
    <p><span id="nearest-tide-2" class="status">-</span></p>
  </div>

  <div class="card">
    <h2>Set current rung</h2>
    <input type="number" id="rung-input" min="0" max="24" step="0.1" value="0.0" class="input-rung">
    <button class="btn btn-success" onclick="setRung()">Set Position</button>
  </div>

  <div class="card">
    <h2>Select Mode</h2>
    <button class="btn btn-success" onclick="sendCmd('SYS:START_NORMAL')">Start Normal Mode</button>
    <button class="btn btn-warning" onclick="sendCmd('CALIB:BEGIN_STEPS')">Start Calibration</button>
  </div>

  <div class="card">
    <h2>Calibration (fill/stop/empty checking ladder rungs)</h2>
    <button class="btn" onclick="sendCmd('PUMP:UP')">Fill ▲</button>
    <button class="btn btn-danger" onclick="sendCmd('PUMP:STOP')">STOP █</button>
    <button class="btn btn-warning" onclick="sendCmd('PUMP:DOWN')">Empty ▼</button>
    <br><br>
    <button class="btn btn-success" onclick="sendCmd('CALIB:NEXT')">Valid & next rung</button>
    <button class="btn btn-danger" onclick="sendCmd('CALIB:END')">End Calibration</button>
  </div>

  <script>
    function sendCmd(cmd) {
      console.log('[CMD]', cmd);
      fetch('/api/command?cmd=' + encodeURIComponent(cmd))
        .then(res => res.text())
        .catch(err => console.error('Erreur :', err));
    }

    function setRung() {
      const rawValue = document.getElementById('rung-input').value;
      const parsedValue = parseFloat(rawValue);
      if (!Number.isNaN(parsedValue)) {
        const roundedStep = (Math.round(parsedValue / 0.1) * 0.1).toFixed(1);
        sendCmd('SET_RUNG:' + roundedStep);
      }
    }

    function formatSingleExtremum(item) {
      if (!item) {
        return '-';
      }
      let label = 'low tide at ';
      if (item.isHigh) {
        label = 'high tide at ';
      }
      const hStr = String(item.hour).padStart(2, '0');
      const mStr = String(item.minute).padStart(2, '0');
      const valStr = Number(item.height).toFixed(2) + ' m';
      if (item.hour >= 0 && item.minute >= 0) {
        return label + ' ' + hStr + ':' + mStr + ' | height: ' + valStr;
      }
      return label + ' | height: ' + valStr;
    }

    function updateStatus() {
      fetch('/api/status')
        .then(res => res.json())
        .then(data => {
          document.getElementById('ip-info').innerText = data.ip;

          const stateEl = document.getElementById('sys-state');
          stateEl.innerText = data.state;
          if (data.state === 'RUNNING' && !data.isSynced) {
            stateEl.className = 'status status-unsynced';
          } else {
            stateEl.className = 'status';
          }

          document.getElementById('rung-info').innerText = Number(data.rung).toFixed(2) + ' / ' + Number(data.maxRung);
          document.getElementById('rung-input').max = Number(data.maxRung);

          if (data.targetRungValid) {
            document.getElementById('rung-target-info').innerText = Number(data.targetRung).toFixed(2) + ' / ' + Number(data.maxRung);
          } else {
            document.getElementById('rung-target-info').innerText = 'N/A';
          }

          const trendEl = document.getElementById('tide-trend-info');
          if (data.tideValid) {
            document.getElementById('tide-level-info').innerText = Number(data.tideLevel).toFixed(2) + ' m';
            if (data.tideTrend === 'UP') {
              trendEl.innerText = '▲';
              trendEl.className = 'trend-badge trend-up';
              trendEl.title = 'Marée montante';
            } else if (data.tideTrend === 'DOWN') {
              trendEl.innerText = '▼';
              trendEl.className = 'trend-badge trend-down';
              trendEl.title = 'Marée descendante';
            } else {
              trendEl.innerText = '=';
              trendEl.className = 'trend-badge';
              trendEl.title = 'Étale';
            }
          } else {
            document.getElementById('tide-level-info').innerText = 'N/A';
            trendEl.innerText = '-';
            trendEl.className = 'trend-badge';
            trendEl.title = 'Tendance marée';
          }

          const nearestList = data.nearestTides;
          if (Array.isArray(nearestList) && nearestList.length > 0) {
            document.getElementById('nearest-tide-1').innerText = formatSingleExtremum(nearestList[0]);
            if (nearestList.length > 1) {
              document.getElementById('nearest-tide-2').innerText = formatSingleExtremum(nearestList[1]);
            } else {
              document.getElementById('nearest-tide-2').innerText = '-';
            }
          } else {
            document.getElementById('nearest-tide-1').innerText = '-';
            document.getElementById('nearest-tide-2').innerText = '-';
          }
        })
        .catch(err => console.error('Erreur status :', err));
    }

    setInterval(updateStatus, 1000);
    updateStatus();
  </script>
</body>
</html>
)rawliteral";

void handleRoot() {
  tideServer.send_P(200, "text/html", HTML_INTERFACE);
}

void handleCommand() {
  if (tideServer.hasArg("cmd")) {
    String command = tideServer.arg("cmd");
    Serial.print("[WEB RX] Commande reçue : ");
    Serial.println(command);

    if (command.startsWith("SET_RUNG:")) {
      float targetRung = command.substring(9).toFloat();
      setFractionalRungPosition(targetRung);
    } else {
      processCalibrationCommand(command);
    }

    tideServer.send(200, "text/plain", "OK");
  } else {
    tideServer.send(400, "text/plain", "Missing cmd parameter");
  }
}

void handleStatus() {
  String stateStr = "INCONNU";
  switch (currentState) {
    case STATE_IDLE:          stateStr = "IDLE"; break;
    case STATE_NORMAL:        stateStr = "RUNNING"; break;
    case STATE_DRAINING_ZERO: stateStr = "HOMING"; break;
    case STATE_CALIBRATING:   stateStr = "CALIBRATION ON"; break;
  }

  float activeRung = getFractionalRungFromPosition(false);
  float scheduleTargetRung = getCurrentTideTargetRung();
  bool targetRungValid = false;
  if (scheduleTargetRung >= 0.0f) {
    targetRungValid = true;
  }

  bool tideValid = false;
  float tideLevelMeters = 0.0f;
  String tideTrendStr = "NONE";
  int nowMinutesInt = -1;
  struct tm timeInfo;
  if (getLocalTime(&timeInfo, 0)) {
    nowMinutesInt = timeInfo.tm_hour * 60 + timeInfo.tm_min;
    if (hourlyLevelsValid) {
      float nowMinutesFloat = static_cast<float>(nowMinutesInt) + (static_cast<float>(timeInfo.tm_sec) / 60.0f);
      tideLevelMeters = getInterpolatedWaterLevelAtMinutes(nowMinutesFloat);
      tideValid = true;
    }
  }

  String syncedJson = "false";
  if (isSynced) {
    syncedJson = "true";
  }

  String targetRungValidJson = "false";
  if (targetRungValid) {
    targetRungValidJson = "true";
  }

  String tideValidJson = "false";
  if (tideValid) {
    tideValidJson = "true";
  }

  int prevIdx = -1;
  int prevMinutes = -1;
  int nextIdx = -1;
  int nextMinutes = 1000000;

  if (dailyExtremaValid && nowMinutesInt >= 0) {
    for (int i = 0; i < dailyExtremaCount; i = i + 1) {
      if (!dailyExtrema[i].valid) continue;
      if (dailyExtrema[i].hour < 0 || dailyExtrema[i].minute < 0) continue;

      int extremumMinutes = dailyExtrema[i].hour * 60 + dailyExtrema[i].minute;

      if (extremumMinutes <= nowMinutesInt) {
        if (extremumMinutes > prevMinutes) {
          prevMinutes = extremumMinutes;
          prevIdx = i;
        }
      } else {
        if (extremumMinutes < nextMinutes) {
          nextMinutes = extremumMinutes;
          nextIdx = i;
        }
      }
    }
  }

  if (nextIdx >= 0 && nextIdx < dailyExtremaCount) {
    if (dailyExtrema[nextIdx].isHigh) {
      tideTrendStr = "UP";
    } else {
      tideTrendStr = "DOWN";
    }
  } else if (tideValid) {
    float nowMinutesFloat = static_cast<float>(nowMinutesInt) + (static_cast<float>(timeInfo.tm_sec) / 60.0f);
    float futureHeight = getInterpolatedWaterLevelAtMinutes(nowMinutesFloat + static_cast<float>(TIDE_UPDATE_MINUTES));
    if (futureHeight > tideLevelMeters + 0.001f) {
      tideTrendStr = "UP";
    } else if (futureHeight < tideLevelMeters - 0.001f) {
      tideTrendStr = "DOWN";
    } else {
      tideTrendStr = "FLAT";
    }
  }

  String nearestJson = "[";
  int addedCount = 0;
  int selectedIndices[2];
  selectedIndices[0] = prevIdx;
  selectedIndices[1] = nextIdx;

  for (int k = 0; k < 2; k = k + 1) {
    int idx = selectedIndices[k];
    if (idx >= 0 && idx < dailyExtremaCount) {
      if (addedCount > 0) {
        nearestJson += ",";
      }
      String isHighStr = "false";
      if (dailyExtrema[idx].isHigh) {
        isHighStr = "true";
      }
      nearestJson += "{\"isHigh\":" + isHighStr +
                     ",\"hour\":" + String(dailyExtrema[idx].hour) +
                     ",\"minute\":" + String(dailyExtrema[idx].minute) +
                     ",\"height\":" + String(dailyExtrema[idx].height, 2) + "}";
      addedCount = addedCount + 1;
    }
  }
  nearestJson += "]";

  String json = "{";
  json += "\"ip\":\"" + WiFi.localIP().toString() + "\",";
  json += "\"state\":\"" + stateStr + "\",";
  json += "\"isSynced\":" + syncedJson + ",";
  json += "\"rung\":" + String(activeRung, 2) + ",";
  json += "\"targetRung\":" + String(scheduleTargetRung, 2) + ",";
  json += "\"targetRungValid\":" + targetRungValidJson + ",";
  json += "\"maxRung\":" + String(maxTargetRungCoef120) + ",";
  json += "\"tideLevel\":" + String(tideLevelMeters, 2) + ",";
  json += "\"tideTrend\":\"" + tideTrendStr + "\",";
  json += "\"tideValid\":" + tideValidJson + ",";
  json += "\"nearestTides\":" + nearestJson;
  json += "}";

  tideServer.send(200, "application/json", json);
}

void setupWebServer() {
  tideServer.on("/", handleRoot);
  tideServer.on("/api/command", handleCommand);
  tideServer.on("/api/status", handleStatus);
  tideServer.begin();
  Serial.println("Http Web server started.");
}

void handleWebServer() {
  tideServer.handleClient();
}
