#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

struct TideExtremum {
  bool valid;
  bool isHigh;
  int dayOffset; // 0 = today, 1 = tomorrow
  int hour;
  int minute;
  float height;
};

const int MAX_DAILY_EXTREMA = 12;

extern WebServer tideServer;
extern bool isSynced;
extern const unsigned long TIDE_UPDATE_MINUTES;
extern TideExtremum dailyExtrema[MAX_DAILY_EXTREMA];
extern int dailyExtremaCount;
extern bool dailyExtremaValid;

void setupWebServer();
void handleWebServer();
void setFractionalRungPosition(float targetRung);

#endif // WEB_SERVER_H
