#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

extern WebServer tideServer;
extern bool isSynced;
extern const unsigned long TIDE_UPDATE_MINUTES;

void setupWebServer();
void handleWebServer();
void setRungPosition(int targetRung);
void setFractionalRungPosition(float targetRung);

#endif // WEB_SERVER_H
