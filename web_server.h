#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <WiFi.h>
#include <WebServer.h>

extern WebServer tideServer;

void setupWebServer();
void handleWebServer();
void setRungPosition(int targetRung);

#endif // WEB_SERVER_H