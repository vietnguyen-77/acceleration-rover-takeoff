// TUNING_MODE 1: the rover makes its own Wi-Fi network (WEB_AP_SSID) and answers:
// GET http://192.168.4.1/status  -> one status line (same as the "status" command)
// GET http://192.168.4.1/cmd?c=<text>  -> runs <text> like a typed command, returns the reply lines
// The laptop's ROS 2 bridge node polls /status and forwards commands to /cmd.
// It runs in its own task on core 0, so the rover drives the same with no laptop.
// TUNING_MODE 0: no Wi-Fi at all (competition runs). USB serial tuning still works.
#include "config.h"
#include "tuning.h"

#if TUNING_MODE == 1

#include <WiFi.h>
#include <WebServer.h>
#include "params.h"
#include "telemetry.h"

static WebServer server(80);       // web server on the normal HTTP port
static volatile bool running = false;   // set once Wi-Fi is up (read from the other core)

// Reply callback for handleCommand: add each reply line to a String
static void collect(const char* line, void* ctx) {
  String* out = (String*)ctx;   // ctx is the String we passed in
  *out += line;
  *out += '\n';
}

// GET /cmd?c=...
static void handleCmd() {
  String out;
  handleCommand(server.arg("c").c_str(), collect, &out);
  server.send(200, "text/plain", out);
}

// GET /status
static void handleStatus() {
  char buf[240];
  formatStatus(buf, sizeof buf);
  server.send(200, "text/plain", buf);
}

// Runs forever on core 0
static void webTask(void* arg) {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WEB_AP_SSID, WEB_AP_PASS);
  server.on("/cmd", handleCmd);
  server.on("/status", handleStatus);
  server.begin();
  running = true;
  while (true) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));   // sleep 2 ms so other tasks get time
  }
}

void startTuning() {
  // function, name, stack bytes, argument, priority, handle, core
  xTaskCreatePinnedToCore(webTask, "webtune", 8192, nullptr, 1, nullptr, 0);
}

const char* tuningState() {
  if (running) {
    return "wifi:192.168.4.1";
  }
  return "wifi:starting";
}

#else   // TUNING_MODE 0

void startTuning() {
  // no Wi-Fi in this mode
}

const char* tuningState() {
  return "serial";
}

#endif