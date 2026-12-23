#pragma once

#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <time.h>
#include <sys/time.h>
#include "cloud_config.h"
#include "cloud_ca.h"

constexpr uint32_t CLOUD_INTERVAL_MS = 1000;
constexpr uint32_t HISTORY_INTERVAL_MS = 10000;
constexpr int64_t CLOUD_COMMAND_LIFETIME_MS = 15000;

enum class CloudOp {
  Invalid, Start, Stop, Refill, AutoRefill, Calibrate, Reset,
  P1Auto, P1Manual, P1Start, P1Stop,
  P2Auto, P2Manual, P2Start, P2Stop,
  ValveAuto, ValveManual, ValveOpen, ValveClose
};

struct CloudSnapshot { char json[1024]; };
struct CloudCommand {
  char id[37];
  CloudOp operation;
  int64_t issuedAt;
};
struct CloudAck {
  char id[37];
  bool accepted;
};

static QueueHandle_t cloudSnapshots = nullptr;
static QueueHandle_t cloudCommands = nullptr;
static QueueHandle_t cloudAcks = nullptr;
static char cloudSession[33];

static int64_t cloudClockMs() {
  struct timeval clock;
  gettimeofday(&clock, nullptr);
  return int64_t(clock.tv_sec) * 1000 + clock.tv_usec / 1000;
}

static bool cloudCommandFresh(int64_t issuedAt) {
  const int64_t now = cloudClockMs();
  return issuedAt > 0 && issuedAt <= now + 2000 &&
         now - issuedAt < CLOUD_COMMAND_LIFETIME_MS;
}

static CloudOp parseCloudOp(const String &op) {
  if (op == "start") return CloudOp::Start;
  if (op == "stop") return CloudOp::Stop;
  if (op == "refill") return CloudOp::Refill;
  if (op == "autoRefill") return CloudOp::AutoRefill;
  if (op == "calibrate") return CloudOp::Calibrate;
  if (op == "reset") return CloudOp::Reset;
  if (op == "p1Auto") return CloudOp::P1Auto;
  if (op == "p1Manual") return CloudOp::P1Manual;
  if (op == "p1Start") return CloudOp::P1Start;
  if (op == "p1Stop") return CloudOp::P1Stop;
  if (op == "p2Auto") return CloudOp::P2Auto;
  if (op == "p2Manual") return CloudOp::P2Manual;
  if (op == "p2Start") return CloudOp::P2Start;
  if (op == "p2Stop") return CloudOp::P2Stop;
  if (op == "valveAuto") return CloudOp::ValveAuto;
  if (op == "valveManual") return CloudOp::ValveManual;
  if (op == "valveOpen") return CloudOp::ValveOpen;
  if (op == "valveClose") return CloudOp::ValveClose;
  return CloudOp::Invalid;
}

static int cloudHttp(const String &url, const char *verb, const String &payload, String &response) {
  WiFiClientSecure transport;
  transport.setCACert(GOOGLE_ROOTS);
  transport.setHandshakeTimeout(4);
  HTTPClient http;
  http.setConnectTimeout(2500);
  http.setTimeout(2500);
  if (!http.begin(transport, url)) return -1;
  int status;
  if (strcmp(verb, "GET") == 0) {
    status = http.GET();
  } else {
    http.addHeader("Content-Type", "application/json");
    status = http.sendRequest(verb, payload);
  }
  if (status == 200 && strcmp(verb, "PUT") != 0) {
    response = http.getString();
  }
  http.end();
  return status;
}

static String cloudSignIn() {
  JsonDocument doc;
  doc["email"] = DEVICE_EMAIL;
  doc["password"] = DEVICE_PASSWORD;
  doc["returnSecureToken"] = true;
  String body;
  serializeJson(doc, body);
  String response;
  const String endpoint = String("https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=")
                          + FIREBASE_API_KEY;
  if (cloudHttp(endpoint, "POST", body, response) != 200) return "";
  if (deserializeJson(doc, response)) return "";
  return doc["idToken"].as<String>();
}

static String databaseUrl(const char *path, const String &token) {
  return String(FIREBASE_DATABASE) + "/electrolyzer/" + path + ".json?auth=" + token;
}

static void cloudWorker(void *) {
  String token;
  uint32_t signedInAt = 0;
  uint32_t lastPublished = millis() - 2000;
  uint32_t lastHistoryLogged = 0;
  bool wasCellActive = false;
  uint32_t runCounter = 0;
  char runSession[44] = {};
  char lastQueued[37] = {};
  CloudAck pendingAck{};
  CloudSnapshot snapshot;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(CLOUD_INTERVAL_MS));
    if (WiFi.status() != WL_CONNECTED || time(nullptr) < 1700000000) continue;

    if (!token.length() || millis() - signedInAt >= 3000000) {
      token = cloudSignIn();
      if (!token.length()) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        continue;
      }
      signedInAt = millis();
    }

    CloudAck newAck;
    if (xQueueReceive(cloudAcks, &newAck, 0) == pdTRUE) pendingAck = newAck;
    if (pendingAck.id[0]) {
      JsonDocument doc;
      doc["id"] = pendingAck.id;
      doc["session"] = cloudSession;
      doc["accepted"] = pendingAck.accepted;
      String body, unused;
      serializeJson(doc, body);
      const int result = cloudHttp(databaseUrl("ack", token), "PUT", body, unused);
      if (result == 200) {
        pendingAck.id[0] = 0;
        lastPublished = millis() - 2000;
      }
      if (result == 401 || result == 403) { token = ""; continue; }
    }

    String response;
    int status = cloudHttp(databaseUrl("request", token), "GET", "", response);
    if (status == 401 || status == 403) { token = ""; continue; }
    if (status == 200 && response != "null") {
      JsonDocument doc;
      if (!deserializeJson(doc, response)) {
        const char *id = doc["id"] | "";
        const char *session = doc["session"] | "";
        const int64_t issuedAt = doc["issuedAt"].as<int64_t>();
        const CloudOp operation = parseCloudOp(doc["op"].as<String>());
        if (strlen(id) == 36 && strcmp(session, cloudSession) == 0 &&
            strcmp(id, lastQueued) != 0 && cloudCommandFresh(issuedAt) &&
            operation != CloudOp::Invalid) {
          CloudCommand command{};
          memcpy(command.id, id, sizeof command.id);
          command.issuedAt = issuedAt;
          command.operation = operation;
          if (xQueueSend(cloudCommands, &command, 0) == pdTRUE) {
            memcpy(lastQueued, id, sizeof lastQueued);
          }
        }
      }
    }

    if (millis() - lastPublished >= 2000 && xQueuePeek(cloudSnapshots, &snapshot, 0) == pdTRUE) {
      JsonDocument doc;
      if (!deserializeJson(doc, snapshot.json)) {
        doc["session"] = cloudSession;
        doc["updatedAt"][".sv"] = "timestamp";
        String body, unused;
        serializeJson(doc, body);
        status = cloudHttp(databaseUrl("status", token), "PUT", body, unused);
        if (status == 200) lastPublished = millis();
        if (status == 401 || status == 403) token = "";

        const bool cellActive = doc["rCell"] | false;
        bool shouldLogNow = false;
        if (cellActive) {
          if (!wasCellActive) {
            // Cell just started -> begin a fresh session and log immediately
            runCounter++;
            snprintf(runSession, sizeof runSession, "%s_r%lu", cloudSession, (unsigned long)runCounter);
            shouldLogNow = true;
          } else if (millis() - lastHistoryLogged >= HISTORY_INTERVAL_MS) {
            shouldLogNow = true;
          }
        }
        wasCellActive = cellActive;

        if (token.length() && shouldLogNow && runSession[0]) {
          JsonDocument hdoc;
          hdoc["ts"][".sv"] = "timestamp";
          hdoc["session"] = runSession;
          hdoc["temp"] = doc["temp"];
          hdoc["h2"] = doc["h2"];
          hdoc["v"] = doc["volt"];
          hdoc["i"] = doc["curr"];
          hdoc["p"] = doc["power"];
          hdoc["waterOK"] = doc["waterOK"];
          hdoc["tankAdc"] = doc["tankAdc"];
          hdoc["cell"] = doc["rCell"];
          hdoc["p1"] = doc["rP1"];
          hdoc["p2"] = doc["rP2"];
          hdoc["valve"] = doc["tankValveOpen"];
          hdoc["fault"] = doc["fault"];
          String hbody, hresp;
          serializeJson(hdoc, hbody);
          int hstatus = cloudHttp(databaseUrl("history", token), "POST", hbody, hresp);
          if (hstatus == 200) lastHistoryLogged = millis();
          if (hstatus == 401 || hstatus == 403) token = "";
        }
      }
    }
  }
}

static void reconnectCloudWifi(const char *ssid, const char *password) {
  WiFi.disconnect(false, false); // Keep local AP (192.168.4.1) running!
  WiFi.setAutoReconnect(true);
  if (ssid && ssid[0] && strcmp(ssid, "YOUR_INTERNET_WIFI") != 0) {
    WiFi.begin(ssid, password ? password : "");
    configTime(0, 0, "time.google.com", "pool.ntp.org");
  }
}

static void startCloudLink(const char *ssid, const char *password) {
  cloudSnapshots = xQueueCreate(1, sizeof(CloudSnapshot));
  cloudCommands = xQueueCreate(1, sizeof(CloudCommand));
  cloudAcks = xQueueCreate(1, sizeof(CloudAck));
  if (!cloudSnapshots || !cloudCommands || !cloudAcks) return;

  uint32_t randomWords[4];
  esp_fill_random(randomWords, sizeof(randomWords));
  snprintf(cloudSession, sizeof cloudSession, "%08lx%08lx%08lx%08lx",
           (unsigned long)randomWords[0], (unsigned long)randomWords[1],
           (unsigned long)randomWords[2], (unsigned long)randomWords[3]);

  reconnectCloudWifi(ssid, password);

  if (xTaskCreate(cloudWorker, "firebase", 12288, nullptr, 1, nullptr) != pdPASS) {
    Serial.println("Firebase task could not start");
  }
}
