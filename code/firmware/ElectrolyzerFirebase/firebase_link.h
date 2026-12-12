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

constexpr uint32_t CLOUD_INTERVAL_MS = 250;
constexpr int64_t CLOUD_COMMAND_LIFETIME_MS = 15000;

enum class CloudOp {
  Invalid, Start, Stop, Refill, AutoRefill, Calibrate, Reset,
  P1Auto, P1Manual, P1Start, P1Stop,
  P2Auto, P2Manual, P2Start, P2Stop,
  ValveAuto, ValveManual, ValveOpen, ValveClose
};

struct CloudSnapshot { char json[768]; };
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

static int cloudDbHttp(WiFiClientSecure &transport, HTTPClient &http,
                       const String &url, const char *verb,
                       const String &payload, String &response) {
  http.setReuse(true);
  http.setConnectTimeout(3000);
  http.setTimeout(3000);
  String fullUrl = (strcmp(verb, "PUT") == 0) ? (url + "&print=silent") : url;
  if (!http.begin(transport, fullUrl)) {
    transport.stop();
    return -1;
  }
  int status;
  if (strcmp(verb, "GET") == 0) {
    status = http.GET();
  } else {
    http.addHeader("Content-Type", "application/json");
    status = http.sendRequest(verb, payload);
  }
  if (status > 0) {
    // Always drain response body so Keep-Alive TLS stream stays clean!
    if (strcmp(verb, "GET") == 0 && status == 200) {
      response = http.getString();
    } else if (status != 204) {
      http.getString();
    }
  } else {
    http.end();
    transport.stop();
    return status;
  }
  http.end();
  return status;
}

static void cloudWorker(void *) {
  String token;
  uint32_t signedInAt = 0;
  uint32_t lastPublished = millis() - 1500;
  char lastQueued[37] = {};
  CloudAck pendingAck{};
  CloudSnapshot snapshot;

  WiFiClientSecure dbTransport;
  dbTransport.setCACert(GOOGLE_ROOTS);
  dbTransport.setHandshakeTimeout(4);
  HTTPClient dbHttp;
  dbHttp.setReuse(true);

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(CLOUD_INTERVAL_MS));
    if (WiFi.status() != WL_CONNECTED || time(nullptr) < 1700000000) continue;

    if (!token.length() || millis() - signedInAt >= 3000000) {
      token = cloudSignIn();
      if (!token.length()) {
        vTaskDelay(pdMS_TO_TICKS(5000));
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
      const int result = cloudDbHttp(dbTransport, dbHttp, databaseUrl("ack", token), "PUT", body, unused);
      if (result == 200 || result == 204) {
        pendingAck.id[0] = 0;
        lastPublished = millis() - 1500;
      }
      if (result == 401 || result == 403) { token = ""; continue; }
    }

    String response;
    int status = cloudDbHttp(dbTransport, dbHttp, databaseUrl("request", token), "GET", "", response);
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
            // Wait briefly for loop() to process & queue the ack so it ships immediately
            vTaskDelay(pdMS_TO_TICKS(50));
            if (xQueueReceive(cloudAcks, &newAck, 0) == pdTRUE) {
              pendingAck = newAck;
              JsonDocument ackDoc;
              ackDoc["id"] = pendingAck.id;
              ackDoc["session"] = cloudSession;
              ackDoc["accepted"] = pendingAck.accepted;
              String ackBody, ackUnused;
              serializeJson(ackDoc, ackBody);
              const int ackRes = cloudDbHttp(dbTransport, dbHttp, databaseUrl("ack", token), "PUT", ackBody, ackUnused);
              if (ackRes == 200 || ackRes == 204) {
                pendingAck.id[0] = 0;
                lastPublished = millis() - 1500;
              }
            }
          }
        }
      }
    }

    if (millis() - lastPublished >= 1000 && xQueuePeek(cloudSnapshots, &snapshot, 0) == pdTRUE) {
      JsonDocument doc;
      if (!deserializeJson(doc, snapshot.json)) {
        doc["session"] = cloudSession;
        doc["updatedAt"][".sv"] = "timestamp";
        String body, unused;
        serializeJson(doc, body);
        status = cloudDbHttp(dbTransport, dbHttp, databaseUrl("status", token), "PUT", body, unused);
        if (status == 200 || status == 204) lastPublished = millis();
        if (status == 401 || status == 403) token = "";
      }
    }
  }
}

static void startCloudLink() {
  if (strcmp(WIFI_SSID, "YOUR_INTERNET_WIFI") == 0) return;
  cloudSnapshots = xQueueCreate(1, sizeof(CloudSnapshot));
  cloudCommands = xQueueCreate(1, sizeof(CloudCommand));
  cloudAcks = xQueueCreate(1, sizeof(CloudAck));
  if (!cloudSnapshots || !cloudCommands || !cloudAcks) return;

  uint32_t randomWords[4];
  esp_fill_random(randomWords, sizeof(randomWords));
  snprintf(cloudSession, sizeof cloudSession, "%08lx%08lx%08lx%08lx",
           (unsigned long)randomWords[0], (unsigned long)randomWords[1],
           (unsigned long)randomWords[2], (unsigned long)randomWords[3]);

  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  configTime(0, 0, "time.google.com", "pool.ntp.org");

  if (xTaskCreate(cloudWorker, "firebase", 12288, nullptr, 1, nullptr) != pdPASS) {
    Serial.println("Firebase task could not start");
  }
}
