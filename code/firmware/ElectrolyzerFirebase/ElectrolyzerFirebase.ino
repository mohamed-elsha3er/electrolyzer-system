/*
 * ============================================================================
 *  Electrolyzer Smart Controller & Safety Firmware (ESP32 38-Pin)
 * ============================================================================
 *  Hardware:
 *    - ESP32S ESP-WROOM-32 (38-Pin)
 *    - MAX6675 + K-Type Thermocouple (Library: "MAX6675" by Rob Tillaart)
 *    - MQ-8 Hydrogen Sensor (via 10k/10k Voltage Divider -> GPIO 34)
 *    - LJC18A3-B-Z/BX Capacitive Level Sensor (via PC817 / 1N4007 -> GPIO 27)
 *    - 3x Used Relay Channels (Active-LOW):
 *        Relay 1 (GPIO 25): Electrolyzer Cell (24V -> SW2 -> XL4016E1)
 *        Relay 3 (GPIO 32): Peristaltic Pump 1 (24V - Auto Water Refill)
 *        Relay 4 (GPIO 33): Peristaltic Pump 2 (24V - Timed Cycle)
 *
 *  Wi-Fi Web Dashboard (No internet needed):
 *    SSID: Electrolyzer-Control
 *    PASS: LOCAL_AP_PASSWORD in cloud_config.h
 *    URL:  http://192.168.4.1
 * ============================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include "MAX6675.h"
#include "firebase_link.h"
#include "tank_refill.h"

// ======================= 1. PIN DEFINITIONS =======================
const int PIN_MAX_CS      = 5;
const int PIN_MAX_SO      = 19;
const int PIN_MAX_SCK     = 18;

const int PIN_MQ8_AO          = 34; // ADC1 (Safe with Wi-Fi)
const int PIN_VOLTAGE_SENSOR  = 36; // VP - ADC1_CH0 (Safe with Wi-Fi; NOTE: G14 is ADC2 & blocked by Wi-Fi!)
const int PIN_CURRENT_SENSOR  = 39; // VN - ADC1_CH3 (Safe with Wi-Fi; NOTE: G21 has NO ADC on ESP32!)
const int PIN_LEVEL           = 27; // INPUT_PULLUP (LOW = Water OK, HIGH = Low Water / Disconnected)

// Active-LOW relay outputs
const int PIN_RELAY_CELL  = 25; // Relay 1: Electrolyzer Power
const int PIN_RELAY_PUMP1 = 32; // Relay 3: Peristaltic Pump 1 (Water Refill)
const int PIN_RELAY_PUMP2 = 33; // Relay 4: Peristaltic Pump 2 (Timed Cycle)
const int PIN_RELAY_PLC   = 13; // PLC Dry-Contact Signal (ON when Cell is running, OFF when stopped)

const bool RELAY_ACTIVE_LOW = true;

// ======================= 2. CALIBRATION & SAFETY LIMITS =======================
const bool BYPASS_TEMP_SENSOR_TEST = false;
const float TEMP_OFFSET           = 0.0;   // Verified 0.0 C against medical thermometer
constexpr float TEMP_CUTOFF_C    = 80.0;
constexpr float TEMP_RESTART_C   = 50.0;
static_assert(TEMP_RESTART_C < TEMP_CUTOFF_C, "Temperature restart must be below cutoff");

// MQ-8 Settings
// For 10k + 10k divider -> 2.0 | For 10k + 20k divider -> 1.5
const float MQ8_DIVIDER_RATIO     = 2.0;
const float MQ8_RL_KOHM           = 10.0;
const float MQ8_CLEAN_AIR_FACTOR  = 70.0;
const float H2_WARN_PPM           = 500.0;  // Dashboard hydrogen warning
const float H2_EMERGENCY_PPM      = 1500.0; // Emergency Cell Shutdown (< 4% of LEL)
const uint32_t MQ8_WARMUP_MS      = 0;      // Warm-up delay disabled

// Water Level & Pump Timing
const uint32_t LEVEL_DEBOUNCE_MS  = 1500;   // Require a stable level signal for 1.5 s
const uint32_t PUMP1_MAX_RUN_MS   = 120000; // Max 2 min continuous refill
const uint32_t PUMP2_ON_MS        = 120000;
const uint32_t PUMP2_OFF_MS       = 180000;

// Manual control safety timeouts
const uint32_t MANUAL_PUMP1_MAX_RUN_MS  = 120000; // Manual Pump 1 auto-stops after 2 min
const uint32_t MANUAL_PUMP2_MAX_RUN_MS  = 600000; // Manual Pump 2 auto-stops after 10 min
const uint32_t MANUAL_VALVE_MAX_OPEN_MS = 300000; // Manual Tank Valve auto-closes after 5 min
const bool MANUAL_PUMP1_STOP_WHEN_FULL  = false;  // Allow manual Pump 1 testing anytime

// Voltage Sensor (0-25V module, 5:1 divider) & Current Sensor (ACS712-30A + 10k/10k divider)
const float VOLTAGE_DIVIDER_RATIO     = 5.0;   // 30k/7.5k standard 0-25V sensor module
const float VOLTAGE_CAL_MULT          = 1.05;  // Standard 5:1 divider trim (re-calibrate once VP gets >0V!)
const float ACS712_DIVIDER_RATIO      = 2.0;   // 10k/10k divider to protect ESP32 3.3V pin
const float ACS712_SENSITIVITY_V_A    = 0.066; // 0.066 V/A for ACS712-30A (66 mV/A)

// Wi-Fi Access Point Credentials
const char* AP_SSID = "Electrolyzer-Control";

// ======================= 3. GLOBALS =======================
MAX6675 thermoCouple(PIN_MAX_CS, PIN_MAX_SO, PIN_MAX_SCK);
WebServer server(IPAddress(192, 168, 4, 1), 80);
Preferences prefs;

// Sensor readings
float currentTempC      = 25.0;
float latestTempC       = 25.0;
bool  tempSensorFault   = false;
float tempBuf[5]        = {25, 25, 25, 25, 25};
int   tempBufIdx        = 0;

bool  waterOK           = false;
bool  waterLevelKnown   = false;
bool  rawLevelLast      = false;
uint32_t levelChangeMs  = 0;

float mq8_R0            = 10.0;
float mq8_Vao           = 0.0;
float mq8_Rs            = 100.0;
float currentH2ppm      = 0.0;
float cellVoltageV      = 0.0;
float cellCurrentA      = 0.0;
float cellPowerW        = 0.0;
float rawPinV_mV        = 0.0;
float rawPinI_mV        = 0.0;
float acs712ZeroPinV    = 1.25; // Raw ESP32 pin voltage at 0 A with 10k/10k divider (~1.25V)
uint32_t bootMs         = 0;

// Local offline session logger (stores up to 600 points = 100 min @ 10s interval in RAM)
constexpr uint16_t LOCAL_LOG_MAX         = 600;
constexpr uint32_t LOCAL_LOG_INTERVAL_MS = 10000;
struct LocalLogEntry {
  uint16_t session;
  uint32_t uptimeSec;
  uint32_t epochSec; // 0 when offline (browser computes local date/time from uptimeSec!)
  float    tempC;
  float    voltV;
  float    currA;
  uint16_t h2Ppm;
  uint16_t tankAdc;
  uint8_t  flags;    // b0:waterOK b1:cell b2:p1 b3:p2 b4:valve b5:emergency
};
LocalLogEntry localLog[LOCAL_LOG_MAX];
uint16_t localLogHead       = 0;
uint16_t localLogCount      = 0;
uint16_t localSessionNum    = 0;
bool     localWasCellActive = false;
uint32_t lastLocalLogMs     = 0;

// Control & Safety States
bool cellRequested      = false; // User wants cell ON (starts OFF for safety!)
bool autoRefillEnabled  = true;  // Auto-refill while a run is requested
bool manualPump1        = false; // Legacy auto-mode refill trigger
bool pump1Manual        = false; // false = Auto, true = Manual
bool pump2Manual        = false;
bool valveManual        = false;
bool pump1ManualOn      = false;
bool pump2ManualOn      = false;
bool valveManualOn      = false;
uint32_t pump2ManualStartMs = 0;
uint32_t valveManualStartMs = 0;

bool emergencyLatched   = false;
bool thermalPaused      = false;
String faultReason      = "OK";
String savedWifiSsid    = "";
String savedWifiPass    = "";

bool relayCellState     = false;
bool relayPump1State    = false;
bool relayPump2State    = false;
bool relayValveState    = false;

uint32_t pump1StartMs   = 0;
uint32_t pump2PhaseStartMs = 0;
bool pump1TimeoutFault  = false;
int tankAdc = -1;
TankRefill tankRefill(TANK_LOW_ADC, TANK_FULL_ADC, TANK_VALVE_MAX_OPEN_MS);

void recordLocalLogIfNeeded() {
  const uint32_t now = millis();
  bool shouldRecord = false;
  if (relayCellState) {
    if (!localWasCellActive) {
      localSessionNum++;
      shouldRecord = true;
    } else if (now - lastLocalLogMs >= LOCAL_LOG_INTERVAL_MS) {
      shouldRecord = true;
    }
  }
  localWasCellActive = relayCellState;
  if (!shouldRecord) return;

  lastLocalLogMs = now;
  uint16_t idx = (localLogHead + localLogCount) % LOCAL_LOG_MAX;
  if (localLogCount < LOCAL_LOG_MAX) {
    localLogCount++;
  } else {
    localLogHead = (localLogHead + 1) % LOCAL_LOG_MAX;
  }
  LocalLogEntry &e = localLog[idx];
  e.session   = localSessionNum;
  e.uptimeSec = now / 1000;
  time_t tNow = time(nullptr);
  e.epochSec  = (tNow >= 1700000000) ? (uint32_t)tNow : 0;
  e.tempC     = currentTempC;
  e.voltV     = cellVoltageV;
  e.currA     = cellCurrentA;
  e.h2Ppm     = (uint16_t)constrain((int)roundf(currentH2ppm), 0, 65535);
  e.tankAdc   = (uint16_t)constrain(tankAdc, 0, 4095);
  e.flags     = (waterOK ? 1 : 0) |
                (relayCellState ? 2 : 0) |
                (relayPump1State ? 4 : 0) |
                (relayPump2State ? 8 : 0) |
                (relayValveState ? 16 : 0) |
                (emergencyLatched ? 32 : 0);
}

// ======================= 4. RELAY HELPER (SAFE BOOT) =======================
void writeRelayPin(int pin, bool on) {
  if (RELAY_ACTIVE_LOW) {
    digitalWrite(pin, on ? LOW : HIGH);
  } else {
    digitalWrite(pin, on ? HIGH : LOW);
  }
}

void writeTankValve(bool open) {
  if (TANK_VALVE_ENABLED) {
    digitalWrite(TANK_VALVE_PIN, open == TANK_RELAY_ACTIVE_LOW ? LOW : HIGH);
  }
}

void sampleTankLevel() {
  int sum = 0;
  for (int i = 0; i < 4; ++i) {
    sum += analogRead(TANK_SENSOR_PIN);
  }
  tankAdc = sum / 4;
}

void initRelaysSafe() {
  if (TANK_VALVE_ENABLED) {
    writeTankValve(false);
    pinMode(TANK_VALVE_PIN, OUTPUT);
    writeTankValve(false);
  }
  const int pins[] = {PIN_RELAY_CELL, PIN_RELAY_PUMP1, PIN_RELAY_PUMP2, PIN_RELAY_PLC};
  for (int pin : pins) {
    // Set OFF level BEFORE pinMode OUTPUT to prevent boot-time glitch!
    writeRelayPin(pin, false);
    pinMode(pin, OUTPUT);
    writeRelayPin(pin, false);
  }
}

// ======================= 5. SENSOR FUNCTIONS =======================
void updateTemperature() {
  if (BYPASS_TEMP_SENSOR_TEST) {
    tempSensorFault = false;
    latestTempC = 25.0;
    currentTempC = 25.0;
    return;
  }
  int status = thermoCouple.read();
  if (status != STATUS_OK) {
    tempSensorFault = true;
    return;
  }
  tempSensorFault = false;
  latestTempC = thermoCouple.getTemperature() + TEMP_OFFSET;
  tempBuf[tempBufIdx] = latestTempC;
  tempBufIdx = (tempBufIdx + 1) % 5;

  float sum = 0;
  for (int i = 0; i < 5; i++) sum += tempBuf[i];
  currentTempC = sum / 5.0;
}

void updateWaterLevel() {
  // LOW = Water detected (NPN NO active / PC817 active), HIGH = Low Water or Disconnected (Fail-Safe!)
  bool rawOK = (digitalRead(PIN_LEVEL) == LOW);
  if (rawOK != rawLevelLast) {
    rawLevelLast = rawOK;
    levelChangeMs = millis();
  }
  if (millis() - levelChangeMs >= LEVEL_DEBOUNCE_MS) {
    waterOK = rawOK;
    waterLevelKnown = true;
  }
}

float readMQ8Voltage() {
  uint32_t sum_mV = 0;
  for (int i = 0; i < 20; i++) {
    sum_mV += analogReadMilliVolts(PIN_MQ8_AO);
    delay(2);
  }
  return (sum_mV / 20.0 / 1000.0) * MQ8_DIVIDER_RATIO;
}

void updateMQ8() {
  mq8_Vao = readMQ8Voltage();
  if (mq8_Vao <= 0.05) {
    mq8_Rs = 999.0;
    currentH2ppm = 0.0;
  } else if (mq8_Vao >= 4.95) {
    mq8_Rs = 0.1;
    currentH2ppm = 10000.0; // Sensor saturated with high H2!
  } else {
    mq8_Rs = MQ8_RL_KOHM * (5.0 - mq8_Vao) / mq8_Vao;
    float ratio = mq8_Rs / mq8_R0;
    // MQ-8 datasheet curve aligned with MQ8_CLEAN_AIR_FACTOR = 70.0 (Rs/R0 = 1.0 at 1000 ppm)
    currentH2ppm = (ratio > 0.01) ? pow(10.0, (log10(ratio) - 4.095) / -1.365) : 10000.0;
    if (currentH2ppm > 10000.0) currentH2ppm = 10000.0;
  }
}

bool calibrateMQ8CleanAir() {
  float v = readMQ8Voltage();
  if (v > 0.05 && v < 4.95) {
    float rs = MQ8_RL_KOHM * (5.0 - v) / v;
    mq8_R0 = rs / MQ8_CLEAN_AIR_FACTOR;
    prefs.begin("elec", false);
    prefs.putFloat("mq8_r0", mq8_R0);
    prefs.end();
    Serial.printf(">> MQ-8 CALIBRATED & SAVED! Rs=%.2f kOhm -> R0=%.4f\n", rs, mq8_R0);
    return true;
  }
  Serial.println(">> MQ-8 Calibration FAILED: check wiring/divider!");
  return false;
}

void updateVoltageAndCurrent() {
  uint32_t sumV_mV = 0;
  uint32_t sumV_raw = 0;
  uint32_t sumI_mV = 0;
  for (int i = 0; i < 64; i++) {
    sumV_raw += analogRead(PIN_VOLTAGE_SENSOR);
    sumV_mV  += analogReadMilliVolts(PIN_VOLTAGE_SENSOR);
    sumI_mV  += analogReadMilliVolts(PIN_CURRENT_SENSOR);
    delayMicroseconds(300);
  }
  const float avgV_raw = sumV_raw / 64.0f;
  rawPinV_mV = (avgV_raw < 5.0f) ? 0.0f : (sumV_mV / 64.0f);
  rawPinI_mV = sumI_mV / 64.0f;

  float pinV = rawPinV_mV / 1000.0f;
  float vNew = pinV * VOLTAGE_DIVIDER_RATIO * VOLTAGE_CAL_MULT;
  if (!relayCellState || avgV_raw < 5.0f || vNew < 0.25f) {
    cellVoltageV = 0.0f;
  } else {
    cellVoltageV = (cellVoltageV < 0.1f) ? vNew : (cellVoltageV * 0.65f + vNew * 0.35f);
  }

  float pinI = rawPinI_mV / 1000.0f;
  if (!relayCellState) {
    // Cell relay is OFF -> zero current flows; smoothly track 0 A baseline
    if (pinI > 0.60f && pinI < 1.90f) {
      acs712ZeroPinV = (acs712ZeroPinV * 0.85f) + (pinI * 0.15f);
    }
    cellCurrentA = 0.0f;
  } else if (pinI < 0.20f) {
    cellCurrentA = 0.0f;
  } else {
    float deltaV = fabs(pinI - acs712ZeroPinV) * ACS712_DIVIDER_RATIO;
    float iNew = deltaV / ACS712_SENSITIVITY_V_A;
    if (iNew < 0.25f) iNew = 0.0f; // Filter ACS712-30A noise floor (~16 mV)
    cellCurrentA = (cellCurrentA < 0.1f) ? iNew : (cellCurrentA * 0.65f + iNew * 0.35f);
  }
  cellPowerW = cellVoltageV * cellCurrentA;
}

void calibrateACS712Zero() {
  uint32_t sumI_mV = 0;
  for (int i = 0; i < 64; i++) {
    sumI_mV += analogReadMilliVolts(PIN_CURRENT_SENSOR);
    delay(2);
  }
  float pin0 = (sumI_mV / 64.0f) / 1000.0f;
  if (pin0 > 0.60f && pin0 < 1.90f) {
    acs712ZeroPinV = pin0;
  } else {
    acs712ZeroPinV = 1.25f;
  }
  Serial.printf("ACS712-30A Zero Cal: pin0=%.3fV (expected ~1.25V with 10k/10k)\n", acs712ZeroPinV);
}

// ======================= 6. CONTROL & SAFETY ENGINE =======================
void evaluateSafetyAndOutputs() {
  const uint32_t now = millis();
  const bool warmupDone = (now - bootMs) > MQ8_WARMUP_MS;
  const bool wasCellRunning = relayCellState;
  const bool refillNeeded = waterLevelKnown && !waterOK;

  // Auto-clear refill timeout once water level recovers to OK
  if (waterLevelKnown && waterOK && pump1TimeoutFault) {
    pump1TimeoutFault = false;
  }

  // Pause at the upper limit and wait for a valid reading at the lower limit.
  if (!tempSensorFault) {
    if (latestTempC >= TEMP_CUTOFF_C) {
      thermalPaused = true;
    } else if (latestTempC <= TEMP_RESTART_C) {
      thermalPaused = false;
    }
  }

  // --- Check Hard Emergency Conditions (Latching) ---
  // MQ-8 is display-only (does not trigger emergency shutdown).
  if (tempSensorFault) {
    emergencyLatched = true;
    faultReason = "TEMP_SENSOR_FAULT (Check MAX6675)";
  }

  // --- Cell Relay (Independent of float switch; only thermal pause / hard emergency stops it) ---
  relayCellState = cellRequested && !thermalPaused && !emergencyLatched;

  // --- Relay 3: Pump 1 (Auto-refills on LOW float switch ONLY while cell is running) ---
  if (pump1Manual) {
    bool wantPump1 = pump1ManualOn && !emergencyLatched &&
                     !(MANUAL_PUMP1_STOP_WHEN_FULL && waterLevelKnown && waterOK);
    if (wantPump1) {
      if (!relayPump1State) pump1StartMs = now;
      if (now - pump1StartMs >= MANUAL_PUMP1_MAX_RUN_MS) wantPump1 = false;
    }
    if (!wantPump1) pump1ManualOn = false;
    relayPump1State = wantPump1;
  } else {
    // Auto: turns ON Pump 1 when water level is LOW while cell is ON; turns OFF when cell is OFF
    const bool refillAllowed = relayCellState && refillNeeded && !emergencyLatched && !pump1TimeoutFault;
    if (!refillAllowed) {
      manualPump1 = false;
    }
    bool wantPump1 = refillAllowed && (autoRefillEnabled || manualPump1);
    if (wantPump1) {
      if (!relayPump1State) pump1StartMs = now;
      if (now - pump1StartMs >= PUMP1_MAX_RUN_MS) {
        wantPump1 = false;
        manualPump1 = false;
        pump1TimeoutFault = true;
      }
    }
    relayPump1State = wantPump1;
  }

  if (!emergencyLatched) {
    if (thermalPaused) {
      faultReason = "THERMAL_PAUSE";
    } else if (pump1TimeoutFault) {
      faultReason = "PUMP1_REFILL_TIMEOUT (Check Water Tank)";
    } else if (relayPump1State && !pump1Manual) {
      faultReason = "REFILLING";
    } else {
      faultReason = "OK";
    }
  }

  // --- Relay 4: Pump 2 (Turns OFF when cell is OFF) ---
  if (pump2Manual) {
    bool wantPump2 = pump2ManualOn && !emergencyLatched;
    if (wantPump2) {
      if (!relayPump2State) pump2ManualStartMs = now;
      if (now - pump2ManualStartMs >= MANUAL_PUMP2_MAX_RUN_MS) wantPump2 = false;
    }
    if (!wantPump2) pump2ManualOn = false;
    relayPump2State = wantPump2;
  } else if (!relayCellState) {
    relayPump2State = false;
  } else if (!wasCellRunning) {
    relayPump2State = true;
    pump2PhaseStartMs = now;
  } else {
    const uint32_t phaseDurationMs = relayPump2State ? PUMP2_ON_MS : PUMP2_OFF_MS;
    if (now - pump2PhaseStartMs >= phaseDurationMs) {
      relayPump2State = !relayPump2State;
      pump2PhaseStartMs = now;
    }
  }

  // --- Supply Tank Valve (Turns OFF when cell is OFF in Auto mode) ---
  if (valveManual) {
    bool wantValve = valveManualOn && TANK_VALVE_ENABLED && !emergencyLatched;
    if (wantValve) {
      if (!relayValveState) valveManualStartMs = now;
      if (now - valveManualStartMs >= MANUAL_VALVE_MAX_OPEN_MS) wantValve = false;
    }
    if (!wantValve) valveManualOn = false;
    relayValveState = wantValve;
  } else {
    tankRefill.update(now, tankAdc, !relayCellState || !TANK_VALVE_ENABLED || tankAdc < 0 || emergencyLatched);
    relayValveState = tankRefill.opened();
  }
  writeTankValve(relayValveState);

  // --- Apply to Hardware Pins ---
  writeRelayPin(PIN_RELAY_CELL,  relayCellState);
  writeRelayPin(PIN_RELAY_PUMP1, relayPump1State);
  writeRelayPin(PIN_RELAY_PUMP2, relayPump2State);
  writeRelayPin(PIN_RELAY_PLC,   relayCellState);
}

int64_t lastStopAt = 0;

void setCellRequested(bool requested) {
  cellRequested = requested;
  if (!requested) {
    // Stopping the cell shuts down all pumps and valve too
    manualPump1 = false;
    pump1ManualOn = false;
    pump2ManualOn = false;
    valveManualOn = false;
    lastStopAt = cloudClockMs();
    evaluateSafetyAndOutputs();
  }
}

// ======================= 7. WEB DASHBOARD (HTML + API) =======================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Electrolyzer Control</title>
  <style>
    :root {
      color-scheme: light;
      --ink: #14303b;
      --muted: #5b6f76;
      --line: #dde5e3;
      --track: #e9efee;
      --white: #ffffff;
      --teal: #00806a;
      --amber: #d98e04;
      --red: #c0302a;
    }
    * { box-sizing: border-box; }
    body { margin: 0; background: var(--white); color: var(--ink); font-family: system-ui, "Segoe UI", Roboto, sans-serif; }
    main { width: min(100% - 28px, 720px); margin: 18px auto 40px; }
    header { border-bottom: 2px solid var(--ink); padding-bottom: 16px; }
    .top { display: flex; justify-content: space-between; align-items: center; gap: 8px; flex-wrap: wrap; }
    h1 { margin: 14px 0 12px; font-size: clamp(26px, 6vw, 38px); line-height: 1.15; }
    h2 { margin: 0 0 10px; font-size: 1.05rem; }
    .device { color: var(--muted); font-weight: 700; font-size: .85rem; }
    .link { display: inline-flex; align-items: center; gap: 6px; border: 1px solid var(--line); padding: 5px 11px; border-radius: 30px; font-size: .8rem; }
    .link::before { content: ""; width: 8px; height: 8px; background: var(--amber); border-radius: 50%; }
    .link[data-online="true"]::before { background: var(--teal); }
    .banner { margin: 0; padding: 10px 12px; border-radius: 10px; background: var(--track); overflow-wrap: anywhere; }
    .banner[data-kind="ok"] { background: #e2f4ee; color: #005a4a; }
    .banner[data-kind="warn"] { background: #fff1d1; color: #5a3a00; }
    .banner[data-kind="error"] { background: #fde0dc; color: #7a1c17; }
    section { margin-top: 24px; }
    .gauges { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 10px; }
    .gauge, .panel { background: var(--white); border: 1px solid var(--line); border-radius: 14px; }
    .gauge { padding: 12px 12px 10px; text-align: center; }
    .gauge > span { color: var(--muted); font-size: .85rem; display: block; text-align: left; }
    .gauge svg { width: 100%; max-width: 220px; display: block; margin: 4px auto 0; }
    .gauge .value { font-size: clamp(1.1rem, 4.6vw, 1.6rem); font-weight: 700; font-variant-numeric: tabular-nums; margin-top: -4px; }
    .gauge .sub { color: var(--muted); font-size: .78rem; margin-top: 2px; }
    .scale { font-size: 9px; fill: var(--muted); }
    .panel { padding: 11px 13px; }
    .actions { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
    button { min-height: 44px; padding: 8px 11px; font: inherit; font-weight: 700; border: 1px solid var(--line); border-radius: 10px; background: var(--white); color: var(--ink); cursor: pointer; }
    button:focus-visible { outline: 3px solid #2e6fac; outline-offset: 2px; }
    button:disabled { opacity: .6; cursor: default; }
    .start { background: var(--teal); color: var(--white); border-color: var(--teal); }
    .stop { background: var(--red); color: var(--white); border-color: var(--red); }
    .row { display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 5px 10px; padding: 7px 0; }
    .row + .row { border-top: 1px solid var(--line); }
    .row > span { font-weight: 650; }
    .row button, .pump-state { min-width: 100px; text-align: center; }
    .row button[data-on="true"], .pump-state[data-on="true"] { background: #e2f4ee; color: #005a4a; }
    .pump-state { border-radius: 10px; padding: 8px 10px; background: var(--track); }
    .pump + .pump { margin-top: 10px; }
    .pump .actions { margin-top: 6px; }
    .seg { display: inline-flex; border: 1px solid var(--line); border-radius: 10px; overflow: hidden; }
    .seg button { border: 0; border-radius: 0; min-width: 88px; min-height: 38px; }
    .seg button + button { border-left: 1px solid var(--line); }
    .seg button[aria-pressed="true"] { background: var(--ink); color: var(--white); }
    .hint { color: var(--muted); font-size: .82rem; margin: 8px 0 2px; }
    .feedback { color: var(--muted); font-size: .88rem; margin: 8px 0 0; }
    .feedback:empty { display: none; }
    .sessions { margin-top: 12px; display: grid; gap: 8px; }
    .session-item { display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 8px 12px; border: 1px solid var(--line); border-radius: 10px; padding: 10px 12px; background: #fbfdfd; }
    .session-info { display: grid; gap: 3px; }
    .session-title { font-weight: 750; font-size: .95rem; }
    .session-meta { color: var(--muted); font-size: .82rem; font-variant-numeric: tabular-nums; }
    .session-btn { min-height: 36px; padding: 6px 12px; font-size: .85rem; }
    .wifi-form { display: flex; flex-wrap: wrap; gap: 8px; align-items: end; margin-top: 8px; }
    .wifi-form label { display: grid; gap: 4px; flex: 1 1 160px; font-size: .84rem; color: var(--muted); font-weight: 650; }
    .wifi-form input { min-width: 0; padding: 9px 10px; font: inherit; color: var(--ink); border: 1px solid var(--line); border-radius: 8px; background: var(--white); }
    @media (max-width: 420px) { .gauges { grid-template-columns: 1fr; } }
  </style>
</head>
<body>
<main>
  <header>
    <div class="top">
      <span class="device">ESP32 · Local</span>
      <span class="link" id="connection">Connecting</span>
    </div>
    <h1>Electrolyzer Control</h1>
    <p class="banner" id="banner" role="status">Waiting for sensor readings</p>
  </header>

  <section aria-labelledby="readings">
    <h2 id="readings">Sensor readings</h2>
    <div class="gauges">
      <div class="gauge">
        <span>Temperature (MAX6675)</span>
        <svg viewBox="0 0 200 118" id="g-temp" aria-hidden="true"></svg>
        <div class="value" id="temp">—</div>
        <div class="sub">Cutoff 80 °C · restart 50 °C</div>
      </div>
      <div class="gauge">
        <span>Hydrogen (MQ-8)</span>
        <svg viewBox="0 0 200 118" id="g-h2" aria-hidden="true"></svg>
        <div class="value" id="h2">—</div>
        <div class="sub" id="r0">R0 —</div>
      </div>
      <div class="gauge">
        <span>Cell water level</span>
        <svg viewBox="0 0 200 118" aria-hidden="true">
          <rect x="70" y="8" width="60" height="96" rx="8" fill="none" stroke="#14303b" stroke-width="3"/>
          <rect id="tank-fill" x="74" y="100" width="52" height="0" rx="4" fill="#9aa7ab"/>
          <line x1="132" y1="40" x2="146" y2="40" stroke="#5b6f76" stroke-width="2"/>
          <text x="150" y="43" class="scale">Sensor</text>
        </svg>
        <div class="value" id="level">—</div>
        <div class="sub">PP float switch (auto Pump 1)</div>
      </div>
      <div class="gauge">
        <span>Supply tank</span>
        <svg viewBox="0 0 200 118" id="g-tank" aria-hidden="true"></svg>
        <div class="value" id="tank-adc">—</div>
        <div class="sub" id="tank-valve">Valve —</div>
      </div>
      <div class="gauge">
        <span>Cell voltage (G36)</span>
        <svg viewBox="0 0 200 118" id="g-volt" aria-hidden="true"></svg>
        <div class="value" id="volt">—</div>
        <div class="sub" id="power">Power —</div>
      </div>
      <div class="gauge">
        <span>Cell current (G39)</span>
        <svg viewBox="0 0 200 118" id="g-curr" aria-hidden="true"></svg>
        <div class="value" id="curr">—</div>
        <div class="sub">ACS712 · Limit 10 A</div>
      </div>
    </div>
  </section>

  <section aria-labelledby="cell-heading">
    <h2 id="cell-heading">Cell</h2>
    <div class="panel">
      <div class="row"><span>Cell relay</span><strong class="pump-state" id="cell">—</strong></div>
      <div class="actions">
        <button type="button" class="start" data-command="/api/cell?on=1">Start cell</button>
        <button type="button" class="stop" data-command="/api/cell?on=0">Stop cell</button>
      </div>
    </div>
  </section>

  <section aria-labelledby="aux-heading">
    <h2 id="aux-heading">Pumps &amp; Valve</h2>
    <div class="panel pump">
      <div class="row"><span>Pump 1 (water refill)</span><strong class="pump-state" id="p1">—</strong></div>
      <div class="row"><span>Mode</span>
        <div class="seg" role="group" aria-label="Pump 1 mode">
          <button type="button" id="p1-auto" data-command="/api/pump?id=1&amp;mode=auto">Auto</button>
          <button type="button" id="p1-manual" data-command="/api/pump?id=1&amp;mode=manual">Manual</button>
        </div>
      </div>
      <div class="row" id="p1-auto-row"><span id="auto-label">Auto refill</span><button type="button" id="auto" aria-labelledby="auto-label auto" data-command="/api/toggle?dev=autorefill">—</button></div>
      <div class="actions" id="p1-controls">
        <button type="button" class="start" data-command="/api/pump?id=1&amp;on=1">Start pump 1</button>
        <button type="button" class="stop" data-command="/api/pump?id=1&amp;on=0">Stop pump 1</button>
      </div>
      <p class="hint" id="p1-hint"></p>
    </div>

    <div class="panel pump">
      <div class="row"><span>Pump 2 (circulation)</span><strong class="pump-state" id="p2">—</strong></div>
      <div class="row"><span>Mode</span>
        <div class="seg" role="group" aria-label="Pump 2 mode">
          <button type="button" id="p2-auto" data-command="/api/pump?id=2&amp;mode=auto">Auto</button>
          <button type="button" id="p2-manual" data-command="/api/pump?id=2&amp;mode=manual">Manual</button>
        </div>
      </div>
      <div class="actions" id="p2-controls">
        <button type="button" class="start" data-command="/api/pump?id=2&amp;on=1">Start pump 2</button>
        <button type="button" class="stop" data-command="/api/pump?id=2&amp;on=0">Stop pump 2</button>
      </div>
      <p class="hint" id="p2-hint"></p>
    </div>

    <div class="panel pump">
      <div class="row"><span>Supply tank valve (12V)</span><strong class="pump-state" id="valve">—</strong></div>
      <div class="row"><span>Mode</span>
        <div class="seg" role="group" aria-label="Tank valve mode">
          <button type="button" id="valve-auto" data-command="/api/valve?mode=auto">Auto</button>
          <button type="button" id="valve-manual" data-command="/api/valve?mode=manual">Manual</button>
        </div>
      </div>
      <div class="actions" id="valve-controls">
        <button type="button" class="start" data-command="/api/valve?on=1">Open valve</button>
        <button type="button" class="stop" data-command="/api/valve?on=0">Close valve</button>
      </div>
      <p class="hint" id="valve-hint"></p>
    </div>
  </section>

  <section aria-labelledby="log-heading">
    <h2 id="log-heading">Local sessions &amp; Excel log (every 10s)</h2>
    <div class="panel">
      <div class="actions">
        <button type="button" id="download-csv" class="start">Download all (.csv)</button>
        <button type="button" id="refresh-log">Refresh sessions</button>
        <button type="button" id="clear-log">Clear log</button>
      </div>
      <p id="log-feedback" class="feedback" role="status"></p>
      <div id="sessions-list" class="sessions"></div>
    </div>
  </section>

  <section aria-labelledby="wifi-heading">
    <h2 id="wifi-heading">Wi-Fi &amp; Global Cloud setup</h2>
    <div class="panel">
      <div class="row"><span>Cloud Wi-Fi status</span><strong class="pump-state" id="wifi-state">Checking...</strong></div>
      <form id="wifi-form" class="wifi-form">
        <label>Wi-Fi Name (SSID)<input id="wifi-ssid" name="ssid" type="text" required autocomplete="off" placeholder="Enter Wi-Fi name"></label>
        <label>Wi-Fi Password<input id="wifi-pass" name="pass" type="password" autocomplete="off" placeholder="Enter password"></label>
        <button type="submit" id="wifi-save" class="start">Save &amp; Connect</button>
      </form>
      <p id="wifi-feedback" class="feedback" role="status"></p>
    </div>
  </section>

  <section aria-labelledby="service-heading">
    <h2 id="service-heading">Maintenance and alarms</h2>
    <div class="actions">
      <button type="button" data-command="/api/cal_mq8">Calibrate MQ-8</button>
      <button type="button" data-command="/api/reset">Reset alarm</button>
    </div>
    <p id="feedback" class="feedback" role="status"></p>
  </section>
</main>
<script>
  const el = id => document.getElementById(id);
  const onOff = on => on ? 'On' : 'Off';
  const C = { teal: '#00806a', amber: '#d98e04', red: '#c0302a', track: '#e9efee', grey: '#9aa7ab' };
  const faultLabels = {
    'TEMP_SENSOR_FAULT (Check MAX6675)': 'Temperature sensor fault (check MAX6675)',
    'THERMAL_PAUSE': 'Paused until the temperature drops',
    'H2_GAS_LEAK_CRITICAL (>= 1500 ppm)': 'Hydrogen level critical',
    'WATER_LEVEL_PENDING': 'Confirming water level',
    'LOW_WATER_INHIBIT': 'Water level low',
    'REFILLING': 'Refilling water from the tank',
    'PUMP1_REFILL_TIMEOUT (Check Water Tank)': 'Refill timed out. Check the supply tank'
  };

  // ---- Semicircle gauge drawing ----
  const CX = 100, CY = 100, R = 80;
  const pt = f => { const a = Math.PI * (1 - f); return [CX + R * Math.cos(a), CY - R * Math.sin(a)]; };
  const arc = (f0, f1) => {
    const [x0, y0] = pt(f0), [x1, y1] = pt(f1);
    return `M${x0.toFixed(1)} ${y0.toFixed(1)} A${R} ${R} 0 0 1 ${x1.toFixed(1)} ${y1.toFixed(1)}`;
  };
  const NS = 'http://www.w3.org/2000/svg';
  function makeGauge(id, min, max, zones, labels) {
    const svg = el(id);
    const add = (tag, attrs) => { const n = document.createElementNS(NS, tag); for (const k in attrs) n.setAttribute(k, attrs[k]); svg.appendChild(n); return n; };
    add('path', { d: arc(0, 1), fill: 'none', stroke: C.track, 'stroke-width': 16 });
    zones.forEach(([from, to, color]) => {
      const f0 = (from - min) / (max - min), f1 = (to - min) / (max - min);
      const n = add('path', { d: arc(f0, f1), fill: 'none', stroke: color, 'stroke-width': 3, opacity: .55 });
      n.setAttribute('transform', `translate(${CX} ${CY}) scale(1.14) translate(${-CX} ${-CY})`);
    });
    const bar = add('path', { d: arc(0, 0.001), fill: 'none', stroke: C.grey, 'stroke-width': 16 });
    const needle = add('line', { x1: CX, y1: CY, x2: CX - 62, y2: CY, stroke: '#14303b', 'stroke-width': 3, 'stroke-linecap': 'round' });
    add('circle', { cx: CX, cy: CY, r: 5, fill: '#14303b' });
    add('text', { x: 18, y: 115, class: 'scale', 'text-anchor': 'middle' }).textContent = labels[0];
    add('text', { x: 182, y: 115, class: 'scale', 'text-anchor': 'middle' }).textContent = labels[1];
    return { min, max, zones, bar, needle };
  }
  function setGauge(g, value, valid = true) {
    if (!valid) { g.bar.setAttribute('d', arc(0, 0.001)); g.bar.setAttribute('stroke', C.grey); g.needle.setAttribute('transform', 'rotate(0 100 100)'); return; }
    const f = Math.min(1, Math.max(0.001, (value - g.min) / (g.max - g.min)));
    let color = C.teal;
    g.zones.forEach(([from, to, c]) => { if (value >= from && value <= to) color = c; });
    g.bar.setAttribute('d', arc(0, f));
    g.bar.setAttribute('stroke', color);
    g.needle.setAttribute('transform', `rotate(${(f * 180).toFixed(1)} 100 100)`);
  }

  const gTemp = makeGauge('g-temp', 0, 100, [[0, 50, C.teal], [50, 80, C.amber], [80, 100, C.red]], ['0 °C', '100 °C']);
  const gH2   = makeGauge('g-h2', 0, 2000, [[0, 500, C.teal], [500, 1500, C.amber], [1500, 10000, C.red]], ['0', '2000 ppm']);
  const gTank = makeGauge('g-tank', 0, 4095, [[0, 1200, C.red], [1200, 2500, C.amber], [2500, 4095, C.teal]], ['0', '4095']);
  const gVolt = makeGauge('g-volt', 0, 25, [[0, 15, C.teal], [15, 22, C.amber], [22, 25, C.red]], ['0 V', '25 V']);
  const gCurr = makeGauge('g-curr', 0, 10, [[0, 6, C.teal], [6, 8.5, C.amber], [8.5, 10, C.red]], ['0 A', '10 A']);

  function setToggle(id, on) {
    el(id).textContent = onOff(on);
    el(id).dataset.on = on;
  }

  const fmtTime = s => Math.floor(s / 60) + ':' + String(s % 60).padStart(2, '0');
  const pumpHints = {
    1: ['Auto: refills while the cell runs and the water level is low.',
        'Manual: stops automatically after 2 min, when water level reads OK, or on emergency.'],
    2: ['Auto: runs 2 min on / 3 min off while the cell is running.',
        'Manual: stops automatically after 10 min or on emergency.']
  };
  function renderPump(n, running, manual, left) {
    const state = el('p' + n);
    state.textContent = running ? (manual && left ? 'Running · ' + fmtTime(left) + ' left' : 'Running') : 'Stopped';
    state.dataset.on = running;
    el('p' + n + '-auto').setAttribute('aria-pressed', !manual);
    el('p' + n + '-manual').setAttribute('aria-pressed', manual);
    el('p' + n + '-controls').querySelectorAll('button').forEach(b => { b.disabled = !manual; });
    if (n === 1) el('p1-auto-row').hidden = manual;
    el('p' + n + '-hint').textContent = pumpHints[n][manual ? 1 : 0];
  }
  function renderValve(open, manual, left, enabled) {
    const state = el('valve');
    state.textContent = !enabled ? 'Disabled' : (open ? (manual && left ? 'Open · ' + fmtTime(left) + ' left' : 'Open') : 'Closed');
    state.dataset.on = open;
    el('valve-auto').setAttribute('aria-pressed', !manual);
    el('valve-manual').setAttribute('aria-pressed', manual);
    el('valve-controls').querySelectorAll('button').forEach(b => { b.disabled = !manual || !enabled; });
    el('valve-hint').textContent = manual
      ? 'Manual: closes automatically after 5 min or on emergency.'
      : 'Auto: opens when supply tank ADC is low and closes when full.';
  }

  function render(data) {
    el('temp').textContent = data.tempFault ? 'Sensor fault' : data.temp.toFixed(1) + ' °C';
    setGauge(gTemp, data.temp, !data.tempFault);

    el('h2').textContent = data.warmup ? Math.round(data.h2) + ' ppm (warming up)' : Math.round(data.h2) + ' ppm';
    el('r0').textContent = 'R0 ' + data.r0.toFixed(2) + ' kΩ';
    setGauge(gH2, data.h2);

    const fill = el('tank-fill');
    let h = 40, color = C.grey, text = 'Checking';
    if (data.levelReady) {
      h = data.waterOK ? 80 : 22;
      color = data.waterOK ? C.teal : C.red;
      text = data.waterOK ? 'Level OK' : 'Level low';
    }
    fill.setAttribute('height', h);
    fill.setAttribute('y', 100 - h);
    fill.setAttribute('fill', color);
    el('level').textContent = text;

    const tankValid = Number.isInteger(data.tankAdc) && data.tankAdc >= 0;
    el('tank-adc').textContent = tankValid ? 'ADC ' + data.tankAdc : '—';
    setGauge(gTank, data.tankAdc, tankValid);
    el('tank-valve').textContent = data.tankValveTimeout ? 'Valve: Fill timeout'
      : !data.tankValveEnabled ? 'Valve: Disabled'
      : data.tankValveOpen ? 'Valve: Open' : 'Valve: Closed';

    const vValid = typeof data.volt === 'number';
    const cValid = typeof data.curr === 'number';
    el('volt').textContent = vValid ? data.volt.toFixed(2) + ' V' : '—';
    el('power').textContent = (typeof data.power === 'number') ? 'Power ' + data.power.toFixed(1) + ' W' : 'Power —';
    setGauge(gVolt, vValid ? data.volt : 0, vValid);
    el('curr').textContent = cValid ? data.curr.toFixed(2) + ' A' : '—';
    setGauge(gCurr, cValid ? data.curr : 0, cValid);

    setToggle('cell', data.rCell);
    setToggle('auto', data.autoRefill);
    renderPump(1, data.rP1, Boolean(data.p1Manual), data.p1Left || 0);
    renderPump(2, data.rP2, Boolean(data.p2Manual), data.p2Left || 0);
    renderValve(Boolean(data.tankValveOpen), Boolean(data.valveManual), data.valveLeft || 0, data.tankValveEnabled !== false);

    const banner = el('banner');
    const fault = faultLabels[data.fault] || data.fault;
    if (data.emergency) {
      banner.dataset.kind = 'error';
      banner.textContent = 'Emergency stop: ' + fault;
    } else if (data.fault !== 'OK' || data.gasWarning || data.warmup) {
      banner.dataset.kind = 'warn';
      if (data.fault !== 'OK') banner.textContent = fault;
      else if (data.gasWarning) banner.textContent = 'Warning: hydrogen reading is high';
      else banner.textContent = 'Hydrogen sensor is warming up';
    } else {
      banner.dataset.kind = 'ok';
      banner.textContent = 'No active alarms';
    }
  }

  let polling = false;
  async function poll() {
    if (polling) return;
    polling = true;
    try {
      const response = await fetch('/api/status', {cache: 'no-store'});
      if (!response.ok) throw new Error();
      render(await response.json());
      el('connection').textContent = 'Connected';
      el('connection').dataset.online = 'true';
    } catch (error) {
      el('connection').textContent = 'Disconnected';
      el('connection').dataset.online = 'false';
      el('banner').dataset.kind = 'warn';
      el('banner').textContent = 'Could not update readings';
    } finally {
      polling = false;
    }
  }

  async function sendCommand(button) {
    const url = button.dataset.command;
    const calibrating = url === '/api/cal_mq8';
    if (calibrating && !confirm('Make sure the MQ-8 sensor is in clean air and ready to calibrate. Continue?')) return;

    button.disabled = true;
    el('feedback').textContent = '';
    try {
      const response = await fetch(url, {cache: 'no-store'});
      if (!response.ok || (calibrating && (await response.text()) !== 'CALIBRATED')) {
        throw new Error();
      }
      if (calibrating) el('feedback').textContent = 'MQ-8 calibration saved';
    } catch (error) {
      el('feedback').textContent = calibrating ? 'MQ-8 calibration failed' : 'Could not send the command';
    } finally {
      button.disabled = false;
      poll();
    }
  }

  document.querySelectorAll('[data-command]').forEach(button => {
    button.addEventListener('click', () => sendCommand(button));
  });

  const csvCell = v => {
    const s = v === undefined || v === null ? '' : String(v);
    return /[",\n\r]/.test(s) ? '"' + s.replace(/"/g, '""') + '"' : s;
  };
  const fmtDuration = sec => {
    sec = Math.max(0, Math.round(sec));
    const h = Math.floor(sec / 3600), m = Math.floor((sec % 3600) / 60), s = sec % 60;
    return h > 0 ? `${h}h ${m}m ${s}s` : (m > 0 ? `${m}m ${s}s` : `${s}s`);
  };
  const fmtHms = sec => {
    sec = Math.max(0, Math.round(sec));
    return [Math.floor(sec / 3600), Math.floor((sec % 3600) / 60), sec % 60].map(v => String(v).padStart(2, '0')).join(':');
  };

  let cachedSessions = [];
  function groupLocalSessions(payload) {
    const nowMs = Date.now();
    const nowUp = payload.nowUp || 0;
    const rows = (payload.rows || []).map(r => {
      const ts = r.ts > 0 ? r.ts * 1000 : (nowMs - Math.max(0, nowUp - r.up) * 1000);
      const f = r.f || 0;
      return {
        sid: r.s, ts, temp: r.temp, v: r.v, i: r.i, p: +(r.v * r.i).toFixed(2),
        h2: r.h2, tankAdc: r.tank,
        waterOK: !!(f & 1), cell: !!(f & 2), p1: !!(f & 4), p2: !!(f & 8), valve: !!(f & 16),
        fault: (f & 32) ? 'EMERGENCY' : 'OK'
      };
    });
    const map = new Map();
    for (const r of rows) {
      if (!map.has(r.sid)) map.set(r.sid, { index: r.sid, startTs: r.ts, endTs: r.ts, rows: [] });
      const s = map.get(r.sid);
      if (r.ts < s.startTs) s.startTs = r.ts;
      if (r.ts > s.endTs) s.endTs = r.ts;
      s.rows.push(r);
    }
    const sessions = [...map.values()];
    for (const s of sessions) {
      s.durationSec = Math.max(0, Math.round((s.endTs - s.startTs) / 1000));
      const dS = new Date(s.startTs), dE = new Date(s.endTs);
      s.dateStr = dS.toLocaleDateString('en-CA');
      s.startTime = dS.toLocaleTimeString('en-GB', { hour12: false });
      s.endTime = dE.toLocaleTimeString('en-GB', { hour12: false });
    }
    return sessions;
  }

  function downloadCsvForSessions(sessions, filename) {
    const header = ['Session','Date','Time','Elapsed','Session_Duration','Temp_C','Voltage_V','Current_A','Power_W','H2_ppm','Water_OK','Tank_ADC','Cell_ON','Pump1_ON','Pump2_ON','Valve_Open','Status'];
    const lines = [header.join(',')];
    let n = 0;
    for (const s of sessions) {
      const durStr = fmtHms(s.durationSec);
      for (const r of s.rows) {
        const d = new Date(r.ts);
        const elapsed = Math.round((r.ts - s.startTs) / 1000);
        lines.push([
          `Session ${s.index}`, d.toLocaleDateString('en-CA'), d.toLocaleTimeString('en-GB', { hour12: false }),
          fmtHms(elapsed), durStr, r.temp.toFixed(2), r.v.toFixed(2), r.i.toFixed(2), r.p.toFixed(2),
          r.h2, r.waterOK ? 'OK' : 'LOW', r.tankAdc, r.cell ? 'ON' : 'OFF', r.p1 ? 'ON' : 'OFF',
          r.p2 ? 'ON' : 'OFF', r.valve ? 'OPEN' : 'CLOSED', r.fault
        ].map(csvCell).join(','));
        n++;
      }
    }
    const blob = new Blob(['\uFEFF' + lines.join('\r\n')], { type: 'text/csv;charset=utf-8;' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url; a.download = filename; document.body.appendChild(a); a.click(); a.remove();
    URL.revokeObjectURL(url);
    return n;
  }

  async function refreshSessions(silent = false) {
    const list = el('sessions-list'), fb = el('log-feedback');
    if (!silent) fb.textContent = 'Loading local sessions...';
    try {
      const resp = await fetch('/api/history', { cache: 'no-store' });
      if (!resp.ok) throw new Error();
      const payload = await resp.json();
      cachedSessions = groupLocalSessions(payload);
      list.innerHTML = '';
      if (!cachedSessions.length) {
        fb.textContent = 'No local sessions yet (starts automatically when cell turns ON).';
        return;
      }
      fb.textContent = `${cachedSessions.length} session(s) · ${(payload.rows || []).length} readings stored on ESP32`;
      [...cachedSessions].reverse().forEach(s => {
        const item = document.createElement('div'); item.className = 'session-item';
        const info = document.createElement('div'); info.className = 'session-info';
        const title = document.createElement('div'); title.className = 'session-title';
        title.textContent = `Session ${s.index} · ${s.dateStr}`;
        const meta = document.createElement('div'); meta.className = 'session-meta';
        meta.textContent = `${s.startTime} → ${s.endTime} · Duration: ${fmtDuration(s.durationSec)} (${s.rows.length} pts)`;
        info.append(title, meta);
        const btn = document.createElement('button'); btn.type = 'button'; btn.className = 'session-btn'; btn.textContent = 'Excel (.csv)';
        btn.addEventListener('click', () => {
          const fname = `electrolyzer_local_s${s.index}_${s.dateStr}_${s.startTime.replace(/:/g, '-')}.csv`;
          const n = downloadCsvForSessions([s], fname);
          fb.textContent = `Downloaded Session ${s.index} (${n} rows)`;
        });
        item.append(info, btn); list.appendChild(item);
      });
    } catch {
      if (!silent) fb.textContent = 'Could not load local history';
    }
  }

  el('refresh-log').addEventListener('click', () => refreshSessions(false));
  el('download-csv').addEventListener('click', async () => {
    await refreshSessions(true);
    if (!cachedSessions.length) return;
    const now = new Date();
    const stamp = now.toLocaleDateString('en-CA') + '_' + String(now.getHours()).padStart(2,'0') + '-' + String(now.getMinutes()).padStart(2,'0');
    const fname = `electrolyzer_local_all_${stamp}.csv`;
    const n = downloadCsvForSessions(cachedSessions, fname);
    el('log-feedback').textContent = `Downloaded ${cachedSessions.length} session(s), ${n} rows (${fname})`;
  });
  el('clear-log').addEventListener('click', async () => {
    if (!confirm('Clear all local history stored on ESP32?')) return;
    await fetch('/api/history_clear', { cache: 'no-store' });
    cachedSessions = []; el('sessions-list').innerHTML = '';
    el('log-feedback').textContent = 'Local history cleared.';
  });

  let wifiPrefilled = false;
  async function refreshWifiStatus() {
    try {
      const r = await fetch('/api/wifi_status', { cache: 'no-store' });
      if (!r.ok) return;
      const w = await r.json();
      const st = el('wifi-state');
      if (w.connected) {
        st.textContent = (w.ntp ? 'Connected · Cloud ready (' : 'Connected · Syncing time (') + w.ip + ')';
        st.dataset.on = 'true';
      } else {
        st.textContent = w.ssid ? ('Disconnected (' + w.ssid + ')') : 'Not configured';
        st.dataset.on = 'false';
      }
      if (!wifiPrefilled && w.ssid) {
        el('wifi-ssid').value = w.ssid;
        wifiPrefilled = true;
      }
    } catch {}
  }

  el('wifi-form').addEventListener('submit', async e => {
    e.preventDefault();
    const ssid = el('wifi-ssid').value.trim();
    const pass = el('wifi-pass').value;
    if (!ssid) return;
    const btn = el('wifi-save'), fb = el('wifi-feedback');
    btn.disabled = true;
    fb.textContent = 'Saving and connecting to ' + ssid + '...';
    try {
      const body = new URLSearchParams({ ssid, pass });
      const resp = await fetch('/api/wifi', { method: 'POST', body });
      if (!resp.ok) throw new Error();
      fb.textContent = 'Saved! Connecting to ' + ssid + ' (global cloud ready in ~5-10s)...';
      el('wifi-pass').value = '';
      setTimeout(refreshWifiStatus, 2500);
      setTimeout(refreshWifiStatus, 6000);
    } catch {
      fb.textContent = 'Could not save Wi-Fi credentials.';
    } finally {
      btn.disabled = false;
    }
  });

  poll();
  refreshSessions(true);
  refreshWifiStatus();
  setInterval(poll, 1000);
  setInterval(refreshWifiStatus, 4000);
</script>
</body>
</html>
)rawliteral";

String controllerStatusJson() {
  bool warmup = (millis() - bootMs) <= MQ8_WARMUP_MS;
  String json = "{";
  json += "\"temp\":" + String(currentTempC, 2) + ",";
  json += "\"tempFault\":" + String(tempSensorFault ? "true" : "false") + ",";
  json += "\"waterOK\":" + String(waterOK ? "true" : "false") + ",";
  json += "\"levelReady\":" + String(waterLevelKnown ? "true" : "false") + ",";
  json += "\"h2\":" + String(currentH2ppm, 1) + ",";
  json += "\"r0\":" + String(mq8_R0, 3) + ",";
  json += "\"rCell\":" + String(relayCellState ? "true" : "false") + ",";
  json += "\"rP1\":" + String(relayPump1State ? "true" : "false") + ",";
  json += "\"rP2\":" + String(relayPump2State ? "true" : "false") + ",";
  json += "\"autoRefill\":" + String(autoRefillEnabled ? "true" : "false") + ",";
  json += "\"emergency\":" + String(emergencyLatched ? "true" : "false") + ",";
  json += "\"warmup\":" + String(warmup ? "true" : "false") + ",";
  json += "\"gasWarning\":false,";
  json += "\"fault\":\"" + faultReason + "\"";
  json += ",\"tankAdc\":" + String(tankAdc);
  json += ",\"volt\":" + String(cellVoltageV, 2);
  json += ",\"curr\":" + String(cellCurrentA, 2);
  json += ",\"power\":" + String(cellPowerW, 2);
  json += ",\"tankValveEnabled\":" + String(TANK_VALVE_ENABLED ? "true" : "false");
  json += ",\"tankValveOpen\":" + String(relayValveState ? "true" : "false");
  json += ",\"tankValveTimeout\":" + String(tankRefill.timedOut() ? "true" : "false");
  json += ",\"p1Manual\":" + String(pump1Manual ? "true" : "false");
  json += ",\"p2Manual\":" + String(pump2Manual ? "true" : "false");
  json += ",\"valveManual\":" + String(valveManual ? "true" : "false");
  {
    const uint32_t now = millis();
    uint32_t p1Left = 0, p2Left = 0, vLeft = 0;
    if (pump1Manual && relayPump1State && now - pump1StartMs < MANUAL_PUMP1_MAX_RUN_MS)
      p1Left = (MANUAL_PUMP1_MAX_RUN_MS - (now - pump1StartMs)) / 1000;
    if (pump2Manual && relayPump2State && now - pump2ManualStartMs < MANUAL_PUMP2_MAX_RUN_MS)
      p2Left = (MANUAL_PUMP2_MAX_RUN_MS - (now - pump2ManualStartMs)) / 1000;
    if (valveManual && relayValveState && now - valveManualStartMs < MANUAL_VALVE_MAX_OPEN_MS)
      vLeft = (MANUAL_VALVE_MAX_OPEN_MS - (now - valveManualStartMs)) / 1000;
    json += ",\"p1Left\":" + String(p1Left);
    json += ",\"p2Left\":" + String(p2Left);
    json += ",\"valveLeft\":" + String(vLeft);
  }
  json += "}";
  return json;
}

void setPumpMode(int id, bool manual) {
  if (id == 1) {
    pump1Manual = manual;
    pump1ManualOn = false;
  } else {
    pump2Manual = manual;
    pump2ManualOn = false;
    if (!manual) {
      relayPump2State = relayCellState;
      pump2PhaseStartMs = millis();
    }
  }
  evaluateSafetyAndOutputs();
}

String setPumpManual(int id, bool on) {
  if ((id == 1 && !pump1Manual) || (id == 2 && !pump2Manual)) return "Switch the pump to Manual first";
  if (on && emergencyLatched) return "Reset the emergency alarm first";
  if (on && id == 1 && MANUAL_PUMP1_STOP_WHEN_FULL && waterLevelKnown && waterOK)
    return "Water level already reads OK";
  if (id == 1) pump1ManualOn = on; else pump2ManualOn = on;
  evaluateSafetyAndOutputs();
  return "";
}

void setValveMode(bool manual) {
  valveManual = manual;
  valveManualOn = false;
  evaluateSafetyAndOutputs();
}

String setValveManual(bool on) {
  if (!valveManual) return "Switch the valve to Manual first";
  if (!TANK_VALVE_ENABLED) return "Tank valve is disabled";
  if (on && emergencyLatched) return "Reset the emergency alarm first";
  valveManualOn = on;
  evaluateSafetyAndOutputs();
  return "";
}

void toggleManualPump1() {
  manualPump1 = cellRequested && waterLevelKnown && !waterOK && !thermalPaused &&
                !emergencyLatched && !pump1TimeoutFault && !manualPump1;
}

void resetControllerAlarm() {
  emergencyLatched = false;
  pump1TimeoutFault = false;
  tankRefill.resetTimeout();
  faultReason = "OK";
  setCellRequested(false);
}

void handleCloudCommand() {
  if (!cloudCommands || !cloudAcks) return;
  CloudCommand command;
  if (xQueueReceive(cloudCommands, &command, 0) != pdTRUE) return;

  CloudAck ack{};
  memcpy(ack.id, command.id, sizeof ack.id);
  if (cloudCommandFresh(command.issuedAt)) {
    ack.accepted = true;
    switch (command.operation) {
      case CloudOp::Start:
        ack.accepted = command.issuedAt > lastStopAt &&
                       !emergencyLatched && !pump1TimeoutFault && !thermalPaused &&
                       !tempSensorFault && waterLevelKnown;
        if (ack.accepted) setCellRequested(true);
        break;
      case CloudOp::Stop:
        setCellRequested(false);
        break;
      case CloudOp::Refill:
        ack.accepted = cellRequested && waterLevelKnown && !waterOK && !thermalPaused &&
                       !emergencyLatched && !pump1TimeoutFault;
        if (ack.accepted) toggleManualPump1();
        break;
      case CloudOp::AutoRefill:
        autoRefillEnabled = !autoRefillEnabled;
        break;
      case CloudOp::Calibrate:
        ack.accepted = !cellRequested && !relayCellState && !emergencyLatched &&
                       millis() - bootMs > MQ8_WARMUP_MS && calibrateMQ8CleanAir();
        break;
      case CloudOp::Reset:
        resetControllerAlarm();
        ack.accepted = !emergencyLatched;
        break;
      case CloudOp::P1Auto:
        setPumpMode(1, false);
        break;
      case CloudOp::P1Manual:
        setPumpMode(1, true);
        break;
      case CloudOp::P1Start:
        ack.accepted = setPumpManual(1, true).isEmpty();
        break;
      case CloudOp::P1Stop:
        ack.accepted = setPumpManual(1, false).isEmpty();
        break;
      case CloudOp::P2Auto:
        setPumpMode(2, false);
        break;
      case CloudOp::P2Manual:
        setPumpMode(2, true);
        break;
      case CloudOp::P2Start:
        ack.accepted = setPumpManual(2, true).isEmpty();
        break;
      case CloudOp::P2Stop:
        ack.accepted = setPumpManual(2, false).isEmpty();
        break;
      case CloudOp::ValveAuto:
        setValveMode(false);
        break;
      case CloudOp::ValveManual:
        setValveMode(true);
        break;
      case CloudOp::ValveOpen:
        ack.accepted = setValveManual(true).isEmpty();
        break;
      case CloudOp::ValveClose:
        ack.accepted = setValveManual(false).isEmpty();
        break;
      default:
        ack.accepted = false;
        break;
    }
  }
  xQueueOverwrite(cloudAcks, &ack);
}

void setupWebRoutes() {
  server.on("/", []() { server.send_P(200, "text/html; charset=utf-8", INDEX_HTML); });

  server.on("/api/status", []() {
    server.send(200, "application/json", controllerStatusJson());
  });

  server.on("/api/cell", []() {
    setCellRequested(server.arg("on") == "1");
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/toggle", []() {
    String dev = server.arg("dev");
    if (dev == "p1") {
      toggleManualPump1();
    } else if (dev == "autorefill") {
      autoRefillEnabled = !autoRefillEnabled;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/pump", []() {
    int id = server.arg("id").toInt();
    if (id != 1 && id != 2) { server.send(400, "text/plain", "Invalid pump id"); return; }
    if (server.hasArg("mode")) {
      setPumpMode(id, server.arg("mode") == "manual");
      server.send(200, "text/plain", "OK");
      return;
    }
    if (server.hasArg("on")) {
      String err = setPumpManual(id, server.arg("on") == "1");
      if (err.length()) { server.send(409, "text/plain", err); return; }
      server.send(200, "text/plain", "OK");
      return;
    }
    server.send(400, "text/plain", "Missing mode or on");
  });

  server.on("/api/valve", []() {
    if (server.hasArg("mode")) {
      setValveMode(server.arg("mode") == "manual");
      server.send(200, "text/plain", "OK");
      return;
    }
    if (server.hasArg("on")) {
      String err = setValveManual(server.arg("on") == "1");
      if (err.length()) { server.send(409, "text/plain", err); return; }
      server.send(200, "text/plain", "OK");
      return;
    }
    server.send(400, "text/plain", "Missing mode or on");
  });

  server.on("/api/cal_mq8", []() {
    bool ok = calibrateMQ8CleanAir();
    server.send(200, "text/plain", ok ? "CALIBRATED" : "FAIL");
  });

  server.on("/api/reset", []() {
    resetControllerAlarm();
    server.send(200, "text/plain", "RESET");
  });

  server.on("/api/history", []() {
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "application/json", "");
    String hdr = "{\"nowUp\":" + String(millis() / 1000) + ",\"rows\":[";
    server.sendContent(hdr);
    for (uint16_t k = 0; k < localLogCount; k++) {
      const LocalLogEntry &e = localLog[(localLogHead + k) % LOCAL_LOG_MAX];
      char row[140];
      snprintf(row, sizeof row,
               "%s{\"s\":%u,\"up\":%lu,\"ts\":%lu,\"temp\":%.2f,\"v\":%.2f,\"i\":%.2f,\"h2\":%u,\"tank\":%u,\"f\":%u}",
               (k > 0 ? "," : ""),
               (unsigned)e.session,
               (unsigned long)e.uptimeSec,
               (unsigned long)e.epochSec,
               e.tempC, e.voltV, e.currA,
               (unsigned)e.h2Ppm, (unsigned)e.tankAdc, (unsigned)e.flags);
      server.sendContent(row);
    }
    server.sendContent("]}");
    server.sendContent("");
  });

  server.on("/api/history_clear", []() {
    localLogHead = 0;
    localLogCount = 0;
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/wifi_status", []() {
    JsonDocument doc;
    doc["ssid"] = savedWifiSsid;
    doc["connected"] = (WiFi.status() == WL_CONNECTED);
    doc["ip"] = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "";
    doc["ntp"] = (time(nullptr) >= 1700000000);
    String out;
    serializeJson(doc, out);
    server.send(200, "application/json", out);
  });

  server.on("/api/wifi", HTTP_POST, []() {
    String ssid = server.arg("ssid");
    String pass = server.arg("pass");
    ssid.trim();
    if (!ssid.length() || ssid.length() > 64) {
      server.send(400, "text/plain", "Invalid SSID");
      return;
    }
    savedWifiSsid = ssid;
    savedWifiPass = pass;
    prefs.begin("elec", false);
    prefs.putString("wifi_ssid", savedWifiSsid);
    prefs.putString("wifi_pass", savedWifiPass);
    prefs.end();
    Serial.printf(">> Wi-Fi updated from Local AP: SSID='%s' -> reconnecting...\n", savedWifiSsid.c_str());
    reconnectCloudWifi(savedWifiSsid.c_str(), savedWifiPass.c_str());
    server.send(200, "text/plain", "OK");
  });

  server.begin();
}

// ======================= 8. SETUP & LOOP =======================
void setup() {
  initRelaysSafe();

  Serial.begin(115200);
  delay(300);
  bootMs = millis();

  // Load saved MQ-8 R0 and Wi-Fi credentials from flash
  prefs.begin("elec", true);
  mq8_R0 = prefs.getFloat("mq8_r0", 10.0);
  savedWifiSsid = prefs.getString("wifi_ssid", "");
  savedWifiPass = prefs.getString("wifi_pass", "");
  prefs.end();
  if (!savedWifiSsid.length()) {
    savedWifiSsid = WIFI_SSID;
    savedWifiPass = WIFI_PASSWORD;
  }

  thermoCouple.begin();
  pinMode(PIN_LEVEL, INPUT_PULLUP);
  rawLevelLast = (digitalRead(PIN_LEVEL) == LOW);
  levelChangeMs = millis();
  analogReadResolution(12);
  pinMode(TANK_SENSOR_PIN, INPUT);
  pinMode(PIN_VOLTAGE_SENSOR, INPUT);
  pinMode(PIN_CURRENT_SENSOR, INPUT);
  analogSetPinAttenuation(TANK_SENSOR_PIN, ADC_11db);
  analogSetPinAttenuation(PIN_MQ8_AO, ADC_11db);
  analogSetPinAttenuation(PIN_VOLTAGE_SENSOR, ADC_11db);
  analogSetPinAttenuation(PIN_CURRENT_SENSOR, ADC_11db);
  calibrateACS712Zero();

  const bool localApEnabled = strlen(LOCAL_AP_PASSWORD) >= 12 &&
                              strcmp(LOCAL_AP_PASSWORD, "CHANGE_ME") != 0;
  WiFi.mode(localApEnabled ? WIFI_AP_STA : WIFI_STA);
  if (localApEnabled && WiFi.softAP(AP_SSID, LOCAL_AP_PASSWORD)) {
    setupWebRoutes();
    Serial.println("Local dashboard ready at http://192.168.4.1");
  }
  startCloudLink(savedWifiSsid.c_str(), savedWifiPass.c_str());

  Serial.printf("Loaded MQ8_R0 = %.4f\n", mq8_R0);
  Serial.println("Serial Cmds: 's'=Start/Stop Cell | 'c'=Calibrate MQ-8 | 'r'=Reset Alarm");
}

void handleSerial() {
  if (!Serial.available()) return;
  char cmd = Serial.read();
  if (cmd == 's' || cmd == 'S') {
    setCellRequested(!cellRequested);
    Serial.printf(">> Cell Requested: %s\n", cellRequested ? "ON" : "OFF");
  } else if (cmd == 'c' || cmd == 'C') {
    calibrateMQ8CleanAir();
  } else if (cmd == 'r' || cmd == 'R') {
    resetControllerAlarm();
    Serial.println(">> Alarm RESET.");
  }
}

uint32_t lastReadMs = 0;

void loop() {
  server.handleClient();
  handleSerial();

  if (millis() - lastReadMs >= 500) {
    lastReadMs = millis();
    updateTemperature();
    updateWaterLevel();
    sampleTankLevel();
    updateMQ8();
    updateVoltageAndCurrent();
    evaluateSafetyAndOutputs();
    recordLocalLogIfNeeded();
    handleCloudCommand();
    if (cloudSnapshots) {
      const String status = controllerStatusJson();
      CloudSnapshot snapshot{};
      if (status.length() < sizeof snapshot.json) {
        status.toCharArray(snapshot.json, sizeof snapshot.json);
        xQueueOverwrite(cloudSnapshots, &snapshot);
      }
    }

    static int printDiv = 0;
    if (++printDiv >= 2) { // Print to Serial every 1s
      printDiv = 0;
      Serial.printf("T:%.1fC | Water:%s | V:%.2fV(%.0fmV) I:%.2fA(%.0fmV) P:%.1fW | H2:%.0fppm | Tank:%d Valve:%s | Cell:%s P1:%s P2:%s | %s\n",
                    currentTempC,
                    waterLevelKnown ? (waterOK ? "OK" : "LOW") : "PENDING",
                    cellVoltageV, rawPinV_mV, cellCurrentA, rawPinI_mV, cellPowerW,
                    currentH2ppm,
                    tankAdc, tankRefill.timedOut() ? "TIMEOUT" : (tankRefill.opened() ? "OPEN" : "CLOSED"),
                    relayCellState ? "ON" : "OFF",
                    relayPump1State ? "ON" : "OFF",
                    relayPump2State ? "ON" : "OFF",
                    faultReason.c_str());
    }
  }
}
