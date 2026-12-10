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

const int PIN_MQ8_AO      = 34; // ADC1 (Safe with Wi-Fi)
const int PIN_LEVEL       = 27; // INPUT_PULLUP (LOW = Water OK, HIGH = Low Water / Disconnected)

// Active-LOW relay outputs
const int PIN_RELAY_CELL  = 25; // Relay 1: Electrolyzer Power
const int PIN_RELAY_PUMP1 = 32; // Relay 3: Peristaltic Pump 1 (Water Refill)
const int PIN_RELAY_PUMP2 = 33; // Relay 4: Peristaltic Pump 2 (Timed Cycle)

const bool RELAY_ACTIVE_LOW = true;

// ======================= 2. CALIBRATION & SAFETY LIMITS =======================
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
uint32_t bootMs         = 0;

// Control & Safety States
bool cellRequested      = false; // User wants cell ON (starts OFF for safety!)
bool autoRefillEnabled  = true;  // Auto-refill while a run is requested
bool manualPump1        = false;

bool emergencyLatched   = false;
bool thermalPaused      = false;
String faultReason      = "OK";

bool relayCellState     = false;
bool relayPump1State    = false;
bool relayPump2State    = false;

uint32_t pump1StartMs   = 0;
uint32_t pump2PhaseStartMs = 0;
bool pump1TimeoutFault  = false;
int tankAdc = -1;
TankRefill tankRefill(TANK_LOW_ADC, TANK_FULL_ADC, TANK_VALVE_MAX_OPEN_MS);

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
  const int pins[] = {PIN_RELAY_CELL, PIN_RELAY_PUMP1, PIN_RELAY_PUMP2};
  for (int pin : pins) {
    // Set OFF level BEFORE pinMode OUTPUT to prevent boot-time glitch!
    writeRelayPin(pin, false);
    pinMode(pin, OUTPUT);
    writeRelayPin(pin, false);
  }
}

// ======================= 5. SENSOR FUNCTIONS =======================
void updateTemperature() {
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
  if (mq8_Vao > 0.05 && mq8_Vao < 4.95) {
    mq8_Rs = MQ8_RL_KOHM * (5.0 - mq8_Vao) / mq8_Vao;
    float ratio = mq8_Rs / mq8_R0;
    currentH2ppm = (ratio > 0.01) ? pow(10.0, (log10(ratio) - 2.60) / -1.497) : 9999.0;
    if (currentH2ppm > 10000.0) currentH2ppm = 10000.0;
  } else {
    mq8_Rs = 999.0;
    currentH2ppm = 0.0;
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

// ======================= 6. CONTROL & SAFETY ENGINE =======================
void evaluateSafetyAndOutputs() {
  const uint32_t now = millis();
  const bool warmupDone = (now - bootMs) > MQ8_WARMUP_MS;
  const bool wasCellRunning = relayCellState;
  const bool refillNeeded = waterLevelKnown && !waterOK;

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

  // --- Relay 3: Pump 1 refills only while the confirmed level is low ---
  const bool refillAllowed = cellRequested && refillNeeded &&
                             !thermalPaused && !emergencyLatched && !pump1TimeoutFault;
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
      cellRequested = false;
    }
  }
  relayPump1State = wantPump1;

  // An active refill can keep a running cell on. Starting still requires water OK.
  const bool continuingDuringRefill = wasCellRunning && relayPump1State;
  relayCellState = cellRequested && waterLevelKnown &&
                   !thermalPaused && !emergencyLatched && !pump1TimeoutFault &&
                   (waterOK || continuingDuringRefill);

  if (!emergencyLatched) {
    if (pump1TimeoutFault) {
      faultReason = "PUMP1_REFILL_TIMEOUT (Check Water Tank)";
    } else if (thermalPaused) {
      faultReason = "THERMAL_PAUSE";
    } else if (!waterLevelKnown) {
      faultReason = "WATER_LEVEL_PENDING";
    } else if (relayPump1State) {
      faultReason = "REFILLING";
    } else {
      faultReason = waterOK ? "OK" : "LOW_WATER_INHIBIT";
    }
  }

  // --- Relay 4: Pump 2 cycles while the cell is energized ---
  if (!relayCellState) {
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

  // Tank supply follows its own sensor, independently of the cell Start/Stop.
  tankRefill.update(now, tankAdc, !TANK_VALVE_ENABLED || tankAdc < 0 || emergencyLatched);
  writeTankValve(tankRefill.opened());

  // --- Apply to Hardware Pins ---
  writeRelayPin(PIN_RELAY_CELL,  relayCellState);
  writeRelayPin(PIN_RELAY_PUMP1, relayPump1State);
  writeRelayPin(PIN_RELAY_PUMP2, relayPump2State);
}

int64_t lastStopAt = 0;

void setCellRequested(bool requested) {
  cellRequested = requested;
  if (!requested) {
    lastStopAt = cloudClockMs();
    evaluateSafetyAndOutputs();
  }
}

// ======================= 7. WEB DASHBOARD (HTML + API) =======================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="ar" dir="rtl">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>لوحة تحكم الإلكتروليزر</title>
  <style>
    :root {
      color-scheme: light;
      --ink: #162e39;
      --muted: #4a626a;
      --line: #cedbd8;
      --paper: #f0f4ef;
      --white: #fff;
      --teal: #006554;
      --red: #ac2924;
    }
    * { box-sizing: border-box; }
    body { margin: 0; background: var(--paper); color: var(--ink); font-family: system-ui, Tahoma, sans-serif; }
    main { width: min(100% - 28px, 660px); margin: 18px auto 36px; }
    header { background: var(--ink); color: var(--white); border-radius: 22px; padding: clamp(18px, 5vw, 30px); }
    .top { display: flex; justify-content: space-between; align-items: center; gap: 8px; flex-wrap: wrap; }
    h1 { margin: 20px 0 14px; font-size: clamp(25px, 6vw, 39px); line-height: 1.25; }
    h2 { margin: 0 0 10px; font-size: 1.05rem; }
    .device { color: #acddd1; font: 700 .83rem ui-monospace, monospace; }
    .link { display: inline-flex; align-items: center; gap: 6px; border: 1px solid #6c8a90; padding: 5px 10px; border-radius: 30px; font-size: .79rem; }
    .link::before { content: ""; width: 7px; height: 7px; background: #f7c77a; border-radius: 50%; }
    .link[data-online="true"]::before { background: #66e8be; }
    .banner { margin: 0; padding: 10px 12px; border-radius: 10px; background: #2c4651; overflow-wrap: anywhere; }
    .banner[data-kind="ok"] { background: #0b554b; }
    .banner[data-kind="warn"] { background: #ffe2a5; color: #462c04; }
    .banner[data-kind="error"] { background: #ffd9d3; color: #751d18; }
    section { margin-top: 20px; }
    .meters { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 8px; }
    .meter, .panel { background: var(--white); border: 1px solid var(--line); border-radius: 14px; }
    .meter { padding: 12px; min-height: 96px; }
    .meter span { color: var(--muted); font-size: .82rem; display: block; }
    .meter strong { display: block; margin-top: 9px; font-size: clamp(1rem, 4.8vw, 1.65rem); font-variant-numeric: tabular-nums; }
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
    .row button[data-on="true"], .pump-state[data-on="true"] { background: #e0f4eb; color: #005a46; }
    .pump-state { border-radius: 10px; padding: 8px 10px; background: var(--paper); }
    .feedback { color: var(--muted); font-size: .88rem; margin: 8px 0 0; }
    .feedback:empty { display: none; }
  </style>
</head>
<body>
<main>
  <header>
    <div class="top">
      <span class="device" dir="ltr">ESP32</span>
      <span class="link" id="connection">جارٍ الاتصال</span>
    </div>
    <h1>لوحة تحكم الإلكتروليزر</h1>
    <p class="banner" id="banner" role="status">في انتظار قراءات الحساسات</p>
  </header>

  <section aria-labelledby="readings">
    <h2 id="readings">القراءات</h2>
    <div class="meters">
      <div class="meter"><span>درجة الحرارة</span><strong id="temp" dir="auto">—</strong></div>
      <div class="meter"><span>مستوى المياه</span><strong id="level">—</strong></div>
      <div class="meter"><span>الهيدروجين · MQ-8</span><strong id="h2" dir="ltr" style="text-align:right">—</strong></div>
      <div class="meter"><span>معايرة المقاومة · R0</span><strong id="r0" dir="ltr" style="text-align:right">—</strong></div>
      <div class="meter"><span>قراءة حساس خزان التغذية</span><strong id="tank-adc" dir="ltr" style="text-align:right">—</strong></div>
      <div class="meter"><span>صمام تغذية الخزان</span><strong id="tank-valve">—</strong></div>
    </div>
  </section>

  <section aria-labelledby="cell-heading">
    <h2 id="cell-heading">الخلية</h2>
    <div class="panel">
      <div class="row"><span>حالة ريليه الخلية</span><strong id="cell">—</strong></div>
      <div class="actions">
        <button type="button" class="start" data-command="/api/cell?on=1">تشغيل الخلية</button>
        <button type="button" class="stop" data-command="/api/cell?on=0">إيقاف الخلية</button>
      </div>
    </div>
  </section>

  <section aria-labelledby="aux-heading">
    <h2 id="aux-heading">المضخات</h2>
    <div class="panel">
      <div class="row"><span id="auto-label">التعبئة التلقائية</span><button type="button" id="auto" aria-labelledby="auto-label auto" data-command="/api/toggle?dev=autorefill">—</button></div>
      <div class="row"><span id="p1-label">المضخة ١</span><button type="button" id="p1" aria-labelledby="p1-label p1" data-command="/api/toggle?dev=p1">—</button></div>
      <div class="row"><span>المضخة ٢ · تشغيل دوري</span><strong class="pump-state" id="p2">—</strong></div>
    </div>
  </section>

  <section aria-labelledby="service-heading">
    <h2 id="service-heading">الصيانة والإنذارات</h2>
    <div class="actions">
      <button type="button" data-command="/api/cal_mq8">معايرة MQ-8</button>
      <button type="button" data-command="/api/reset">إعادة ضبط الإنذار</button>
    </div>
    <p id="feedback" class="feedback" role="status"></p>
  </section>
</main>
<script>
  const el = id => document.getElementById(id);
  const onOff = on => on ? 'تشغيل' : 'إيقاف';
  const faultLabels = {
    'TEMP_SENSOR_FAULT (Check MAX6675)': 'عطل في حساس الحرارة MAX6675',
    'THERMAL_PAUSE': 'توقف مؤقت حتى تنخفض درجة الحرارة',
    'H2_GAS_LEAK_CRITICAL (>= 1500 ppm)': 'ارتفاع قراءة الهيدروجين',
    'WATER_LEVEL_PENDING': 'جارٍ تأكيد مستوى المياه',
    'LOW_WATER_INHIBIT': 'مستوى المياه منخفض',
    'REFILLING': 'جارٍ تعبئة المياه من الخزان',
    'PUMP1_REFILL_TIMEOUT (Check Water Tank)': 'انتهت مهلة التعبئة. افحص خزان التغذية'
  };

  function setToggle(id, on) {
    el(id).textContent = onOff(on);
    el(id).dataset.on = on;
  }

  function render(data) {
    el('tank-adc').textContent = Number.isInteger(data.tankAdc) && data.tankAdc >= 0 ? data.tankAdc : '—';
    el('tank-valve').textContent = data.tankValveTimeout ? 'انتهت مهلة الملء'
      : !data.tankValveEnabled ? 'معطل'
      : data.tankValveOpen ? 'مفتوح' : 'مغلق';
    el('temp').textContent = data.tempFault ? 'عطل الحساس' : data.temp.toFixed(1) + ' °C';
    el('level').textContent = data.levelReady
      ? (data.waterOK ? 'المستوى مناسب' : 'المستوى منخفض')
      : 'جارٍ التحقق';
    el('h2').textContent = Math.round(data.h2) + ' ppm';
    el('r0').textContent = data.r0.toFixed(2) + ' kΩ';
    el('cell').textContent = onOff(data.rCell);
    setToggle('auto', data.autoRefill);
    setToggle('p1', data.rP1);
    setToggle('p2', data.rP2);

    const banner = el('banner');
    const fault = faultLabels[data.fault] || data.fault;
    if (data.emergency) {
      banner.dataset.kind = 'error';
      banner.textContent = 'إيقاف طوارئ · ' + fault;
    } else if (data.fault !== 'OK' || data.gasWarning || data.warmup) {
      banner.dataset.kind = 'warn';
      if (data.fault !== 'OK') banner.textContent = fault;
      else if (data.gasWarning) banner.textContent = 'تنبيه · ارتفاع قراءة الهيدروجين';
      else banner.textContent = 'حساس الهيدروجين في مرحلة التسخين';
    } else {
      banner.dataset.kind = 'ok';
      banner.textContent = 'لا توجد إنذارات نشطة';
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
      el('connection').textContent = 'متصل';
      el('connection').dataset.online = 'true';
    } catch (error) {
      el('connection').textContent = 'الاتصال منقطع';
      el('connection').dataset.online = 'false';
      el('banner').dataset.kind = 'warn';
      el('banner').textContent = 'تعذّر تحديث القراءات';
    } finally {
      polling = false;
    }
  }

  async function sendCommand(button) {
    const url = button.dataset.command;
    const calibrating = url === '/api/cal_mq8';
    if (calibrating && !confirm('تأكد أن حساس MQ-8 في هواء نقي وجاهز للمعايرة. هل تريد المتابعة؟')) return;

    button.disabled = true;
    el('feedback').textContent = '';
    try {
      const response = await fetch(url, {cache: 'no-store'});
      if (!response.ok || (calibrating && (await response.text()) !== 'CALIBRATED')) {
        throw new Error();
      }
      if (calibrating) el('feedback').textContent = 'تم حفظ معايرة MQ-8';
    } catch (error) {
      el('feedback').textContent = calibrating ? 'تعذّرت معايرة MQ-8' : 'تعذّر إرسال الأمر';
    } finally {
      button.disabled = false;
      poll();
    }
  }

  document.querySelectorAll('[data-command]').forEach(button => {
    button.addEventListener('click', () => sendCommand(button));
  });
  poll();
  setInterval(poll, 1000);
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
  json += ",\"tankValveEnabled\":" + String(TANK_VALVE_ENABLED ? "true" : "false");
  json += ",\"tankValveOpen\":" + String(tankRefill.opened() ? "true" : "false");
  json += ",\"tankValveTimeout\":" + String(tankRefill.timedOut() ? "true" : "false");
  json += "}";
  return json;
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

  server.on("/api/cal_mq8", []() {
    bool ok = calibrateMQ8CleanAir();
    server.send(200, "text/plain", ok ? "CALIBRATED" : "FAIL");
  });

  server.on("/api/reset", []() {
    resetControllerAlarm();
    server.send(200, "text/plain", "RESET");
  });

  server.begin();
}

// ======================= 8. SETUP & LOOP =======================
void setup() {
  initRelaysSafe();

  Serial.begin(115200);
  delay(300);
  bootMs = millis();

  // Load saved MQ-8 R0 from flash
  prefs.begin("elec", true);
  mq8_R0 = prefs.getFloat("mq8_r0", 10.0);
  prefs.end();

  thermoCouple.begin();
  pinMode(PIN_LEVEL, INPUT_PULLUP);
  rawLevelLast = (digitalRead(PIN_LEVEL) == LOW);
  levelChangeMs = millis();
  analogReadResolution(12);
  pinMode(TANK_SENSOR_PIN, INPUT);
  analogSetPinAttenuation(TANK_SENSOR_PIN, ADC_11db);
  analogSetPinAttenuation(PIN_MQ8_AO, ADC_11db);

  const bool localApEnabled = strlen(LOCAL_AP_PASSWORD) >= 12 &&
                              strcmp(LOCAL_AP_PASSWORD, "CHANGE_ME") != 0;
  WiFi.mode(localApEnabled ? WIFI_AP_STA : WIFI_STA);
  if (localApEnabled && WiFi.softAP(AP_SSID, LOCAL_AP_PASSWORD)) {
    setupWebRoutes();
    Serial.println("Local dashboard ready at http://192.168.4.1");
  }
  startCloudLink();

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
    evaluateSafetyAndOutputs();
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
      Serial.printf("T:%.1fC | Water:%s | H2:%.0fppm (V=%.2f) | Tank ADC:%d Valve:%s | Cell:%s P1:%s P2:%s | %s\n",
                    currentTempC,
                    waterLevelKnown ? (waterOK ? "OK" : "LOW") : "PENDING",
                    currentH2ppm, mq8_Vao,
                    tankAdc, tankRefill.timedOut() ? "TIMEOUT" : (tankRefill.opened() ? "OPEN" : "CLOSED"),
                    relayCellState ? "ON" : "OFF",
                    relayPump1State ? "ON" : "OFF",
                    relayPump2State ? "ON" : "OFF",
                    faultReason.c_str());
    }
  }
}
