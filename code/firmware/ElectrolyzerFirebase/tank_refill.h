 #pragma once

#include <stdint.h>

// GPIO 35 is the ADC input. GPIO 16 drives the tank solenoid valve relay.
constexpr int TANK_SENSOR_PIN = 35;
constexpr int TANK_VALVE_PIN = 16;
constexpr bool TANK_VALVE_ENABLED = true;
constexpr bool TANK_RELAY_ACTIVE_LOW = true;
constexpr int TANK_LOW_ADC = 500;
constexpr int TANK_FULL_ADC = 1400;
constexpr uint32_t TANK_VALVE_MAX_OPEN_MS = 0; // 0 = no fill timeout
constexpr uint32_t TANK_LOW_CONFIRM_MS = 1500;

static_assert(!TANK_VALVE_ENABLED ||
              (TANK_LOW_ADC >= 0 && TANK_LOW_ADC < TANK_FULL_ADC &&
               TANK_FULL_ADC <= 4095),
              "Set measured tank thresholds before enabling refill");

class TankRefill {
 public:
  TankRefill(int low, int full, uint32_t maxOpenMs)
      : low_(low), full_(full), maxOpenMs_(maxOpenMs) {}

  void update(uint32_t now, int reading, bool inhibited) {
    if (inhibited || timedOut_) {
      opened_ = false;
      lowTracking_ = false;
      return;
    }

    if (opened_) {
      if (reading >= full_) {
        opened_ = false;
      } else if (maxOpenMs_ > 0 && now - openedAt_ >= maxOpenMs_) {
        timedOut_ = true;
        opened_ = false;
      }
      return;
    }

    if (reading > low_) {
      lowTracking_ = false;
    } else if (!lowTracking_) {
      lowTracking_ = true;
      lowSince_ = now;
    } else if (now - lowSince_ >= TANK_LOW_CONFIRM_MS) {
      opened_ = true;
      openedAt_ = now;
      lowTracking_ = false;
    }
  }

  void resetTimeout() { timedOut_ = false; }
  bool opened() const { return opened_; }
  bool timedOut() const { return timedOut_; }

 private:
  int low_;
  int full_;
  uint32_t maxOpenMs_;
  uint32_t lowSince_ = 0;
  uint32_t openedAt_ = 0;
  bool lowTracking_ = false;
  bool opened_ = false;
  bool timedOut_ = false;
};
