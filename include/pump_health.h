#pragma once

// Three checks on the pump and the line that catch a failing part before it matters, from what
// the board already measures (line pressure and pump current). They only warn (trouble codes);
// the pump's latched faults stay with pump_guard.h. Pure logic with no Arduino calls, tested on
// a PC (test/test_pcb).
//
//   Key-on check   Shortly after power-up, engine stopped: the pump runs flat out for at most
//                  kKeyOnMaxMs with the solenoid valve SHUT (nothing sprays) and the line
//                  pressure must reach the target. No pressure: a dead pump, an empty tank or
//                  line, a pump wire off. Stops early once the target is reached, and well
//                  inside pump_guard's own 1.5 s, so the check itself never latches a fault.
//   Hold check     Once the pump stops the valve shuts and should hold the line's pressure.
//                  Losing over half of it within kHoldMs, kHoldStrikes times running: the valve
//                  leaks (dribbles into the intake), a fitting leaks, or the pump's own check
//                  valve lets it back to the tank.
//   Current trend  The pump's usual current at full drive is learned once (kLearnMs of running)
//                  and kept; each drive's own average is then compared with it. kTrendShare
//                  more: a clogging filter or nozzle; that much less: a worn pump or air in the
//                  line. Relearned on request (a new pump or nozzle).
#include <math.h>
#include <stdint.h>

namespace pump_health {

// ---- Key-on check ----
constexpr uint32_t kKeyOnAfterMs = 2000;    // 12 V there this long first (the sensor supply settles)
constexpr uint32_t kKeyOnWindowMs = 60000;  // Only in the first minute after power-up
constexpr uint32_t kKeyOnMaxMs = 1200;      // Under pump_guard::kPressureRiseMs (1.5 s)
constexpr float kKeyOnDefaultPsi = 20.0f;   // Target without a minimum line pressure set

enum KeyOn : uint8_t { kKeyOnWaiting = 0, kKeyOnRunning = 1, kKeyOnPassed = 2, kKeyOnNoPressure = 3, kKeyOnSkipped = 4 };

inline const char *keyOnText(uint8_t r) {
  switch (r) {
  case kKeyOnWaiting: return "waiting";
  case kKeyOnRunning: return "running";
  case kKeyOnPassed: return "passed";
  case kKeyOnNoPressure: return "no pressure";
  default: return "not run";
  }
}

class KeyOnCheck {
public:
  struct Pass {
    uint32_t now{0};
    bool supplyOk{false};      // 12 V there (not USB alone)
    bool sensorReady{false};   // A line pressure sensor set up and reading
    bool allowed{false};       // Engine stopped, no fault or hold, tank not low, nothing else running
    bool pressureValid{false};
    float psi{0.0f};
    float targetPsi{0.0f};     // The minimum line pressure set (0: kKeyOnDefaultPsi)
  };
  // Each pass; true while the pump should run (with the valve shut).
  bool update(const Pass &p) {
    if (result_ != kKeyOnWaiting && result_ != kKeyOnRunning) return false;
    if (result_ == kKeyOnWaiting) {
      if (p.now >= kKeyOnWindowMs) { result_ = kKeyOnSkipped; return false; }
      if (!p.supplyOk) { supplySeen_ = false; return false; }
      if (!supplySeen_) { supplySeen_ = true; supplySinceMs_ = p.now; }
      if (p.now - supplySinceMs_ < kKeyOnAfterMs) return false;
      if (!p.sensorReady) { result_ = kKeyOnSkipped; return false; }   // Nothing to measure it with
      if (!p.allowed) return false;                                     // Waits (inside the minute)
      result_ = kKeyOnRunning;
      startMs_ = p.now;
      peakPsi_ = 0.0f;
    }
    // Running.
    if (!p.allowed || !p.supplyOk) { result_ = kKeyOnSkipped; return false; }   // Interrupted: no verdict
    const float target = p.targetPsi > 0.0f ? p.targetPsi : kKeyOnDefaultPsi;
    if (p.pressureValid && p.psi > peakPsi_) peakPsi_ = p.psi;
    if (p.pressureValid && p.psi >= target) { result_ = kKeyOnPassed; msTaken_ = p.now - startMs_; return false; }
    if (p.now - startMs_ >= kKeyOnMaxMs) { result_ = kKeyOnNoPressure; msTaken_ = p.now - startMs_; return false; }
    return true;
  }
  uint8_t result() const { return result_; }
  bool running() const { return result_ == kKeyOnRunning; }
  float peakPsi() const { return peakPsi_; }
  uint32_t msTaken() const { return msTaken_; }

private:
  uint8_t result_{kKeyOnWaiting};
  uint32_t supplySinceMs_{0};
  bool supplySeen_{false};
  uint32_t startMs_{0};
  uint32_t msTaken_{0};
  float peakPsi_{0.0f};
};

// ---- Hold check ----
constexpr uint32_t kHoldSettleMs = 300;     // After the stop: the pump spun down, the valve shut
constexpr uint32_t kHoldMs = 1500;          // Then this long
constexpr float kHoldMinPsi = 20.0f;        // Only from a real pressure
constexpr float kHoldLostShare = 0.5f;      // Over half gone: a leak
constexpr uint8_t kHoldStrikes = 3;         // Running, before the code (a single odd one is ignored)

class HoldCheck {
public:
  // Each pass. pumpOn: driven; valveOpen: the valve's state. Returns true when the leak code
  // should be present (set after kHoldStrikes leaks in a row, cleared by a good hold).
  bool update(uint32_t now, bool pumpOn, bool valveOpen, bool pressureValid, float psi) {
    if (pumpOn) { pumpWasOn_ = true; phase_ = kIdle; return leaking_; }
    if (pumpWasOn_) { pumpWasOn_ = false; phase_ = kSettling; stopMs_ = now; }
    if (valveOpen || !pressureValid) { phase_ = kIdle; return leaking_; }   // Valve open on the bench: not a hold
    if (phase_ == kSettling && now - stopMs_ >= kHoldSettleMs) {
      if (psi >= kHoldMinPsi) { startPsi_ = psi; phase_ = kHolding; } else phase_ = kIdle;
    } else if (phase_ == kHolding && now - stopMs_ >= kHoldSettleMs + kHoldMs) {
      phase_ = kIdle;
      lastStartPsi_ = startPsi_;
      lastEndPsi_ = psi;
      ++checks_;
      if (psi < startPsi_ * (1.0f - kHoldLostShare)) {
        if (strikes_ < 255) ++strikes_;
        if (strikes_ >= kHoldStrikes) leaking_ = true;
      } else {
        strikes_ = 0;
        leaking_ = false;
      }
    }
    return leaking_;
  }
  bool leaking() const { return leaking_; }
  uint32_t checks() const { return checks_; }
  float lastStartPsi() const { return lastStartPsi_; }
  float lastEndPsi() const { return lastEndPsi_; }

private:
  enum Phase : uint8_t { kIdle, kSettling, kHolding };
  uint8_t phase_{kIdle};
  bool pumpWasOn_{false};
  bool leaking_{false};
  uint8_t strikes_{0};
  uint32_t stopMs_{0};
  uint32_t checks_{0};
  float startPsi_{0.0f};
  float lastStartPsi_{-1.0f};
  float lastEndPsi_{-1.0f};
};

// ---- Current trend ----
constexpr uint32_t kSettleMs = 400;          // Past each run's start-up surge
constexpr uint32_t kLearnMs = 30000;         // Full-drive running to learn the usual current
constexpr uint32_t kCompareMs = 10000;       // Full-drive running in a drive before comparing
constexpr float kTrendShare = 0.30f;         // 30 % off the usual
constexpr float kMinUsualAmps = 0.5f;        // Under this the learned figure is not a pump's

enum Trend : uint8_t { kTrendOk = 0, kTrendHigh = 1, kTrendLow = 2 };

class CurrentTrend {
public:
  // usualAmps: the stored figure (0: none yet).
  void begin(float usualAmps) { usual_ = usualAmps >= kMinUsualAmps ? usualAmps : 0.0f; }
  // Each pass. Returns true once a new usual figure has been learned (to store).
  bool update(uint32_t now, float dutyPct, float amps) {
    const bool full = dutyPct >= 99.5f;
    if (full && !wasFull_) fullSinceMs_ = now;
    const uint32_t step = wasFull_ && full && now - lastMs_ < 1000 ? now - lastMs_ : 0;
    wasFull_ = full;
    lastMs_ = now;
    if (!full || now - fullSinceMs_ < kSettleMs) return false;
    fullMs_ += step;
    // A slow average (about 2 s of running) of this drive's full-drive current.
    average_ = samples_ == 0 ? amps : average_ + (amps - average_) * 0.01f;
    if (samples_ < 0xFFFF) ++samples_;
    if (usual_ == 0.0f && fullMs_ >= kLearnMs && average_ >= kMinUsualAmps) {
      usual_ = average_;
      return true;
    }
    if (usual_ > 0.0f && fullMs_ >= kCompareMs) {
      trend_ = average_ > usual_ * (1.0f + kTrendShare) ? kTrendHigh : average_ < usual_ * (1.0f - kTrendShare) ? kTrendLow : kTrendOk;
    }
    return false;
  }
  // Forget the usual figure: learned again from the next kLearnMs of running.
  void relearn() { usual_ = 0.0f; trend_ = kTrendOk; fullMs_ = 0; samples_ = 0; }
  float usual() const { return usual_; }
  float driveAverage() const { return samples_ ? average_ : 0.0f; }
  uint32_t fullMs() const { return fullMs_; }
  uint8_t trend() const { return trend_; }

private:
  float usual_{0.0f};
  float average_{0.0f};
  uint32_t fullSinceMs_{0};
  uint32_t lastMs_{0};
  uint32_t fullMs_{0};
  uint16_t samples_{0};
  uint8_t trend_{kTrendOk};
  bool wasFull_{false};
};

} // namespace pump_health
