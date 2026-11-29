/*
Rebelia-Robotic-Firmware is the control software for the Rebelia Robotic Hand, a robotic end-effector device (see https://www.robotgarage.org).

The Copyright Notice
Copyright (C)  2023 Vittorio Lumare

The License Notices
    This file is part of Rebelia-Robotic-Firmware.

    Rebelia-Robotic-Firmware is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.

    Rebelia-Robotic-Firmware is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.

    You should have received a copy of the GNU General Public License along with Rebelia-Hand-Firmware. If not, see <https://www.gnu.org/licenses/>.
*/

/*
Build environment used for the CE-assessed firmware:
  Arduino IDE, board package "esp32" by Espressif Systems 3.3.12 (do not update without re-testing).

Command channels: Bluetooth Classic SPP and USB serial (921600), one command per line.
  Each channel has its own session: until "AUTH <password>" succeeds no other command is accepted.
  After power-on the hand does not move until it receives CALIBRATE (no automatic restart).
  Normal commands:   CALIBRATE | TELEMETRY ON|OFF | POWER | BAR | MONKEY | PINCH1 | PINCH2 | <0..100> | ROS a b c d e
                     FI|FM|FR|FT|RT <0..100> | INFO <1..5> | POS | STOPONHIT [ON|OFF] | CONTROL
                     LOGOUT | SETPASS <old> <new> | PAIRING | UNPAIR ALL | SERVICE ON | HELP
  Service commands (only after SERVICE ON):
                     INSTALL | TEST | CALIBRATE | SETCENTER <1..5> | SETPINCH <-40..40>
                     LIM <1..5> <0..1000> | HOLD <0..1000> (test, not saved) | CYCLE <s> <n> [servo] (test) | CYCLE LOG | TLOG <min> / TLOG SHOW / TLOG OFF | KTEST <1..5> <start> <step> <steps> | MOVE <1..5> <0..4095> | SUPPLY [<preset>] | SERVICE OFF
  Power presets (SUPPLY): torque limits that keep the supply current within a budget,
  stored in the hand and applied at start-up. Built in: 5A (default), 1A.
  Every other line is rejected with "ERR" and causes no motion.
Factory provisioning, USB serial only: FACTORY STATUS | FACTORY PROVISION <serial> <L|R> <password>
  (once per device; the password cannot be read back. Until provisioned, Bluetooth stays off.)
*/

#include <SCServo.h>
#include <BluetoothSerial.h>
#include "fingers_controller.h"
#include "security.h"
#include <Preferences.h>

#define S_RXD 18
#define S_TXD 19
#define DEBUG false

static const size_t MAX_LINE_LEN = 64;

BluetoothSerial SerialBT;
SMS_STS st;
FingersController fc(&SerialBT);

/// Pings servo IDs 0..5 and prints which answer (debug, not called).
void servoIdDiscovery() {
  SerialBT.println("Servo ID Discovery");
  for (int i = 0; i <= 5; i++) {
    int ID = st.Ping(i);
    if (ID != -1) {
      SerialBT.print("Servo ID:");
      SerialBT.println(ID, DEC);
      delay(100);
    } else {
      SerialBT.print("Servo ID:");
      SerialBT.print(ID, DEC);
      SerialBT.println(" ERROR!");
      delay(2000);
    }
  }
}

/// Start-up: loads provisioning; if not provisioned only USB FACTORY commands work (no Bluetooth, no motion). Otherwise starts secured Bluetooth, sets hand side (L/R) and power preset. The hand does not move until CALIBRATE.
void setup() {
  Serial.begin(921600);
  Serial.setTimeout(50);

  HandSecurity::loadProvisioning();
  if (HandSecurity::isProvisioned()) {
    // Bluetooth: Wi-Fi is never initialised; BLE is released (unused interface).
    HandSecurity::preBeginBluetooth(SerialBT);
    SerialBT.begin(HandSecurity::deviceName(), false, true);
    SerialBT.setTimeout(50);
    Serial.printf("%s started.\n", HandSecurity::deviceName().c_str());
  } else {
    // Not provisioned: no radio, no calibration, no motion. Only FACTORY commands
    // on USB are served (see loop), so provisioning works even without 12 V.
    Serial.println("Bluetooth off.");
    printProvisioningHelp(Serial);
    return;
  }

  // Hand side from the model stored at provisioning (L = left, R = right)
  if (HandSecurity::model() == "R") {
    fc.setHandSide(FingersController::HandSide::RightSide);
  } else {
    fc.setHandSide(FingersController::HandSide::LeftSide);
    if (HandSecurity::model() != "L") Serial.println("WARNING: model not provisioned, assuming left hand (L)");
  }

  // Power preset (torque limits for the available supply current)
  String preset = loadPowerPreset();
  if (!fc.setPowerPreset(preset)) {
    Serial.printf("WARNING: unknown power preset %s, using 5A\n", preset.c_str());
    fc.setPowerPreset("5A");
  }
  Serial.printf("Power preset: %s\n", fc.powerPresetName());
  fc.setStopOnLoadHit(loadStopOnLoadHit());
  markLogsStoppedByReset();

  // No movement at power-on (Machinery Directive Annex I 1.2.3 / 1.2.6): the hand
  // stays still until it receives CALIBRATE from an authenticated client.
  fc.setOutput(&Serial);
  Serial.println("Hand ready, NOT CALIBRATED: send AUTH <password>, then CALIBRATE.");
}

FingersController::GraspType g_grasp_type = FingersController::GraspType::MONKEY;
FingersController::GraspType g_new_grasp_type = g_grasp_type;
int g_closurePercent = 0;
int g_newClosurePercent = 0;
bool g_preparation = true;
bool g_closure = false;
bool g_serviceMode = false;
bool g_calibrated = false;  ///< false after every power-on: no motion until CALIBRATE
// Telemetry (ROSPOS, ROSLOAD, ...) per channel; TELEMETRY OFF/ON, back ON at every new connection.
bool g_telemetryBt = true;
bool g_telemetryUsb = true;

/// Main state: Control (grasps move), TendonInstall (INSTALL, runs once), Testing (TEST, does nothing), DoNothing. CONTROL, SERVICE OFF and CALIBRATE return to Control.
enum class FSM {
  Control,
  TendonInstall,
  Testing,
  DoNothing
};
FSM gFsmState = FSM::Control;

/// CALIBRATE: runs FingersController::calibrateHand(), marks the hand calibrated, returns to FSM::Control and moves to the selected grasp's start pose.
void doCalibrate() {
  reply("OK CALIBRATE: calibrating, keep clear of the fingers");
  fc.calibrateHand();
  g_calibrated = true;
  gFsmState = FSM::Control;  // back to control after INSTALL / TEST (decided 29/11)
  g_preparation = true;  // then move to the selected grasp's start position
  reply("OK CALIBRATED");
}

/// Replies ERR NOT CALIBRATED and returns true if the hand is not calibrated (motion commands call it first).
bool refuseIfNotCalibrated() {
  if (g_calibrated) return false;
  reply("ERR NOT CALIBRATED: send CALIBRATE first");
  return true;
}

/// Replies ERR HOT and returns true if @p closing and a servo is above the warning temperature. Opening is always allowed.
bool refuseIfHot(bool closing) {
  if (!closing) return false;
  int t;
  int id = fc.hotServo(&t);
  if (id == 0) return false;
  char msg[120];
  snprintf(msg, sizeof(msg), "ERR HOT: servo %d %d C (warning at %d C), let the hand cool, opening still allowed", id, t, fc.warnTemp());
  reply(msg);
  return true;
}
int g_lastRos[5] = { 0, 0, 0, 0, 0 };
int g_lastFinger[5] = { 0, 0, 0, 0, 0 };

Stream *g_out = &Serial;  // channel of the command being executed

// ---------- Endurance cycling (service command CYCLE, manufacturer tests) ----------
// The hand alternates closure 100 and 0 of the selected grasp every period. Every 50
// cycles it stores the cycle number, the time since the start and the five servo
// temperatures in flash (namespace "yhcycle"), together with the maximum temperature of
// each servo and the reason it stopped, so the record survives an app crash, a reset or
// a power-off. CYCLE LOG prints it; the next CYCLE erases it. The cycle stops at the
// end, on WARN HOT, or when a command other than INFO / TELEMETRY / AUTH / SERVICE ON /
// CYCLE LOG arrives. It does NOT stop on a Bluetooth link loss (manufacturer test under
// supervision), so a crash of the logging phone does not end the test.
const int CYCLE_LOG_MAX = 40;  // 40 entries x 50 cycles = 2000 cycles
struct CycleEntry {
  uint16_t cycle;
  uint32_t secs;
  int8_t t[5];
};
bool g_cycleActive = false;
bool g_cycleClosed = false;
unsigned long g_cyclePeriodMs = 5000;
unsigned long g_cycleNext = 0;
unsigned long g_cycleStartMs = 0;
long g_cycleCount = 0;
long g_cycleTotal = 0;
int g_cycleServo = 0;  // 0 = selected grasp; 1..5 = only that servo (CYCLE <s> <n> <servo>)
void moveFinger(FingersController::VectorIdx idx, int factor);
/// CYCLE: closes (100) or opens (0) the selected grasp, or only the servo g_cycleServo.
void cycleClose(bool close) {
  if (g_cycleServo == 0) {
    g_newClosurePercent = close ? 100 : 0;
  } else {
    moveFinger((FingersController::VectorIdx)fc.getVectorIndexByMotorID(g_cycleServo), close ? 100 : 0);
  }
}
int8_t g_cycleMax[5] = { -1, -1, -1, -1, -1 };
Stream *g_cycleOut = nullptr;

/// True if the CYCLE output channel can be written (never blocks on a lost Bluetooth link).
bool cycleOutReady() {
  if (!g_cycleOut) return false;
  if (g_cycleOut == &SerialBT && !SerialBT.hasClient()) return false;  // never block on a lost link
  return true;
}

/// Prints the cycle count and the 5 servo temperatures.
void printCycleTemps(const char *tag) {
  if (!cycleOutReady()) return;
  g_cycleOut->printf("%s %ld T: %d %d %d %d %d\n", tag, g_cycleCount, fc.lastTemp(1), fc.lastTemp(2), fc.lastTemp(3),
                     fc.lastTemp(4), fc.lastTemp(5));
}

/// Updates the maximum temperature of each servo during CYCLE.
void cycleUpdateMax() {
  for (int i = 0; i < 5; ++i) {
    int t = fc.lastTemp(i + 1);
    if (t > g_cycleMax[i]) g_cycleMax[i] = (int8_t)t;
  }
}

/// CYCLE: erases the flash log (NVS "yhcycle") and stores the test parameters.
void cycleLogStart(int seconds, long total) {
  Preferences p;
  p.begin("yhcycle", false);
  p.clear();
  p.putUShort("s", (uint16_t)seconds);
  p.putUInt("n", (uint32_t)total);
  p.putString("pre", fc.powerPresetName());
  p.putUChar("cnt", 0);
  p.putString("end", "running");
  p.end();
}

/// CYCLE: appends one record (cycle, time, temperatures) to the flash log, every 50 cycles.
void cycleLogAppend() {
  Preferences p;
  p.begin("yhcycle", false);
  uint8_t cnt = p.getUChar("cnt", 0);
  if (cnt < CYCLE_LOG_MAX) {
    CycleEntry e[CYCLE_LOG_MAX];
    p.getBytes("e", e, sizeof(e));
    e[cnt].cycle = (uint16_t)g_cycleCount;
    e[cnt].secs = (millis() - g_cycleStartMs) / 1000UL;
    for (int i = 0; i < 5; ++i) e[cnt].t[i] = (int8_t)fc.lastTemp(i + 1);
    p.putBytes("e", e, sizeof(e));
    p.putUChar("cnt", cnt + 1);
  }
  p.putBytes("max", g_cycleMax, sizeof(g_cycleMax));
  p.end();
}

/// CYCLE: stores the end reason, cycles done and duration in the flash log.
void cycleLogEnd(const char *why) {
  Preferences p;
  p.begin("yhcycle", false);
  p.putBytes("max", g_cycleMax, sizeof(g_cycleMax));
  p.putUInt("k", (uint32_t)g_cycleCount);
  p.putUInt("dur", (millis() - g_cycleStartMs) / 1000UL);
  p.putString("end", why);
  p.end();
}

/// CYCLE LOG: prints the flash log (also after a reset or power-off).
void printCycleLog() {
  Preferences p;
  p.begin("yhcycle", true);
  uint8_t cnt = p.getUChar("cnt", 0);
  g_out->printf("CYCLE LOG s=%u n=%u preset=%s%s\n", p.getUShort("s", 0), p.getUInt("n", 0),
                p.getString("pre", "-").c_str(), g_cycleActive ? " (still running)" : "");
  CycleEntry e[CYCLE_LOG_MAX];
  if (cnt > 0) p.getBytes("e", e, sizeof(e));
  for (int i = 0; i < cnt; ++i) {
    g_out->printf("CYCLE %u t=%lum%02lus T: %d %d %d %d %d\n", e[i].cycle, (unsigned long)(e[i].secs / 60),
                  (unsigned long)(e[i].secs % 60), e[i].t[0], e[i].t[1], e[i].t[2], e[i].t[3], e[i].t[4]);
  }
  int8_t mx[5] = { -1, -1, -1, -1, -1 };
  p.getBytes("max", mx, sizeof(mx));
  g_out->printf("CYCLE MAX T: %d %d %d %d %d\n", mx[0], mx[1], mx[2], mx[3], mx[4]);
  uint32_t dur = p.getUInt("dur", 0);
  g_out->printf("CYCLE END %s after %u cycles, %lum%02lus\n", p.getString("end", "-").c_str(), p.getUInt("k", 0),
                (unsigned long)(dur / 60), (unsigned long)(dur % 60));
  p.end();
}

/// Stops CYCLE, opens the hand and closes the log with the reason.
void stopCycle(const char *why) {
  if (!g_cycleActive) return;
  g_cycleActive = false;
  cycleClose(false);  // finish open
  cycleUpdateMax();
  cycleLogEnd(why);
  if (cycleOutReady()) g_cycleOut->printf("CYCLE STOPPED (%s) after %ld cycles\n", why, g_cycleCount);
  printCycleTemps("CYCLE END");
}

/// Called every loop: at each half period toggles closed/open, counts cycles, logs, stops on WARN HOT or at the end.
void cycleUpdate() {
  if (!g_cycleActive || (long)(millis() - g_cycleNext) < 0) return;
  g_cycleNext += g_cyclePeriodMs;
  int t;
  int hot = fc.hotServo(&t);
  if (!g_cycleClosed && hot != 0) {
    char why[48];
    snprintf(why, sizeof(why), "WARN HOT servo %d %d C", hot, t);
    stopCycle(why);
    return;
  }
  if (!g_cycleClosed) {
    cycleClose(true);
    g_cycleClosed = true;
  } else {
    cycleClose(false);
    g_cycleClosed = false;
    g_cycleCount++;
    cycleUpdateMax();
    if (g_cycleCount % 50 == 0) {
      cycleLogAppend();
      printCycleTemps("CYCLE");
    }
    if (g_cycleCount >= g_cycleTotal) stopCycle("done");
  }
}

// ---------- Temperature/position recorder (service command TLOG, manufacturer tests) ----------
// Every <minutes> stores the time since start, the five servo temperatures and positions
// in flash (namespace "yhtlog", up to 60 records). It runs in the background, is not
// stopped by other commands or by a link loss, stops when full, with TLOG OFF or at a
// reset. TLOG SHOW prints the record (also after a reset or a power-off).
const int TLOG_MAX = 60;
struct TlogEntry {
  uint32_t secs;
  int16_t p[5];
  int8_t t[5];
};
bool g_tlogActive = false;
unsigned long g_tlogPeriodMs = 300000UL;
unsigned long g_tlogNext = 0;
unsigned long g_tlogStartMs = 0;

/// TLOG: appends one record (time, 5 temperatures, 5 positions) to NVS "yhtlog"; stops when full (60).
void tlogRecord() {
  Preferences p;
  p.begin("yhtlog", false);
  uint8_t cnt = p.getUChar("cnt", 0);
  if (cnt >= TLOG_MAX) {
    g_tlogActive = false;
    p.putString("end", "full");
    p.end();
    return;
  }
  TlogEntry e[TLOG_MAX];
  if (cnt > 0) p.getBytes("e", e, sizeof(e));
  e[cnt].secs = (millis() - g_tlogStartMs) / 1000UL;
  for (int i = 0; i < 5; ++i) {
    e[cnt].t[i] = (int8_t)fc.lastTemp(i + 1);
    e[cnt].p[i] = (int16_t)fc.readPos(i + 1);
  }
  p.putBytes("e", e, sizeof(e));
  p.putUChar("cnt", cnt + 1);
  p.end();
}

/// Called every loop: records when the TLOG period has elapsed.
void tlogUpdate() {
  if (!g_tlogActive || (long)(millis() - g_tlogNext) < 0) return;
  g_tlogNext += g_tlogPeriodMs;
  tlogRecord();
}

/// TLOG \<min\>: erases the record and starts recording every @p minutes.
void tlogStart(int minutes) {
  Preferences p;
  p.begin("yhtlog", false);
  p.clear();
  p.putUShort("min", (uint16_t)minutes);
  p.putString("pre", fc.powerPresetName());
  p.putString("end", "running");
  p.end();
  g_tlogPeriodMs = (unsigned long)minutes * 60000UL;
  g_tlogStartMs = millis();
  g_tlogNext = millis();
  g_tlogActive = true;
  tlogUpdate();  // first record now
}

/// TLOG SHOW: prints the record.
void tlogShow() {
  Preferences p;
  p.begin("yhtlog", true);
  uint8_t cnt = p.getUChar("cnt", 0);
  g_out->printf("TLOG every %u min, preset=%s, %s%s\n", p.getUShort("min", 0), p.getString("pre", "-").c_str(),
                p.getString("end", "-").c_str(), g_tlogActive ? " (recording)" : "");
  TlogEntry e[TLOG_MAX];
  if (cnt > 0) p.getBytes("e", e, sizeof(e));
  for (int i = 0; i < cnt; ++i) {
    g_out->printf("TLOG t=%lum T: %d %d %d %d %d P: %d %d %d %d %d\n", (unsigned long)(e[i].secs / 60), e[i].t[0],
                  e[i].t[1], e[i].t[2], e[i].t[3], e[i].t[4], e[i].p[0], e[i].p[1], e[i].p[2], e[i].p[3], e[i].p[4]);
  }
  p.end();
}

// ---------- Stiffness test (service command KTEST, research measurements) ----------
// KTEST <servo> <start> <step> <steps>   servo: 1..5 (one finger; several fingers later)
// Opens the hand, then closes ONLY the selected finger on the object with its torque limit
// at <start>, then raises it by <step> for <steps> times. At every step
// it waits until the servo is still and records the limit and the position. For every
// step K = delta limit / |delta position| (stiffness, limit units per position step, 1 step = 0.088 deg);
// the result is the mean K. Limits are capped by the power preset (MAX_LOAD, TF_MAX_LOAD
// for the thumb): use SUPPLY TEST for a wider range. Blocking test (a few seconds per
// step); the safety check runs between steps and stops the test on a fault.
static const char *KSERVO_NAME[6] = { "", "index", "middle", "ring+little", "thumb flexion", "thumb rotation" };

int g_kSettleMs = 1000;  // wait after the servo is still, before reading the position

// Still = the position of every selected servo changes by less than 2 steps over 500 ms
// (a slow finger at low torque can report "not moving" before it has started), at most
// 10 s; then wait the settle time. Runs the safety check every second.
// ---------- Piano (service command PIANO [s] [period ms] [max %], smoothness test of 10 Hz streaming) ----------
// For <seconds> (default 5) sends new targets to all fingers every 100 ms, exactly as a ROS
// client at 10 Hz (fc.move: asynchronous, carrot, holding phase). Rolling wave like the
// video of 29/11: every finger curls from open to <max> % (default 85) and back with a smooth
// (raised cosine) profile, period <period> ms (default 1000); the wave runs from ring+little
// to middle, index and thumb, a quarter period apart. Thumb rotation still at 50 %.
// The hand opens at the end.
void runPiano(int seconds, int periodMs, int maxPct) {
  if (refuseIfNotCalibrated()) return;
  if (refuseIfHot(true)) return;
  FingersController::VectorIdx IDXs[5] = { FingersController::VectorIdx::Index, FingersController::VectorIdx::Middle,
                                            FingersController::VectorIdx::Ring, FingersController::VectorIdx::Thumb,
                                            FingersController::VectorIdx::ThumbRot };
  // wave order: ring+little first, then middle, index, thumb
  const float phase[4] = { 0.50f, 0.25f, 0.0f, 0.75f };  // index, middle, ring, thumb
  const float T = periodMs / 1000.0f;
  u16 Speed[5] = { 3000, 3000, 3000, 3000, 3000 };
  u8 Acc[5] = { 0, 0, 0, 0, 0 };
  g_out->printf("OK PIANO %d s at 10 Hz, period %d ms, max %d %%\n", seconds, periodMs, maxPct);
  unsigned long t0 = millis(), nextCmd = t0, nextSafety = t0 + 1000;
  int sent = 0;
  bool fault = false;
  while (millis() - t0 < (unsigned long)seconds * 1000UL) {
    unsigned long now = millis();
    if ((long)(now - nextCmd) >= 0) {
      nextCmd += 100;
      float t = (now - t0) / 1000.0f;
      u8 f[5];
      for (int i = 0; i < 4; i++) {
        float c = 0.5f * (1.0f - cosf(2.0f * PI * (t / T - phase[i])));  // 0 open .. 1 curled
        f[i] = (u8)(maxPct * c);
      }
      f[4] = 50;
      fc.move(5, IDXs, f, Speed, Acc);
      sent++;
    }
    fc.holdUpdate();
    if ((long)(now - nextSafety) >= 0) {
      nextSafety += 1000;
      fc.safetyFeature();
      if (fc.anySafetyTripped()) {
        fault = true;
        break;
      }
    }
    delay(2);
  }
  u8 open[5] = { 0, 0, 0, 0, 50 };
  fc.move(5, IDXs, open, Speed, Acc);
  g_closurePercent = g_newClosurePercent = 0;
  g_out->printf(fault ? "PIANO STOPPED: safety fault after %d commands\n" : "PIANO END: %d commands\n", sent);
}

// ---------- Reversal latency sweep (service command SWEEP, diagnosis) ----------
// With an object in the hand, for every speed/acceleration pair: close the 4 flexion servos
// on the object at full torque (no hold), wait 2 s (the servo's internal setpoint reaches the
// far goal), then command the opening and sample the positions every 10 ms for 2 s.
// Per servo: delay = ms until it has opened 20 steps beyond its start, dip = steps it first
// moved the closing way, open = ms until within 30 steps of the open goal (-1 = not reached).
void runSweep() {
  if (!g_calibrated) {
    reply("ERR NOT CALIBRATED: send CALIBRATE first");
    return;
  }
  static const u16 SPEEDS[] = { 0, 1000, 2000, 3000, 4000 };
  static const u8 ACCS[] = { 0, 50, 100, 200, 254 };
  u8 ids[4] = { 1, 2, 3, 4 };
  s16 closed[4], open[4];
  for (int k = 0; k < 4; k++) {
    closed[k] = fc.getPosFromFactor(k, 100);
    open[k] = fc.getPosFromFactor(k, 0);
  }
  const SafetyLimits &lim = fc.safetyLimits();
  int savedHold = lim.HOLD_LOAD;
  fc.setHoldLoad(1000);  // no holding phase during the sweep
  fc.setMaxTorque(4, ids, (u16[]){ (u16)lim.MAX_LOAD, (u16)lim.MAX_LOAD, (u16)lim.MAX_LOAD, (u16)lim.TF_MAX_LOAD });
  g_out->println("SWEEP spd acc | id1 delay/dip/open | id2 | id3 | id4   (ms, steps, ms)");
  Preferences sw;  // results also kept in flash: SWEEP SHOW
  sw.begin("yhsweep", false);
  sw.clear();
  int row = 0;
  bool aborted = false;
  for (unsigned si = 0; si < sizeof(SPEEDS) / sizeof(SPEEDS[0]) && !aborted; si++) {
    for (unsigned ai = 0; ai < sizeof(ACCS) / sizeof(ACCS[0]) && !aborted; ai++) {
      u16 spd[4] = { SPEEDS[si], SPEEDS[si], SPEEDS[si], SPEEDS[si] };
      u8 acc[4] = { ACCS[ai], ACCS[ai], ACCS[ai], ACCS[ai] };
      // open fully, at a known moderate speed
      u16 s0[4] = { 2000, 2000, 2000, 2000 };
      u8 a0[4] = { 200, 200, 200, 200 };
      fc.rawGoals(4, ids, open, s0, a0);
      delay(2500);
      // close on the object with the parameters under test, wait for the setpoint to arrive
      fc.rawGoals(4, ids, closed, spd, acc);
      delay(2000);
      fc.safetyFeature();
      if (fc.anySafetyTripped()) {
        aborted = true;
        break;
      }
      s16 start[4];
      fc.readPositions(4, ids, start);
      // reversal: open
      fc.rawGoals(4, ids, open, spd, acc);
      unsigned long t0 = millis();
      int delayMs[4] = { -1, -1, -1, -1 }, openMs[4] = { -1, -1, -1, -1 }, dip[4] = { 0, 0, 0, 0 };
      while (millis() - t0 < 2000) {
        s16 p[4];
        fc.readPositions(4, ids, p);
        int t = millis() - t0;
        for (int k = 0; k < 4; k++) {
          int dirOpen = open[k] > start[k] ? 1 : -1;
          int moved = (p[k] - start[k]) * dirOpen;  // > 0 towards open
          if (-moved > dip[k]) dip[k] = -moved;
          if (delayMs[k] < 0 && moved > 20) delayMs[k] = t;
          if (openMs[k] < 0 && abs(p[k] - open[k]) <= 30) openMs[k] = t;
        }
        delay(10);
      }
      char line[112];
      snprintf(line, sizeof(line), "SWEEP %4u %3u | %4d/%3d/%4d | %4d/%3d/%4d | %4d/%3d/%4d | %4d/%3d/%4d", SPEEDS[si],
               ACCS[ai], delayMs[0], dip[0], openMs[0], delayMs[1], dip[1], openMs[1], delayMs[2], dip[2], openMs[2],
               delayMs[3], dip[3], openMs[3]);
      g_out->println(line);
      char key[8];
      snprintf(key, sizeof(key), "r%d", row++);
      sw.putString(key, line);
      sw.putInt("n", row);
    }
  }
  if (aborted) g_out->println("SWEEP STOPPED: safety fault (see SAFETY message)");
  sw.end();
  fc.setHoldLoad(savedHold);
  fc.forgetGoals();
  fc.requestHold();
  g_closurePercent = g_newClosurePercent = 0;  // the hand ends open
  g_out->println("SWEEP END");
}

/// KTEST: waits until the servos are still (< 2 steps in 500 ms, max 10 s) plus the settle time; false on a safety fault.
bool kWaitStill(u8 ids[], int n) {
  unsigned long t0 = millis(), lastSafety = millis();
  int prev[4];
  for (int k = 0; k < n; k++) prev[k] = fc.readPos(ids[k]);
  delay(200);  // let the movement start
  while (millis() - t0 < 10000) {
    delay(500);
    bool still = true;
    for (int k = 0; k < n; k++) {
      int p = fc.readPos(ids[k]);
      if (abs(p - prev[k]) >= 2) still = false;
      prev[k] = p;
    }
    if (millis() - lastSafety >= 1000) {
      fc.safetyFeature();
      lastSafety = millis();
      if (fc.anySafetyTripped()) return false;
    }
    if (still) break;
  }
  delay(g_kSettleMs);  // settle
  fc.safetyFeature();
  return !fc.anySafetyTripped();
}

/// KTEST: closes one finger on an object, raises its torque limit step by step, prints K = dLIM/|dP| per step and the mean (steps 2..N). Blocking.
void runKTest(int sel, int start, int step, int steps) {
  if (!g_calibrated) {
    reply("ERR NOT CALIBRATED: send CALIBRATE first");
    return;
  }
  u8 ids[1] = { (u8)sel };
  const int n = 1;
  const SafetyLimits &lim = fc.safetyLimits();
  const int MAXSTEPS = 20;
  if (steps > MAXSTEPS) steps = MAXSTEPS;
  int limits[MAXSTEPS + 1][1];
  int pos[MAXSTEPS + 1][1];
  int savedHold = lim.HOLD_LOAD;
  bool savedStop = fc.stopOnLoadHit();
  fc.setHoldLoad(1000);  // no holding phase during the test
  fc.setStopOnLoadHit(false);  // the finger must keep pushing at every step

  g_out->printf("KTEST grasp %s, servo %s, start %d, step %d, %d steps, settle %d ms, preset %s\n",
                FingersController::getGraspStringByType(g_grasp_type).c_str(), KSERVO_NAME[sel], start, step, steps,
                g_kSettleMs, fc.powerPresetName());
  // Step 0: open, then close on the object with the start limit
  for (int k = 0; k < n; k++) fc.setMaxTorque(ids[k], start);
  fc.action(g_grasp_type, 0);  // open the whole hand (grasp opening position)
  delay(1500);
  g_closurePercent = g_newClosurePercent = 0;
  {
    // close ONLY the finger under test; the other fingers stay open
    FingersController::VectorIdx idx[1] = { (FingersController::VectorIdx)(sel - 1) };
    u8 factor[1] = { 100 };
    u16 speed[1] = { 3073 };
    u8 acc[1] = { 200 };
    fc.move(1, idx, factor, speed, acc);
  }
  bool ok = kWaitStill(ids, n);
  int done = 0;
  for (int s = 0; ok && s <= steps; s++) {
    if (s > 0) {
      for (int k = 0; k < n; k++) fc.setMaxTorque(ids[k], start + s * step);
      ok = kWaitStill(ids, n);
      if (!ok) break;
    }
    for (int k = 0; k < n; k++) {
      int cap = (ids[k] == FingersController::THUMB_ID) ? lim.TF_MAX_LOAD : lim.MAX_LOAD;
      int l = start + s * step;
      limits[s][k] = l > cap ? cap : l;
      pos[s][k] = fc.readPos(ids[k]);
    }
    done = s;
  }
  if (!ok) g_out->println("KTEST STOPPED: safety fault (see SAFETY message), results up to the last step");

  for (int k = 0; k < n; k++) {
    u8 id = ids[k];
    g_out->printf("KTEST servo %d (%s)\n", id, KSERVO_NAME[id]);
    g_out->printf("KTEST step 0 LIM %d P %d\n", limits[0][k], pos[0][k]);
    float sumK = 0;
    int nK = 0;
    for (int s = 1; s <= done; s++) {
      int dL = limits[s][k] - limits[s - 1][k];
      int dP = abs(pos[s][k] - pos[s - 1][k]);
      if (dL <= 0) {
        g_out->printf("KTEST step %d LIM %d P %d (limit capped by preset, not used)\n", s, limits[s][k], pos[s][k]);
        continue;
      }
      if (dP == 0) {  // no movement: infinitely stiff at this resolution, not averaged
        g_out->printf("KTEST step %d LIM %d P %d dLIM %d dP 0 K inf (no movement, not in the mean)\n", s, limits[s][k],
                      pos[s][k], dL);
        continue;
      }
      float K = (float)dL / (float)dP;  // stiffness: limit units per position step
      if (s == 1) {  // from step 0 to 1 the finger reaches the object: free travel, not stiffness
        g_out->printf("KTEST step %d LIM %d P %d dLIM %d dP %d K %.4f (first contact, not in the mean)\n", s,
                      limits[s][k], pos[s][k], dL, dP, K);
        continue;
      }
      sumK += K;
      nK++;
      g_out->printf("KTEST step %d LIM %d P %d dLIM %d dP %d K %.4f\n", s, limits[s][k], pos[s][k], dL, dP, K);
    }
    if (nK > 0) {
      float Km = sumK / nK;
      g_out->printf("KTEST RESULT servo %d (%s): K mean %.4f LIM units/step = %.3f LIM units/deg (%d steps)\n", id,
                    KSERVO_NAME[id], Km, Km * 4096.0f / 360.0f, nK);
    } else {
      g_out->printf("KTEST RESULT servo %d (%s): no valid step\n", id, KSERVO_NAME[id]);
    }
  }
  // Back to normal: preset working torque, then the holding phase
  fc.setHoldLoad(savedHold);
  fc.setStopOnLoadHit(savedStop);
  for (int k = 0; k < n; k++) {
    u8 id = ids[k];
    fc.setMaxTorque(id, id == FingersController::THUMB_ID ? lim.TF_MAX_LOAD : lim.MAX_LOAD);
  }
  fc.requestHold();
  g_closurePercent = g_newClosurePercent = 100;  // so that a following "0" opens the hand
  g_out->println("KTEST END (finger still closed; send 0 to open)");
}


// ---------- Strict argument parsing ----------

/// True if the whole string is an integer in [minV, maxV] (no extra characters).
bool parseIntStrict(const String &s, int minV, int maxV, int &value) {
  if (s.length() == 0 || s.length() > 6) return false;
  size_t i = 0;
  if (s[0] == '-' || s[0] == '+') {
    if (s.length() == 1) return false;
    i = 1;
  }
  for (; i < s.length(); i++) {
    if (!isDigit(s[i])) return false;
  }
  long v = s.toInt();
  if (v < minV || v > maxV) return false;
  value = (int)v;
  return true;
}

/// Parses "prefix int" strictly.
bool parseOneArg(const String &line, const char *prefix, int minV, int maxV, int &value) {
  if (!line.startsWith(prefix)) return false;
  return parseIntStrict(line.substring(strlen(prefix)), minV, maxV, value);
}

/// Parses "prefix int int" strictly.
bool parseTwoArgs(const String &line, const char *prefix, int min1, int max1, int min2, int max2, int &a, int &b) {
  if (!line.startsWith(prefix)) return false;
  String args = line.substring(strlen(prefix));
  int sep = args.indexOf(' ');
  if (sep < 0) return false;
  return parseIntStrict(args.substring(0, sep), min1, max1, a) && parseIntStrict(args.substring(sep + 1), min2, max2, b);
}


/// Prints a line on the channel of the command being executed (g_out).
void reply(const char *msg) {
  g_out->println(msg);
}

// ---------- Commands ----------

/// FI/FM/FR/FT/RT: blocking move of one finger to factor 0..100.
void moveFinger(FingersController::VectorIdx idx, int factor) {
  fc.moveUntilLoadLimitHit(idx, factor, 3073, 200);
}

/// Power preset name stored in NVS "yhcfg" (default 5A).
String loadPowerPreset() {
  Preferences cfg;
  cfg.begin("yhcfg", true);
  String name = cfg.getString("power", "5A");
  cfg.end();
  return name;
}

/// At start-up: a TLOG or CYCLE record left "running" was interrupted by a reset or a
/// power-off (e.g. the USB cable plugged back in): mark it so, the data are kept.
void markLogsStoppedByReset() {
  const char *ns[2] = { "yhtlog", "yhcycle" };
  for (int i = 0; i < 2; i++) {
    Preferences p;
    p.begin(ns[i], false);
    if (p.getString("end", "") == "running") p.putString("end", "stopped by reset or power-off");
    p.end();
  }
}

/// STOPONHIT setting stored in NVS "yhcfg" (default OFF).
bool loadStopOnLoadHit() {
  Preferences cfg;
  cfg.begin("yhcfg", true);
  bool on = cfg.getBool("stopld", false);
  cfg.end();
  return on;
}

/// Stores the STOPONHIT setting in NVS (kept after a restart).
void saveStopOnLoadHit(bool on) {
  Preferences cfg;
  cfg.begin("yhcfg", false);
  cfg.putBool("stopld", on);
  cfg.end();
}

/// Stores the power preset name in NVS (applied at the next start-up).
void savePowerPreset(const String &name) {
  Preferences cfg;
  cfg.begin("yhcfg", false);
  cfg.putString("power", name);
  cfg.end();
}

/// SUPPLY: prints the active preset's limits and the available presets.
void printPowerPresets() {
  const SafetyLimits &l = fc.safetyLimits();
  g_out->printf("SUPPLY %s: MAX_LOAD=%d TF_MAX_LOAD=%d OVER_CURRENT=%d OVER_LOAD=%d OVER_TEMP=%d HOLD_LOAD=%d\n", fc.powerPresetName(),
                l.MAX_LOAD, l.TF_MAX_LOAD, l.OVER_CURRENT, l.OVER_LOAD, l.OVER_TEMP, l.HOLD_LOAD);
  g_out->print("Available presets:");
  for (int i = 0; i < FingersController::POWER_PRESETS_COUNT; i++) g_out->printf(" %s", FingersController::POWER_PRESETS[i].name);
  g_out->println();
}

/// Service commands (after SERVICE ON): INSTALL, TEST, CALIBRATE, SETCENTER, SUPPLY, SETPINCH, LIM, KTEST, TLOG, CYCLE, HOLD, MOVE, SERVICE OFF. Returns false if @p cmd is none of them.
bool processServiceCommand(const String &cmd) {
  int a, b;
  if (cmd == "SERVICE OFF") {
    g_serviceMode = false;
    gFsmState = FSM::Control;
    reply("OK SERVICE OFF");
  } else if (cmd == "INSTALL") {
    gFsmState = FSM::TendonInstall;
    g_calibrated = false;  // tendons being (re)installed: the calibration is no longer valid
    reply("OK INSTALL: after installing the tendons send CALIBRATE");
  } else if (cmd == "TEST") {
    gFsmState = FSM::Testing;
    reply("OK TEST");
  } else if (cmd == "CALIBRATE") {
    doCalibrate();
  } else if (parseOneArg(cmd, "SETCENTER ", 1, 5, a)) {
    fc.setCenterOfRange(a);
  } else if (cmd == "SUPPLY") {
    printPowerPresets();
  } else if (cmd.startsWith("SUPPLY ")) {
    String name = cmd.substring(7);
    if (!FingersController::findPowerPreset(name)) {
      reply("ERR SUPPLY: unknown preset");
      printPowerPresets();
    } else {
      savePowerPreset(name);
      g_out->printf("OK SUPPLY %s, restarting to apply\n", name.c_str());
      g_out->flush();
      delay(200);
      ESP.restart();
    }
  } else if (parseOneArg(cmd, "SETPINCH ", -40, 40, a)) {
    fc.setPinchOffset(a);
  } else if (parseTwoArgs(cmd, "LIM ", 1, 5, 0, 1000, a, b)) {
    fc.setMaxTorque(a, b);
    reply("OK LIM");
  } else if (cmd.startsWith("KTEST ")) {
    // KTEST <1..5> <start> <step> <steps>
    int sel = -1, st = 0, sp = 0, ns = 0;
    String rest = cmd.substring(6);
    rest.trim();
    int settle = 1000;
    int nArgs = sscanf(rest.c_str(), "%d %d %d %d %d", &sel, &st, &sp, &ns, &settle);
    if (nArgs < 4) sel = -1;
    if (sel < 1 || sel > 5 || st < 0 || st > 1000 || sp < 1 || sp > 500 || ns < 2 || ns > 20 || settle < 0 ||
        settle > 10000) {
      reply("ERR KTEST <servo 1..5> <start 0..1000> <step 1..500> <steps 2..20> [settle ms 0..10000, default 1000]");
    } else {
      g_kSettleMs = settle;
      runKTest(sel, st, sp, ns);
    }
  } else if (cmd == "TLOG SHOW") {
    tlogShow();
  } else if (cmd == "TLOG OFF") {
    if (g_tlogActive) {
      g_tlogActive = false;
      Preferences p;
      p.begin("yhtlog", false);
      p.putString("end", "stopped");
      p.end();
    }
    reply("OK TLOG OFF");
  } else if (parseOneArg(cmd, "TLOG ", 1, 60, a)) {
    tlogStart(a);
    g_out->printf("OK TLOG every %d min (max %d records), read with TLOG SHOW\n", a, TLOG_MAX);
  } else if (cmd == "CYCLE LOG") {
    printCycleLog();
  } else if (cmd.startsWith("CYCLE ")) {
    // Test only: endurance cycling, a seconds closed + a seconds open, b cycles, of the selected
    // grasp or, with a third argument, of one servo only (1..5, e.g. 4 = thumb flexion, run-in)
    int sv = 0, consumed = 0;
    int n = sscanf(cmd.c_str(), "CYCLE %d %d %d%n", &a, &b, &sv, &consumed);
    if (n < 3) {
      consumed = 0;
      sv = 0;
      n = sscanf(cmd.c_str(), "CYCLE %d %d%n", &a, &b, &consumed);
      if (n < 2) n = 0;
    }
    if (n == 0 || (size_t)consumed != cmd.length() || a < 1 || a > 60 || b < 1 || b > 2000 || sv < 0 || sv > 5) {
      reply("ERR CYCLE <s 1..60> <n 1..2000> [servo 1..5]");
      return true;
    }
    if (refuseIfNotCalibrated()) return true;
    g_cycleServo = sv;
    g_cyclePeriodMs = (unsigned long)a * 1000UL;
    g_cycleTotal = b;
    g_cycleCount = 0;
    g_cycleClosed = false;
    g_cycleOut = g_out;
    g_cycleNext = millis();
    g_cycleStartMs = millis();
    for (int i = 0; i < 5; ++i) g_cycleMax[i] = -1;
    cycleUpdateMax();
    cycleLogStart(a, b);
    g_cycleActive = true;
    if (sv) g_out->printf("CYCLE servo %d only\n", sv);
    g_out->printf("OK CYCLE %d s closed + %d s open, %d cycles; any command except INFO/TELEMETRY/SERVICE ON/CYCLE LOG stops it; record kept in flash, read it with CYCLE LOG\n", a, a, b);
    printCycleTemps("CYCLE");
  } else if (parseOneArg(cmd, "REGS ", 1, 5, a)) {
    // Diagnosis: every register 0..70 of one servo (EEPROM 0..39, RAM 40..70), one byte each.
    // Useful: 34 protective torque, 35 protection time, 36 overload torque, 40 torque enable,
    // 42-43 goal position, 48-49 torque limit, 65 status (fault bits), 66 moving.
    for (int r = 0; r <= 70; r += 10) {
      g_out->printf("REGS %d", a);
      for (int k = r; k < r + 10 && k <= 70; k++) g_out->printf(" %d:%d", k, fc.readRegByte(a, k));
      g_out->println();
    }
  } else if (parseOneArg(cmd, "LEAD ", 0, 2000, a)) {
    fc.setCarrotLead(a);
    g_out->printf("OK LEAD %d (until restart)\n", a);
  } else if (cmd == "PIANO" || cmd.startsWith("PIANO ")) {
    int sec = 5, per = 1000, mx = 85, consumed = 0;
    int n = cmd == "PIANO" ? 0 : sscanf(cmd.c_str(), "PIANO %d %d %d%n", &sec, &per, &mx, &consumed);
    if (n > 0 && n < 3) {  // fewer arguments: parse again to check the whole line
      consumed = 0;
      if (n == 1) sscanf(cmd.c_str(), "PIANO %d%n", &sec, &consumed);
      else sscanf(cmd.c_str(), "PIANO %d %d%n", &sec, &per, &consumed);
    }
    if ((n > 0 && (size_t)consumed != cmd.length()) || (cmd != "PIANO" && n <= 0) || sec < 1 || sec > 60 || per < 300 ||
        per > 3000 || mx < 10 || mx > 100) {
      reply("ERR PIANO [seconds 1..60] [period ms 300..3000] [max % 10..100]");
    } else {
      runPiano(sec, per, mx);
    }
  } else if (cmd == "SWEEP") {
    runSweep();
  } else if (cmd == "SWEEP SHOW") {
    Preferences sw;
    sw.begin("yhsweep", true);
    int n = sw.getInt("n", 0);
    g_out->println("SWEEP spd acc | id1 delay/dip/open | id2 | id3 | id4   (ms, steps, ms)");
    for (int i = 0; i < n; i++) {
      char key[8];
      snprintf(key, sizeof(key), "r%d", i);
      g_out->println(sw.getString(key, "-"));
    }
    sw.end();
  } else if (cmd == "HOLDLOG ON" || cmd == "HOLDLOG OFF") {
    fc.setHoldLog(cmd == "HOLDLOG ON");
    reply(cmd == "HOLDLOG ON" ? "OK HOLDLOG ON" : "OK HOLDLOG OFF");
  } else if (parseOneArg(cmd, "HOLD ", 0, 1000, a)) {
    // Test only: holding torque until restart (not saved). Never above the preset MAX_LOAD.
    const SafetyLimits &l = fc.safetyLimits();
    int maxHold = max(l.MAX_LOAD, l.TF_MAX_LOAD);
    if (a > maxHold) a = maxHold;
    fc.setHoldLoad(a);
    g_out->printf("OK HOLD %d (until restart, not saved)\n", a);
  } else if (parseTwoArgs(cmd, "MOVE ", 1, 5, 0, 4095, a, b)) {
    fc.moveUntilLoadLimitHit(a, b, 2000, 200);
    reply("OK MOVE");
  } else {
    return false;
  }
  return true;
}

/// Executes one command line of an authenticated or authenticating session. Order: AUTH/LOGOUT/SETPASS/PAIRING, authentication check, CYCLE stop, TELEMETRY, CALIBRATE, grasp, closure 0..100, ROS, FI..RT, INFO, POS, CONTROL, HELP, SERVICE ON, service commands.
void processStringCmd(const String &cmd, HandSecurity::Session &session) {
  g_out = session.out;
  fc.setOutput(session.out);

  // Authentication commands are always evaluated first.
  if (HandSecurity::handleCommand(cmd, session)) {
    if (cmd.startsWith("AUTH ") && session.authenticated && !g_calibrated) {
      reply("INFO NOT CALIBRATED: the hand will not move until you send CALIBRATE");
    }
    return;
  }

  if (!session.authenticated) {
    reply("ERR AUTH REQUIRED");
    return;
  }

  // Any command stops an endurance cycle, except reading INFO and switching telemetry
  if (g_cycleActive && !cmd.startsWith("CYCLE ") && !cmd.startsWith("INFO ") && !cmd.startsWith("TELEMETRY") &&
      !cmd.startsWith("TLOG") && cmd != "SERVICE ON")
    stopCycle("command received");

  int a;

  // Telemetry on/off for this channel
  if (cmd == "TELEMETRY OFF" || cmd == "TELEMETRY ON") {
    bool on = cmd == "TELEMETRY ON";
    if (&session == &HandSecurity::bluetoothSession()) g_telemetryBt = on; else g_telemetryUsb = on;
    reply(on ? "OK TELEMETRY ON" : "OK TELEMETRY OFF");
    return;
  }

  // Calibration on request (also allowed outside service mode)
  if (cmd == "CALIBRATE") {
    doCalibrate();
    return;
  }

  // Grasp selection (exact match)
  FingersController::GraspType grasp = FingersController::getGraspTypeByString(cmd);
  if (grasp != FingersController::GraspType::_MAX && cmd == FingersController::getGraspStringByType(grasp)) {
    if (refuseIfNotCalibrated()) return;
    g_new_grasp_type = grasp;
    reply("OK GRASP");
    return;
  }

  // Closure percentage: the whole line must be an integer 0..100
  if (parseIntStrict(cmd, 0, 100, a)) {
    if (refuseIfNotCalibrated()) return;
    if (refuseIfHot(a > g_newClosurePercent)) return;
    g_newClosurePercent = a;
    g_out->printf("OK CLOSURE %d\n", a);
    return;
  }

  // ROS a b c d e: all five values validated before any motion
  if (cmd.startsWith("ROS ")) {
    int v[5];
    int consumed = 0;
    int n = sscanf(cmd.c_str(), "ROS %d %d %d %d %d%n", &v[0], &v[1], &v[2], &v[3], &v[4], &consumed);
    bool valid = (n == 5) && ((size_t)consumed == cmd.length());
    for (int i = 0; valid && i < 5; ++i) {
      if (v[i] < 0 || v[i] > 100) valid = false;
    }
    if (!valid) {
      reply("ERR ROS");
      return;
    }
    if (refuseIfNotCalibrated()) return;
    bool rosCloses = false;
    for (int i = 0; i < 5; ++i) {
      if (v[i] > g_lastRos[i]) rosCloses = true;
    }
    if (refuseIfHot(rosCloses)) return;
    for (int i = 0; i < 5; ++i) g_lastRos[i] = v[i];
    const u8 IDN = 5;
    FingersController::VectorIdx IDXs[IDN] = { FingersController::VectorIdx::Index, FingersController::VectorIdx::Middle, FingersController::VectorIdx::Ring, FingersController::VectorIdx::Thumb, FingersController::VectorIdx::ThumbRot };
    u8 Factor[IDN] = { (u8)v[0], (u8)v[1], (u8)v[2], (u8)v[3], (u8)v[4] };
    u16 Speed[IDN] = { 3000, 3000, 3000, 3000, 3000 };
    u8 Acc[IDN] = { 0, 0, 0, 0, 0 };  // 0 = maximum acceleration (SWEEP 28/11: shortest reversal delay)
    fc.move(IDN, IDXs, Factor, Speed, Acc);  // async: holdUpdate() lowers the torque when the fingers stop
    return;
  }

  // Single finger moves (factor 0..100)
  {
    static const char *FCMD[5] = { "FI ", "FM ", "FR ", "FT ", "RT " };
    static const FingersController::VectorIdx FIDX[5] = { FingersController::VectorIdx::Index, FingersController::VectorIdx::Middle,
                                                          FingersController::VectorIdx::Ring, FingersController::VectorIdx::Thumb,
                                                          FingersController::VectorIdx::ThumbRot };
    for (int f = 0; f < 5; ++f) {
      if (parseOneArg(cmd, FCMD[f], 0, 100, a)) {
        if (refuseIfNotCalibrated()) return;
        if (refuseIfHot(a > g_lastFinger[f])) return;
        g_lastFinger[f] = a;
        moveFinger(FIDX[f], a);
        return;
      }
    }
  }

  // Read-only commands
  if (parseOneArg(cmd, "INFO ", 1, 5, a)) {
    int IDX = fc.getVectorIndexByMotorID(a);
    if (IDX < 0 || IDX >= FingersController::SERVOS_SIZE) {
      g_out->printf("ERR ID %d\n", a);
      return;
    }
    fc.printFeedback(a);
    g_out->printf("Factor: %d\n", fc.getFactorFromPos(IDX, fc.readPos(a)));
    return;
  }
  if (cmd == "POS") {
    u8 IDN = 4;
    u8 IDs[IDN] = { 1, 2, 3, 4 };
    s16 pos[IDN];
    fc.readPositions(IDN, IDs, pos);
    g_out->printf("Positions: %d %d %d %d\n", pos[0], pos[1], pos[2], pos[3]);
    return;
  }
  // Holding phase behaviour of grasps and ROS (stored, kept after a restart)
  if (cmd == "STOPONHIT ON" || cmd == "STOPONHIT OFF") {
    bool on = cmd == "STOPONHIT ON";
    fc.setStopOnLoadHit(on);
    saveStopOnLoadHit(on);
    reply(on ? "OK STOPONHIT ON: on contact the fingers stay where they stopped" : "OK STOPONHIT OFF: on contact the fingers keep pushing with the hold torque");
    return;
  }
  if (cmd == "STOPONHIT") {
    reply(fc.stopOnLoadHit() ? "STOPONHIT ON" : "STOPONHIT OFF");
    return;
  }
  if (cmd == "CONTROL") {
    if (refuseIfNotCalibrated()) return;  // e.g. after INSTALL: calibrate first
    gFsmState = FSM::Control;
    reply("OK CONTROL");
    return;
  }
  if (cmd == "HELP") {
    reply("Commands: CALIBRATE, TELEMETRY ON|OFF, POWER|BAR|MONKEY|PINCH1|PINCH2, 0..100, ROS a b c d e, FI|FM|FR|FT|RT n, INFO id, POS, STOPONHIT [ON|OFF], CONTROL,");
    reply("LOGOUT, SETPASS old new, PAIRING, UNPAIR ALL, SERVICE ON");
    return;
  }

  // Service mode: calibration, tendon installation, raw positions, torque limits
  if (cmd == "SERVICE ON") {
    g_serviceMode = true;
    reply("OK SERVICE ON");
    return;
  }
  if (g_serviceMode && processServiceCommand(cmd)) return;

  reply(g_serviceMode ? "ERR UNKNOWN" : "ERR UNKNOWN (service commands need SERVICE ON)");
}

/// Moves to the start pose of the selected grasp (called from loop()).
void prepareGrasp() {

  if (g_grasp_type < FingersController::GraspType::_MAX) {
    fc.prepareGrasp(g_grasp_type);
  }
  g_preparation = false;
}

/// Telemetry: ROSPOS, ROSLOAD, ROSVOLT, ROSTEMP, ROSAMPR lines (every 100 ms to authenticated channels with TELEMETRY ON).
void sendRosFeedback(Stream &out) {
  u8 factors[FingersController::SERVOS_SIZE];
  s16 load[FingersController::SERVOS_SIZE];
  u8 volt[FingersController::SERVOS_SIZE];
  u8 temp[FingersController::SERVOS_SIZE];
  s16 ampr[FingersController::SERVOS_SIZE];
  fc.readFeedback(load, volt, temp, ampr);
  if (g_calibrated) {
    fc.readFactors(factors);
    out.printf("ROSPOS %d %d %d %d %d\n", factors[0], factors[1], factors[2], factors[3], factors[4]);
  } else {
    out.println("ROSPOS -1 -1 -1 -1 -1");  // positions unknown until CALIBRATE
  }
  out.printf("ROSLOAD %d %d %d %d %d\n", load[0], load[1], load[2], load[3], load[4]);
  out.printf("ROSVOLT %d %d %d %d %d\n", volt[0], volt[1], volt[2], volt[3], volt[4]);
  out.printf("ROSTEMP %d %d %d %d %d\n", temp[0], temp[1], temp[2], temp[3], temp[4]);
  out.printf("ROSAMPR %d %d %d %d %d\n", ampr[0], ampr[1], ampr[2], ampr[3], ampr[4]);
}

/// Reads one line, trims it; lines longer than MAX_LINE_LEN are dropped.
bool readLine(Stream &in, String &line) {
  line = in.readStringUntil('\n');
  line.trim();
  if (line.length() > MAX_LINE_LEN) {
    line = "";
    return false;
  }
  return line.length() > 0;
}

/// Help text shown on USB while the hand is not provisioned.
void printProvisioningHelp(Stream &out) {
  out.println("NOT PROVISIONED - manufacturer setup, one time only:");
  out.println("  FACTORY PROVISION <serial> <L|R> <password>");
  out.println("  serial:   year-number as on the nameplate, e.g. 2026-00001");
  out.println("  L|R:      model, Yeah Hand L (left) or Yeah Hand R (right)");
  out.println("  password: 10-32 characters, no spaces (use a random one, write it on the label)");
  out.println("  example:  FACTORY PROVISION 2026-00001 L <random password>");
  out.println("  FACTORY STATUS shows the current state.");
}

/// Reads all pending lines of one channel: FACTORY on USB only, nothing else until provisioned; of several ROS lines only the last is executed.
void readChannel(Stream &in, HandSecurity::Session &session, bool isUsb) {
  String lastPosCmd = "";
  String cmd;
  while (in.available()) {
    if (!readLine(in, cmd)) continue;
    if (isUsb && HandSecurity::handleFactoryCommand(cmd, in)) continue;
    if (!HandSecurity::isProvisioned()) {
      printProvisioningHelp(in);  // any other line on an unprovisioned hand
      continue;
    }
    if (!isUsb && cmd.startsWith("FACTORY")) {
      session.out->println("ERR FACTORY COMMANDS ONLY ON USB");
      continue;
    }
    if (cmd.startsWith("ROS ")) {
      lastPosCmd = cmd;  // only the most recent position command is executed
    } else {
      processStringCmd(cmd, session);
    }
  }
  if (lastPosCmd.length() > 0) {
    processStringCmd(lastPosCmd, session);
  }
}

/// Bluetooth link lost: ends service mode, cancels pending motion; the hand holds its position (an object is not released).
void enterSafeStateAfterLinkLoss() {
  g_telemetryBt = true;  // default for the next connection
  g_serviceMode = false;
  gFsmState = FSM::Control;
  g_closure = false;
  g_preparation = false;
  g_new_grasp_type = g_grasp_type;
  g_newClosurePercent = g_closurePercent;
}

/// Main loop: security housekeeping, reads USB and Bluetooth, CYCLE/TLOG, executes grasp changes and closures in FSM::Control, INSTALL once, telemetry every 100 ms, holding phase, safety check every second.
void loop() {
  if (!HandSecurity::isProvisioned()) {
    readChannel(Serial, HandSecurity::usbSession(), true);  // FACTORY commands only
    return;
  }

  HandSecurity::loop();
  if (HandSecurity::takeBluetoothLinkClosedEvent()) enterSafeStateAfterLinkLoss();

  readChannel(Serial, HandSecurity::usbSession(), true);
  readChannel(SerialBT, HandSecurity::bluetoothSession(), false);

  cycleUpdate();
  tlogUpdate();

  if (gFsmState == FSM::Control && g_calibrated) {  // no motion before CALIBRATE
    if (g_new_grasp_type != g_grasp_type) {
      auto full_cmd = FingersController::getGraspStringByType(g_new_grasp_type);
      String msg = full_cmd + " GRASP ENABLED";

      g_out->println(msg);

      g_preparation = true;
      g_closure = false;
      g_grasp_type = g_new_grasp_type;
    }

    if (g_newClosurePercent != g_closurePercent) {

      g_preparation = false;
      g_closure = true;
      g_closurePercent = g_newClosurePercent;
    }

    if (g_preparation) {
      prepareGrasp();
    }

    if (g_closure) {
      fc.action(g_grasp_type, g_closurePercent);
      g_closure = false;
    }

  } else if (gFsmState == FSM::TendonInstall) {

    g_out->println("Tendon Install..");
    fc.tendonInstallation();
    g_out->println("Please install tendons.");
    gFsmState = FSM::DoNothing;  // once: the servos keep the position

  } else if (gFsmState == FSM::Testing) {
    // test();
  } else if (gFsmState == FSM::DoNothing) {
    delay(10);
  }

  // Telemetry only to authenticated sessions
  static auto t_prev_ros_feedback = millis();
  auto t_now_ros_feedback = millis();
  if (t_now_ros_feedback - t_prev_ros_feedback > 100) {
    if (HandSecurity::bluetoothSession().authenticated && g_telemetryBt) sendRosFeedback(SerialBT);
    if (HandSecurity::usbSession().authenticated && g_telemetryUsb) sendRosFeedback(Serial);
    t_prev_ros_feedback = t_now_ros_feedback;
  }

  fc.holdUpdate();  // holding phase: lower torque once the fingers have stopped

  static auto t_safety = millis();
  if (millis() - t_safety > 1000) {
    fc.safetyFeature();
    t_safety = millis();
  }

  static long t_prev_loop = micros();
  long t_cur_loop = micros();
  while (micros() - t_prev_loop < 100)
    ;
  t_prev_loop = t_cur_loop;
}
