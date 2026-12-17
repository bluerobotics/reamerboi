/*
 * ReamerBoi - automated drill/reamer on a Teknic ClearCore (Arduino IDE).
 *
 *   M-0: Z feed axis, ClearPath-SD (step/dir). 0 = top hard stop, positive = down.
 *   M-1: Spindle,     ClearPath-SD (step/dir). Positive = cutting direction.
 *
 * Talks to the BR Equipment Control App over USB with plain text lines:
 *   in:  "drill 35 0.5\n"
 *   out: "REAMERBOI_DONE: drill", "REAMERBOI_ERROR: drill - not homed",
 *        "REAMERBOI_TELEM: state=idle;homed=1;z_pos=12.30;..."
 *
 * MSP setup expected on both motors: Step and Direction input, HLFB mode
 * "Measured Torque" at 482 Hz so torque is reported continuously while enabled.
 * ("ASG-Position w/ Measured Torque" only reports torque during moves.)
 * MSP homing OFF on Z - the firmware homes by torque.
 *
 * Z has no position feedback and falls (to ~215 mm) when unpowered, so any time
 * the Z motor loses power its position is treated as unknown until re-homed.
 */
#include "ClearCore.h"

#define FEED    ConnectorM0
#define SPINDLE ConnectorM1

// ---- Machine settings: must match MSP and the mechanics ----
const float FEED_STEPS_PER_MM     = 800.0 / 5.0;  // MSP input resolution / lead screw pitch (mm)
const float SPINDLE_STEPS_PER_REV = 800.0;        // MSP input resolution
const bool  Z_INVERT_DIRECTION    = true;         // flip if Z moves the wrong way (positive must be down)
const float Z_MIN_MM              = 0.0;
const float Z_MAX_MM              = 250.0;        // soft limit; the axis can physically sag to ~260
const float Z_MAX_SPEED_MM_S      = 201.0;
const float Z_ACCEL_MM_S2         = 600.0;
const float SPINDLE_MAX_RPM       = 3070.0;
const float SPINDLE_ACCEL_RPM_S   = 5000.0;

// ---- Homing ----
// Primary: drive up until the home sensor triggers and zero there. Reaching HOME_TORQUE_PCT
// first means Z hit the hard stop without seeing the sensor, which is an error.
// HOME_WITH_SENSOR = false homes on torque alone (zero at the hard stop) if the sensor fails.
// Sensor: NPN N.O. prox (AutomationDirect DW-AS-611-M12) on DI-6. ClearCore inputs have a
// built-in pull-up, so a broken wire reads "no target" and homing ends in the torque error.
#define HOME_SENSOR ConnectorDI6
const bool  HOME_WITH_SENSOR      = true;
const float HOME_SENSOR_Z_MM      = 0.0;    // Z value assigned where the sensor triggers
const float HOME_CLEAR_MM         = 10.0;   // if the sensor is already on, move down this far to clear it first
const float HOME_SPEED_MM_S       = 20.0;
const float HOME_TORQUE_PCT       = 10.0;   // % of max torque; must be above the torque needed to lift Z
const uint32_t HOME_SETTLE_MS     = 50;     // after reaching homing speed, let the accel torque spike die out
                                            // (Z can travel ~0.3 mm before torque is watched)
const float HOME_MAX_TRAVEL_MM    = 320.0;  // give up if no hard stop is found within this
const float HOME_BACKOFF_MM       = 0.5;    // torque-only homing: back off the stop after zeroing

// ---- Light curtain (JLCMC LE066ANCPE02G, NPN normally closed) on DI-7 ----
// Wiring: brown +24V, blue 0V (same 0V as ClearCore), white signal -> DI-7.
// Beams clear = output ON (pulls DI-7 low = State() true). Beams blocked, a broken wire or
// an unpowered curtain all leave DI-7 floating high = tripped, so it fails safe.
// If anything moves (Z or spindle) while the curtain is blocked: Z stops but stays powered
// (unpowered it would fall), the spindle brakes and powers down, and the machine latches in
// "estop" until the curtain is clear and "reset" is sent. While idle, a blocked curtain only
// refuses motion commands, so the operator can load parts without tripping it.
#define CURTAIN ConnectorDI7
const bool  CURTAIN_ENABLED          = true;
const bool  CURTAIN_TRIP_WHEN_IDLE   = false;   // true = latch the e-stop even when nothing is moving
const float Z_ESTOP_DECEL_MM_S2      = 2000.0;  // Z stop rate on a trip (from 150 mm/s: ~6 mm)
const float SPINDLE_ESTOP_DECEL_RPM_S = 20000.0; // spindle braking rate on a trip (3000 rpm: ~0.15 s)

// ---- Crash detection during move_z / drill ----
// If homing zeroed early (false torque spike), Z is offset and a move can run into an end.
// Must be above the torque used for lifting and normal drilling/reaming thrust.
const float Z_CRASH_TORQUE_PCT    = 10.0;

// ---- Spindle load protection (torque in % of peak, from HLFB) ----
const float SPINDLE_TORQUE_LIMIT_PCT = 60.0;  // stop if the cutting load stays above this...
const uint32_t SPINDLE_OVERLOAD_MS   = 250;   // ...for this long (ignores short spikes)
const float SPINDLE_STUCK_TORQUE_PCT = 95.0;  // torque pegged this high while turning = stalled
const uint32_t SPINDLE_STUCK_MS      = 100;

const uint32_t TELEM_INTERVAL_MS  = 100;
const char *FW_VERSION = "0.3.0";

enum State { IDLE, HOME_ENABLE, HOME_CLEAR, HOME_SEEK, HOME_BACKOFF, MOVING, FEEDING, DWELLING, RETRACTING, FAULT, ESTOP };
const char *STATE_NAMES[] = { "idle", "homing", "homing", "homing", "homing", "moving", "feeding", "dwelling", "retracting", "fault", "estop" };

State state = IDLE;
bool homed = false;          // false = Z position unknown
const char *activeCmd = "";  // Z command that still owes a DONE
uint32_t stateTimer = 0;
float drillStartZ = 0;
float drillFeed = 0;
float dwellS = 0;
float moveTargetMm = 0;      // kept so a paused move can be resumed
float moveSpeedMmS = 0;
bool paused = false;
uint32_t pausedDwellMs = 0;

float spindleRpm = 0;
bool spindlePending = false;   // waiting to reach spindleRpm (then idle if it's 0)
bool spindleEnabling = false;  // powering up before spinning
uint32_t spindleTimer = 0;
const char *spindleCmd = "";   // command owed a DONE, "" for none
uint32_t loopMaxUs = 0;        // longest loop() pass since the last telemetry line

int32_t mmToSteps(float mm) { return (int32_t)(mm * FEED_STEPS_PER_MM); }
int32_t rpmToSteps(float rpm) { return (int32_t)(rpm * SPINDLE_STEPS_PER_REV / 60.0); }
float zPos() { return FEED.PositionRefCommanded() / FEED_STEPS_PER_MM; }

// Reads 0 when the motor is disabled - an unpowered ClearPath doesn't report torque.
float torque(MotorDriver &motor) {
  float t = motor.HlfbPercent();
  return t == MotorDriver::HLFB_DUTY_UNKNOWN ? 0 : t;
}

// With "Measured Torque" a healthy motor sends a torque PWM instead of a solid HLFB.
bool hlfbOn(MotorDriver &motor) {
  MotorDriver::HlfbStates s = motor.HlfbState();
  return s == MotorDriver::HLFB_ASSERTED || s == MotorDriver::HLFB_HAS_MEASUREMENT;
}

void reply(const char *type, const char *cmd, const char *detail = nullptr) {
  if (!Serial) return;
  Serial.print("REAMERBOI_");
  Serial.print(type);
  Serial.print(": ");
  Serial.print(cmd);
  if (detail) {
    Serial.print(" - ");
    Serial.print(detail);
  }
  Serial.println();
}

void sendTelemetry() {
  if (!Serial) return;
  Serial.print("REAMERBOI_TELEM: state=");
  Serial.print(paused ? "paused" : STATE_NAMES[state]);
  Serial.print(";homed=");
  Serial.print(homed ? 1 : 0);
  Serial.print(";z_enabled=");
  Serial.print(FEED.EnableRequest() ? 1 : 0);
  Serial.print(";home_sensor=");
  Serial.print(homeSensorOn() ? 1 : 0);
  Serial.print(";light_curtain=");
  Serial.print(curtainClear() ? 1 : 0);
  Serial.print(";z_pos=");
  Serial.print(zPos(), 2);
  Serial.print(";z_torque=");
  Serial.print(torque(FEED), 1);
  Serial.print(";spindle_rpm=");
  Serial.print(SPINDLE.VelocityRefCommanded() * 60.0 / SPINDLE_STEPS_PER_REV, 0);
  Serial.print(";spindle_torque=");
  Serial.print(torque(SPINDLE), 1);
  // Longest loop pass since the last line. The curtain is checked once per pass, so this is
  // the worst-case firmware delay before a trip; it should be well under 1 ms.
  Serial.print(";loop_ms=");
  Serial.println(loopMaxUs / 1000.0, 2);
  loopMaxUs = 0;
}

// ---- Motion helpers ----

void startZMove(float targetMm, float speedMmS) {
  moveTargetMm = targetMm;
  moveSpeedMmS = speedMmS;
  FEED.VelMax(mmToSteps(speedMmS));
  FEED.Move(mmToSteps(targetMm), MotorDriver::MOVE_TARGET_ABSOLUTE);
}

// ClearCore inputs are negative-true, so State() is true while the NPN sensor sees the target.
bool homeSensorOn() { return HOME_SENSOR.State() != 0; }

// True while every beam is clear (NPN N.C. output conducting).
bool curtainClear() { return !CURTAIN_ENABLED || CURTAIN.State() != 0; }

void startHomeSeek() {
  stateTimer = 0;  // set once the ramp is done
  state = HOME_SEEK;
  if (!FEED.MoveVelocity(-mmToSteps(HOME_SPEED_MM_S))) fault("z move rejected");
}

bool zMoveDone() {
  return FEED.StepsComplete() && hlfbOn(FEED);
}

void finishZ() {
  reply("DONE", activeCmd);
  activeCmd = "";
  state = IDLE;
}

void setSpindle(float rpm, const char *cmd) {
  spindleRpm = rpm;
  spindleCmd = cmd;
  spindlePending = true;
  if (rpm > 0) {
    if (SPINDLE.EnableRequest()) {
      if (!SPINDLE.MoveVelocity(rpmToSteps(rpm))) fault("spindle move rejected");
    } else {
      SPINDLE.EnableRequest(true);
      spindleEnabling = true;
      spindleTimer = millis();
    }
  } else {
    // Ramp down, then updateSpindle() de-energizes it.
    spindleEnabling = false;
    SPINDLE.MoveStopDecel();
  }
}

void stopAll() {
  if (state >= HOME_ENABLE && state <= HOME_BACKOFF) homed = false;
  FEED.MoveStopAbrupt();
  setSpindle(0, "");  // ramp down and idle without sending a DONE
  paused = false;
  activeCmd = "";
}

// Z unpowered = it can fall, so its position is no longer known.
void idleZ() {
  FEED.MoveStopAbrupt();
  FEED.EnableRequest(false);
  homed = false;
  paused = false;
}

void fault(const char *reason) {
  FEED.MoveStopAbrupt();
  SPINDLE.MoveStopAbrupt();
  spindleRpm = 0;
  spindlePending = false;
  spindleEnabling = false;
  paused = false;
  homed = false;
  state = FAULT;
  reply("ERROR", activeCmd[0] ? activeCmd : "fault", reason);
  activeCmd = "";
}

// ---- Light curtain e-stop ----

bool machineMoving() {
  bool zActive = state != IDLE && state != FAULT && state != ESTOP;
  return zActive || spindleEnabling || SPINDLE.VelocityRefCommanded() != 0;
}

void curtainEStop() {
  if (state >= HOME_ENABLE && state <= HOME_BACKOFF) homed = false;  // homing didn't finish

  // Z: fast controlled stop and keep it powered so it holds instead of falling.
  // Position stays known (if the stop is too hard and Z faults, checkFaults() unhomes it).
  if (FEED.EnableRequest()) FEED.MoveStopDecel(mmToSteps(Z_ESTOP_DECEL_MM_S2));

  // Spindle: brake hard, then updateSpindle() de-energizes it once stopped.
  if (spindleEnabling || !SPINDLE.EnableRequest()) {
    SPINDLE.EnableRequest(false);
    spindlePending = false;
  } else {
    SPINDLE.MoveStopDecel(rpmToSteps(SPINDLE_ESTOP_DECEL_RPM_S));
    spindlePending = true;
  }
  spindleEnabling = false;
  spindleRpm = 0;

  // Fail whatever command was running so a job script stops instead of waiting.
  bool told = false;
  if (activeCmd[0]) { reply("ERROR", activeCmd, "light curtain tripped"); told = true; }
  if (spindleCmd[0] && spindleCmd != activeCmd) { reply("ERROR", spindleCmd, "light curtain tripped"); told = true; }
  if (!told) reply("ERROR", "estop", "light curtain tripped");
  activeCmd = "";
  spindleCmd = "";
  paused = false;
  state = ESTOP;
}

void checkCurtain() {
  if (curtainClear() || state == ESTOP || state == FAULT) return;
  if (CURTAIN_TRIP_WHEN_IDLE || machineMoving()) curtainEStop();
}

// Shared refusal for anything that would start motion.
bool motionBlocked(const char *cmd) {
  if (state == ESTOP)  { reply("ERROR", cmd, "light curtain e-stop - clear the area and reset"); return true; }
  if (!curtainClear()) { reply("ERROR", cmd, "light curtain blocked"); return true; }
  return false;
}

// Z commands need a homed, idle machine.
bool zReady(const char *cmd) {
  if (motionBlocked(cmd)) return false;
  if (state == FAULT) { reply("ERROR", cmd, "in fault, run home"); return false; }
  if (state != IDLE)  { reply("ERROR", cmd, "busy"); return false; }
  if (!homed)         { reply("ERROR", cmd, "z position unknown, run home"); return false; }
  return true;
}

bool cutting() { return state == FEEDING || state == DWELLING || state == RETRACTING; }

// ---- Commands ----

void handleCommand(char *line) {
  char *cmd = strtok(line, " ");
  if (!cmd) return;

  float arg[3] = { 0, 0, 0 };
  int argc = 0;
  char *tok;
  while (argc < 3 && (tok = strtok(nullptr, " ")) != nullptr) {
    arg[argc++] = atof(tok);
  }

  if (!strcasecmp(cmd, "DISCOVER_DEVICE")) {
    Serial.print("DISCOVERY_RESPONSE: DEVICE_ID=reamerboi PORT=8888 FW=");
    Serial.println(FW_VERSION);
  }
  else if (!strcasecmp(cmd, "cancel") || !strcasecmp(cmd, "abort")) {
    stopAll();
    if (state != FAULT && state != ESTOP) state = IDLE;  // cancel never clears an e-stop
    reply("INFO", "cancel", "stopped");
  }
  else if (!strcasecmp(cmd, "reset")) {
    // Sent by the app's Reset button. A faulted motor can only clear by re-enabling, so
    // leave both disabled and let "home" bring them back.
    // A light curtain e-stop clears only once every beam is clear; Z stayed powered, so
    // it stays homed and can be jogged out of the hole right away.
    if (state == ESTOP && !curtainClear()) return reply("ERROR", cmd, "light curtain still blocked");
    stopAll();
    if (state == FAULT) {
      idleZ();
      SPINDLE.EnableRequest(false);
    }
    state = IDLE;
    reply("DONE", "reset");
  }
  else if (!strcasecmp(cmd, "pause")) {
    // Feed hold: Z stops, spindle keeps turning so the tool isn't left stalled in the hole.
    if (paused || (state != MOVING && !cutting())) return reply("INFO", cmd, "nothing to pause");
    if (state == DWELLING) {
      pausedDwellMs = millis() - stateTimer;
    } else {
      FEED.MoveStopDecel();
    }
    paused = true;
    reply("INFO", cmd, "paused");
  }
  else if (!strcasecmp(cmd, "resume")) {
    if (!paused) return reply("INFO", cmd, "not paused");
    if (!curtainClear()) return reply("ERROR", cmd, "light curtain blocked");
    paused = false;
    if (state == DWELLING) {
      stateTimer = millis() - pausedDwellMs;
    } else {
      startZMove(moveTargetMm, moveSpeedMmS);
    }
    reply("INFO", cmd, "resumed");
  }
  else if (!strcasecmp(cmd, "idle_z")) {
    if (state != IDLE && state != FAULT && state != ESTOP) return reply("ERROR", cmd, "busy");
    idleZ();
    reply("DONE", cmd);
  }
  else if (!strcasecmp(cmd, "disable")) {
    idleZ();
    SPINDLE.MoveStopAbrupt();
    SPINDLE.EnableRequest(false);
    spindleRpm = 0;
    spindlePending = false;
    spindleEnabling = false;
    state = IDLE;
    activeCmd = "";
    reply("DONE", "disable");
  }
  else if (!strcasecmp(cmd, "home")) {
    if (motionBlocked(cmd)) return;
    if (state != IDLE && state != FAULT) return reply("ERROR", cmd, "busy");
    if (SPINDLE.VelocityRefCommanded() != 0) return reply("ERROR", cmd, "stop spindle first");
    // Power-cycling Z clears its faults before homing. The spindle is left idle;
    // spindle_on re-enables it (which clears its faults the same way).
    FEED.ClearAlerts();
    SPINDLE.ClearAlerts();
    FEED.EnableRequest(false);
    SPINDLE.EnableRequest(false);
    spindleRpm = 0;
    spindlePending = false;
    spindleEnabling = false;
    homed = false;
    paused = false;
    activeCmd = "home";
    stateTimer = millis();
    state = HOME_ENABLE;
  }
  else if (!strcasecmp(cmd, "move_z")) {
    // move_z <position mm> <speed mm/s>
    if (!zReady(cmd)) return;
    if (argc < 2) return reply("ERROR", cmd, "usage: move_z <position> <speed>");
    if (arg[0] < Z_MIN_MM || arg[0] > Z_MAX_MM) return reply("ERROR", cmd, "position must be 0 to 210");
    if (arg[1] <= 0 || arg[1] > Z_MAX_SPEED_MM_S) return reply("ERROR", cmd, "bad speed");
    startZMove(arg[0], arg[1]);
    activeCmd = "move_z";
    state = MOVING;
  }
  else if (!strcasecmp(cmd, "jog_z")) {
    // jog_z <distance mm, + is down> <speed mm/s> - clamped to the 0..210 range
    if (!zReady(cmd)) return;
    if (argc < 2) return reply("ERROR", cmd, "usage: jog_z <distance> <speed>");
    if (arg[1] <= 0 || arg[1] > Z_MAX_SPEED_MM_S) return reply("ERROR", cmd, "bad speed");
    float target = constrain(zPos() + arg[0], Z_MIN_MM, Z_MAX_MM);
    startZMove(target, arg[1]);
    activeCmd = "jog_z";
    state = MOVING;
  }
  else if (!strcasecmp(cmd, "drill")) {
    // drill <end z mm> <feed mm/s> [dwell s] - feeds from the current Z to end_z and back at feed speed.
    if (!zReady(cmd)) return;
    if (argc < 2) return reply("ERROR", cmd, "usage: drill <end_z> <feed> [dwell]");
    if (arg[0] <= zPos() || arg[0] > Z_MAX_MM) return reply("ERROR", cmd, "end_z must be below current z and at most 210");
    if (arg[1] <= 0 || arg[1] > Z_MAX_SPEED_MM_S) return reply("ERROR", cmd, "bad feed");
    if (spindleRpm <= 0 || spindlePending) return reply("ERROR", cmd, "spindle not at speed");
    drillStartZ = zPos();
    drillFeed = arg[1];
    dwellS = argc >= 3 ? arg[2] : 0;
    startZMove(arg[0], drillFeed);
    activeCmd = "drill";
    state = FEEDING;
  }
  else if (!strcasecmp(cmd, "spindle_on")) {
    // spindle_on <rpm>
    if (motionBlocked(cmd)) return;
    if (!homed || state == FAULT) return reply("ERROR", cmd, "z position unknown, run home");
    if (cutting()) return reply("ERROR", cmd, "busy");
    if (argc < 1 || arg[0] <= 0 || arg[0] > SPINDLE_MAX_RPM) return reply("ERROR", cmd, "bad rpm");
    setSpindle(arg[0], "spindle_on");
  }
  else if (!strcasecmp(cmd, "spindle_off")) {
    if (cutting()) return reply("ERROR", cmd, "busy");
    setSpindle(0, "spindle_off");
  }
  else {
    reply("ERROR", cmd, "unknown command");
  }
}

void readSerial() {
  static char buf[64];
  static uint8_t len = 0;
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len > 0) {
        buf[len] = '\0';
        handleCommand(buf);
        len = 0;
      }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

// ---- State machine ----

void updateZ() {
  if (paused) return;
  switch (state) {
    case HOME_ENABLE:
      if (!FEED.EnableRequest()) {
        if (millis() - stateTimer > 250) {
          FEED.EnableRequest(true);
          stateTimer = millis();
        }
      } else if (millis() - stateTimer > 250 && hlfbOn(FEED)) {
        // Position is unknown here, so measure travel from wherever Z happens to be.
        FEED.PositionRefSet(0);
        FEED.ClearAlerts();  // same stale-alert issue as the spindle
        if (HOME_WITH_SENSOR && homeSensorOn()) {
          // Already in the sensor zone: back out first so the trigger is always approached from below.
          state = HOME_CLEAR;
          startZMove(HOME_CLEAR_MM, HOME_SPEED_MM_S);
        } else {
          startHomeSeek();
        }
      } else if (millis() - stateTimer > 5000) {
        fault("z motor did not enable");
      }
      break;

    case HOME_CLEAR:
      if (FEED.CruiseVelocityReached() && fabsf(torque(FEED)) >= HOME_TORQUE_PCT) {
        idleZ();
        fault("hit an end while backing off the home sensor");
      } else if (zMoveDone()) {
        if (homeSensorOn()) fault("home sensor stuck on - check sensor and wiring");
        else startHomeSeek();
      }
      break;

    case HOME_SEEK: {
      if (stateTimer == 0 && FEED.CruiseVelocityReached()) stateTimer = millis();
      bool torqueHit = stateTimer != 0 && millis() - stateTimer > HOME_SETTLE_MS &&
                       fabsf(torque(FEED)) >= HOME_TORQUE_PCT;
      if (HOME_WITH_SENSOR && homeSensorOn()) {
        FEED.MoveStopAbrupt();
        FEED.PositionRefSet(mmToSteps(HOME_SENSOR_Z_MM));
        homed = true;
        finishZ();
      } else if (HOME_WITH_SENSOR && torqueHit) {
        idleZ();
        fault("hit the hard stop before the home sensor - check sensor, wiring and target");
      } else if (torqueHit) {
        FEED.MoveStopAbrupt();
        FEED.PositionRefSet(0);
        startZMove(HOME_BACKOFF_MM, HOME_SPEED_MM_S);
        state = HOME_BACKOFF;
      } else if (zPos() < -HOME_MAX_TRAVEL_MM) {
        fault(HOME_WITH_SENSOR ? "home sensor not found" : "no hard stop found");
      }
      break;
    }

    case HOME_BACKOFF:
      if (zMoveDone()) {
        homed = true;
        finishZ();
      }
      break;

    case MOVING:
      if (zMoveDone()) finishZ();
      break;

    case FEEDING:
      if (zMoveDone()) {
        stateTimer = millis();
        state = DWELLING;
      }
      break;

    case DWELLING:
      if (millis() - stateTimer >= dwellS * 1000) {
        startZMove(drillStartZ, drillFeed);
        state = RETRACTING;
      }
      break;

    case RETRACTING:
      if (zMoveDone()) finishZ();
      break;

    default:
      break;
  }
}

void updateSpindle() {
  if (spindleEnabling) {
    if (millis() - spindleTimer > 250 && hlfbOn(SPINDLE)) {
      spindleEnabling = false;
      // A ClearPath slow to report ready leaves a stale "faulted" alert, and ClearCore
      // rejects every move while any alert is set.
      SPINDLE.ClearAlerts();
      if (!SPINDLE.MoveVelocity(rpmToSteps(spindleRpm))) fault("spindle move rejected");
    } else if (millis() - spindleTimer > 5000) {
      fault("spindle did not enable");
    }
    return;
  }
  if (spindlePending && SPINDLE.VelocityRefCommanded() == rpmToSteps(spindleRpm)) {
    spindlePending = false;
    if (spindleRpm == 0) SPINDLE.EnableRequest(false);
    if (spindleCmd[0]) reply("DONE", spindleCmd);
  }
}

// ClearCore flags MotorInFault when a motor is enabled but its HLFB is off, which also
// catches motor power being cut. Skipped while the motors are still coming up.
void checkFaults() {
  if (state == HOME_ENABLE || state == FAULT) return;
  if (FEED.StatusReg().bit.MotorInFault) {
    idleZ();
    fault("z motor fault or lost power (a crash can trip this too)");
  }
  else if (!spindleEnabling && SPINDLE.StatusReg().bit.MotorInFault) {
    // A stalled ClearPath shuts itself down on tracking error, so while turning it's most likely stuck.
    bool turning = SPINDLE.VelocityRefCommanded() != 0;
    fault(turning ? "spindle stuck or motor fault" : "spindle motor fault or lost power");
  }
  else if (!paused && (state == MOVING || state == FEEDING || state == RETRACTING) &&
           fabsf(torque(FEED)) >= Z_CRASH_TORQUE_PCT) {
    // Stop pushing into whatever it hit and drop Z power; position is no longer trustworthy.
    idleZ();
    fault("z crashed into an end - homing probably zeroed early, re-home");
  }
}

void spindleTrip(const char *reason) {
  fault(reason);
  SPINDLE.EnableRequest(false);  // stop it twisting against whatever it's caught on
}

void checkSpindleLoad() {
  static uint32_t overSince = 0;
  static uint32_t stuckSince = 0;
  // ESTOP: braking torque isn't a jam, don't let it turn the e-stop into a fault.
  if (state == FAULT || state == ESTOP || spindleEnabling || SPINDLE.VelocityRefCommanded() == 0) {
    overSince = stuckSince = 0;
    return;
  }
  float t = fabsf(torque(SPINDLE));
  uint32_t now = millis();

  if (t < SPINDLE_STUCK_TORQUE_PCT) stuckSince = 0;
  else if (!stuckSince) stuckSince = now;
  else if (now - stuckSince >= SPINDLE_STUCK_MS) return spindleTrip("spindle stuck");

  // Only at speed: spin-up/down torque isn't cutting load.
  if (spindlePending || t < SPINDLE_TORQUE_LIMIT_PCT) overSince = 0;
  else if (!overSince) overSince = now;
  else if (now - overSince >= SPINDLE_OVERLOAD_MS) return spindleTrip("spindle torque limit exceeded");
}

void setup() {
  Serial.begin(9600);

  HOME_SENSOR.Mode(Connector::INPUT_DIGITAL);
  CURTAIN.Mode(Connector::INPUT_DIGITAL);

  MotorMgr.MotorInputClocking(MotorManager::CLOCK_RATE_NORMAL);
  MotorMgr.MotorModeSet(MotorManager::MOTOR_ALL, Connector::CPM_MODE_STEP_AND_DIR);

  FEED.PolarityInvertSDDirection(Z_INVERT_DIRECTION);
  FEED.HlfbMode(MotorDriver::HLFB_MODE_HAS_BIPOLAR_PWM);
  FEED.HlfbCarrier(MotorDriver::HLFB_CARRIER_482_HZ);
  FEED.AccelMax(mmToSteps(Z_ACCEL_MM_S2));

  SPINDLE.HlfbMode(MotorDriver::HLFB_MODE_HAS_BIPOLAR_PWM);
  SPINDLE.HlfbCarrier(MotorDriver::HLFB_CARRIER_482_HZ);
  SPINDLE.VelMax(rpmToSteps(SPINDLE_MAX_RPM));
  SPINDLE.AccelMax(rpmToSteps(SPINDLE_ACCEL_RPM_S));
  // Motors stay disabled (Z position unknown) until the first "home".
}

void loop() {
  static uint32_t lastTelem = 0;
  uint32_t loopStart = micros();

  checkCurtain();
  readSerial();
  checkCurtain();  // again, so a command that just started motion is caught this pass
  checkFaults();
  checkSpindleLoad();
  updateZ();
  updateSpindle();

  if (millis() - lastTelem >= TELEM_INTERVAL_MS) {
    lastTelem = millis();
    sendTelemetry();
  }

  uint32_t loopUs = micros() - loopStart;
  if (loopUs > loopMaxUs) loopMaxUs = loopUs;
}
