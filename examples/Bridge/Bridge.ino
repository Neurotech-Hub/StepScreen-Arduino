/*
  StepScreen Bridge

  Height controller for the bridge, moved onto the StepScreen
  board (Feather M0 Adalogger + TMC2209). USB serial is the primary
  control. The OLED is an optional local control (Home / Cal / Jog),
  in the same style as SyringePump and Treadmill.

  Build with BRIDGE_LOCAL_CONTROL 0 for a status-only screen.

  Travel is 0..BRIDGE_TOP_FULL_STEPS (default 19000) full steps.
  19000 full steps is 100%.
  Positive steps raise the bridge. Position is kept in software and is
  lost at power-off, so `cal` is required before any move. The driver
  is disabled after each move (BRIDGE_HOLD_AFTER_MOVE 1 keeps it
  energized at the reduced hold current instead).

  Magnet sensor: J7 AUX header only.
    Pin 1  3.3V
    Pin 2  signal, through 1k to A5 (PIN_AUX_IN), 100k pull-down
    Pin 3  GND
  Use a 3.3V push-pull hall sensor, or a reed switch between pin 1 and
  pin 2. Open-drain sensors and 5V-only parts (A3144) will not read.
  Magnet near reads LOW (BRIDGE_MAG_ACTIVE_LEVEL). The screen shows
  Mag ON when the magnet is near and Mag OFF otherwise. `mag` prints
  the raw pin.

  Homing matches the old routine: if the magnet is already near, move
  up at most 6000 full steps until it is not, then move down at most
  19000 full steps until it is near again. That edge is position 0.
  The sensor is sampled on every step, so the home point is one step
  wide rather than a 200-step chunk. Cal runs slower
  (BRIDGE_CAL_SPEED_FULL_SPS) so the edge is repeatable.

  Serial (115200, newline). `cal`, `p0-100`, `mag`, and `help` match
  the old firmware. `steps <n>` replaces `0:<steps>` / `1:<steps>`.
  `stop`, `status`, and `pos` are new. A move no longer blocks the
  USB port: lines other than `stop` wait in a 4-deep queue and run
  when the move finishes. `stop` halts immediately and drops the queue.

  Stepping uses a TC3 ISR so OLED and TMC UART cannot stutter the
  pulse train. AccelStepper is used for ~EN only.

  Direction: BRIDGE_DIR_SIGN +1 means logical up drives DIR HIGH.
  Flip it if the bridge moves the wrong way. Travel defaults to
  BRIDGE_SPEED_FULL_SPS 1000. If moves still stall, lower that speed.
*/

#ifndef BRIDGE_MICROSTEPS
#define BRIDGE_MICROSTEPS 8
#endif
#ifndef STEPSCREEN_MOTOR_MICROSTEPS
#define STEPSCREEN_MOTOR_MICROSTEPS BRIDGE_MICROSTEPS
#endif

#ifndef BRIDGE_TOP_FULL_STEPS
#define BRIDGE_TOP_FULL_STEPS 19000L
#endif
#ifndef BRIDGE_CAL_UP_FULL_STEPS
#define BRIDGE_CAL_UP_FULL_STEPS 6000L
#endif

// Travel speed, twice the previous 500 full steps/s.
#ifndef BRIDGE_SPEED_FULL_SPS
#define BRIDGE_SPEED_FULL_SPS 1000.0f
#endif
// Gentle ramp so the bridge eases in and out instead of jumping to speed.
#ifndef BRIDGE_ACCEL_FULL_SPS2
#define BRIDGE_ACCEL_FULL_SPS2 800.0f
#endif
// Slower than travel so the magnet edge stops on a repeatable step.
#ifndef BRIDGE_CAL_SPEED_FULL_SPS
#define BRIDGE_CAL_SPEED_FULL_SPS 400.0f
#endif

// +1: logical up = DIR HIGH. -1 flips physical direction.
#ifndef BRIDGE_DIR_SIGN
#define BRIDGE_DIR_SIGN 1
#endif

// The installed sensor pulls Mag LOW when the magnet is near.
// Set HIGH if a later sensor drives the pin HIGH at the magnet.
#ifndef BRIDGE_MAG_ACTIVE_LEVEL
#define BRIDGE_MAG_ACTIVE_LEVEL LOW
#endif

#ifndef BRIDGE_HOLD_AFTER_MOVE
#define BRIDGE_HOLD_AFTER_MOVE 0
#endif

#ifndef BRIDGE_LOCAL_CONTROL
#define BRIDGE_LOCAL_CONTROL 1
#endif

#ifndef STEPSCREEN_TMC2209_RUN_CURRENT_MA
#define STEPSCREEN_TMC2209_RUN_CURRENT_MA 600
#endif
#ifndef STEPSCREEN_TMC2209_HOLD_MULT
#define STEPSCREEN_TMC2209_HOLD_MULT 0.3f
#endif
#ifndef STEPSCREEN_TMC2209_TPOWERDOWN
#define STEPSCREEN_TMC2209_TPOWERDOWN 20
#endif
#ifndef STEPSCREEN_TMC2209_IHOLDDELAY
#define STEPSCREEN_TMC2209_IHOLDDELAY 4
#endif
// 0 = StealthChop. Set to 1 if the motor stalls at full speed.
#ifndef STEPSCREEN_TMC2209_SPREADCYCLE
#define STEPSCREEN_TMC2209_SPREADCYCLE 0
#endif

#include <StepScreen.h>
#include <StepScreenNav.h>
#include <StepScreenRTC.h>
#include <StepScreenStepper.h>
#include <StepScreenTMC2209.h>

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

StepScreen screen;
StepScreenRTC rtc;
StepScreenNav nav;
StepScreenTMC2209 tmc;
StepScreenStepper stepper;

bool motorReady = false;
bool motorConfigured = false;
bool isCalibrated = false;
bool serialOwnsMove = false;

int16_t targetPercent = 0;
uint8_t jogIndex = 1; // 100 full steps
const int16_t JOG_FULL_STEPS[] = {10, 100, 1000};
const uint8_t JOG_COUNT = 3;

enum BridgeScreen : uint8_t {
  SCREEN_HOME = 0,
  SCREEN_CAL,
  SCREEN_JOG,
};

enum CalPhase : uint8_t {
  CAL_IDLE = 0,
  CAL_SEEK_UP,
  CAL_SEEK_DOWN,
  CAL_DONE,
  CAL_FAIL,
};

enum MoveKind : uint8_t {
  MOVE_NONE = 0,
  MOVE_STEPS,
  MOVE_PERCENT,
  MOVE_JOG,
  MOVE_CAL,
};

BridgeScreen currentScreen = SCREEN_HOME;
CalPhase calPhase = CAL_IDLE;
MoveKind activeMove = MOVE_NONE;

volatile int32_t motorPosition = 0;
volatile int32_t motorTarget = 0;
volatile int8_t motorDirSign = 1;
volatile bool motorTickActive = false;
volatile uint32_t stepPeriodTicks = 0;
// 0 = off, 1 = stop when the magnet leaves, 2 = stop when it arrives.
volatile uint8_t calStopOn = 0;
volatile bool calSensorHit = false;

float moveFullSps = BRIDGE_SPEED_FULL_SPS;
float targetSpsCmd = 0.0f;
float currentSps = 0.0f;
uint32_t lastRampMs = 0;
int32_t phaseOriginMicro = 0;

uint32_t lastMotorReadyPollMs = 0;
uint32_t lastDrawMs = 0;
uint32_t usbShowUntilMs = 0;
uint32_t lastMagPrintMs = 0;
bool magMonitor = false;

#define MOTOR_RAMP_MS 5
#define DRAW_INTERVAL_MS 100
#define MOTOR_READY_POLL_MS 1000
#define USB_TAG_MS 2000
#define MAG_PRINT_MS 200
#define LINE_LEN 48
#define QUEUE_LEN 4

char rxBuf[LINE_LEN];
uint8_t rxLen = 0;
char cmdQueue[QUEUE_LEN][LINE_LEN];
uint8_t qHead = 0;
uint8_t qCount = 0;

#if defined(ARDUINO_ARCH_SAMD)
#define MOTOR_GCLK_HZ 48000000UL
#define MOTOR_TIMER_PRESCALE 2
#define MOTOR_TIMER_HZ (MOTOR_GCLK_HZ / MOTOR_TIMER_PRESCALE)
#define MOTOR_PERIOD_MAX 65536u
#define STEP_PULSE_US 2
#define MOTOR_PERIOD_UPDATE_PCT 2u
#endif

int32_t microCount() { return (int32_t)STEPSCREEN_MOTOR_MICROSTEPS; }

int32_t topMicro() { return BRIDGE_TOP_FULL_STEPS * microCount(); }

int32_t fullToMicro(int32_t fullSteps) { return fullSteps * microCount(); }

float fullToSps(float fullPerSec) {
  return fullPerSec * (float)STEPSCREEN_MOTOR_MICROSTEPS;
}

int32_t liveMicro() {
  noInterrupts();
  const int32_t pos = motorPosition;
  interrupts();
  return pos;
}

int32_t positionFull() {
  const int32_t pos = liveMicro();
  return pos / microCount();
}

bool magActive() { return digitalRead(PIN_AUX_IN) == BRIDGE_MAG_ACTIVE_LEVEL; }

bool seeking() {
  return calPhase == CAL_SEEK_UP || calPhase == CAL_SEEK_DOWN;
}

bool motionBusy() { return seeking() || activeMove != MOVE_NONE; }

bool motorIsRunning() {
  noInterrupts();
  const int32_t pos = motorPosition;
  const int32_t tgt = motorTarget;
  interrupts();
  return pos != tgt || currentSps != 0.0f || targetSpsCmd != 0.0f;
}

int32_t traveledFull() {
  int32_t delta = liveMicro() - phaseOriginMicro;
  if (delta < 0) {
    delta = -delta;
  }
  return delta / microCount();
}

void markUsb() { usbShowUntilMs = millis() + USB_TAG_MS; }

bool usbTagOn() {
  return serialOwnsMove || (int32_t)(millis() - usbShowUntilMs) < 0;
}

// --- Driver ----------------------------------------------------------

#if !defined(STEPSCREEN_HOST_SIM)
bool configureDriver(uint16_t microsteps) {
  if (!tmc.configureForStepDir(microsteps, STEPSCREEN_TMC2209_RUN_CURRENT_MA)) {
    return false;
  }
  TMC2209Stepper &drv = tmc.driver();
  drv.rms_current(STEPSCREEN_TMC2209_RUN_CURRENT_MA,
                  STEPSCREEN_TMC2209_HOLD_MULT);
  drv.iholddelay(STEPSCREEN_TMC2209_IHOLDDELAY);
  drv.TPOWERDOWN(STEPSCREEN_TMC2209_TPOWERDOWN);
  drv.en_spreadCycle(STEPSCREEN_TMC2209_SPREADCYCLE != 0);
  return true;
}
#else
bool configureDriver(uint16_t microsteps) {
  return tmc.configureForStepDir(microsteps, STEPSCREEN_TMC2209_RUN_CURRENT_MA);
}
#endif

void refreshMotorReady() {
  const bool prev = motorReady;

  if (!tmc.isReady() && !tmc.verify()) {
    motorReady = false;
    motorConfigured = false;
    if (prev) {
      Serial.println(F("[TMC] UART not ready"));
    }
    return;
  }

#if !defined(STEPSCREEN_HOST_SIM)
  TMC2209Stepper &drv = tmc.driver();
  const bool sawReset = drv.reset();
  const bool sawUv = drv.uv_cp();
  if (sawReset || sawUv) {
    drv.GSTAT(0b111);
  }
  if (sawReset) {
    Serial.println(F("[TMC] chip reset — will reconfigure"));
    motorConfigured = false;
  }
  if (sawUv && drv.uv_cp()) {
    motorReady = false;
    if (prev) {
      Serial.println(F("[TMC] no motor supply (uv_cp)"));
    }
    return;
  }
#endif

  if (!motorConfigured) {
    if (!configureDriver(STEPSCREEN_MOTOR_MICROSTEPS)) {
      motorReady = false;
      if (prev) {
        Serial.println(F("[TMC] configure failed"));
      }
      return;
    }
    motorConfigured = true;
  }

  motorReady = true;
  if (!prev) {
    Serial.println(F("[TMC] motor ready (12V ok)"));
  }
}

void pollMotorReady() {
  if (motionBusy()) {
    return;
  }
  const uint32_t now = millis();
  if ((uint32_t)(now - lastMotorReadyPollMs) < MOTOR_READY_POLL_MS) {
    return;
  }
  lastMotorReadyPollMs = now;
  refreshMotorReady();
}

// --- Step timer ------------------------------------------------------

void applyDirPin(int8_t logicalSign) {
  const bool up = logicalSign > 0;
  const bool high = (BRIDGE_DIR_SIGN >= 0) ? up : !up;
  digitalWrite(PIN_MOTOR_DIR, high ? HIGH : LOW);
}

void setMotorTickActive(bool active) {
  motorTickActive = active;
#if defined(ARDUINO_ARCH_SAMD)
  noInterrupts();
  TC3->COUNT16.CTRLA.bit.ENABLE = 0;
  while (TC3->COUNT16.STATUS.bit.SYNCBUSY) {
  }
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;
  if (!active) {
    stepPeriodTicks = 0;
  }
  interrupts();
#endif
}

void disengageDriver() {
  setMotorTickActive(false);
#if !BRIDGE_HOLD_AFTER_MOVE
  stepper.disable();
#endif
}

#if defined(ARDUINO_ARCH_SAMD)
void motorTimerApplyPeriod(uint32_t period) {
  noInterrupts();
  stepPeriodTicks = period;

  if (!TC3->COUNT16.CTRLA.bit.ENABLE) {
    TC3->COUNT16.CC[0].reg = (uint16_t)(period - 1);
    while (TC3->COUNT16.STATUS.bit.SYNCBUSY) {
    }
    TC3->COUNT16.COUNT.reg = 0;
    while (TC3->COUNT16.STATUS.bit.SYNCBUSY) {
    }
    TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;
    TC3->COUNT16.CTRLA.bit.ENABLE = 1;
    while (TC3->COUNT16.STATUS.bit.SYNCBUSY) {
    }
    interrupts();
    return;
  }

  TC3->COUNT16.CC[0].reg = (uint16_t)(period - 1);
  while (TC3->COUNT16.STATUS.bit.SYNCBUSY) {
  }
  TC3->COUNT16.READREQ.reg = TC_READREQ_RREQ | TC_READREQ_ADDR(0x10);
  while (TC3->COUNT16.STATUS.bit.SYNCBUSY) {
  }
  if (TC3->COUNT16.COUNT.reg >= (uint16_t)(period - 1)) {
    TC3->COUNT16.CTRLBSET.reg = TC_CTRLBSET_CMD_RETRIGGER;
    while (TC3->COUNT16.STATUS.bit.SYNCBUSY) {
    }
  }
  interrupts();
}

void initMotorTimer() {
  GCLK->CLKCTRL.reg = (uint16_t)(GCLK_CLKCTRL_CLKEN | GCLK_CLKCTRL_GEN_GCLK0 |
                                 GCLK_CLKCTRL_ID_TCC2_TC3);
  while (GCLK->STATUS.bit.SYNCBUSY) {
  }

  TC3->COUNT16.CTRLA.bit.ENABLE = 0;
  while (TC3->COUNT16.STATUS.bit.SYNCBUSY) {
  }

  TC3->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 | TC_CTRLA_WAVEGEN_MFRQ |
                           TC_CTRLA_PRESCALER_DIV2;
  TC3->COUNT16.INTENSET.reg = TC_INTENSET_MC0;
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;
  NVIC_EnableIRQ(TC3_IRQn);
}

void isrStepPulse() {
  digitalWrite(PIN_MOTOR_STEP, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(PIN_MOTOR_STEP, LOW);
}

// Sampled after the step that crossed the edge, so home is that step.
void noteCalHit() {
  if (calStopOn == 0) {
    return;
  }
  const bool active = digitalRead(PIN_AUX_IN) == BRIDGE_MAG_ACTIVE_LEVEL;
  const bool hit =
      (calStopOn == 1 && !active) || (calStopOn == 2 && active);
  if (!hit) {
    return;
  }
  motorTarget = motorPosition;
  calSensorHit = true;
  calStopOn = 0;
}

void TC3_Handler() {
  if (TC3->COUNT16.INTFLAG.bit.MC0 == 0) {
    return;
  }
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;
  if (!motorTickActive || stepPeriodTicks == 0) {
    return;
  }
  const int32_t remaining = motorTarget - motorPosition;
  if (remaining == 0) {
    return;
  }
  if ((remaining > 0) != (motorDirSign > 0)) {
    return;
  }
  isrStepPulse();
  motorPosition += motorDirSign;
  noteCalHit();
}
#endif

void applyStepRate(float sps, bool force) {
  if (!motorReady || !motorTickActive) {
    setMotorTickActive(false);
    return;
  }

  const float absSps = fabsf(sps);

#if defined(ARDUINO_ARCH_SAMD)
  if (absSps >= 1.0f) {
    motorDirSign = (sps >= 0.0f) ? 1 : -1;
    applyDirPin(motorDirSign);
  }

  if (absSps < 1.0f) {
    noInterrupts();
    TC3->COUNT16.CTRLA.bit.ENABLE = 0;
    while (TC3->COUNT16.STATUS.bit.SYNCBUSY) {
    }
    TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;
    stepPeriodTicks = 0;
    interrupts();
    return;
  }

  uint32_t period = (uint32_t)(MOTOR_TIMER_HZ / absSps);
  if (period < 2) {
    period = 2;
  } else if (period > MOTOR_PERIOD_MAX) {
    period = MOTOR_PERIOD_MAX;
  }

  if (!force && stepPeriodTicks > 0 && TC3->COUNT16.CTRLA.bit.ENABLE) {
    if (period == stepPeriodTicks) {
      return;
    }
    const uint32_t diff = (period > stepPeriodTicks) ? (period - stepPeriodTicks)
                                                      : (stepPeriodTicks - period);
    if (diff * 100u < stepPeriodTicks * MOTOR_PERIOD_UPDATE_PCT) {
      return;
    }
  }

  motorTimerApplyPeriod(period);
#else
  if (absSps >= 1.0f) {
    motorDirSign = (sps >= 0.0f) ? 1 : -1;
    applyDirPin(motorDirSign);
    stepper.setSpeed(sps);
  } else {
    stepper.setSpeed(0.0f);
  }
#endif
}

#if !defined(ARDUINO_ARCH_SAMD)
void hostStepOne() {
  if (fabsf(currentSps) < 1.0f) {
    return;
  }
  if (!stepper.runSpeed()) {
    return;
  }
  noInterrupts();
  if (motorPosition == motorTarget ||
      ((motorTarget > motorPosition) != (motorDirSign > 0))) {
    interrupts();
    return;
  }
  motorPosition += motorDirSign;
  if (calStopOn != 0) {
    const bool active = digitalRead(PIN_AUX_IN) == BRIDGE_MAG_ACTIVE_LEVEL;
    const bool hit =
        (calStopOn == 1 && !active) || (calStopOn == 2 && active);
    if (hit) {
      motorTarget = motorPosition;
      calSensorHit = true;
      calStopOn = 0;
    }
  }
  const bool arrived = motorPosition == motorTarget;
  interrupts();
  if (arrived) {
    currentSps = 0.0f;
    targetSpsCmd = 0.0f;
    applyStepRate(0.0f, true);
  }
}
#endif

void serviceMotor() {
  if (!motorReady || !motorTickActive) {
    return;
  }

  noInterrupts();
  const int32_t pos = motorPosition;
  const int32_t tgt = motorTarget;
  interrupts();
  const int32_t dist = tgt - pos;

  if (dist != 0 && currentSps != 0.0f && ((dist > 0) != (currentSps > 0.0f))) {
    currentSps = 0.0f;
  }

  if (dist == 0) {
    targetSpsCmd = 0.0f;
    currentSps = 0.0f;
    applyStepRate(0.0f, true);
    lastRampMs = millis();
    return;
  }

  const float maxSps = fullToSps(moveFullSps);
  const float accel = fullToSps(BRIDGE_ACCEL_FULL_SPS2);
  const float remaining = (float)((dist > 0) ? dist : -dist);
  const float absV = fabsf(currentSps);
  const float decelSteps =
      (accel > 0.0f) ? (absV * absV) / (2.0f * accel) : remaining;
  float desired = maxSps;
  if (remaining <= decelSteps) {
    desired = sqrtf(2.0f * accel * remaining);
    if (desired > maxSps) {
      desired = maxSps;
    }
  }
  if (desired < 1.0f && remaining >= 1.0f) {
    desired = 1.0f;
  }
  targetSpsCmd = (dist > 0) ? desired : -desired;

  const uint32_t now = millis();
  const uint32_t dtMs = now - lastRampMs;
  if (dtMs < MOTOR_RAMP_MS) {
#if !defined(ARDUINO_ARCH_SAMD)
    hostStepOne();
#endif
    return;
  }
  lastRampMs = now;

  if (currentSps != targetSpsCmd) {
    const float step = accel * (float)dtMs / 1000.0f;
    if (targetSpsCmd > currentSps) {
      currentSps += step;
      if (currentSps > targetSpsCmd) {
        currentSps = targetSpsCmd;
      }
    } else {
      currentSps -= step;
      if (currentSps < targetSpsCmd) {
        currentSps = targetSpsCmd;
      }
    }
  }

  applyStepRate(currentSps, false);

#if !defined(ARDUINO_ARCH_SAMD)
  hostStepOne();
#endif
}

// Point the motor at an absolute microstep coordinate. Cal destinations
// may be negative (the bridge is still finding zero). Travel moves must
// already be inside 0..top.
bool setDestination(int32_t destMicro, float fullSps) {
  if (!motorReady) {
    return false;
  }
  moveFullSps = fullSps;
  stepper.enable();

  noInterrupts();
  const int32_t delta = destMicro - motorPosition;
  const bool wasStopped = motorTarget == motorPosition;
  if (delta == 0) {
    interrupts();
    return false;
  }
  const int8_t sign = (delta > 0) ? 1 : -1;
  const bool reversing = (currentSps != 0.0f) && ((currentSps > 0.0f) != (sign > 0));
  motorDirSign = sign;
  applyDirPin(motorDirSign);
  motorTarget = destMicro;
  interrupts();

  // setMotorTickActive(true) stops the timer. Only call it when the
  // pulse train is already off, so a same-direction jog keeps stepping.
  if (!motorTickActive) {
    setMotorTickActive(true);
  }
  if (wasStopped || reversing) {
    currentSps = 0.0f;
    targetSpsCmd = 0.0f;
    applyStepRate(0.0f, true);
    lastRampMs = millis();
  }
  return true;
}

void printComplete() {
  Serial.print(F("Movement complete. Current position: "));
  Serial.println(positionFull());
}

void printNotCalibrated() {
  Serial.println(F("Error: System not calibrated. Please run 'cal' first."));
}

void printNoSupply() {
  Serial.println(F("Error: motor supply missing (no 12V)"));
}

// --- Screens ---------------------------------------------------------

void enterHome() {
  currentScreen = SCREEN_HOME;
  nav.enterScreen();
}

void enterCal() {
  currentScreen = SCREEN_CAL;
  nav.enterScreen();
}

void enterJog() {
  currentScreen = SCREEN_JOG;
  nav.enterScreen();
}

// --- Calibration -----------------------------------------------------

void failCalibration(const __FlashStringHelper *msg) {
  noInterrupts();
  calStopOn = 0;
  calSensorHit = false;
  motorTarget = motorPosition;
  interrupts();
  currentSps = 0.0f;
  targetSpsCmd = 0.0f;
  isCalibrated = false;
  calPhase = CAL_FAIL;
  activeMove = MOVE_NONE;
  serialOwnsMove = false;
  disengageDriver();
  Serial.println(msg);
}

void finishCalibration() {
  noInterrupts();
  calStopOn = 0;
  calSensorHit = false;
  motorPosition = 0;
  motorTarget = 0;
  interrupts();
  currentSps = 0.0f;
  targetSpsCmd = 0.0f;
  isCalibrated = true;
  calPhase = CAL_DONE;
  activeMove = MOVE_NONE;
  serialOwnsMove = false;
  targetPercent = 0;
  disengageDriver();
  Serial.println(F("Calibration successful!"));
  Serial.println(F("Final position: 0"));
}

bool armSeek(CalPhase phase, int32_t destMicro, uint8_t watchMode) {
  calPhase = phase;
  phaseOriginMicro = liveMicro();
  noInterrupts();
  calSensorHit = false;
  calStopOn = watchMode;
  interrupts();
  if (!setDestination(destMicro, BRIDGE_CAL_SPEED_FULL_SPS)) {
    noInterrupts();
    calStopOn = 0;
    interrupts();
    return false;
  }
  activeMove = MOVE_CAL;
  return true;
}

void pumpQueue();

bool startCalibration(bool fromSerial) {
  if (motionBusy()) {
    return false;
  }
  if (!motorReady) {
    printNoSupply();
    return false;
  }

  isCalibrated = false;
  calPhase = CAL_IDLE;
  if (fromSerial && currentScreen != SCREEN_HOME) {
    enterHome();
  }
  serialOwnsMove = fromSerial;

  Serial.println(F("Starting calibration routine..."));
  Serial.print(F("Initial MAG_SENSOR state: "));
  Serial.println(digitalRead(PIN_AUX_IN) == HIGH ? 1 : 0);

  const int32_t here = liveMicro();
  if (magActive()) {
    Serial.println(F("Moving up to find sensor..."));
    if (!armSeek(CAL_SEEK_UP, here + fullToMicro(BRIDGE_CAL_UP_FULL_STEPS), 1)) {
      failCalibration(
          F("Calibration failed: No sensor detected after 6000 steps"));
      return false;
    }
    return true;
  }

  Serial.println(F("Moving down to find calibration point..."));
  if (!armSeek(CAL_SEEK_DOWN, here - fullToMicro(BRIDGE_TOP_FULL_STEPS), 2)) {
    failCalibration(F("Calibration failed: Could not find calibration point"));
    return false;
  }
  return true;
}

void serviceCal() {
  if (!seeking() || motorIsRunning()) {
    return;
  }

  bool hit;
  noInterrupts();
  hit = calSensorHit;
  calSensorHit = false;
  calStopOn = 0;
  interrupts();

  if (calPhase == CAL_SEEK_UP) {
    if (!hit) {
      failCalibration(
          F("Calibration failed: No sensor detected after 6000 steps"));
      pumpQueue();
      return;
    }
    Serial.println(F("Found sensor, moving down to calibrate..."));
    const int32_t here = liveMicro();
    if (!armSeek(CAL_SEEK_DOWN, here - fullToMicro(BRIDGE_TOP_FULL_STEPS), 2)) {
      failCalibration(F("Calibration failed: Could not find calibration point"));
      pumpQueue();
    }
    return;
  }

  if (!hit) {
    failCalibration(F("Calibration failed: Could not find calibration point"));
    pumpQueue();
    return;
  }
  finishCalibration();
  pumpQueue();
}

// --- Moves -----------------------------------------------------------

bool launchTo(int32_t destMicro, MoveKind kind, bool fromSerial, float fullSps) {
  if (fromSerial && currentScreen != SCREEN_HOME) {
    enterHome();
  }
  if (!setDestination(destMicro, fullSps)) {
    return false;
  }
  serialOwnsMove = fromSerial;
  activeMove = kind;
  return true;
}

bool commandSteps(long fullSteps, bool fromSerial) {
  if (!isCalibrated) {
    printNotCalibrated();
    return false;
  }
  if (!motorReady) {
    printNoSupply();
    return false;
  }
  // |n| larger than the whole travel can never land inside 0..top, and
  // a raw multiply would overflow int32 for huge serial values.
  if (fullSteps > BRIDGE_TOP_FULL_STEPS) {
    Serial.println(
        F("Warning: Movement would exceed top limit. Movement cancelled."));
    return false;
  }
  if (fullSteps < -BRIDGE_TOP_FULL_STEPS) {
    Serial.println(
        F("Warning: Movement would go below 0. Movement cancelled."));
    return false;
  }
  const int32_t dest = liveMicro() + fullToMicro((int32_t)fullSteps);
  if (dest < 0) {
    Serial.println(
        F("Warning: Movement would go below 0. Movement cancelled."));
    return false;
  }
  if (dest > topMicro()) {
    Serial.println(
        F("Warning: Movement would exceed top limit. Movement cancelled."));
    return false;
  }

  Serial.print(F("Moving "));
  Serial.print(fullSteps);
  Serial.println(F(" steps"));

  const int32_t destFull = dest / microCount();
  int32_t pct = (destFull * 100) / BRIDGE_TOP_FULL_STEPS;
  if (pct < 0) {
    pct = 0;
  } else if (pct > 100) {
    pct = 100;
  }
  targetPercent = (int16_t)pct;

  if (dest == liveMicro()) {
    printComplete();
    return true;
  }
  return launchTo(dest, MOVE_STEPS, fromSerial, BRIDGE_SPEED_FULL_SPS);
}

bool commandPercent(int percentage, bool fromSerial) {
  if (!isCalibrated) {
    printNotCalibrated();
    return false;
  }
  if (percentage < 0 || percentage > 100) {
    Serial.println(F("Error: Percentage must be between 0 and 100"));
    return false;
  }
  if (!motorReady) {
    printNoSupply();
    return false;
  }

  const int32_t targetFull =
      (BRIDGE_TOP_FULL_STEPS * (int32_t)percentage) / 100;
  targetPercent = (int16_t)percentage;

  Serial.print(F("Moving to "));
  Serial.print(percentage);
  Serial.print(F("% ("));
  Serial.print(targetFull);
  Serial.println(F(" steps)"));

  const int32_t dest = fullToMicro(targetFull);
  if (dest == liveMicro()) {
    printComplete();
    return true;
  }
  return launchTo(dest, MOVE_PERCENT, fromSerial, BRIDGE_SPEED_FULL_SPS);
}

void jogByDetents(int32_t detents) {
  if (detents == 0 || !isCalibrated || !motorReady || serialOwnsMove) {
    return;
  }
  if (seeking() || (activeMove != MOVE_NONE && activeMove != MOVE_JOG)) {
    return;
  }

  const int32_t delta =
      detents * (int32_t)JOG_FULL_STEPS[jogIndex] * microCount();
  int32_t base;
  noInterrupts();
  base = (activeMove == MOVE_JOG) ? motorTarget : motorPosition;
  interrupts();
  int32_t dest = base + delta;
  if (dest < 0) {
    dest = 0;
  } else if (dest > topMicro()) {
    dest = topMicro();
  }

  int32_t pct = ((dest / microCount()) * 100) / BRIDGE_TOP_FULL_STEPS;
  if (pct < 0) {
    pct = 0;
  } else if (pct > 100) {
    pct = 100;
  }
  targetPercent = (int16_t)pct;

  if (dest == base) {
    return;
  }
  launchTo(dest, MOVE_JOG, false, BRIDGE_SPEED_FULL_SPS);
}

void haltMotion(bool loseCalibration, bool clearQueue) {
  noInterrupts();
  calStopOn = 0;
  calSensorHit = false;
  motorTarget = motorPosition;
  interrupts();
  currentSps = 0.0f;
  targetSpsCmd = 0.0f;
  if (loseCalibration) {
    isCalibrated = false;
    calPhase = CAL_FAIL;
  }
  activeMove = MOVE_NONE;
  serialOwnsMove = false;
  magMonitor = false;
  if (clearQueue) {
    qCount = 0;
  }
  disengageDriver();
}

void stopCommand() {
  const bool lose = seeking() || activeMove == MOVE_CAL;
  haltMotion(lose, true);
  Serial.println(F("Stopped."));
  if (isCalibrated) {
    Serial.print(F("Current position: "));
    Serial.println(positionFull());
  }
}

void finishMoveIfSettled() {
  if (seeking() || activeMove == MOVE_NONE || activeMove == MOVE_CAL) {
    return;
  }
  if (motorIsRunning()) {
    return;
  }
  const MoveKind done = activeMove;
  const bool fromSerial = serialOwnsMove;
  activeMove = MOVE_NONE;
  serialOwnsMove = false;
  disengageDriver();
  if (fromSerial && (done == MOVE_STEPS || done == MOVE_PERCENT)) {
    printComplete();
  }
  pumpQueue();
}

// --- Serial ----------------------------------------------------------

void trimInPlace(char *s) {
  char *start = s;
  while (*start == ' ' || *start == '\t') {
    start++;
  }
  if (start != s) {
    memmove(s, start, strlen(start) + 1);
  }
  size_t n = strlen(s);
  while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t' || s[n - 1] == '\r')) {
    s[--n] = '\0';
  }
}

bool matchWord(const char *line, const char *word, const char **rest) {
  size_t i = 0;
  while (word[i] != '\0') {
    if (line[i] == '\0' ||
        tolower((unsigned char)line[i]) != tolower((unsigned char)word[i])) {
      return false;
    }
    i++;
  }
  if (line[i] != '\0' && line[i] != ' ' && line[i] != '\t') {
    return false;
  }
  const char *r = line + i;
  while (*r == ' ' || *r == '\t') {
    r++;
  }
  if (rest != nullptr) {
    *rest = r;
  }
  return true;
}

bool isStopLine(const char *line) {
  const char *rest = nullptr;
  return matchWord(line, "stop", &rest) && *rest == '\0';
}

void printHelp() {
  Serial.println(F("\n=== StepScreen Bridge ==="));
  Serial.println(F("cal        - Home on the magnet sensor"));
  Serial.println(F("mag        - Stream Mag level (1 = HIGH)"));
  Serial.println(F("p0-100     - Move to percent of travel"));
  Serial.println(F("steps <n>  - Move by full steps (+ up)"));
  Serial.println(F("stop       - Stop now and drop the queue"));
  Serial.println(F("status     - Position, sensor, 12V, busy"));
  Serial.println(F("pos        - Print the full-step position"));
  Serial.println(F("help       - This menu"));
  Serial.println(F("=========================\n"));
}

void printStatus() {
  const int32_t pos = isCalibrated ? positionFull() : 0;
  int pct = -1;
  if (isCalibrated) {
    pct = (int)((pos * 100L) / BRIDGE_TOP_FULL_STEPS);
  }
  Serial.print(F("status pos="));
  Serial.print(isCalibrated ? pos : (int32_t)-1);
  Serial.print(F(" pct="));
  Serial.print(pct);
  Serial.print(F(" cal="));
  Serial.print(isCalibrated ? 1 : 0);
  Serial.print(F(" mag="));
  Serial.print(digitalRead(PIN_AUX_IN) == HIGH ? 1 : 0);
  Serial.print(F(" pwr="));
  Serial.print(motorReady ? 1 : 0);
  Serial.print(F(" busy="));
  Serial.println(motionBusy() ? 1 : 0);
}

void startMagMonitor() {
  magMonitor = true;
  lastMagPrintMs = millis() - MAG_PRINT_MS;
  Serial.println(F("Monitoring magnetic sensor. Send any command to exit."));
}

void pollMagMonitor() {
  if (!magMonitor) {
    return;
  }
  const uint32_t now = millis();
  if ((uint32_t)(now - lastMagPrintMs) < MAG_PRINT_MS) {
    return;
  }
  lastMagPrintMs = now;
  Serial.print(F("MAG_SENSOR state: "));
  Serial.println(digitalRead(PIN_AUX_IN) == HIGH ? 1 : 0);
}

bool enqueueLine(const char *line) {
  if (qCount >= QUEUE_LEN) {
    Serial.println(F("error: command queue full"));
    return false;
  }
  const uint8_t slot = (uint8_t)((qHead + qCount) % QUEUE_LEN);
  strncpy(cmdQueue[slot], line, LINE_LEN - 1);
  cmdQueue[slot][LINE_LEN - 1] = '\0';
  qCount++;
  return true;
}

void executeLine(char *line) {
  trimInPlace(line);
  if (line[0] == '\0') {
    return;
  }

  const char *rest = nullptr;
  if (isStopLine(line)) {
    stopCommand();
    return;
  }
  if (matchWord(line, "help", &rest) && *rest == '\0') {
    printHelp();
    return;
  }
  if (matchWord(line, "cal", &rest) && *rest == '\0') {
    startCalibration(true);
    return;
  }
  if (matchWord(line, "mag", &rest) && *rest == '\0') {
    startMagMonitor();
    return;
  }
  if (matchWord(line, "status", &rest) && *rest == '\0') {
    printStatus();
    return;
  }
  if (matchWord(line, "pos", &rest) && *rest == '\0') {
    if (!isCalibrated) {
      Serial.println(F("Current position: uncalibrated"));
      return;
    }
    Serial.print(F("Current position: "));
    Serial.println(positionFull());
    return;
  }
  if (matchWord(line, "steps", &rest)) {
    if (*rest == '\0') {
      Serial.println(F("error: steps needs an integer"));
      return;
    }
    char *end = nullptr;
    const long n = strtol(rest, &end, 10);
    if (end == rest || *end != '\0') {
      Serial.println(F("error: steps needs an integer"));
      return;
    }
    commandSteps(n, true);
    return;
  }

  if ((line[0] == 'p' || line[0] == 'P') && line[1] >= '0' && line[1] <= '9') {
    char *end = nullptr;
    const long pct = strtol(line + 1, &end, 10);
    if (end == line + 1 || *end != '\0') {
      Serial.print(F("error: unknown command: "));
      Serial.println(line);
      return;
    }
    commandPercent((int)pct, true);
    return;
  }

  Serial.print(F("error: unknown command: "));
  Serial.println(line);
}

void pumpQueue() {
  while (qCount > 0 && !motionBusy() && !magMonitor) {
    char line[LINE_LEN];
    strncpy(line, cmdQueue[qHead], LINE_LEN);
    line[LINE_LEN - 1] = '\0';
    qHead = (uint8_t)((qHead + 1) % QUEUE_LEN);
    qCount--;
    executeLine(line);
  }
}

bool readSerialLine() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxLen == 0) {
        continue;
      }
      rxBuf[rxLen] = '\0';
      rxLen = 0;
      return true;
    }
    if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    } else {
      rxLen = 0;
      Serial.println(F("error: command too long"));
    }
  }
  return false;
}

void pollSerial() {
  while (readSerialLine()) {
    trimInPlace(rxBuf);
    if (rxBuf[0] == '\0') {
      continue;
    }
    markUsb();
    if (isStopLine(rxBuf)) {
      stopCommand();
      continue;
    }
    if (magMonitor) {
      magMonitor = false;
      pumpQueue();
      continue;
    }
    if (motionBusy()) {
      enqueueLine(rxBuf);
      continue;
    }
    executeLine(rxBuf);
  }
}

// --- Local UI --------------------------------------------------------

void adjustTarget(int32_t enc) {
  int32_t next = (int32_t)targetPercent + enc;
  if (next < 0) {
    next = 0;
  } else if (next > 100) {
    next = 100;
  }
  targetPercent = (int16_t)next;
}

// Knob on Home: each detent changes the height percent and drives the
// bridge there. A further turn retargets a move that is already running.
void driveKnobToTarget() {
  if (!isCalibrated || !motorReady || serialOwnsMove || seeking()) {
    return;
  }
  if (activeMove != MOVE_NONE && activeMove != MOVE_PERCENT) {
    return;
  }
  const int32_t dest =
      fullToMicro((BRIDGE_TOP_FULL_STEPS * (int32_t)targetPercent) / 100);
  noInterrupts();
  const int32_t tgt = motorTarget;
  const int32_t pos = motorPosition;
  interrupts();
  if (dest == tgt && (activeMove == MOVE_PERCENT || dest == pos)) {
    return;
  }
  if (dest == pos && activeMove == MOVE_NONE) {
    return;
  }
  if (!setDestination(dest, BRIDGE_SPEED_FULL_SPS)) {
    return;
  }
  activeMove = MOVE_PERCENT;
  serialOwnsMove = false;
}

void handleHome(uint8_t ev, int32_t enc) {
  const bool moving = motionBusy();
  if (ev & STEPSCREEN_EVT_BACK) {
    if (!moving) {
      enterCal();
    }
    return;
  }
  if (ev & STEPSCREEN_EVT_PUSH) {
    if (moving) {
      return;
    }
    if (!isCalibrated) {
      printNotCalibrated();
      return;
    }
    if (!motorReady) {
      printNoSupply();
      return;
    }
    enterJog();
    return;
  }
  if (ev & STEPSCREEN_EVT_CONFIRM) {
    if (moving && !serialOwnsMove) {
      haltMotion(false, false);
      Serial.println(F("Stopped."));
      if (isCalibrated) {
        Serial.print(F("Current position: "));
        Serial.println(positionFull());
      }
      pumpQueue();
      return;
    }
    if (!moving) {
      commandPercent(targetPercent, false);
    }
    return;
  }
  // Ignore the knob only while a serial move or calibration owns the motor.
  if (enc != 0 && !serialOwnsMove &&
      (activeMove == MOVE_NONE || activeMove == MOVE_PERCENT)) {
    adjustTarget(enc);
    driveKnobToTarget();
  }
}

void handleCal(uint8_t ev) {
  if (ev & STEPSCREEN_EVT_BACK) {
    if (seeking() || activeMove == MOVE_CAL) {
      haltMotion(true, false);
      Serial.println(F("Calibration aborted."));
    }
    enterHome();
    pumpQueue();
    return;
  }
  if ((ev & STEPSCREEN_EVT_CONFIRM) && !seeking()) {
    startCalibration(false);
  }
}

void handleJog(uint8_t ev, int32_t enc) {
  if (ev & STEPSCREEN_EVT_BACK) {
    if (activeMove == MOVE_JOG) {
      haltMotion(false, false);
    }
    enterHome();
    pumpQueue();
    return;
  }
  if (ev & STEPSCREEN_EVT_PUSH) {
    jogIndex = (uint8_t)((jogIndex + 1) % JOG_COUNT);
    return;
  }
  if (ev & STEPSCREEN_EVT_CONFIRM) {
    if (activeMove == MOVE_JOG) {
      haltMotion(false, false);
      Serial.println(F("Stopped."));
      Serial.print(F("Current position: "));
      Serial.println(positionFull());
      pumpQueue();
    }
    return;
  }
  jogByDetents(enc);
}

void handleUi(uint8_t ev, int32_t enc) {
#if !BRIDGE_LOCAL_CONTROL
  (void)ev;
  (void)enc;
  if (currentScreen != SCREEN_HOME) {
    enterHome();
  }
  return;
#else
  if (serialOwnsMove) {
    return;
  }
  switch (currentScreen) {
  case SCREEN_HOME:
    handleHome(ev, enc);
    break;
  case SCREEN_CAL:
    handleCal(ev);
    break;
  case SCREEN_JOG:
    handleJog(ev, enc);
    break;
  }
#endif
}

// --- Drawing ---------------------------------------------------------

// Why the red LED is blinking. Missing 12V is reported first, because
// homing cannot run without the motor supply.
const char *blinkHint() {
  if (!motorReady) {
    return "No 12V";
  }
  if (!isCalibrated) {
    return "Need cal";
  }
  return nullptr;
}

const char *statusText() {
  if (seeking() || activeMove == MOVE_CAL) {
    return "CAL";
  }
  if (activeMove != MOVE_NONE || motorIsRunning()) {
    return "MOVING";
  }
  const char *hint = blinkHint();
  if (hint != nullptr) {
    return hint;
  }
  return "READY";
}

int16_t bridgeLivePercent() {
  if (!isCalibrated) {
    return 0;
  }
  int32_t pos = positionFull();
  if (pos < 0) {
    pos = 0;
  } else if (pos > BRIDGE_TOP_FULL_STEPS) {
    pos = BRIDGE_TOP_FULL_STEPS;
  }
  return (int16_t)((pos * 100L) / BRIDGE_TOP_FULL_STEPS);
}

int16_t clampPct(int16_t pct) {
  if (pct < 0) {
    return 0;
  }
  if (pct > 100) {
    return 100;
  }
  return pct;
}

// 0 at the rim, 1 at the middle of the dome.
float domeShape(int16_t dx, int16_t halfW) {
  if (halfW <= 0) {
    return 0.0f;
  }
  const float n = (float)dx / (float)halfW;
  const float rest = 1.0f - n * n;
  if (rest <= 0.0f) {
    return 0.0f;
  }
  return sqrtf(rest);
}

int16_t domeTopAt(int16_t dx, int16_t halfW, int16_t crest, int16_t arch) {
  if (arch <= 0) {
    return crest;
  }
  const float s = domeShape(dx, halfW);
  return (int16_t)(crest + (int16_t)((1.0f - s) * (float)arch + 0.5f));
}

void drawPlate(StepScreenDisplay &d, int16_t x0, int16_t y0, int16_t x1,
               int16_t y1, uint16_t color) {
  d.drawLine(x0, y0, x1, y1, color);
  d.drawLine(x0, (int16_t)(y0 + 1), x1, (int16_t)(y1 + 1), color);
}

// One pose of the rig. The outer rollers stay on the bottom line. Each
// plate pivots there and rests on the dome. At 0% the plates and the
// dome top are flat; as the height rises the dome lifts and the plates
// rotate up from the rollers.
void drawBridgePose(StepScreenDisplay &d, int16_t cx, int16_t top,
                    int16_t bot, int16_t leftPivot, int16_t rightPivot,
                    int16_t pivotY, bool wide, int16_t pct, bool solid,
                    uint16_t color) {
  pct = clampPct(pct);
  // Small cap, only a little wider than the stem. It grows a little with
  // height and stays a shallow cap, not a circle.
  const int16_t halfMin = wide ? 5 : 4;
  const int16_t halfMax = wide ? 8 : 7;
  const int16_t halfW =
      (int16_t)(halfMin + (int16_t)(((int32_t)(halfMax - halfMin) * pct) / 100));
  const int16_t liftMax = (int16_t)(pivotY - (top + 3));
  const int16_t lift = (int16_t)(((int32_t)liftMax * pct) / 100);
  const int16_t crest = (int16_t)(pivotY - lift);
  const int16_t arch = (int16_t)(((int32_t)3 * pct) / 100);
  const int16_t thick = (pct < 10) ? 2 : 3;

  for (int16_t dx = -halfW; dx <= halfW; dx++) {
    const int16_t yTop = domeTopAt(dx, halfW, crest, arch);
    const int16_t x = (int16_t)(cx + dx);
    if (solid) {
      d.drawFastVLine(x, yTop, thick, color);
    } else if ((dx & 1) == 0) {
      d.drawPixel(x, yTop, color);
    }
  }

  const int16_t shoulder = (int16_t)(halfW - 1);
  const int16_t contactY = domeTopAt(shoulder, halfW, crest, arch);
  const int16_t leftContact = (int16_t)(cx - shoulder);
  const int16_t rightContact = (int16_t)(cx + shoulder);
  if (solid) {
    drawPlate(d, leftPivot, pivotY, leftContact, contactY, color);
    drawPlate(d, rightContact, contactY, rightPivot, pivotY, color);
  } else {
    d.drawLine(leftPivot, pivotY, leftContact, contactY, color);
    d.drawLine(rightContact, contactY, rightPivot, pivotY, color);
  }

  // Rollers at the outer ends, sitting on the bottom line and turning
  // with the plates.
  d.drawCircle(leftPivot, pivotY, 2, color);
  d.drawCircle(rightPivot, pivotY, 2, color);

  if (!solid) {
    return;
  }
  const int16_t stemTop = (int16_t)(crest + thick);
  if (stemTop < bot) {
    d.drawLine((int16_t)(cx - 2), stemTop, (int16_t)(cx - 3), (int16_t)(bot - 1),
               SH110X_WHITE);
    d.drawLine((int16_t)(cx + 2), stemTop, (int16_t)(cx + 3), (int16_t)(bot - 1),
               SH110X_WHITE);
    d.drawFastVLine(cx, stemTop, (int16_t)(bot - stemTop), SH110X_WHITE);
  }
}

// Bottom line, rollers, two plates, and the center dome. livePct is the
// bridge height. A dotted pose shows targetPct when it differs.
void drawBridgeScene(StepScreenDisplay &d, int16_t x, int16_t y, int16_t w,
                     int16_t h, int16_t livePct, int16_t targetPct,
                     bool showLive) {
  const int16_t bot = (int16_t)(y + h - 1);
  const int16_t pivotY = (int16_t)(bot - 3);
  const int16_t leftPivot = (int16_t)(x + 4);
  const int16_t rightPivot = (int16_t)(x + w - 5);
  const bool wide = w >= 110;
  const int16_t cx = (int16_t)(x + w / 2);
  const int16_t shown = showLive ? livePct : 0;

  d.drawFastHLine(x, bot, w, SH110X_WHITE);

  if (targetPct != shown) {
    drawBridgePose(d, cx, y, bot, leftPivot, rightPivot, pivotY, wide,
                   targetPct, false, SH110X_WHITE);
  }
  drawBridgePose(d, cx, y, bot, leftPivot, rightPivot, pivotY, wide, shown,
                 true, SH110X_WHITE);
  if (targetPct != shown) {
    drawBridgePose(d, cx, y, bot, leftPivot, rightPivot, pivotY, wide,
                   targetPct, false, SH110X_BLACK);
  }
}

// Boot screen: the bridge starts flat and the middle rises into the dome.
void playBridgeSplash() {
  const uint32_t startMs = millis();
  const uint16_t totalMs = 3200;
  while (true) {
    const uint32_t elapsed = millis() - startMs;
    if (elapsed >= totalMs) {
      break;
    }
    screen.input().pollButtons();
    if (screen.input().readBack() || screen.input().readConfirm() ||
        screen.input().readPush()) {
      break;
    }

    int16_t pct = 0;
    if (elapsed >= 1800) {
      pct = 100;
    } else if (elapsed > 500) {
      pct = (int16_t)(((elapsed - 500) * 100UL) / 1300UL);
    }

    StepScreenDisplay &d = screen.display();
    d.clearDisplay();
    drawBridgeScene(d, 0, 0, STEPSCREEN_W, 28, pct, pct, true);
    d.setTextSize(1);
    d.setTextColor(SH110X_WHITE);
    if (elapsed >= 700) {
      const char *title = "Bridge v3";
      d.setCursor((STEPSCREEN_W - 6 * (int16_t)strlen(title)) / 2, 32);
      d.print(title);
    }
    if (elapsed >= 1000) {
      const char *credit = "by the Neurotech Hub";
      d.setCursor((STEPSCREEN_W - 6 * (int16_t)strlen(credit)) / 2, 48);
      d.print(credit);
    }
    d.display();
    delay(40);
  }
  screen.display().clearDisplay();
  screen.display().display();
}

void drawHome(StepScreenDisplay &d) {
  char bar[20];
  char clock[13];
  rtc.formatInfoBar(clock, sizeof(clock));
  if (usbTagOn()) {
    snprintf(bar, sizeof(bar), "%s USB", clock);
  } else {
    snprintf(bar, sizeof(bar), "%s", clock);
  }
  d.drawInfoBar(bar);

  const bool moving = motionBusy();
  const bool canGo = isCalibrated && motorReady && !moving;
  const char *ok = nullptr;
#if BRIDGE_LOCAL_CONTROL
  if (serialOwnsMove) {
    ok = nullptr;
  } else if (moving) {
    ok = "Stop";
  } else {
    ok = canGo ? "Go" : "XXX";
  }
  const StepScreenActionLabels labels = {
      serialOwnsMove ? nullptr : "Cal",
      serialOwnsMove ? nullptr : "Jog",
      ok,
  };
#else
  const StepScreenActionLabels labels = {nullptr, nullptr, nullptr};
  (void)ok;
  (void)canGo;
#endif
  d.drawActionColumn(labels, nav.readBack(), nav.readPush(),
                     nav.readConfirm() || (moving && !serialOwnsMove));

  // Home follows the height percent the user set, including before cal.
  drawBridgeScene(d, 0, 9, 98, 36, targetPercent, targetPercent, true);

  d.setTextSize(1);
  d.setTextColor(SH110X_WHITE);
  d.setCursor(0, 48);
  d.print(targetPercent);
  d.print("%  Pos ");
  if (!isCalibrated) {
    d.println("--");
  } else {
    d.println(positionFull());
  }
  d.setCursor(0, 56);
  d.print("Mag ");
  d.print(magActive() ? "ON" : "OFF");
  d.print("  ");
  d.println(statusText());
}

void drawCal(StepScreenDisplay &d) {
  d.drawInfoBar("Cal");
  const char *ok = seeking() ? nullptr : (calPhase == CAL_IDLE ? "Go" : "Rtry");
  const StepScreenActionLabels labels = {"Back", nullptr, ok};
  d.drawActionColumn(labels, nav.readBack(), false, nav.readConfirm());

  d.setTextSize(1);
  d.setCursor(2, 14);
  switch (calPhase) {
  case CAL_SEEK_UP:
    d.println("Seek up");
    break;
  case CAL_SEEK_DOWN:
    d.println("Seek down");
    break;
  case CAL_DONE:
    d.println("Done");
    break;
  case CAL_FAIL:
    d.println("FAIL");
    break;
  case CAL_IDLE:
  default:
    d.println("Ready");
    break;
  }

  d.setCursor(2, 26);
  if (seeking()) {
    d.print(traveledFull());
    d.print(" / ");
    d.println(calPhase == CAL_SEEK_UP ? BRIDGE_CAL_UP_FULL_STEPS
                                      : BRIDGE_TOP_FULL_STEPS);
  } else if (calPhase == CAL_DONE) {
    d.println("Pos 0");
  } else {
    d.println();
  }

  d.setCursor(2, 40);
  d.print("Mag ");
  d.println(magActive() ? "ON" : "OFF");
  d.setCursor(2, 52);
  d.println(motorReady ? statusText() : "No 12V");
}

void drawJog(StepScreenDisplay &d) {
  d.drawInfoBar("Jog");
  char sizeLabel[5];
  snprintf(sizeLabel, sizeof(sizeLabel), "%d", (int)JOG_FULL_STEPS[jogIndex]);
  const bool moving = activeMove == MOVE_JOG;
  const StepScreenActionLabels labels = {"Back", sizeLabel, "Stop"};
  d.drawActionColumn(labels, nav.readBack(), nav.readPush(),
                     moving || nav.readConfirm());

  const int16_t livePct = bridgeLivePercent();
  drawBridgeScene(d, 0, 9, 98, 36, livePct, livePct, isCalibrated);
  d.setTextSize(1);
  d.setTextColor(SH110X_WHITE);
  d.setCursor(0, 48);
  d.print("Pos ");
  d.print(isCalibrated ? positionFull() : 0);
  d.print("  ");
  d.print(livePct);
  d.println("%");
  d.setCursor(0, 56);
  const char *hint = blinkHint();
  if (hint != nullptr) {
    d.println(hint);
  } else {
    d.print("Step ");
    d.println(JOG_FULL_STEPS[jogIndex]);
  }
}

void drawScreen() {
  const uint32_t now = millis();
  if ((uint32_t)(now - lastDrawMs) < DRAW_INTERVAL_MS) {
    return;
  }
  lastDrawMs = now;

  StepScreenDisplay &d = screen.display();
  d.clearDisplay();
  switch (currentScreen) {
  case SCREEN_CAL:
    drawCal(d);
    break;
  case SCREEN_JOG:
    drawJog(d);
    break;
  case SCREEN_HOME:
  default:
    drawHome(d);
    break;
  }
  d.display();
}

void updateStatusLeds() {
  const bool moving = motorIsRunning() || seeking();
  digitalWrite(PIN_LED_GREEN, moving ? HIGH : LOW);
  const bool blink = ((millis() / 250) & 1) == 0;
  digitalWrite(PIN_LED_RED, (blinkHint() != nullptr && blink) ? HIGH : LOW);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  if (!screen.begin()) {
    Serial.println(F("Bridge: display not found"));
    while (1) {
      delay(100);
    }
  }

  rtc.begin();
  rtc.syncFromBuildTimeIfNeeded();
  nav.begin(&screen.input());

  pinMode(PIN_AUX_IN, INPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_LED_RED, LOW);

  tmc.begin();
  motorConfigured = false;
  if (stepper.beginWithDriver(tmc)) {
    motorConfigured = configureDriver(STEPSCREEN_MOTOR_MICROSTEPS);
    refreshMotorReady();
  } else {
    motorReady = false;
    stepper.begin();
  }
  lastMotorReadyPollMs = millis();

#if defined(ARDUINO_ARCH_SAMD)
  pinMode(PIN_MOTOR_STEP, OUTPUT);
  pinMode(PIN_MOTOR_DIR, OUTPUT);
  digitalWrite(PIN_MOTOR_STEP, LOW);
  digitalWrite(PIN_MOTOR_DIR, LOW);
  initMotorTimer();
#else
  Serial.println(F("Warning: TC3 step ISR requires SAMD21"));
#endif

  // --- STEPSCREEN ENCODER ISR SETUP (copy into setup()) ---
  STEPSCREEN_ATTACH_ENCODER_ISRS();
  // --- END STEPSCREEN ENCODER ISR SETUP ---

  playBridgeSplash();

  printHelp();
  enterHome();
}

void loop() {
  pollSerial();
  serviceMotor();
  if (seeking()) {
    serviceCal();
  } else {
    finishMoveIfSettled();
  }
  pollMagMonitor();
  pollMotorReady();

  const uint8_t ev = nav.pollNavEvents();
  const int32_t enc = nav.consumeEncoderDelta();
  handleUi(ev, enc);

  drawScreen();
  updateStatusLeds();
}
