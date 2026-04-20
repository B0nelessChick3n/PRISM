// 
// ╔════════════════════════════════════════════════════════════════╗
// ║                                                                ║
// ║             ██████╗ ██████╗ ██╗███████╗███╗   ███╗             ║
// ║             ██╔══██╗██╔══██╗██║██╔════╝████╗ ████║             ║
// ║             ██████╔╝██████╔╝██║███████╗██╔████╔██║             ║
// ║             ██╔═══╝ ██╔══██╗██║╚════██║██║╚██╔╝██║             ║
// ║             ██║     ██║  ██║██║███████║██║ ╚═╝ ██║             ║
// ║             ╚═╝     ╚═╝  ╚═╝╚═╝╚══════╝╚═╝     ╚═╝             ║
// ║                                                                ║
// ║                      Author: Ryan Coder                        ║
// ║                                                                ║
// ║        Proximity & Rendezvous Integrated Simulation Model      ║
// ╚════════════════════════════════════════════════════════════════╝
// 
// ============================================================
// motors.cpp — Motor/ESC control for PRISM MockSat
// Real PWM via Servo library, empirical RPM trim, dual 4-in-1 boards
// ============================================================

#include "motors.h"
#include "bluetooth.h"  // for raiseError

// ====== HARDWARE ======
Servo    escs[NUM_MOTORS];
uint16_t currentUs[NUM_MOTORS];

// ====== STATE ======
float motorThrottle[NUM_MOTORS] = {0, 0, 0, 0, 0, 0, 0, 0};
bool  motorsArmed = false;

extern float defaultThrottle;

// ============================================================
//  EMPIRICAL TRIM TABLES
//  ─────────────────────────────────────────────────────────
//  motorTrimScale[]  — per-motor trim derived from tachometer
//                      measurements at 20% reference throttle.
//                      Corrects for individual motor + prop
//                      variance within each KV group.
//
//  motorBaseScale[]  — cross-KV baseline.  Motors whose KV
//                      group average is lower than the 2400 KV
//                      reference fleet get a >1.0 boost so they
//                      match the reference group in absolute RPM.
//                      Set to 1.0 for the 2400 KV reference group.
//
//  Combined scale used in pctToUsCorrected():
//    correctedScale[i] = clamp(motorTrimScale[i] * motorBaseScale[i],
//                              MIN_TRIM_SCALE, MAX_TRIM_SCALE)
//
//  HOW TO RECALIBRATE:
//    1. Run all motors at the same throttle % (e.g. 20%).
//    2. Record RPM for each (divide 3-blade tach count by 3).
//    3. Compute group averages by KV tier.
//    4. trimScale[i] = groupAvg / measuredRPM[i]
//    5. baseScale[i] = ref2400Avg / groupAvg  (1.0 for 2400 KV motors)
//    6. Paste updated values below.
//
//  Last characterization: 20% throttle, 3-blade props
//  2400 KV group avg: 20516.4 RPM   (M1-M4; M8 excluded — see WARNING)
//  1100 KV group avg: 18389.2 RPM   (M5-M7)
// ============================================================

// ── Per-motor trim (within-group variance correction) ────────
//  ⚠ M8 is 18.6% faster than its 2400 KV peers.
//    Investigate before trusting this trim value in flight.
float motorTrimScale[NUM_MOTORS] = {
  0.99614f,  // M1  — 2400 KV, -0.39%
  0.99631f,  // M2  — 2400 KV, -0.37%
  0.98118f,  // M3  — 2400 KV, -1.88%
  1.02750f,  // M4  — 2400 KV, +2.75%
  1.00629f,  // M5  — 1100 KV, +0.63%
  0.99761f,  // M6  — 1100 KV, -0.24%
  0.99617f,  // M7  — 1100 KV, -0.38%
  0.84338f   // M8  — 2400 KV, -15.66% ⚠ ANOMALOUS
};

// ── Cross-KV baseline (inter-group equalization) ────────────
//  1100 KV motors need a 1.1157x boost to match 2400 KV avg RPM.
//  2400 KV motors use 1.0 (they are the reference group).
float motorBaseScale[NUM_MOTORS] = {
  1.00000f,  // M1  — 2400 KV reference
  1.00000f,  // M2  — 2400 KV reference
  1.00000f,  // M3  — 2400 KV reference
  1.00000f,  // M4  — 2400 KV reference
  1.11573f,  // M5  — 1100 KV  (20516.4 / 18389.2)
  1.11573f,  // M6  — 1100 KV
  1.11573f,  // M7  — 1100 KV
  1.00000f   // M8  — 2400 KV reference (anomaly handled by trimScale)
};

// ── Combined correction (pre-computed in recalcCorrectionScales) ─
static float correctedScale[NUM_MOTORS] = {1,1,1,1,1,1,1,1};

// ====================================================
// RECALC COMBINED CORRECTION SCALES
// Combines trim + cross-KV baseline, then clamps to safety limits.
// Call once at boot (inside armMotors) and whenever trim is updated.
// ====================================================
void recalcCorrectionScales() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    float combined = motorTrimScale[i] * motorBaseScale[i];
    correctedScale[i] = constrain(combined, MIN_TRIM_SCALE, MAX_TRIM_SCALE);

    char buf[72];
    snprintf(buf, sizeof(buf),
             "M%d trim=%.5f base=%.5f combined=%.5f",
             i + 1,
             motorTrimScale[i],
             motorBaseScale[i],
             correctedScale[i]);
    logger.log(LOG_PREFIX_MOTOR, buf);
  }
}

void logTrimScales() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    char buf[64];
    snprintf(buf, sizeof(buf),
             "M%d trim=%.5f base=%.5f → %.5f",
             i + 1, motorTrimScale[i], motorBaseScale[i], correctedScale[i]);
    logger.log(LOG_PREFIX_MOTOR, buf);
  }
}

// ====================================================
// INTERNAL: pct → µs with full empirical correction
//
// PIPELINE:
//   1. Cap to MOTOR_THROTTLE_CAP (safety ceiling, expressed as a
//      fraction of KV-reference throttle before any scaling).
//   2. Apply correctedScale[i] to the µs active range.
//      scale > 1.0 → motor was slow → we push the µs higher
//      scale < 1.0 → motor was fast → we pull the µs lower
//   3. Clamp to [1000, 2000] µs hard limits.
//   4. Apply spin-direction inversion if flagged in MOTOR_REVERSED_MASK.
//
// NOTE: The cap in step 1 is intentionally applied BEFORE scaling,
// so the 50% cap represents 50% of ideal reference throttle regardless
// of whether this motor needs +10% or -10% µs to achieve it.
// ====================================================
static uint16_t pctToUsCorrected(uint8_t idx, float pct) {
  // Step 1 — cap
  pct = constrain(pct, 0.0f, MOTOR_THROTTLE_CAP);

  // Step 2 — raw µs for an ideal reference motor, then scale
  float rawUs       = 1000.0f + (pct / 100.0f) * 1000.0f;
  float compensated = 1000.0f + (rawUs - 1000.0f) * correctedScale[idx];

  // Step 3 — hard limits
  compensated = constrain(compensated, 1000.0f, 2000.0f);

  // Step 4 — spin-direction inversion
  if (MOTOR_REVERSED_MASK & (1 << idx)) {
    compensated = 3000.0f - compensated;
  }

  return (uint16_t)compensated;
}

// ====================================================
// RAMP (blocking — only used during arm/stop)
// ====================================================
void rampMotor(uint8_t idx, uint16_t targetUs, uint32_t durationMs) {
  uint16_t startUs = currentUs[idx];
  if (startUs == targetUs) return;
  int16_t  delta     = (int16_t)targetUs - (int16_t)startUs;
  uint32_t steps     = (uint32_t)abs(delta);
  uint32_t stepDelay = durationMs / steps;
  if (stepDelay < 1) stepDelay = 1;
  int8_t   dir = (delta > 0) ? 1 : -1;
  uint16_t us  = startUs;
  for (uint32_t i = 0; i < steps; i++) {
    us += dir;
    escs[idx].writeMicroseconds(us);
    delay(stepDelay);
  }
  escs[idx].writeMicroseconds(targetUs);
  currentUs[idx] = targetUs;
}

// ====================================================
// BOARD ARM (blocking — done once at boot)
// ====================================================
void armBoard(uint8_t startIdx, uint8_t endIdx, const char* label) {
  char buf[56];
  snprintf(buf, sizeof(buf), "Arming %s...", label);
  logger.log(LOG_PREFIX_MOTOR, buf);

  for (uint8_t i = startIdx; i <= endIdx; i++) {
    escs[i].attach(MOTOR_PINS[i], 1000, 2000);
    escs[i].writeMicroseconds(1000);
    currentUs[i] = 1000;
  }
  delay(2000);   // Wait for LiPo beeps

  for (uint8_t i = startIdx; i <= endIdx; i++)
    escs[i].writeMicroseconds(2000);
  delay(1000);   // Arming beeps

  for (uint8_t i = startIdx; i <= endIdx; i++) {
    escs[i].writeMicroseconds(1000);
    currentUs[i] = 1000;
  }
  delay(3000);   // Confirmation beeps

  snprintf(buf, sizeof(buf), "%s armed.", label);
  logger.log(LOG_PREFIX_MOTOR, buf);
}

// ====================================================
// ARM / DISARM / STOP
// ====================================================
void initMotorPWM() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    escs[i].attach(MOTOR_PINS[i], 1000, 2000);
    escs[i].writeMicroseconds(1000);
    currentUs[i] = 1000;
  }
}

void armMotors() {
  recalcCorrectionScales();

  // ── M8 anomaly warning ───────────────────────────────────
  // M8 measured 18.6% faster than the other 2400 KV motors.
  // If M8_ANOMALY_FLAG is false (uninvestigated), warn loudly.
#if !M8_ANOMALY_FLAG
  logger.log(LOG_PREFIX_MOTOR,
    "WARNING: M8 RPM anomaly unresolved. "
    "Measured 24326 RPM vs group avg 20516 RPM at 20%% throttle. "
    "Verify motor/prop before flight.");
#endif

  armBoard(0, 3, "Board1 M1-4");
  armBoard(4, 7, "Board2 M5-8");
  motorsArmed = true;
  logger.log(LOG_PREFIX_MOTOR, "All ESCs armed.");
}

void disarmMotors() {
  stopAllMotors();
  motorsArmed = false;
  logger.log(LOG_PREFIX_MOTOR, "ESCs disarmed.");
}

void stopAllMotors() {
  logger.log(LOG_PREFIX_MOTOR, "Stop all motors");
  for (int i = 0; i < NUM_MOTORS; i++) {
    escs[i].writeMicroseconds(1000);
    currentUs[i] = 1000;
    motorThrottle[i] = 0.0f;
  }
}

// ====================================================
// SET THROTTLE (main API — uses empirical correction)
// ====================================================
void setMotorThrottle(int motorNum, float throttle) {
  if (motorNum < 1 || motorNum > NUM_MOTORS) {
    char buf[40];
    snprintf(buf, sizeof(buf), "Invalid motor number: %d", motorNum);
    raiseError(ERR_MOTOR_BAD_INDEX, buf);
    return;
  }
  if (!motorsArmed) {
    raiseError(ERR_MOTOR_NOT_ARMED, "Motor cmd sent before ESCs armed");
    return;
  }
  throttle = constrain(throttle, 0.0f, 100.0f);
  uint8_t  idx = motorNum - 1;
  uint16_t us  = pctToUsCorrected(idx, throttle);
  escs[idx].writeMicroseconds(us);
  currentUs[idx]    = us;
  motorThrottle[idx] = throttle;
}

// Low-level µs setter (bypasses ALL correction — for PID output directly in µs)
void setMotorUs(int motorNum, uint16_t us) {
  if (motorNum < 1 || motorNum > NUM_MOTORS) return;
  if (!motorsArmed) return;
  us = constrain(us, 1000, 2000);
  uint8_t idx = motorNum - 1;
  escs[idx].writeMicroseconds(us);
  currentUs[idx]     = us;
  motorThrottle[idx] = (us - 1000) / 10.0f;  // approx %
}

// ====================================================
// GROUP SETTERS
// ====================================================
void setAllMotors(float t)  { for (int i = 1; i <= NUM_MOTORS; i++) setMotorThrottle(i, t); }
void setEvenMotors(float t) { for (int i = 2; i <= NUM_MOTORS; i += 2) setMotorThrottle(i, t); }
void setOddMotors(float t)  { for (int i = 1; i <= NUM_MOTORS; i += 2) setMotorThrottle(i, t); }

// ====================================================
// MODE APPLY
// ====================================================
void applyMode(int m) {
  stopAllMotors();
  const char* modeNames[] = {
    "PointNav", "Idle", "Full Throttle",
    "Half Throttle", "Spin +Z", "Spin -Z", "Other"
  };
  char buf[48];
  snprintf(buf, sizeof(buf), "Mode applied: %s",
           (m >= 0 && m < 7) ? modeNames[m] : "Unknown");
  logger.log(LOG_PREFIX_MODE, buf);

  switch (m) {
    case 2: setAllMotors(50.0f);             break;  // 50% Throttle
    case 3: setAllMotors(defaultThrottle);   break;  // 20% Throttle
    case 4: setEvenMotors(defaultThrottle);  break;  // Spin +Z
    case 5: setOddMotors(defaultThrottle);   break;  // Spin -Z
    default: break;
  }
}
