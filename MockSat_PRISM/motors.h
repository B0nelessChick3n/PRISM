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
#pragma once
// ============================================================
// motors.h — Motor/ESC control for PRISM MockSat
// Real PWM via Servo library, dual 4-in-1 ESC boards
// Motors 1-4 → Board 1 (pins 2-5) | Motors 5-8 → Board 2 (pins 6-9)
// ============================================================
//
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// EMPIRICAL RPM TRIM SYSTEM
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//
// Each motor has a measured RPM at a known throttle level. Rather
// than guessing at correction via KV ratios (which was ~49% off from
// empirical data), we derive a per-motor trim scale directly from
// tachometer measurements.
//
// METHOD:
//   1. Run all motors at a reference throttle (e.g. 20%).
//   2. Record RPM for each motor (divide raw count by blade count).
//   3. Compute group average RPM for each KV tier.
//   4. trimScale[i] = groupAvg / measuredRPM[i]
//
// EFFECT: A motor spinning 2% fast will have trimScale ~0.98,
// so its throttle command is scaled down proportionally.
// Motors in different KV tiers get separate group averages,
// so a 1100 KV and a 2400 KV motor commanded at "20%" will
// spin at their own group average — not the same absolute RPM,
// but the same RPM relative to their fleet peers.
//
// Cross-KV baseline leveling (making 1100 KV match 2400 KV
// in absolute RPM) is handled by BASE_RPM_SCALE below.
//
// ⚠ WARNING — M8 ANOMALY:
//   At 20% throttle, M8 (nominally 2400 KV) measured 24326 RPM,
//   which is 18.6% faster than the M1–M4 average of 20516 RPM.
//   This is too large to be normal motor variance.
//   Possible causes: wrong motor installed, wrong prop installed,
//   prop pitch mismatch, or wiring error on the ESC channel.
//   M8 trim scale is set to 0.8434 to compensate, but the root
//   cause should be investigated before flight.
//   See: M8_ANOMALY_FLAG below.
//
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// CALIBRATION DATA  (update after each re-characterization run)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//
// Reference throttle used during characterization: 20%
// Tachometer raw counts (3-blade prop, counts = RPM * 3):
//
//   Motor  | Raw Count | RPM      | KV   | Group Avg RPM | trimScale
//   -------|-----------|----------|------|---------------|----------
//   M1     |   61788   | 20596.0  | 2400 | 20516.4       | 0.99614
//   M2     |   61777   | 20592.3  | 2400 | 20516.4       | 0.99631
//   M3     |   62730   | 20910.0  | 2400 | 20516.4       | 0.98118
//   M4     |   59902   | 19967.3  | 2400 | 20516.4       | 1.02750
//   M5     |   54823   | 18274.3  | 1100 | 18389.2       | 1.00629
//   M6     |   55300   | 18433.3  | 1100 | 18389.2       | 0.99761
//   M7     |   55380   | 18460.0  | 1100 | 18389.2       | 0.99617
//   M8 ⚠  |   72979   | 24326.3  | 2400 | 20516.4       | 0.84338  ← ANOMALY
//
// Cross-KV BASE_RPM_SCALE (applied on top of trim to equalize
// 1100 KV motors to the 2400 KV group average):
//   2400 KV group avg:  20516.4 RPM
//   1100 KV group avg:  18389.2 RPM
//   BASE_RPM_SCALE for 1100 KV = 20516.4 / 18389.2 = 1.1157
//
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

#include <Servo.h>
#include "config.h"
#include "logger.h"

// ====== HARDWARE ======
extern Servo    escs[NUM_MOTORS];
extern uint16_t currentUs[NUM_MOTORS];

// ====== THROTTLE STATE ======
extern float motorThrottle[NUM_MOTORS];  // 0.0–100.0 % (display/logic)
extern bool  motorsArmed;

// ====== EMPIRICAL TRIM ======
// Per-motor RPM trim scale, derived from tachometer characterization.
// scale < 1.0 → motor was fast → throttle scaled down
// scale > 1.0 → motor was slow → throttle scaled up
// Clamped to [MIN_TRIM, MAX_TRIM] in motors.cpp for safety.
extern float motorTrimScale[NUM_MOTORS];

// Cross-KV group baseline scales. Motors whose measured group average
// differs from the reference group (2400 KV) get an additional scale
// factor so all motors target the same absolute RPM.
extern float motorBaseScale[NUM_MOTORS];

// Set true if M8's anomalous RPM reading has been investigated and
// confirmed intentional (e.g., different prop pitch by design).
// If false, armMotors() will emit a persistent warning.
#define M8_ANOMALY_FLAG  false

// Trim scale safety clamps (prevents runaway from bad calibration data)
#define MIN_TRIM_SCALE   0.75f
#define MAX_TRIM_SCALE   1.25f

// ====== FUNCTIONS ======
void initMotorPWM();
void armBoard(uint8_t startIdx, uint8_t endIdx, const char* label);
void armMotors();
void disarmMotors();
void stopAllMotors();

// Set motor throttle 0-100%; applies per-motor trim + cross-KV baseline
void setMotorThrottle(int motorNum, float throttle);
// Set µs directly (bypasses all correction — for low-level callers)
void setMotorUs(int motorNum, uint16_t us);

void setAllMotors(float t);
void setEvenMotors(float t);
void setOddMotors(float t);

// Smooth ramp for a single motor (blocking — use only during arm/stop)
void rampMotor(uint8_t idx, uint16_t targetUs, uint32_t durationMs);

// Recompute combined correction scales from trim + base tables.
// Call after modifying motorTrimScale[] or motorBaseScale[] at runtime.
void recalcCorrectionScales();

// Print current trim scales over the logger (useful post-characterization)
void logTrimScales();

void applyMode(int modeIndex);
