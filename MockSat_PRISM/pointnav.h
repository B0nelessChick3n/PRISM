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
// pointnav.h — PointNav & PRESET mission controller
// PRISM MockSat v3.1 | Teensy 4.1
// ============================================================
//
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// COORDINATE FRAMES
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//
// FIXED FRAME (room / ground-station frame)
//   Origin: wherever you zero the system.
//   X, Y:   fixed axes on the floor/table that never move.
//   theta:  angle of the MockSat body-X axis relative to fixed-X,
//           measured CCW positive (standard math, degrees).
//   TEL and CMD are ALWAYS in the fixed frame.
//
// BODY FRAME (MockSat frame)
//   Body +X: the face that carries motors 3 & 4 (they produce +X thrust).
//   Body +Y: the face that carries motors 5 & 6 (they produce +Y thrust).
//   Body frame rotates with the satellite by angle estTheta.
//
// TRANSFORM: fixed → body
//   Given a vector (vx, vy) in the fixed frame, the same vector
//   expressed in the body frame is:
//
//     vx_body =  vx_fixed * cos(θ) + vy_fixed * sin(θ)
//     vy_body = -vx_fixed * sin(θ) + vy_fixed * cos(θ)
//
//   where θ = estTheta in radians.
//
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// PHYSICAL LAYOUT  (top-down, body frame)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//
//                               BODY +X
//                                  ▲
//          ┌───────────────────────┼───────────────────────┐  ← M7,M8 produce -X thrust
//          │          [M8]                   [M7]          │
//          │                                               │
//          │[M1]                                       [M6]│
//          │                                               │
//          │   M5,M6 → +Y thrust   │   M1,M2 → -Y thrust  │
//          │                                               │
// BODY +Y ◄│                                               │► BODY -Y
//          │[M2]                                       [M5]│
//          │                                               │
//          │          [M3]                   [M4]          │
//          └───────────────────────┼───────────────────────┘  ← M3,M4 produce +X thrust
//                                  ▼
//                               BODY -X
//
// Motor membership (face + yaw group):
//   M1: YN, ZN    M2: YN, ZP    M3: XP, ZN    M4: XP, ZP
//   M5: YP, ZN    M6: YP, ZP    M7: XN, ZN    M8: XN, ZP
//
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// DECOUPLING PROPERTY (analytically verified)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//
//   Each translation face pair (e.g. M3+M4 for +X) contains exactly
//   one ZP motor and one ZN motor, so firing a face pair produces
//   zero net yaw torque.
//
//   Each yaw group (ZP or ZN) contains exactly one motor from each of
//   the four translation faces, so firing a full yaw group produces
//   equal and opposite thrust on every face → zero net translation.
//
//   RESULT: translation and yaw are structurally decoupled.
//   The mixer can safely sum their contributions per-motor without
//   cross-axis coupling. No coupling corrections are needed.
//
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// MIXER PHILOSOPHY  (no opposing-face cancellation)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//
//   OLD (broken): ALL motors start at BASE_THROTTLE.
//     PID delta added to the "correct" face, subtracted from the
//     "opposite" face. Result: the opposing face always runs at
//     (BASE_THROTTLE - delta), producing thrust that directly
//     cancels the commanded motion. This wastes power and momentum.
//
//   NEW: ALL motors start at 0.
//     PID output sign selects which face fires. Only that face
//     receives a throttle command; the opposite face remains at 0.
//     A minimum burst floor (MIN_BURST_PCT) prevents sub-threshold
//     commands that would buzz ESCs without producing useful thrust.
//
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// MANEUVER SEQUENCING  (rotate first, then translate)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//
//   When a new target is set, the heading error is evaluated first.
//   If |eYaw| > HEADING_GATE_DEG, ALL translation outputs are forced
//   to zero regardless of position error. The vehicle rotates until
//   it settles within the heading gate, then translation is released.
//
//   This avoids firing translation motors in the wrong direction
//   because the vehicle has not yet rotated to face the target.
//
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// DEADBAND & HYSTERESIS  (station-keeping burst pattern)
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//
//   Each axis has two thresholds: OUTER (trigger motors on when error
//   grows past this) and INNER (turn motors off when error shrinks back
//   inside this). This hysteresis prevents rapid on/off chattering
//   near the boundary.
//
//   While an axis is within its inner deadband:
//     • PID output for that axis = 0 (motors off)
//     • Integral term is frozen (no windup while holding)
//
//   This produces the desired burst pattern: motors fire when the
//   vehicle drifts out of the box, then go fully silent when it
//   drifts back in.

#include <Arduino.h>
#include <SD.h>
#include "config.h"
#include "logger.h"
#include "motors.h"
#include "bluetooth.h"

// ============================================================
//  ██████╗ ██╗██████╗     ████████╗██╗   ██╗███╗   ██╗███████╗
//  ██╔══██╗██║██╔══██╗    ╚══██╔══╝██║   ██║████╗  ██║██╔════╝
//  ██████╔╝██║██║  ██║       ██║   ██║   ██║██╔██╗ ██║█████╗
//  ██╔═══╝ ██║██║  ██║       ██║   ██║   ██║██║╚██╗██║██╔══╝
//  ██║     ██║██████╔╝       ██║   ╚██████╔╝██║ ╚████║███████╗
//  ╚═╝     ╚═╝╚═════╝        ╚═╝    ╚═════╝ ╚═╝  ╚═══╝╚══════╝
// ============================================================
//                    PID TUNING BLOCK
// ============================================================

// Translation (X and Y in body frame):
#define PID_XY_KP        2.0f   // Proportional — stiffness of approach
#define PID_XY_KI        0.05f  // Integral     — eliminates steady-state error
#define PID_XY_KD        0.8f   // Derivative   — damps oscillation
#define PID_XY_MAX_INT   5.0f   // Integral windup clamp (m·s)
#define PID_XY_OUT_MAX  50.0f   // Max XY output (% throttle per axis)

// Heading (yaw about body Z):
#define PID_YAW_KP       3.0f
#define PID_YAW_KI       0.08f
#define PID_YAW_KD       1.2f
#define PID_YAW_MAX_INT  10.0f  // (deg·s)
#define PID_YAW_OUT_MAX  35.0f  // (% throttle)

// ============================================================
//  DEADBAND, HYSTERESIS & BURST CONFIG
// ============================================================

// Position deadband (body frame X and Y):
//   Outer — error must exceed this to trigger motor burst (on)
//   Inner — error must drop below this to silence motors (off)
//   Inner = 0.5 × Outer gives clean hysteresis without chatter.
#define DEADBAND_XY_OUTER_M     0.010f   // 1.0 cm — trigger on
#define DEADBAND_XY_INNER_M     0.005f   // 0.5 cm — trigger off

// Heading deadband:
#define DEADBAND_YAW_OUTER_DEG  3.0f     // trigger yaw burst on
#define DEADBAND_YAW_INNER_DEG  1.5f     // trigger yaw burst off

// Minimum motor throttle for any active burst.
// Commands below this snap up to this value so motors produce
// meaningful thrust rather than buzzing the ESC uselessly.
#define MIN_BURST_PCT           15.0f

// Heading gate for translation sequencing.
// Translation outputs are SUPPRESSED while |eYaw| > this value.
// Must be larger than DEADBAND_YAW_OUTER_DEG to ensure yaw fully
// settles before translation is allowed.
#define HEADING_GATE_DEG        5.0f

// Arrival / waypoint completion thresholds:
#define POSITION_THRESH_M       0.010f   // 1 cm — matches outer XY deadband
#define HEADING_THRESH_DEG      3.0f     // matches outer yaw deadband

// TEL fusion weight:
//   1.0 = hard reset to TEL (full ground-truth trust)
//   0.5 = blend 50/50 with IMU dead-reckoning
#define TEL_FUSION_WEIGHT       1.0f

// ============================================================
//  MOTOR ASSIGNMENT  ← EDIT HERE TO REMAP MOTORS
// ============================================================
// Translation pairs — each pair is ONE face (2 motors).
static const int MTRS_XP[2] = {3, 4};   // +X body-frame thrust
static const int MTRS_XN[2] = {7, 8};   // -X body-frame thrust
static const int MTRS_YP[2] = {5, 6};   // +Y body-frame thrust
static const int MTRS_YN[2] = {1, 2};   // -Y body-frame thrust

// Yaw groups — 4 motors each (one motor from every face → zero net force).
static const int MTRS_ZP[4] = {2, 4, 6, 8};   // CCW rotation (Z+)
static const int MTRS_ZN[4] = {1, 3, 5, 7};   // CW  rotation (Z-)

// ============================================================
//  PRESET TRAJECTORY CONFIG
// ============================================================
#define TRAJECTORY_FILE  "trajectory.csv"
#define MAX_WAYPOINTS    200

// ============================================================
//  TYPES
// ============================================================
struct Waypoint {
  float    x;       // metres, fixed frame
  float    y;       // metres, fixed frame
  float    theta;   // degrees, fixed frame
  uint32_t timeMs;  // ms elapsed from READY signal
};

// ============================================================
//  PUBLIC STATE (defined in pointnav.cpp)
// ============================================================
extern bool presetMode;
extern int  waypointCount;
extern int  currentWaypoint;
extern Waypoint waypoints[MAX_WAYPOINTS];
extern unsigned long readyTimeMs;

// Fused position estimate — ALWAYS in FIXED frame
extern float estX, estY, estTheta;
extern unsigned long lastIMUFuseMs;

// ============================================================
//  FUNCTIONS
// ============================================================
void initPointNav(bool preset);
void updatePointNav();
bool loadTrajectory();
void fuseIMU();
void fuseTEL(float x, float y, float theta);
void runPID();
void stopPointNav();

// ── Station-Keep mode ─────────────────────────────────────────
// Immediately locks target to (0, 0, 0°) in the fixed frame and
// runs the same PID / burst-mixer as PointNav.  No READY command
// needed — starts actively controlling on the first loop() call.
// Optionally accepts TEL updates to reset the position estimate.
void initStationKeep();
void updateStationKeep();
