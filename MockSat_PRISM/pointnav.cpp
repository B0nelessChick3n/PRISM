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
// pointnav.cpp — PointNav & PRESET mission controller
// PRISM MockSat v3.1 | Teensy 4.1
//
// Key changes from v3.0 mixer:
//   • No BASE_THROTTLE. All motors start at 0 each PID cycle.
//   • Sign-selected single-face firing: only the face that produces
//     the commanded direction fires; the opposing face is silent.
//   • Deadband hysteresis per axis: outer threshold triggers burst on,
//     inner threshold silences burst. Integral frozen in deadband.
//   • Heading gate: translation blocked while |eYaw| > HEADING_GATE_DEG.
//   • MIN_BURST_PCT floor on all non-zero outputs.
// ============================================================

#include "pointnav.h"
#include "imu.h"   // linear_x/y, imu_z (fused Euler yaw, offset-corrected)

// ============================================================
//  STATE
// ============================================================
bool     presetMode      = false;
int      waypointCount   = 0;
int      currentWaypoint = 0;
Waypoint waypoints[MAX_WAYPOINTS];
unsigned long readyTimeMs = 0;

// Position estimate — FIXED frame, metres / degrees
float estX     = 0.0f;
float estY     = 0.0f;
float estTheta = 0.0f;

unsigned long lastIMUFuseMs = 0;

// Target — FIXED frame
static float tgtX     = 0.0f;
static float tgtY     = 0.0f;
static float tgtTheta = 0.0f;
static bool  hasTarget = false;

// PID integrators and previous errors
static float intX    = 0, intY    = 0, intYaw  = 0;
static float prevEX  = 0, prevEY  = 0, prevEYaw = 0;
static unsigned long lastPIDMs = 0;

// ============================================================
//  DEADBAND HYSTERESIS STATE
// ============================================================
//  Each axis tracks whether it is currently "active" (burst firing)
//  or "quiet" (inside inner deadband, motors off).
//  State transitions:
//    quiet  → active : |error| crosses OUTER threshold upward
//    active → quiet  : |error| crosses INNER threshold downward
//  This prevents chattering at the deadband boundary.

static bool dbActiveX   = false;   // is X axis currently in a burst?
static bool dbActiveY   = false;
static bool dbActiveYaw = false;

// ============================================================
//  HELPERS
// ============================================================
static float wrapAngle(float a) {
  while (a >  180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// Apply deadband hysteresis to a scalar error magnitude.
// Returns true if the axis should be active (producing thrust).
// Updates the active flag in-place using outer/inner thresholds.
static bool applyDeadband(float absErr, float outer, float inner, bool& active) {
  if (!active && absErr > outer) {
    active = true;   // drifted outside box — start burst
  } else if (active && absErr < inner) {
    active = false;  // returned inside box — stop burst
  }
  return active;
}

// Apply a minimum burst floor: if val is non-zero and |val| < floor,
// return floor with the same sign. If val is zero, return zero.
static float applyBurstFloor(float val, float floor) {
  if (val == 0.0f) return 0.0f;
  float mag = fabsf(val);
  if (mag < floor) mag = floor;
  return (val > 0.0f) ? mag : -mag;
}

// Fire a set of motors at a given throttle (1-based indices, 0 = skip).
// Adds the throttle to the per-motor command array (allows summation
// from multiple axes before writing to hardware).
static void addToGroup(float* cmd, const int* motors, int count, float throttle) {
  throttle = constrain(throttle, 0.0f, 100.0f);
  for (int i = 0; i < count; i++) {
    if (motors[i] > 0) {
      int idx = motors[i] - 1;
      cmd[idx] = constrain(cmd[idx] + throttle, 0.0f, 100.0f);
    }
  }
}

// ============================================================
//  INIT
// ============================================================
void initPointNav(bool preset) {
  presetMode = preset;

  estX = estY = estTheta = 0.0f;
  tgtX = tgtY = tgtTheta = 0.0f;
  hasTarget = false;

  intX = intY = intYaw = 0.0f;
  prevEX = prevEY = prevEYaw = 0.0f;
  dbActiveX = dbActiveY = dbActiveYaw = false;

  lastIMUFuseMs = millis();
  lastPIDMs     = millis();
  currentWaypoint = 0;
  readyTimeMs = 0;

  if (presetMode) {
    logger.log(LOG_PREFIX_MODE, "PointNav PRESET: init. Loading trajectory...");
    char buf[64];
    if (loadTrajectory()) {
      snprintf(buf, sizeof(buf), "PRESET: %d waypoints loaded from %s",
               waypointCount, TRAJECTORY_FILE);
      logger.log(LOG_PREFIX_MODE, buf);
    } else {
      logger.log(LOG_PREFIX_MODE, "PRESET: trajectory load FAILED.");
    }
  } else {
    logger.log(LOG_PREFIX_MODE,
               "PointNav: init. Waiting for READY + CMD from ground station.");
  }
}

// ============================================================
//  TRAJECTORY LOADER
//  CSV format: x,y,theta,timeMs  (header row optional, skipped if non-numeric)
// ============================================================
bool loadTrajectory() {
  waypointCount = 0;

  if (!SD.exists(TRAJECTORY_FILE)) {
    logger.log(LOG_PREFIX_MODE, "PRESET: trajectory.csv not found on SD card.");
    return false;
  }
  File f = SD.open(TRAJECTORY_FILE, FILE_READ);
  if (!f) {
    logger.log(LOG_PREFIX_MODE, "PRESET: could not open trajectory.csv.");
    return false;
  }

  char line[80];
  int  li = 0;
  bool firstLine = true;

  while (f.available() && waypointCount < MAX_WAYPOINTS) {
    char c = f.read();
    if (c == '\r') continue;
    if (c == '\n' || !f.available()) {
      if (!f.available() && c != '\n' && li < (int)sizeof(line) - 1)
        line[li++] = c;
      line[li] = '\0';

      if (li > 0) {
        if (firstLine && (line[0] < '0' || line[0] > '9') && line[0] != '-') {
          firstLine = false; li = 0; continue;
        }
        firstLine = false;
        float x, y, theta; long tmsL;
        if (sscanf(line, "%f,%f,%f,%ld", &x, &y, &theta, &tmsL) == 4) {
          waypoints[waypointCount++] = { x, y, theta, (uint32_t)tmsL };
        } else {
          char w[80];
          snprintf(w, sizeof(w), "PRESET: bad line %d: %s", waypointCount + 1, line);
          logger.log(LOG_PREFIX_MODE, w);
        }
      }
      li = 0;
    } else {
      if (li < (int)sizeof(line) - 1) line[li++] = c;
    }
  }
  f.close();
  return waypointCount > 0;
}

// ============================================================
//  IMU FUSION
// ============================================================
void fuseIMU() {
  unsigned long now = millis();
  float dt = (now - lastIMUFuseMs) / 1000.0f;
  lastIMUFuseMs = now;
  if (dt <= 0.0f || dt > 0.5f) return;

  estTheta = imu_z;

  float hRad  = estTheta * DEG_TO_RAD;
  float cosH  = cosf(hRad);
  float sinH  = sinf(hRad);

  float ax_fixed = linear_x * cosH - linear_y * sinH;
  float ay_fixed = linear_x * sinH + linear_y * cosH;

  estX += 0.5f * ax_fixed * dt * dt;
  estY += 0.5f * ay_fixed * dt * dt;
}

// ============================================================
//  TEL FUSION
// ============================================================
void fuseTEL(float x, float y, float theta) {
  float w  = TEL_FUSION_WEIGHT;
  estX     = w * x     + (1.0f - w) * estX;
  estY     = w * y     + (1.0f - w) * estY;
  estTheta = w * theta + (1.0f - w) * estTheta;

  char buf[72];
  snprintf(buf, sizeof(buf),
           "TEL fused: est x=%.3f y=%.3f th=%.2f", estX, estY, estTheta);
  logger.log(LOG_PREFIX_TEL, buf);
}

// ============================================================
//  PID + BURST MIXER
// ============================================================
void runPID() {
  if (!hasTarget) return;

  unsigned long now = millis();
  float dt = (now - lastPIDMs) / 1000.0f;
  lastPIDMs = now;
  if (dt <= 0.0f || dt > 0.5f) return;

  // ── Step 1: Fixed-frame position error ───────────────────
  float ex_fixed = tgtX - estX;
  float ey_fixed = tgtY - estY;

  // ── Step 2: Rotate into body frame ───────────────────────
  float hRad = estTheta * DEG_TO_RAD;
  float cosH = cosf(hRad);
  float sinH = sinf(hRad);

  float ex_body =  ex_fixed * cosH + ey_fixed * sinH;
  float ey_body = -ex_fixed * sinH + ey_fixed * cosH;

  // ── Step 3: Heading error ─────────────────────────────────
  float eYaw = wrapAngle(tgtTheta - estTheta);

  // ── Step 4: Deadband hysteresis per axis ─────────────────
  bool xActive   = applyDeadband(fabsf(ex_body), DEADBAND_XY_OUTER_M,
                                  DEADBAND_XY_INNER_M,   dbActiveX);
  bool yActive   = applyDeadband(fabsf(ey_body), DEADBAND_XY_OUTER_M,
                                  DEADBAND_XY_INNER_M,   dbActiveY);
  bool yawActive = applyDeadband(fabsf(eYaw),    DEADBAND_YAW_OUTER_DEG,
                                  DEADBAND_YAW_INNER_DEG, dbActiveYaw);

  // ── Step 5: Heading gate ──────────────────────────────────
  bool translationGated = (fabsf(eYaw) > HEADING_GATE_DEG);

  if (translationGated) {
    intX = 0.0f;
    intY = 0.0f;
    prevEX = 0.0f;
    prevEY = 0.0f;
    xActive = false;
    yActive = false;
  }

  // ── Step 6: PID computation ───────────────────────────────
  float outX   = 0.0f;
  float outY   = 0.0f;
  float outYaw = 0.0f;

  if (xActive) {
    intX += ex_body * dt;
    intX  = constrain(intX, -PID_XY_MAX_INT, PID_XY_MAX_INT);
    float dEx = (ex_body - prevEX) / dt;
    outX = PID_XY_KP * ex_body + PID_XY_KI * intX + PID_XY_KD * dEx;
    outX = constrain(outX, -PID_XY_OUT_MAX, PID_XY_OUT_MAX);
  } else {
    prevEX = ex_body;
  }
  prevEX = ex_body;

  if (yActive) {
    intY += ey_body * dt;
    intY  = constrain(intY, -PID_XY_MAX_INT, PID_XY_MAX_INT);
    float dEy = (ey_body - prevEY) / dt;
    outY = PID_XY_KP * ey_body + PID_XY_KI * intY + PID_XY_KD * dEy;
    outY = constrain(outY, -PID_XY_OUT_MAX, PID_XY_OUT_MAX);
  } else {
    prevEY = ey_body;
  }
  prevEY = ey_body;

  if (yawActive) {
    intYaw += eYaw * dt;
    intYaw  = constrain(intYaw, -PID_YAW_MAX_INT, PID_YAW_MAX_INT);
    float dEyaw = (eYaw - prevEYaw) / dt;
    outYaw = PID_YAW_KP * eYaw + PID_YAW_KI * intYaw + PID_YAW_KD * dEyaw;
    outYaw = constrain(outYaw, -PID_YAW_OUT_MAX, PID_YAW_OUT_MAX);
  } else {
    prevEYaw = eYaw;
  }
  prevEYaw = eYaw;

  // ── Step 7: Apply minimum burst floor ────────────────────
  outX   = applyBurstFloor(outX,   MIN_BURST_PCT);
  outY   = applyBurstFloor(outY,   MIN_BURST_PCT);
  outYaw = applyBurstFloor(outYaw, MIN_BURST_PCT);

  // ── Step 8: Log PID state ─────────────────────────────────
  {
    char buf[112];
    snprintf(buf, sizeof(buf),
             "PID body ex=%.3f ey=%.3f eyaw=%.1f | "
             "outX=%.1f outY=%.1f outYaw=%.1f | "
             "gated=%c xA=%c yA=%c yawA=%c",
             ex_body, ey_body, eYaw,
             outX, outY, outYaw,
             translationGated ? 'Y' : 'N',
             xActive   ? 'Y' : 'N',
             yActive   ? 'Y' : 'N',
             yawActive ? 'Y' : 'N');
    logger.log(LOG_PREFIX_MODE, buf);
  }

  // ── Step 9: BURST MIXER ───────────────────────────────────
  float cmd[NUM_MOTORS] = {0, 0, 0, 0, 0, 0, 0, 0};

  if (outX > 0.0f) {
    addToGroup(cmd, MTRS_XP, 2,  outX);
  } else if (outX < 0.0f) {
    addToGroup(cmd, MTRS_XN, 2, -outX);
  }

  if (outY > 0.0f) {
    addToGroup(cmd, MTRS_YP, 2,  outY);
  } else if (outY < 0.0f) {
    addToGroup(cmd, MTRS_YN, 2, -outY);
  }

  if (outYaw > 0.0f) {
    addToGroup(cmd, MTRS_ZP, 4,  outYaw);
  } else if (outYaw < 0.0f) {
    addToGroup(cmd, MTRS_ZN, 4, -outYaw);
  }

  // ── Step 10: Write commands to hardware ──────────────────
  for (int i = 0; i < NUM_MOTORS; i++) {
    setMotorThrottle(i + 1, cmd[i]);
  }

  // ── Step 11: Log motor commands ──────────────────────────
  {
    char buf[80];
    snprintf(buf, sizeof(buf),
             "MTR: %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f",
             cmd[0], cmd[1], cmd[2], cmd[3],
             cmd[4], cmd[5], cmd[6], cmd[7]);
    logger.log(LOG_PREFIX_MOTOR, buf);
  }

  // ── Step 12: Arrival / waypoint check ────────────────────
  float dist = sqrtf(ex_fixed * ex_fixed + ey_fixed * ey_fixed);
  bool  arrived = (dist < POSITION_THRESH_M && fabsf(eYaw) < HEADING_THRESH_DEG);

  if (arrived) {
    char buf[64];
    if (!presetMode) {
      logger.log(LOG_PREFIX_MODE, "PointNav: target reached. Station-keeping.");
    } else {
      snprintf(buf, sizeof(buf), "PRESET: WP%d/%d reached.",
               currentWaypoint + 1, waypointCount);
      logger.log(LOG_PREFIX_MODE, buf);
      currentWaypoint++;
      intX = intY = intYaw = 0.0f;
      dbActiveX = dbActiveY = dbActiveYaw = false;
      if (currentWaypoint >= waypointCount) {
        logger.log(LOG_PREFIX_MODE, "PRESET: all waypoints complete.");
        stopPointNav();
      }
    }
  }
}

// ============================================================
//  STOP POINT NAV
// ============================================================
void stopPointNav() {
  hasTarget = false;
  intX = intY = intYaw = 0.0f;
  dbActiveX = dbActiveY = dbActiveYaw = false;
  stopAllMotors();
  logger.log(LOG_PREFIX_MODE, "PointNav: stopped. All motors zeroed.");
}

// ============================================================
//  STATION-KEEP
// ============================================================
void initStationKeep() {
  presetMode = false;

  estX = estY = estTheta = 0.0f;

  tgtX = 0.0f;
  tgtY = 0.0f;
  tgtTheta = 0.0f;
  hasTarget = true;

  intX = intY = intYaw = 0.0f;
  prevEX = prevEY = prevEYaw = 0.0f;
  dbActiveX = dbActiveY = dbActiveYaw = false;

  lastIMUFuseMs = millis();
  lastPIDMs     = millis();

  pointNavState = PN_STATIONKEEPING;
  logger.log(LOG_PREFIX_MODE,
             "StationKeep: active. Target locked to (0,0,0). No GS required.");
}

void updateStationKeep() {
  fuseIMU();

  if (newTelemetry) {
    newTelemetry = false;
    fuseTEL(telPos.x, telPos.y, telPos.theta);
    char buf[72];
    snprintf(buf, sizeof(buf),
             "StationKeep: TEL reset -> est x=%.3f y=%.3f th=%.2f",
             estX, estY, estTheta);
    logger.log(LOG_PREFIX_MODE, buf);
  }

  if (newStop) {
    newStop = false;
    pointNavState = PN_STOPPED;
    stopPointNav();
    logger.log(LOG_PREFIX_MODE, "StationKeep: STOP from ground station.");
    needsRedraw = true;
    return;
  }

  if (pointNavState == PN_STATIONKEEPING) {
    runPID();
  } else {
    stopAllMotors();
  }
}

// ============================================================
//  MAIN UPDATE — call from loop() while in MODE_POINTNAV
// ============================================================
void updatePointNav() {

  // Always integrate IMU (keeps heading/position estimate current)
  fuseIMU();

  // ── TEL packet: fuse into fixed-frame estimate ────────────
  if (newTelemetry) {
    newTelemetry = false;
    fuseTEL(telPos.x, telPos.y, telPos.theta);
  }

  // ── PRESET: load waypoint by mission timestamp ────────────
  if (presetMode && pointNavState == PN_RUNNING) {
    if (currentWaypoint < waypointCount) {
      unsigned long elapsed = millis() - readyTimeMs;
      const Waypoint& wp   = waypoints[currentWaypoint];
      if (elapsed >= wp.timeMs) {
        tgtX     = wp.x;
        tgtY     = wp.y;
        tgtTheta = wp.theta;
        hasTarget = true;
        char buf[80];
        snprintf(buf, sizeof(buf),
                 "PRESET: WP%d active -> x=%.2f y=%.2f th=%.1f (t=%lums)",
                 currentWaypoint + 1, tgtX, tgtY, tgtTheta, elapsed);
        logger.log(LOG_PREFIX_MODE, buf);
      }
    }
  }

  // ── FIX: use else-if so both blocks cannot fire in the same call.
  //
  //    READY → RUNNING on first CMD:
  //      pointNavState is already PN_READY (set immediately in parseMessage)
  //      so this block fires correctly even if CMD arrived in the same
  //      serial flush as READY.
  //
  //    Mid-run CMD update:
  //      Only reachable if first block did NOT match, i.e. we were
  //      already PN_RUNNING before this CMD arrived.
  // ──────────────────────────────────────────────────────────
  if (!presetMode && newCommand && pointNavState == PN_READY) {
    newCommand    = false;
    pointNavState = PN_RUNNING;
    tgtX     = cmdPos.x;
    tgtY     = cmdPos.y;
    tgtTheta = cmdPos.theta;
    hasTarget = true;
    intX = intY = intYaw = 0.0f;
    dbActiveX = dbActiveY = dbActiveYaw = false;
    char buf[72];
    snprintf(buf, sizeof(buf),
             "PointNav RUNNING: CMD x=%.2f y=%.2f th=%.1f (fixed frame)",
             tgtX, tgtY, tgtTheta);
    logger.log(LOG_PREFIX_MODE, buf);
    needsRedraw = true;

  } else if (!presetMode && newCommand && pointNavState == PN_RUNNING) {
    // Mid-run retarget
    newCommand = false;
    tgtX     = cmdPos.x;
    tgtY     = cmdPos.y;
    tgtTheta = cmdPos.theta;
    intX = intY = intYaw = 0.0f;
    dbActiveX = dbActiveY = dbActiveYaw = false;
    char buf[72];
    snprintf(buf, sizeof(buf),
             "PointNav CMD update: x=%.2f y=%.2f th=%.1f (fixed frame)",
             tgtX, tgtY, tgtTheta);
    logger.log(LOG_PREFIX_MODE, buf);
    needsRedraw = true;
  }

  // ── STOP from ground station ──────────────────────────────
  if (newStop) {
    newStop = false;
    pointNavState = PN_STOPPED;
    stopPointNav();
    logger.log(LOG_PREFIX_MODE, "PointNav: STOP from ground station.");
    needsRedraw = true;
    return;
  }

  // ── Run PID if mission is active ─────────────────────────
  if (pointNavState == PN_RUNNING) {
    runPID();
  } else {
    stopAllMotors();
  }
}
