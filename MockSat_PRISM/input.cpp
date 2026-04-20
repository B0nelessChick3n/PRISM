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
// input.cpp — Hardware button handling for PRISM MockSat
// ============================================================

#include "input.h"
#include "pointnav.h"

static int lastK1State = HIGH;
static int lastK2State = HIGH;
static int lastK3State = HIGH;
static int lastK4State = HIGH;

void initButtons() {
  pinMode(PIN_K1, INPUT_PULLUP);
  pinMode(PIN_K2, INPUT_PULLUP);
  pinMode(PIN_K3, INPUT_PULLUP);
  pinMode(PIN_K4, INPUT_PULLUP);
  logger.log(LOG_PREFIX_INFO, "Buttons init: K1=Select K2=Up K3=Down K4=Back");
}

void handleButtons() {
  int k1 = digitalRead(PIN_K1);
  int k2 = digitalRead(PIN_K2);
  int k3 = digitalRead(PIN_K3);
  int k4 = digitalRead(PIN_K4);

  if (k1 != lastK1State) { if (k1 == LOW) handleSelect(); }
  lastK1State = k1;
  if (k2 != lastK2State) { if (k2 == LOW) handleUp(); }
  lastK2State = k2;
  if (k3 != lastK3State) { if (k3 == LOW) handleDown(); }
  lastK3State = k3;
  if (k4 != lastK4State) { if (k4 == LOW) handleBack(); }
  lastK4State = k4;
}

// ====================================================
// SELECT (K1)
// ====================================================
void handleSelect() {
  logger.log(LOG_PREFIX_INPUT, "K1 - Select");

  switch (currentState) {

    case MAIN_MENU:
      switch (mainMenuCursor) {
        case 0: currentState = PICK_MODE_MENU;   pickModeCursor = 0;    break;
        case 1: currentState = BLUETOOTH_MENU;   btMenuCursor = 0;      break;
        case 2: currentState = SETTINGS_MENU;    settingsCursor = 0;    break;
        case 3: currentState = DIAGNOSTICS_MENU; diagnosticsCursor = 0; break;
        case 4: currentState = CONFIRM_RESET;                           break;
      }
      break;

    case PICK_MODE_MENU:
      {
        // Mode indices:
        //   0=PointNav  1=PRESET  2=StationKeep  3=Idle  4=Full Throttle
        //   5=Half Throttle  6=Spin +Z  7=Spin -Z  8=Other
        const char* modes[] = {
          "PointNav", "PRESET", "StationKeep", "Idle", "Full Throttle",
          "Half Throttle", "Spin +Z", "Spin -Z", "Other"
        };
        selectedMode = modes[pickModeCursor];
        logger.log(LOG_PREFIX_MODE, ("Selected: " + selectedMode).c_str());

        if (pickModeCursor == 0) {
          // PointNav: wait for READY then CMD
          pointNavState = PN_WAITING;
          initPointNav(false);
          currentState = MODE_POINTNAV;

        } else if (pickModeCursor == 1) {
          // PRESET: read trajectory.csv, wait for READY
          pointNavState = PN_WAITING;
          initPointNav(true);
          if (waypointCount == 0) {
            // trajectory.csv missing or empty
            raiseError(ERR_PN_NO_TRAJECTORY,
                       "PRESET: trajectory.csv not found or empty");
            lcd.clear(); lcd.print("No trajectory!");
            lcd.setCursor(0, 1); lcd.print("Add trajectory.csv");
            delay(2500);
            currentState = PICK_MODE_MENU;
          } else {
            currentState = MODE_POINTNAV;
          }

        } else if (pickModeCursor == 2) {
          // StationKeep: lock to (0,0,0), start immediately
          initStationKeep();
          currentState = MODE_STATIONKEEP;

        } else {
          // All other modes: apply motor preset, go to position screen.
          // Shift index by 3 to match motors.cpp applyMode() offsets:
          //   PICK index 3=Idle        → applyMode(1)
          //   PICK index 4=Full        → applyMode(2)  etc.
          applyMode(pickModeCursor - 2);
          currentState = MODE_ACTIVE;
        }
      }
      break;

    // ---- BLUETOOTH ----
    case BLUETOOTH_MENU:
      switch (btMenuCursor) {
        case 0: currentState = BLUETOOTH_VIEW; break;
        case 1: currentState = BLUETOOTH_MODE; break;
        case 2:
          if (btIsMaster) {
            btStartScan();
            currentState = BLUETOOTH_SCAN;
          } else {
            lcd.clear(); lcd.print("Master mode");
            lcd.setCursor(0, 1); lcd.print("required first");
            logger.log(LOG_PREFIX_BT, "Must be in master mode to scan.");
            delay(2000);
            currentState = BLUETOOTH_MENU;
          }
          break;
      }
      break;

    case BLUETOOTH_MODE:
      if (!btIsMaster) {
        lcd.clear(); lcd.print("Setting Master..");
        lcd.setCursor(0, 1); lcd.print("Resetting HM-10");
        btSetMaster();
        delay(1500);
      } else {
        lcd.clear(); lcd.print("Setting Slave...");
        lcd.setCursor(0, 1); lcd.print("Resetting HM-10");
        btSetSlave();
        delay(1500);
      }
      currentState = BLUETOOTH_MENU;
      break;

    case BLUETOOTH_SCAN:
      btScanning = false;
      currentState = BLUETOOTH_DEVICES;
      break;

    case BLUETOOTH_DEVICES:
      if (btDeviceCount > 0) {
        lcd.clear(); lcd.print("Connecting...");
        lcd.setCursor(0, 1);
        String shortName = btDevices[btDeviceCursor];
        if (shortName.length() > 16) shortName = shortName.substring(0, 16);
        lcd.print(shortName);
        btConnectToDevice(btDeviceCursor);
        delay(2000);
        currentState = BLUETOOTH_VIEW;
      }
      break;

    // ---- SETTINGS ----
    case SETTINGS_MENU:
      switch (settingsCursor) {
        case 0: tempThrottle  = defaultThrottle;  currentState = SETTINGS_ADJUST_THROTTLE;   break;
        case 1: tempMotorTest = motorTestDuration; currentState = SETTINGS_ADJUST_MOTOR_TEST; break;
        case 2: tempIMURate   = imuUpdateRate;     currentState = SETTINGS_ADJUST_IMU_RATE;   break;
        case 3:
          if (imuAvailable) {
            lcd.clear(); lcd.print("Calibrating IMU");
            lcd.setCursor(0, 1); lcd.print("Please wait...");
            CalibrateIMU();
            lcd.clear(); lcd.print("IMU Calibrated");
            lcd.setCursor(0, 1); lcd.print("Complete!");
            delay(2000);
          } else {
            lcd.clear(); lcd.print("IMU Not Found");
            lcd.setCursor(0, 1); lcd.print("Cannot Calibrate");
            logger.log(LOG_PREFIX_WARN, "Calibration requested but IMU not available.");
            delay(2000);
          }
          currentState = SETTINGS_MENU;
          break;
      }
      break;

    case SETTINGS_ADJUST_THROTTLE:
      defaultThrottle = tempThrottle;
      { char b[40]; snprintf(b, sizeof(b), "Default throttle: %.1f%%", defaultThrottle);
        logger.log(LOG_PREFIX_SETTINGS, b); }
      currentState = SETTINGS_MENU;
      break;

    case SETTINGS_ADJUST_MOTOR_TEST:
      motorTestDuration = tempMotorTest;
      { char b[40]; snprintf(b, sizeof(b), "Motor test duration: %ds", motorTestDuration);
        logger.log(LOG_PREFIX_SETTINGS, b); }
      currentState = SETTINGS_MENU;
      break;

    case SETTINGS_ADJUST_IMU_RATE:
      imuUpdateRate = tempIMURate;
      SENSOR_UPDATE_INTERVAL = imuUpdateRate;
      { char b[40]; snprintf(b, sizeof(b), "IMU update rate: %dms", imuUpdateRate);
        logger.log(LOG_PREFIX_SETTINGS, b); }
      currentState = SETTINGS_MENU;
      break;

    // ---- DIAGNOSTICS ----
    case DIAGNOSTICS_MENU:
      switch (diagnosticsCursor) {
        case 0: currentState = DIAGNOSTICS_IMU;      imuDataScreen = 0; break;
        case 1: currentState = DIAGNOSTICS_TEMP;     break;
        case 2: currentState = DIAGNOSTICS_BATTERY;  break;
        case 3: currentState = DIAGNOSTICS_MOTORS;   break;
        case 4: currentState = DIAGNOSTICS_POSITION; break;
        case 5: currentState = DIAGNOSTICS_COMMAND;  break;
      }
      break;

    case MODE_ACTIVE:
      // K1 clears the last error code
      if (lastError != ERR_NONE) {
        logger.log(LOG_PREFIX_SYSTEM, "Error cleared by user (K1).");
        lastError = ERR_NONE;
      }
      break;

    case MODE_POINTNAV:
      // K1 clears the last error code
      if (lastError != ERR_NONE) {
        logger.log(LOG_PREFIX_SYSTEM, "Error cleared by user (K1).");
        lastError = ERR_NONE;
      }
      break;

    case MODE_STATIONKEEP:
      // K1 clears the last error code
      if (lastError != ERR_NONE) {
        logger.log(LOG_PREFIX_SYSTEM, "Error cleared by user (K1).");
        lastError = ERR_NONE;
      }
      break;

    case ERROR_SCREEN:
      lastError = ERR_NONE;
      logger.log(LOG_PREFIX_SYSTEM, "Error cleared. Returning to main menu.");
      currentState = MAIN_MENU;
      break;

    case CONFIRM_RESET:
      lcd.clear(); lcd.print("Resetting...");
      stopPointNav();
      stopAllMotors();
      bluetoothConnected = false;
      telPos   = {0.0f, 0.0f, 0.0f};
      cmdPos   = {0.0f, 0.0f, 0.0f};
      localPos = {0.0f, 0.0f, 0.0f};
      lastError     = ERR_NONE;
      pointNavState = PN_WAITING;
      logger.log(LOG_PREFIX_SYSTEM, "System reset triggered.");
      delay(1000);
      currentState   = BOOT;
      bootStep       = 0;
      bootTimer      = millis();
      mainMenuCursor = 0;
      selectedMode   = "None";
      break;

    default: break;
  }
  needsRedraw = true;
}

// ====================================================
// UP (K2)
// ====================================================
void handleUp() {
  logger.log(LOG_PREFIX_INPUT, "K2 - Up");
  switch (currentState) {
    case MAIN_MENU:         mainMenuCursor--;    if (mainMenuCursor < 0)    mainMenuCursor = 4;    break;
    case PICK_MODE_MENU:    pickModeCursor--;    if (pickModeCursor < 0)    pickModeCursor = 8;    break;  // 9 modes now
    case BLUETOOTH_MENU:    btMenuCursor--;      if (btMenuCursor < 0)      btMenuCursor = 2;      break;
    case BLUETOOTH_DEVICES: btDeviceCursor--;    if (btDeviceCursor < 0)    btDeviceCursor = max(0, btDeviceCount - 1); break;
    case SETTINGS_MENU:     settingsCursor--;    if (settingsCursor < 0)    settingsCursor = 3;    break;
    case DIAGNOSTICS_MENU:  diagnosticsCursor--; if (diagnosticsCursor < 0) diagnosticsCursor = 5; break;
    case SETTINGS_ADJUST_THROTTLE:
      tempThrottle += 5.0f; if (tempThrottle > 100.0f) tempThrottle = 100.0f;
      { char b[32]; snprintf(b, sizeof(b), "Throttle preview: %.1f%%", tempThrottle);
        logger.log(LOG_PREFIX_SETTINGS, b); } break;
    case SETTINGS_ADJUST_MOTOR_TEST:
      tempMotorTest++; if (tempMotorTest > 10) tempMotorTest = 10;
      { char b[40]; snprintf(b, sizeof(b), "Motor test preview: %ds", tempMotorTest);
        logger.log(LOG_PREFIX_SETTINGS, b); } break;
    case SETTINGS_ADJUST_IMU_RATE:
      tempIMURate -= 50; if (tempIMURate < 50) tempIMURate = 50;
      { char b[40]; snprintf(b, sizeof(b), "IMU rate preview: %dms", tempIMURate);
        logger.log(LOG_PREFIX_SETTINGS, b); } break;
    case DIAGNOSTICS_IMU:
      imuDataScreen--; if (imuDataScreen < 0) imuDataScreen = NUM_IMU_SCREENS - 1;
      { char b[24]; snprintf(b, sizeof(b), "IMU screen: %d", imuDataScreen);
        logger.log(LOG_PREFIX_IMU, b); } break;
    default: break;
  }
  needsRedraw = true;
}

// ====================================================
// DOWN (K3)
// ====================================================
void handleDown() {
  logger.log(LOG_PREFIX_INPUT, "K3 - Down");
  switch (currentState) {
    case MAIN_MENU:         mainMenuCursor++;    if (mainMenuCursor > 4)               mainMenuCursor = 0;    break;
    case PICK_MODE_MENU:    pickModeCursor++;    if (pickModeCursor > 8)               pickModeCursor = 0;    break;  // 9 modes
    case BLUETOOTH_MENU:    btMenuCursor++;      if (btMenuCursor > 2)                btMenuCursor = 0;      break;
    case BLUETOOTH_DEVICES: btDeviceCursor++;    if (btDeviceCursor >= btDeviceCount)  btDeviceCursor = 0;   break;
    case SETTINGS_MENU:     settingsCursor++;    if (settingsCursor > 3)               settingsCursor = 0;    break;
    case DIAGNOSTICS_MENU:  diagnosticsCursor++; if (diagnosticsCursor > 5)            diagnosticsCursor = 0; break;
    case SETTINGS_ADJUST_THROTTLE:
      tempThrottle -= 5.0f; if (tempThrottle < 0.0f) tempThrottle = 0.0f;
      { char b[32]; snprintf(b, sizeof(b), "Throttle preview: %.1f%%", tempThrottle);
        logger.log(LOG_PREFIX_SETTINGS, b); } break;
    case SETTINGS_ADJUST_MOTOR_TEST:
      tempMotorTest--; if (tempMotorTest < 1) tempMotorTest = 1;
      { char b[40]; snprintf(b, sizeof(b), "Motor test preview: %ds", tempMotorTest);
        logger.log(LOG_PREFIX_SETTINGS, b); } break;
    case SETTINGS_ADJUST_IMU_RATE:
      tempIMURate += 50; if (tempIMURate > 500) tempIMURate = 500;
      { char b[40]; snprintf(b, sizeof(b), "IMU rate preview: %dms", tempIMURate);
        logger.log(LOG_PREFIX_SETTINGS, b); } break;
    case DIAGNOSTICS_IMU:
      imuDataScreen++; if (imuDataScreen >= NUM_IMU_SCREENS) imuDataScreen = 0;
      { char b[24]; snprintf(b, sizeof(b), "IMU screen: %d", imuDataScreen);
        logger.log(LOG_PREFIX_IMU, b); } break;
    default: break;
  }
  needsRedraw = true;
}

// ====================================================
// BACK (K4)
// ====================================================
void handleBack() {
  logger.log(LOG_PREFIX_INPUT, "K4 - Back");
  switch (currentState) {
    case MAIN_MENU: break;
    case PICK_MODE_MENU:
    case BLUETOOTH_MENU:
    case SETTINGS_MENU:
    case DIAGNOSTICS_MENU:
    case CONFIRM_RESET:
      currentState = MAIN_MENU; break;
    case MODE_ACTIVE:
      // Leaving an active motor mode — stop all motors safely
      stopAllMotors();
      logger.log(LOG_PREFIX_MODE, "Mode exited by user (K4). Motors stopped.");
      currentState = MAIN_MENU; break;
    case MODE_POINTNAV:
    case ERROR_SCREEN:
      // Leaving an active mission — stop motors safely
      if (currentState == MODE_POINTNAV) {
        stopPointNav();
        logger.log(LOG_PREFIX_MODE, "PointNav aborted by user (K4).");
      }
      currentState = MAIN_MENU; break;
    case MODE_STATIONKEEP:
      stopPointNav();
      logger.log(LOG_PREFIX_MODE, "StationKeep aborted by user (K4). Motors stopped.");
      currentState = MAIN_MENU; break;
    case BLUETOOTH_VIEW:
    case BLUETOOTH_MODE:
    case BLUETOOTH_SCAN:
    case BLUETOOTH_DEVICES:
      btScanning = false;
      currentState = BLUETOOTH_MENU; break;
    case SETTINGS_ADJUST_THROTTLE:
    case SETTINGS_ADJUST_MOTOR_TEST:
    case SETTINGS_ADJUST_IMU_RATE:
      logger.log(LOG_PREFIX_SETTINGS, "Settings change cancelled.");
      currentState = SETTINGS_MENU; break;
    case DIAGNOSTICS_IMU:
    case DIAGNOSTICS_TEMP:
    case DIAGNOSTICS_BATTERY:
    case DIAGNOSTICS_MOTORS:
    case DIAGNOSTICS_POSITION:
    case DIAGNOSTICS_COMMAND:
      currentState = DIAGNOSTICS_MENU; break;
    default: break;
  }
  needsRedraw = true;
}