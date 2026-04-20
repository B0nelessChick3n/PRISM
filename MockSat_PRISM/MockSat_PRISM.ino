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
// MockSat_PRISM.ino — Main sketch
// MockSat v3.1 | PRISM Capstone | Teensy 4.1
//
// Hardware:
//   LCD1602 I2C @ 0x27
//   BNO055 IMU  @ 0x28
//   HM-10 BLE   -> Serial1 (RX=0, TX=1)
//   SD Card     -> Teensy 4.1 BUILTIN_SDCARD
//   K1=14 K2=15 K3=16 K4=17
//   Motors 1-4  -> ESC Board 1 (pins 2-5)
//   Motors 5-8  -> ESC Board 2 (pins 6-9)
//
// File layout:
//   config.h        — pins, constants, structs, enums, motor pins, KV ref
//   logger.h        — SD + Serial unified logger
//   imu.h/.cpp      — BNO055 init, calibration, sensor update
//   bluetooth.h/.cpp— HM-10 receive, AT commands, message parse
//   motors.h/.cpp   — Servo/PWM ESC arm, KV compensation, throttle API
//   display.h/.cpp  — LCD menu rendering
//   input.h/.cpp    — K1–K4 button event handlers
//   pointnav.h/.cpp — PointNav + PRESET PID mission controller
// ============================================================

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <Servo.h>
#include <SD.h>

#include "config.h"
#include "logger.h"
#include "imu.h"
#include "bluetooth.h"
#include "motors.h"
#include "display.h"
#include "input.h"
#include "pointnav.h"

// ====== HARDWARE OBJECTS ======
LiquidCrystal_I2C lcd(0x27, 16, 2);
Adafruit_BNO055   bno = Adafruit_BNO055(55, 0x28, &Wire);
// Pins 0,1:Serial1 | Pins TX24,RX25:Serial6
HardwareSerial&   BLE = Serial6;
Logger            logger;

// ====== GLOBAL STATE ======
MenuState     currentState   = BOOT;
PointNavState pointNavState  = PN_WAITING;
ErrorCode     lastError      = ERR_NONE;

int mainMenuCursor    = 0;
int pickModeCursor    = 0;
int btMenuCursor      = 0;
int settingsCursor    = 0;
int diagnosticsCursor = 0;
int imuDataScreen     = 0;

float defaultThrottle   = 20.0f;
int   motorTestDuration = 3;
int   imuUpdateRate     = 100;

float tempThrottle  = 20.0f;
int   tempMotorTest = 3;
int   tempIMURate   = 100;

String selectedMode = "None";
bool   needsRedraw  = true;

int           bootStep  = 0;
unsigned long bootTimer = 0;

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  Wire.begin();

  lcd.init();
  lcd.backlight();

  // Logger first — writes PRISM banner to Serial + SD
  logger.begin();
  if (!logger.sdReady()) {
    raiseError(ERR_SD_INIT_FAIL, "SD card failed to initialize");
  }

  logger.log(LOG_PREFIX_INFO, "=================================");
  logger.log(LOG_PREFIX_INFO, "Hardware Button Controls:");
  logger.log(LOG_PREFIX_INFO, "  K1 (Pin 14) = Select");
  logger.log(LOG_PREFIX_INFO, "  K2 (Pin 15) = Up");
  logger.log(LOG_PREFIX_INFO, "  K3 (Pin 16) = Down");
  logger.log(LOG_PREFIX_INFO, "  K4 (Pin 17) = Back/Cancel");
  logger.log(LOG_PREFIX_INFO, "Motor PWM: M1-4 pins 2-5, M5-8 pins 6-9");
  logger.log(LOG_PREFIX_INFO, "KV Reference: 2400 (configure in motors.cpp motorKV[])");
  logger.log(LOG_PREFIX_INFO, "PID gains:    see pointnav.h tuning block");
  logger.log(LOG_PREFIX_INFO, "=================================");

  initButtons();
  initBluetooth();

  currentState = BOOT;
  bootTimer    = millis();
  randomSeed(analogRead(A0));
}

// ============================================================
//  MAIN LOOP
// ============================================================
void loop() {
  handleButtons();
  handleBluetooth();

  if (currentState == BOOT) {
    handleBootSequence();
    return;
  }

  // ---- BLE scan timeout ----
  if (btScanning && millis() - btScanTimer > BT_SCAN_TIMEOUT_MS) {
    btScanning = false;
    char buf[48];
    snprintf(buf, sizeof(buf), "Scan complete. Found %d device(s).", btDeviceCount);
    logger.log(LOG_PREFIX_BT, buf);
    currentState = BLUETOOTH_DEVICES;
    needsRedraw  = true;
  }

  // ---- Telemetry callback ----
  if (newTelemetry) {
    onTelemetryReceived();
    // Telemetry consumed inside updatePointNav() — don't clear here
    // so pointnav.cpp can also act on it.
  }
  if (newCommand) {
    onCommandReceived();
    // newCommand consumed inside updatePointNav() for PN_READY→PN_RUNNING
  }

  // ---- PointNav / PRESET state machine ----
  if (currentState == MODE_POINTNAV) {

    // READY signal is now handled immediately inside parseMessage()
    // (pointNavState → PN_READY and readyTimeMs are set there so that
    // a CMD arriving in the same serial flush sees the correct state).
    // Consume the flag here in case anything else checks it.
    if (newReady) { newReady = false; }

    // Run the active mission controller
    updatePointNav();

    // DISP screen switching (remote diagnostic)
    if (newDispScreen >= 0) {
      imuDataScreen = newDispScreen;
      logger.logfmt(LOG_PREFIX_MODE, "PointNav DISP screen set to %d",
                    (float)newDispScreen, 0);
      newDispScreen = -1;
      needsRedraw = true;
    }

  // ---- StationKeep state machine ----
  } else if (currentState == MODE_STATIONKEEP) {

    // StationKeep does not use READY or CMD — discard them silently.
    if (newReady)   { newReady   = false; }
    if (newCommand) { newCommand = false; }
    // STOP and TEL are consumed inside updateStationKeep().

    updateStationKeep();

    // Surface completion on display if GS STOP was received.
    if (pointNavState == PN_STOPPED) {
      needsRedraw = true;
    }

    // DISP screen switching still works for remote diagnostics.
    if (newDispScreen >= 0) {
      imuDataScreen = newDispScreen;
      newDispScreen = -1;
      needsRedraw = true;
    }

  } else {
    // Not in any nav mode — consume all pending BT nav flags.
    if (newReady)              { newReady      = false; }
    if (newStop)               { newStop       = false; }
    if (newCommand)            { newCommand    = false; }
    if (newTelemetry)          { newTelemetry  = false; }
    if (newDispScreen >= 0)    { newDispScreen = -1;    }
  }

  // ---- IMU sensor update ----
  updateSensorData();

  // ---- Display refresh ----
  if (needsRedraw) {
    updateDisplay();
    needsRedraw = false;
  }

  delay(5);  // 200 Hz max loop rate — IMU and PID run on their own dt timers
}

// ============================================================
//  BOOT SEQUENCE
// ============================================================
void handleBootSequence() {
  unsigned long elapsed = millis() - bootTimer;

  if (bootStep == 0 && elapsed > 0) {
    lcd.clear(); lcd.print("MockSat v3.1");
    lcd.setCursor(0, 1); lcd.print("Initializing...");
    logger.log(LOG_PREFIX_BOOT, "MockSat v3.1 Initializing...");
    bootStep++; bootTimer = millis();

  } else if (bootStep == 1 && elapsed > 1500) {
    lcd.clear(); lcd.print("Init Bluetooth");
    lcd.setCursor(0, 1); lcd.print("HM-10 Serial1");
    logger.log(LOG_PREFIX_BOOT, "Bluetooth HM-10: Serial1 @ 9600 baud");
    bootStep++; bootTimer = millis();

  } else if (bootStep == 2 && elapsed > 1000) {
    lcd.clear(); lcd.print("Init I2C Wire");
    lcd.setCursor(0, 1); lcd.print("Status: OK");
    logger.log(LOG_PREFIX_BOOT, "I2C Wire: OK");
    bootStep++; bootTimer = millis();

  } else if (bootStep == 3 && elapsed > 1000) {
    lcd.clear(); lcd.print("Init IMU");
    lcd.setCursor(0, 1);
    initIMU();
    if (imuAvailable) {
      lcd.print("Status: OK");
      delay(500);
      lcd.clear(); lcd.print("Calibrating IMU");
      lcd.setCursor(0, 1); lcd.print("Please wait...");
      CalibrateIMU();
      lcd.clear(); lcd.print("IMU Calibrated");
      lcd.setCursor(0, 1); lcd.print("Ready!");
      logger.log(LOG_PREFIX_BOOT, "IMU calibration complete.");
    } else {
      lcd.print("Status: N/A");
    }
    bootStep++; bootTimer = millis();

  } else if (bootStep == 4 && elapsed > 1500) {
    // ---- ARM MOTORS (real PWM, dual-board sequence) ----
    lcd.clear(); lcd.print("Init Motors");
    lcd.setCursor(0, 1); lcd.print("Plug in LiPo...");
    logger.log(LOG_PREFIX_BOOT, "Beginning ESC arm sequence...");
    armMotors();  // blocks ~10 s total (arm + beep sequence x2 boards)
    lcd.clear(); lcd.print("Init Motors");
    lcd.setCursor(0, 1); lcd.print("ESCs Armed: OK");
    logger.log(LOG_PREFIX_BOOT, "All ESCs armed.");
    bootStep++; bootTimer = millis();

  } else if (bootStep == 5 && elapsed > 1000) {
    lcd.clear(); lcd.print("System Ready!");
    lcd.setCursor(0, 1); lcd.print("Loading menu...");
    logger.log(LOG_PREFIX_BOOT, "System Ready!");
    bootStep++; bootTimer = millis();

  } else if (bootStep == 6 && elapsed > 1000) {
    currentState = MAIN_MENU;
    needsRedraw  = true;
    logger.log(LOG_PREFIX_BOOT, "Boot complete. Entering main menu.");
  }
}
