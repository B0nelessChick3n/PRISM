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
// input.h — Hardware button handling for PRISM MockSat
// K1=Select  K2=Up  K3=Down  K4=Back/Cancel
// ============================================================

#include <Arduino.h>
#include <LiquidCrystal_I2C.h>
#include "config.h"
#include "logger.h"
#include "imu.h"
#include "bluetooth.h"
#include "motors.h"
#include "pointnav.h"

extern MenuState     currentState;
extern PointNavState pointNavState;
extern ErrorCode     lastError;
extern bool   needsRedraw;
extern int    mainMenuCursor, pickModeCursor, btMenuCursor;
extern int    settingsCursor, diagnosticsCursor, imuDataScreen;
extern float  defaultThrottle, tempThrottle;
extern int    motorTestDuration, tempMotorTest;
extern int    imuUpdateRate, tempIMURate;
extern unsigned long SENSOR_UPDATE_INTERVAL;
extern String selectedMode;
extern LiquidCrystal_I2C lcd;
extern int           bootStep;
extern unsigned long bootTimer;

void initButtons();
void handleButtons();
void handleSelect();
void handleUp();
void handleDown();
void handleBack();
