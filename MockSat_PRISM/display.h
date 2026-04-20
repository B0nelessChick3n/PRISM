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
// display.h — LCD1602 I2C display management for PRISM MockSat
// ============================================================

#include <Arduino.h>
#include <LiquidCrystal_I2C.h>
#include "config.h"
#include "imu.h"
#include "bluetooth.h"
#include "motors.h"
#include "pointnav.h"

extern LiquidCrystal_I2C lcd;
extern MenuState     currentState;
extern PointNavState pointNavState;
extern ErrorCode     lastError;

extern int mainMenuCursor;
extern int pickModeCursor;
extern int btMenuCursor;
extern int settingsCursor;
extern int diagnosticsCursor;
extern int imuDataScreen;

extern float defaultThrottle;
extern int   motorTestDuration;
extern int   imuUpdateRate;
extern float tempThrottle;
extern int   tempMotorTest;
extern int   tempIMURate;

extern String selectedMode;
extern bool   needsRedraw;

void updateDisplay();
