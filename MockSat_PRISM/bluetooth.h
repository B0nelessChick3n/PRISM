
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
// bluetooth.h — HM-10 BLE management for PRISM MockSat
// ============================================================

#include <Arduino.h>
#include "config.h"
#include "logger.h"

// ====== BLE INTERFACE ======
extern HardwareSerial& BLE;

// ====== STATE ======
extern bool   bluetoothConnected;
extern bool   btIsMaster;
extern String btMode;

extern String btDevices[MAX_BT_DEVICES];
extern int    btDeviceCount;
extern int    btDeviceCursor;
extern bool   btScanning;
extern unsigned long btScanTimer;

extern Position telPos;
extern Position cmdPos;
extern Position localPos;

extern bool newTelemetry;
extern bool newCommand;
extern bool newReady;           // Ground station sent READY
extern bool newStop;            // Ground station sent STOP
extern int  newDispScreen;      // -1 = none, 0-4 = DISP screen index

// ====== SHARED STATE (for auto-redraw and error handling) ======
extern MenuState     currentState;
extern bool          needsRedraw;
extern ErrorCode     lastError;
extern PointNavState pointNavState;

// ====== FUNCTIONS ======
void initBluetooth();
void handleBluetooth();
void handleATResponse(String line);
void sendATCommand(String cmd);
void btSetSlave();
void btSetMaster();
void btStartScan();
void btConnectToDevice(int index);
void parseMessage(const char* msg);
void onTelemetryReceived();
void onCommandReceived();
void raiseError(ErrorCode code, const char* context);
