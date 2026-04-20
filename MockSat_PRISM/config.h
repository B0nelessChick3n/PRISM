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
// config.h — Pin definitions, constants, shared structs/enums
// MockSat v3.1 | PRISM Capstone | Teensy 4.1
// ============================================================

#include <Arduino.h>

// ====== HARDWARE PINS — BUTTONS ======
#define PIN_K1  14   // Select
#define PIN_K2  15   // Up
#define PIN_K3  16   // Down
#define PIN_K4  17   // Back/Cancel

// ====== MOTOR PWM PINS ======
// Board 1: Motors 1-4 → Teensy pins 2-5
// Board 2: Motors 5-8 → Teensy pins 6-9
// All Teensy 4.1 PWM-capable, no timer conflicts
static const uint8_t MOTOR_PINS[8] = {1, 2, 3, 4, 5, 6, 7, 8}; 

// ====== MOTOR KV ======
// Reference KV — all motors are normalised to this value.
// Set individual motors in motors.cpp: motorKV[] array.
// A 2300 KV motor will receive ~4.3 % more µs to match 2400 KV output.
#define KV_REFERENCE  2400

// ====== BLE (HM-10) ======
//   HM-10 TXD -> Teensy Pin 0 (RX1)
//   HM-10 RXD -> Teensy Pin 1 (TX1)
#define BLE_BAUD 9600

// ====== IMU ======
#define BNO055_SAMPLERATE_DELAY_MS 100

// ====== MOTORS ======
#define NUM_MOTORS 8

// Maximum throttle command allowed for any motor, expressed as a percentage
// of the KV_REFERENCE (2400 KV) range.  The cap is applied BEFORE KV
// compensation so a lower-KV motor still cannot exceed the equivalent RPM of
// a KV_REFERENCE motor running at MOTOR_THROTTLE_CAP %.
// Range: 0–100.  Default: 50 (50 % of full throttle on a 2400 KV motor).
#define MOTOR_THROTTLE_CAP  50.0f

// ====== MOTOR SPIN DIRECTION ======
// Bit N (0-indexed) = 1 → motor N+1 is reversed (ESC PWM range flipped).
// Inversion mirrors the 1000–2000 µs range so the ESC spins opposite.
// Example: motors 1,3,5,7 reversed → bits 0,2,4,6 set:
//   0b01010101 = 0x55
// Example: motors 2,4,6,8 reversed → bits 1,3,5,7 set:
//   0b10101010 = 0xAA
// Example: no motors reversed:
//   0b00000000 = 0x00
//
//  Bit:  7    6    5    4    3    2    1    0
//  Motor: M8   M7   M6   M5   M4   M3   M2   M1
//                                              ↑ LSB = Motor 1
#define MOTOR_REVERSED_MASK  0x00   // ← EDIT THIS LINE

// ====== BT SCAN ======
#define MAX_BT_DEVICES      8
#define BT_SCAN_TIMEOUT_MS  6000

// ====== IMU ======
#define NUM_IMU_SCREENS 5

// ====== MESSAGE BUFFERS ======
#define MSG_BUFFER_SIZE  512
#define BLE_RESP_SIZE    256

// ====== POSITION ======
struct Position {
  float x;
  float y;
  float theta;
};

// ====== ERROR CODES ======
// E000 — No error
// E1xx — Bluetooth / Comms
// E2xx — IMU
// E3xx — Motor / ESC
// E4xx — PointNav / Mission
// E5xx — System
enum ErrorCode {
  ERR_NONE             = 0,

  // Bluetooth / Comms
  ERR_BT_BUF_OVERFLOW  = 100,
  ERR_BT_MSG_MALFORMED = 101,
  ERR_BT_MSG_UNKNOWN   = 102,
  ERR_BT_NOT_MASTER    = 103,

  // IMU
  ERR_IMU_NOT_FOUND    = 200,
  ERR_IMU_CAL_TIMEOUT  = 201,

  // Motor / ESC
  ERR_MOTOR_NOT_ARMED  = 300,
  ERR_MOTOR_BAD_INDEX  = 301,

  // PointNav / Mission
  ERR_PN_NO_READY      = 400,
  ERR_PN_BAD_CMD       = 401,
  ERR_PN_BAD_DISP      = 402,
  ERR_PN_STOP_EARLY    = 403,
  ERR_PN_NO_TRAJECTORY = 404,  // PRESET: trajectory.csv missing or empty

  // System
  ERR_SD_INIT_FAIL     = 500,
  ERR_SD_FILE_OPEN     = 501,
};

// ====== POINTNAV STATES ======
enum PointNavState {
  PN_WAITING,        // Showing "Waiting for ground station..."
  PN_READY,          // READY received, awaiting CMD
  PN_RUNNING,        // Moving toward commanded position
  PN_STOPPED,        // STOP received, test complete
  PN_STATIONKEEPING  // StationKeep mode: holding 0,0,0 indefinitely
};

// ====== MENU STATES ======
enum MenuState {
  BOOT,
  MAIN_MENU,
  PICK_MODE_MENU,
  // Bluetooth
  BLUETOOTH_MENU,
  BLUETOOTH_VIEW,
  BLUETOOTH_MODE,
  BLUETOOTH_SCAN,
  BLUETOOTH_DEVICES,
  // Settings
  SETTINGS_MENU,
  SETTINGS_ADJUST_THROTTLE,
  SETTINGS_ADJUST_MOTOR_TEST,
  SETTINGS_ADJUST_IMU_RATE,
  // Diagnostics
  DIAGNOSTICS_MENU,
  DIAGNOSTICS_IMU,
  DIAGNOSTICS_TEMP,
  DIAGNOSTICS_BATTERY,
  DIAGNOSTICS_MOTORS,
  DIAGNOSTICS_POSITION,
  DIAGNOSTICS_COMMAND,
  // Active mode screens
  MODE_ACTIVE,         // Default post-mode screen: EST + TEL positions
  MODE_POINTNAV,       // PointNav / PRESET mission screen
  MODE_STATIONKEEP,    // StationKeep: hold 0,0,0, no GS required
  // Error
  ERROR_SCREEN,
  // System
  CONFIRM_RESET
};
