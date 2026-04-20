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
# PRISM MockSat — Error Code Reference
**Platform:** Teensy 4.1 | **Version:** v3.1

Error codes are displayed on the LCD as `ERR Exxx` on line 2 of any active/diagnostic screen. They are also written to the serial log and SD card as `[ERROR   ] ERROR Exxx — <context>`. Press **K1** on any active mode screen to acknowledge and clear the current error. The Error Screen (`Diagnostics → …`) shows the last error code at any time.

---

## E0xx — No Error

| Code | Enum | Meaning |
|------|------|---------|
| E000 | `ERR_NONE` | No error. System operating normally. |

---

## E1xx — Bluetooth / Comms

| Code | Enum | Trigger | Likely Cause | Action |
|------|------|---------|--------------|--------|
| E100 | `ERR_BT_BUF_OVERFLOW` | Incoming BLE byte arrives when the 128-byte receive buffer is already full. | Ground station sending messages too fast, or a very long malformed packet with no newline terminator. | Check ground station baud rate (must be 9600). Ensure all messages end with `\n`. |
| E101 | `ERR_BT_MSG_MALFORMED` | `TEL:` or `CMD:` prefix found but `sscanf` could not parse three floats. | Missing comma separators, non-numeric characters, truncated packet. | Expected format: `TEL:x,y,theta\n` e.g. `TEL:1.50,2.00,90.0\n` |
| E102 | `ERR_BT_MSG_UNKNOWN` | A complete message was received that does not match `TEL:`, `CMD:`, `READY`, `STOP`, or `DISP:`. | Typo in ground station protocol, stray debug output sent over BLE, or firmware mismatch. | Check ground station message format exactly. All messages must end with `\n`. |
| E103 | `ERR_BT_NOT_MASTER` | `btStartScan()` was called while the HM-10 is in Slave mode. | User pressed Scan in the Bluetooth menu before switching to Master mode. | Go to **Bluetooth → Switch Mode → K1** to set Master, then scan. |

---

## E2xx — IMU

| Code | Enum | Trigger | Likely Cause | Action |
|------|------|---------|--------------|--------|
| E200 | `ERR_IMU_NOT_FOUND` | `bno.begin()` returns false during boot. | BNO055 not connected, wrong I2C address, or I2C bus fault. | Check wiring to pins 18 (SDA) / 19 (SCL). Confirm I2C address is `0x28`. Check pull-up resistors. |
| E201 | `ERR_IMU_CAL_TIMEOUT` | Reserved for future use — calibration watchdog. | Calibration loop did not complete within a time limit. | Move sensor through all axes. Check for magnetic interference near the BNO055. |

---

## E3xx — Motor / ESC

| Code | Enum | Trigger | Likely Cause | Action |
|------|------|---------|--------------|--------|
| E300 | `ERR_MOTOR_NOT_ARMED` | `setMotorThrottle()` called while `motorsArmed == false`. | A mode was applied or a motion command was issued before the ESC arming sequence completed at boot. | Allow boot sequence to complete fully. If reset mid-run, re-select the mode to re-arm via `armMotors()`. |
| E301 | `ERR_MOTOR_BAD_INDEX` | `setMotorThrottle()` called with a motor number outside the range 1–8. | Bug in motor control logic passing an out-of-bounds index. | Inspect any direct `setMotorThrottle()` calls. Valid range is 1–8. |

---

## E4xx — PointNav / Mission

| Code | Enum | Trigger | Likely Cause | Action |
|------|------|---------|--------------|--------|
| E400 | `ERR_PN_NO_READY` | A `CMD:` message is received but `pointNavState` is not `PN_READY` or `PN_RUNNING`. | Ground station sent a position command before sending `READY`, or the MockSat was not in PointNav mode. | Ground station must send `READY\n` first and wait for the MockSat to transition before sending `CMD:`. |
| E401 | `ERR_PN_BAD_CMD` | `CMD:` prefix found but floats could not be parsed. | Malformed position command from ground station. | Expected format: `CMD:x,y,theta\n` e.g. `CMD:3.00,1.50,45.0\n` |
| E402 | `ERR_PN_BAD_DISP` | `DISP:n` received where `n` is outside the range 0–4. | Ground station sent an invalid screen index. | Valid DISP values: `0`=Euler, `1`=Gyro, `2`=Accel, `3`=Mag, `4`=Linear Accel. |
| E403 | `ERR_PN_STOP_EARLY` | `STOP` received while `pointNavState` is not `PN_RUNNING`. | Ground station sent STOP before a test was active, or sent it twice. | Ensure `READY\n` → `CMD:…\n` → `STOP\n` sequence is followed. STOP is only valid during an active run. |

---

## E5xx — System

| Code | Enum | Trigger | Likely Cause | Action |
|------|------|---------|--------------|--------|
| E500 | `ERR_SD_INIT_FAIL` | `SD.begin(BUILTIN_SDCARD)` returns false at boot. | No SD card inserted, card not formatted (must be FAT32), or hardware fault on the Teensy 4.1 SD slot. | Insert a FAT32-formatted microSD card. System continues logging to Serial only. |
| E501 | `ERR_SD_FILE_OPEN` | `SD.open(filename, FILE_WRITE)` returns a null File handle. | SD initialised but the filesystem is full, corrupted, or the file count limit is reached. | Delete old `LOGn.txt` files from the card, or reformat. |

---

## Ground Station Protocol Summary

All messages must be terminated with `\n` (newline). Carriage returns (`\r`) are silently ignored.

| Message | Direction | When to Send |
|---------|-----------|--------------|
| `READY\n` | GS → MockSat | Once per test, before sending any CMD |
| `CMD:x,y,theta\n` | GS → MockSat | After READY, to command a target position |
| `STOP\n` | GS → MockSat | To end the active test run |
| `DISP:n\n` | GS → MockSat | During a run, to switch the MockSat display (0–4) |
| `TEL:x,y,theta\n` | GS → MockSat | Any time, to update the ground station's position estimate |

## Error Acknowledgement

- **On active mode screen (MODE_ACTIVE / MODE_POINTNAV):** Error code appears on LCD line 2. Press **K1** to clear.
- **From any menu:** Navigate to **Diagnostics → Error Screen** to view the last error. Press **K1** to clear and return to menu.
- **On reset:** All errors are cleared automatically.
- Errors are always written to Serial and the SD log regardless of display state.
