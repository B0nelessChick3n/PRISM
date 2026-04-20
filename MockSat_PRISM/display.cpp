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
// display.cpp — LCD1602 I2C display management for PRISM MockSat
// ============================================================

#include "display.h"
#include "pointnav.h"

void updateDisplay() {
  lcd.clear();

  bool showErrorBar = (lastError != ERR_NONE) &&
                      (currentState == MODE_ACTIVE      ||
                       currentState == MODE_POINTNAV    ||
                       currentState == MODE_STATIONKEEP ||
                       currentState == DIAGNOSTICS_POSITION ||
                       currentState == DIAGNOSTICS_COMMAND);

  switch (currentState) {

    // ---- MAIN MENU ----
    case MAIN_MENU:
      {
        String items[] = { "Pick Mode", "Bluetooth", "Settings", "Diagnostics", "Reset" };
        lcd.print("MockSat v3.1");
        lcd.setCursor(0, 1); lcd.print(">"); lcd.print(items[mainMenuCursor]);
      }
      break;

    case PICK_MODE_MENU:
      {
        // 0=PointNav 1=PRESET 2=StationKeep 3=Idle 4=Full Throttle
        // 5=Half Throttle 6=Spin +Z 7=Spin -Z 8=Other
        String modes[] = { "PointNav", "PRESET", "StationKeep", "Idle",
                           "Full Throttle", "20% Throttle", "Spin +Z", "Spin -Z", "Other" };
        lcd.print("Select Mode:");
        lcd.setCursor(0, 1); lcd.print(">"); lcd.print(modes[pickModeCursor]);
      }
      break;

    // ---- BLUETOOTH ----
    case BLUETOOTH_MENU:
      {
        String opts[] = { "View Status", "Switch Mode", "Scan Devices" };
        lcd.print("Bluetooth:");
        lcd.setCursor(0, 1); lcd.print(">"); lcd.print(opts[btMenuCursor]);
      }
      break;

    case BLUETOOTH_VIEW:
      lcd.print(bluetoothConnected ? "BT: Connected" : "BT: No Signal");
      lcd.setCursor(0, 1);
      lcd.print("Mode: "); lcd.print(btMode);
      break;

    case BLUETOOTH_MODE:
      lcd.print("Current:");
      lcd.setCursor(0, 1);
      if (!btIsMaster) lcd.print("Slave  K1=Master");
      else             lcd.print("Master K1=Slave ");
      break;

    case BLUETOOTH_SCAN:
      lcd.print("Scanning BLE...");
      lcd.setCursor(0, 1);
      lcd.print("Found: "); lcd.print(btDeviceCount);
      lcd.print("  K1=Stop");
      break;

    case BLUETOOTH_DEVICES:
      if (btDeviceCount == 0) {
        lcd.print("No devices found");
        lcd.setCursor(0, 1); lcd.print("K4=Back");
      } else {
        lcd.print("Dev "); lcd.print(btDeviceCursor + 1);
        lcd.print("/"); lcd.print(btDeviceCount);
        lcd.print(" K1=Conn");
        lcd.setCursor(0, 1);
        String d = btDevices[btDeviceCursor];
        if (d.length() > 16) d = d.substring(0, 16);
        lcd.print(d);
      }
      break;

    // ---- SETTINGS ----
    case SETTINGS_MENU:
      {
        String s[] = { "Def Throttle", "Motor Test", "IMU Rate", "Calibrate IMU" };
        lcd.print("Settings:");
        lcd.setCursor(0, 1); lcd.print(">"); lcd.print(s[settingsCursor]);
      }
      break;

    case SETTINGS_ADJUST_THROTTLE:
      lcd.print("Def Throttle:");
      lcd.setCursor(0, 1); lcd.print(tempThrottle, 0); lcd.print("% K1=OK K4=X");
      break;

    case SETTINGS_ADJUST_MOTOR_TEST:
      lcd.print("Motor Test:");
      lcd.setCursor(0, 1); lcd.print(tempMotorTest); lcd.print("s K1=OK K4=X");
      break;

    case SETTINGS_ADJUST_IMU_RATE:
      lcd.print("IMU Rate:");
      lcd.setCursor(0, 1); lcd.print(tempIMURate); lcd.print("ms K1=OK K4=X");
      break;

    // ---- DIAGNOSTICS ----
    case DIAGNOSTICS_MENU:
      {
        String d[] = { "IMU Data", "Temp & Mag", "Battery", "Motors", "Position", "Command" };
        lcd.print("Diagnostics:");
        lcd.setCursor(0, 1); lcd.print(">"); lcd.print(d[diagnosticsCursor]);
      }
      break;

    case DIAGNOSTICS_IMU:
      if (imuAvailable) {
        switch (imuDataScreen) {
          case 0:
            lcd.print("Euler X:"); lcd.print(imu_x, 2);
            lcd.setCursor(0, 1); lcd.print("Y:"); lcd.print(imu_y, 2);
            lcd.print(" Z:"); lcd.print(imu_z, 2); break;
          case 1:
            lcd.print("Gyro X:"); lcd.print(gyro_x, 2);
            lcd.setCursor(0, 1); lcd.print("Y:"); lcd.print(gyro_y, 2);
            lcd.print(" Z:"); lcd.print(gyro_z, 2); break;
          case 2:
            lcd.print("Accel X:"); lcd.print(accel_x, 2);
            lcd.setCursor(0, 1); lcd.print("Y:"); lcd.print(accel_y, 2);
            lcd.print(" Z:"); lcd.print(accel_z, 2); break;
          case 3:
            lcd.print("Mag X:"); lcd.print(mag_x, 2);
            lcd.setCursor(0, 1); lcd.print("Y:"); lcd.print(mag_y, 2);
            lcd.print(" Z:"); lcd.print(mag_z, 2); break;
          case 4:
            lcd.print("Lin X:"); lcd.print(linear_x, 2);
            lcd.setCursor(0, 1); lcd.print("Y:"); lcd.print(linear_y, 2);
            lcd.print(" Z:"); lcd.print(linear_z, 2); break;
        }
      } else {
        lcd.print("IMU Data");
        lcd.setCursor(0, 1); lcd.print("Not Available");
      }
      break;

    case DIAGNOSTICS_TEMP:
      if (imuAvailable) {
        lcd.print("IMU Temp:");
        lcd.setCursor(0, 1); lcd.print(imu_temp, 1); lcd.print(" C");
      } else {
        lcd.print("Temp & Mag");
        lcd.setCursor(0, 1); lcd.print("Not Available");
      }
      break;

    case DIAGNOSTICS_BATTERY:
      lcd.print("Battery Data");
      lcd.setCursor(0, 1); lcd.print("Not Available");
      break;

    case DIAGNOSTICS_MOTORS:
      lcd.print("M1-4:");
      lcd.print(motorThrottle[0], 0); lcd.print(" ");
      lcd.print(motorThrottle[1], 0); lcd.print(" ");
      lcd.print(motorThrottle[2], 0); lcd.print(" ");
      lcd.print(motorThrottle[3], 0);
      lcd.setCursor(0, 1);
      lcd.print("M5-8:");
      lcd.print(motorThrottle[4], 0); lcd.print(" ");
      lcd.print(motorThrottle[5], 0); lcd.print(" ");
      lcd.print(motorThrottle[6], 0); lcd.print(" ");
      lcd.print(motorThrottle[7], 0);
      break;

    case DIAGNOSTICS_POSITION:
      {
        char line1[17], line2[17];
        // Show fused estimate (EST) and TEL
        snprintf(line1, sizeof(line1), "EST:%.1f,%.1f,%.0f", estX, estY, estTheta);
        snprintf(line2, sizeof(line2), "TEL:%.1f,%.1f,%.0f", telPos.x, telPos.y, telPos.theta);
        lcd.print(line1);
        lcd.setCursor(0, 1);
        if (showErrorBar) {
          char ebuf[17];
          snprintf(ebuf, sizeof(ebuf), "ERR E%03d       ", (int)lastError);
          lcd.print(ebuf);
        } else {
          lcd.print(line2);
        }
      }
      break;

    case DIAGNOSTICS_COMMAND:
      {
        char line1[17], line2[17];
        snprintf(line1, sizeof(line1), "CMD:%.1f,%.1f,%.0f", cmdPos.x, cmdPos.y, cmdPos.theta);
        snprintf(line2, sizeof(line2), "TEL:%.1f,%.1f,%.0f", telPos.x, telPos.y, telPos.theta);
        lcd.print(line1);
        lcd.setCursor(0, 1);
        if (showErrorBar) {
          char ebuf[17];
          snprintf(ebuf, sizeof(ebuf), "ERR E%03d       ", (int)lastError);
          lcd.print(ebuf);
        } else {
          lcd.print(line2);
        }
      }
      break;

    // ---- MODE ACTIVE ----
    case MODE_ACTIVE:
      {
        char line1[17], line2[17];
        snprintf(line1, sizeof(line1), "EST:%.1f,%.1f,%.0f", estX, estY, estTheta);
        snprintf(line2, sizeof(line2), "TEL:%.1f,%.1f,%.0f", telPos.x, telPos.y, telPos.theta);
        lcd.print(line1);
        lcd.setCursor(0, 1);
        if (showErrorBar) {
          char ebuf[17];
          snprintf(ebuf, sizeof(ebuf), "ERR E%03d       ", (int)lastError);
          lcd.print(ebuf);
        } else {
          lcd.print(line2);
        }
      }
      break;

    // ---- POINTNAV / PRESET MISSION SCREEN ----
    case MODE_POINTNAV:
      switch (pointNavState) {
        case PN_WAITING:
          if (presetMode) {
            lcd.print("PRESET Active");
            lcd.setCursor(0, 1);
            // Show how many waypoints loaded
            char wbuf[17];
            snprintf(wbuf, sizeof(wbuf), "%d WPs Wait GS..", waypointCount);
            lcd.print(wbuf);
          } else {
            lcd.print("PointNav Active");
            lcd.setCursor(0, 1);
            lcd.print("Wait ground stn.");
          }
          break;

        case PN_READY:
          if (presetMode) {
            lcd.print("PRESET Ready!");
            lcd.setCursor(0, 1);
            lcd.print("Mission start...");
          } else {
            lcd.print("GS Ready! Await");
            lcd.setCursor(0, 1);
            lcd.print("CMD...          ");
          }
          break;

        case PN_RUNNING:
          {
            // Line 1: fused estimate
            // Line 2: target (CMD or current waypoint)
            char line1[17], line2[17];
            snprintf(line1, sizeof(line1), "EST:%.1f,%.1f,%.0f", estX, estY, estTheta);
            if (presetMode) {
              // Show which waypoint and target
              snprintf(line2, sizeof(line2), "WP%d:%.1f,%.1f,%.0f",
                       currentWaypoint + 1,
                       waypoints[currentWaypoint < waypointCount ? currentWaypoint : waypointCount - 1].x,
                       waypoints[currentWaypoint < waypointCount ? currentWaypoint : waypointCount - 1].y,
                       waypoints[currentWaypoint < waypointCount ? currentWaypoint : waypointCount - 1].theta);
            } else {
              snprintf(line2, sizeof(line2), "CMD:%.1f,%.1f,%.0f",
                       cmdPos.x, cmdPos.y, cmdPos.theta);
            }
            lcd.print(line1);
            lcd.setCursor(0, 1);
            if (showErrorBar) {
              char ebuf[17];
              snprintf(ebuf, sizeof(ebuf), "ERR E%03d       ", (int)lastError);
              lcd.print(ebuf);
            } else {
              lcd.print(line2);
            }
          }
          break;

        case PN_STOPPED:
          if (presetMode) {
            lcd.print("PRESET Done!");
          } else {
            lcd.print("Test Complete!");
          }
          lcd.setCursor(0, 1);
          lcd.print("K4=Menu         ");
          break;
      }
      break;

    // ---- STATION-KEEP ----
    case MODE_STATIONKEEP:
      {
        char line1[17], line2[17];
        snprintf(line1, sizeof(line1), "SK:%.2f,%.2f,%.0f", estX, estY, estTheta);
        // Line 2: error from origin, or error bar if faulted
        float exDisp = 0.0f - estX;
        float eyDisp = 0.0f - estY;
        float etDisp = 0.0f - estTheta;
        snprintf(line2, sizeof(line2), "Er:%.2f,%.2f,%.0f", exDisp, eyDisp, etDisp);
        lcd.print(line1);
        lcd.setCursor(0, 1);
        if (showErrorBar) {
          char ebuf[17];
          snprintf(ebuf, sizeof(ebuf), "ERR E%03d       ", (int)lastError);
          lcd.print(ebuf);
        } else {
          lcd.print(line2);
        }
      }
      break;

    // ---- ERROR SCREEN ----
    case ERROR_SCREEN:
      {
        lcd.print("Last Error:");
        lcd.setCursor(0, 1);
        if (lastError == ERR_NONE) {
          lcd.print("E000 None       ");
        } else {
          char ebuf[17];
          snprintf(ebuf, sizeof(ebuf), "E%03d           ", (int)lastError);
          lcd.print(ebuf);
        }
      }
      break;

    case CONFIRM_RESET:
      lcd.print("Reset System?");
      lcd.setCursor(0, 1); lcd.print("K1=Yes K4=No");
      break;

    default: break;
  }
}
