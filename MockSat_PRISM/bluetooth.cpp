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
// bluetooth.cpp — HM-10 BLE management for PRISM MockSat
// ============================================================

#include "bluetooth.h"
#include "pointnav.h"

// ====== BT STATE ======
bool   bluetoothConnected = false;
bool   btIsMaster         = false;
String btMode             = "Slave";

String btDevices[MAX_BT_DEVICES];
int    btDeviceCount  = 0;
int    btDeviceCursor = 0;
bool   btScanning     = false;
unsigned long btScanTimer = 0;

Position telPos   = {0.0, 0.0, 0.0};
Position cmdPos   = {0.0, 0.0, 0.0};
Position localPos = {0.0, 0.0, 0.0};

bool newTelemetry  = false;
bool newCommand    = false;
bool newReady      = false;
bool newStop       = false;
int  newDispScreen = -1;

// ====== INTERNAL BUFFERS ======
static char   msgBuffer[MSG_BUFFER_SIZE];

static int    msgIndex     = 0;
static String bleLastResponse = "";

// ====================================================
// ERROR HELPER
// ====================================================
void raiseError(ErrorCode code, const char* context) {
  lastError = code;
  char buf[80];
  snprintf(buf, sizeof(buf), "ERROR E%03d — %s", (int)code, context);
  logger.log(LOG_PREFIX_ERROR, buf);
  // Push to error screen only if we're in a mode-active or PointNav state
  // so menu navigation errors don't hijack the display
  if (currentState == MODE_ACTIVE || currentState == MODE_POINTNAV ||
      currentState == DIAGNOSTICS_POSITION || currentState == DIAGNOSTICS_COMMAND) {
    needsRedraw = true;
  }
}

// ====================================================
// INIT
// ====================================================
void initBluetooth() {
  BLE.begin(BLE_BAUD);
  logger.log(LOG_PREFIX_BOOT, "Bluetooth HM-10: Serial1 @ 9600 baud");
  logger.log(LOG_PREFIX_INFO, "BT protocol: TEL:x,y,theta | CMD:x,y,theta | READY | STOP | DISP:n");
  logger.log(LOG_PREFIX_INFO, "bluetoothConnected stays false until first data message received");
}

// ====================================================
// MAIN RECEIVE HANDLER (call from loop)
// ====================================================
void handleBluetooth() {
  while (BLE.available() > 0) {
    char c = BLE.read();
    if (c == '\r') continue;

    if (c == '\n') {
      msgBuffer[msgIndex] = '\0';
      if (msgIndex > 0) {
        String line = String(msgBuffer);
        logger.log(LOG_PREFIX_BT, ("<<< Raw: " + line).c_str());

        if (btScanning || line.startsWith("OK") || line.startsWith("AT") ||
            line.indexOf(":") > 6 || line.length() == 12) {
          handleATResponse(line);
        } else {
          if (!bluetoothConnected) {
            bluetoothConnected = true;
            logger.log(LOG_PREFIX_BT, "Connection detected - first data message received.");
          }
          parseMessage(msgBuffer);
        }
      }
      msgIndex = 0;
    } else {
      if (msgIndex < MSG_BUFFER_SIZE - 1) {
        msgBuffer[msgIndex++] = c;
      } else {
        raiseError(ERR_BT_BUF_OVERFLOW, "BLE receive buffer overflow");
        msgIndex = 0;
      }
    }
  }
}

// ====================================================
// AT RESPONSE PARSER
// ====================================================
void handleATResponse(String line) {
  logger.log(LOG_PREFIX_BT, ("AT Response: " + line).c_str());
  bleLastResponse = line;

  if (btScanning) {
    if (line.startsWith("OK+DIS") || line.startsWith("OK+DISC:")) {
      int lastColon = line.lastIndexOf(':');
      if (lastColon >= 0 && btDeviceCount < MAX_BT_DEVICES) {
        String device = line.substring(lastColon + 1);
        device.trim();
        if (device.length() > 0 && device != "0" && device != "1") {
          btDevices[btDeviceCount++] = device;
          logger.log(LOG_PREFIX_BT, ("Found device: " + device).c_str());
        }
      }
    }
  }
}

// ====================================================
// AT COMMAND SENDER
// ====================================================
void sendATCommand(String cmd) {
  logger.log(LOG_PREFIX_BT, (">>> AT: " + cmd).c_str());
  BLE.print(cmd);
  delay(100);
}

void btSetSlave() {
  sendATCommand("AT+ROLE0");
  delay(200);
  sendATCommand("AT+RESET");
  btIsMaster = false;
  btMode = "Slave";
  logger.log(LOG_PREFIX_BT, "Mode set to SLAVE. Module resetting...");
}

void btSetMaster() {
  sendATCommand("AT+ROLE1");
  delay(200);
  sendATCommand("AT+RESET");
  btIsMaster = true;
  btMode = "Master";
  logger.log(LOG_PREFIX_BT, "Mode set to MASTER. Module resetting...");
}

void btStartScan() {
  if (!btIsMaster) {
    raiseError(ERR_BT_NOT_MASTER, "Scan attempted in slave mode");
    return;
  }
  btDeviceCount = 0;
  btDeviceCursor = 0;
  btScanning = true;
  btScanTimer = millis();
  sendATCommand("AT+DISC?");
  logger.log(LOG_PREFIX_BT, "Scanning for BLE devices...");
}

void btConnectToDevice(int index) {
  if (index < 0 || index >= btDeviceCount) return;
  String mac = btDevices[index];
  mac.replace(":", "");
  String cmd = "AT+CON" + mac;
  logger.log(LOG_PREFIX_BT, ("Connecting to: " + btDevices[index]).c_str());
  sendATCommand(cmd);
}

// ====================================================
// MESSAGE PARSING
// ====================================================
void parseMessage(const char* msg) {
  float x, y, theta;

  if (strncmp(msg, "TEL:", 4) == 0) {
    // TEL:x,y,theta
    if (sscanf(msg + 4, "%f,%f,%f", &x, &y, &theta) == 3) {
      telPos = {x, y, theta};
      newTelemetry = true;
    } else {
      raiseError(ERR_BT_MSG_MALFORMED, "Malformed TEL message");
    }

  } else if (strncmp(msg, "CMD:", 4) == 0) {
    // Diagnostics screens bypass the READY guard — they're just for
    // verifying reception, not running a live mission.
    bool diagMode = (currentState == DIAGNOSTICS_COMMAND ||
                     currentState == DIAGNOSTICS_POSITION);
    if (!diagMode && pointNavState != PN_READY && pointNavState != PN_RUNNING) {
      raiseError(ERR_PN_NO_READY, "CMD received before READY");
      return;
    }
    if (sscanf(msg + 4, "%f,%f,%f", &x, &y, &theta) == 3) {
      cmdPos = {x, y, theta};
      newCommand = true;
    } else {
      raiseError(ERR_PN_BAD_CMD, "Malformed CMD message");
    }

  } else if (strcmp(msg, "READY") == 0) {
    // ── FIX: transition pointNavState to PN_READY HERE, immediately,
    //    so that a CMD arriving in the same serial flush (same
    //    handleBluetooth() call) sees PN_READY instead of PN_WAITING.
    //    The main loop still checks newReady to record readyTimeMs for
    //    PRESET timestamp base — that logic is unchanged.
    if (currentState == MODE_POINTNAV && pointNavState == PN_WAITING) {
      pointNavState = PN_READY;
      readyTimeMs   = millis();
      logger.log(LOG_PREFIX_CMD, "Ground station: READY — PointNav armed.");
      needsRedraw = true;
    } else {
      // Not in PointNav or already past WAITING — log but don't fault.
      logger.log(LOG_PREFIX_CMD, "Ground station: READY (ignored — wrong state/mode)");
    }
    newReady = true;   // still set so main loop can react if needed

  } else if (strcmp(msg, "STOP") == 0) {
    // Ground station ends the test
    if (pointNavState != PN_RUNNING && pointNavState != PN_STATIONKEEPING) {
      raiseError(ERR_PN_STOP_EARLY, "STOP received outside active run");
    }
    logger.log(LOG_PREFIX_CMD, "Ground station: STOP");
    newStop = true;

  } else if (strncmp(msg, "DISP:", 5) == 0) {
    // DISP:n — ground station requests a specific diagnostic screen (0-4)
    int screen = atoi(msg + 5);
    if (screen < 0 || screen > 4) {
      raiseError(ERR_PN_BAD_DISP, "DISP value out of range (0-4)");
    } else {
      char buf[40];
      snprintf(buf, sizeof(buf), "Ground station: DISP screen %d", screen);
      logger.log(LOG_PREFIX_CMD, buf);
      newDispScreen = screen;
    }

  } else {
    char buf[MSG_BUFFER_SIZE + 30];
    snprintf(buf, sizeof(buf), "Unknown message type: %s", msg);
    raiseError(ERR_BT_MSG_UNKNOWN, buf);
  }
}

// ====================================================
// EVENT CALLBACKS
// ====================================================
void onTelemetryReceived() {
  char buf[64];
  snprintf(buf, sizeof(buf), "Position -> x:%.2f y:%.2f theta:%.2f",
           telPos.x, telPos.y, telPos.theta);
  logger.log(LOG_PREFIX_TEL, buf);
  if (currentState == DIAGNOSTICS_POSITION ||
      currentState == DIAGNOSTICS_COMMAND  ||
      currentState == MODE_ACTIVE          ||
      currentState == MODE_POINTNAV) {
    needsRedraw = true;
  }
}

void onCommandReceived() {
  char buf[64];
  snprintf(buf, sizeof(buf), "GTSS target -> x:%.2f y:%.2f theta:%.2f",
           cmdPos.x, cmdPos.y, cmdPos.theta);
  logger.log(LOG_PREFIX_CMD, buf);
  if (currentState == DIAGNOSTICS_COMMAND ||
      currentState == MODE_ACTIVE         ||
      currentState == MODE_POINTNAV) {
    needsRedraw = true;
  }
  // TODO: Pass cmdPos + localPos to motion controller
}
