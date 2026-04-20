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
// logger.h — SD card + Serial unified logger for PRISM MockSat
// Teensy 4.1 built-in SD (BUILTIN_SDCARD)
// Log file: LOG.txt, LOG1.txt, LOG2.txt ... (iterates on boot)
// ============================================================

#include <Arduino.h>
#include <SD.h>

// ---- Log level prefixes ----
#define LOG_PREFIX_BOOT     "[BOOT]    "
#define LOG_PREFIX_INFO     "[INFO]    "
#define LOG_PREFIX_INPUT    "[INPUT]   "
#define LOG_PREFIX_MOTOR    "[MOTOR]   "
#define LOG_PREFIX_MODE     "[MODE]    "
#define LOG_PREFIX_BT       "[BT]      "
#define LOG_PREFIX_TEL      "[TEL]     "
#define LOG_PREFIX_CMD      "[CMD]     "
#define LOG_PREFIX_IMU      "[IMU]     "
#define LOG_PREFIX_SETTINGS "[SETTINGS]"
#define LOG_PREFIX_SYSTEM   "[SYSTEM]  "
#define LOG_PREFIX_WARN     "[WARN]    "
#define LOG_PREFIX_ERROR    "[ERROR]   "

class Logger {
public:
  Logger() : _sdReady(false), _logFile() {}

  // Call once in setup() — initializes SD and opens a new unique log file
  bool begin() {
    if (!SD.begin(BUILTIN_SDCARD)) {
      Serial.println("[ERROR   ] SD init failed — logging to Serial only.");
      _sdReady = false;
      return false;
    }
    _sdReady = true;
    _openLogFile();
    _writeBanner();
    return true;
  }

  // Core log call: log(LOG_PREFIX_BOOT, "System starting")
  void log(const char* prefix, const char* msg) {
    char buf[256];
    snprintf(buf, sizeof(buf), "%s [%8lums] %s", prefix, millis(), msg);
    Serial.println(buf);
    if (_sdReady && _logFile) {
      _logFile.println(buf);
      _logFile.flush();
    }
  }

  void log(const char* prefix, const String& msg) {
    log(prefix, msg.c_str());
  }

  // Convenience: log with one int value appended
  void logf(const char* prefix, const char* msg, float val, int decimals = 2) {
    char vbuf[32];
    dtostrf(val, 1, decimals, vbuf);
    String full = String(msg) + vbuf;
    log(prefix, full.c_str());
  }

  // Convenience: log a formatted C-string (printf-style)
  void logfmt(const char* prefix, const char* fmt, ...) {
    char buf[200];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    log(prefix, buf);
  }

  void close() {
    if (_sdReady && _logFile) _logFile.close();
  }

  bool sdReady() const { return _sdReady; }
  String logFileName() const { return _logFileName; }

private:
  bool      _sdReady;
  File      _logFile;
  String    _logFileName;

  void _openLogFile() {
    // Base name: LOG.txt, then LOG1.txt, LOG2.txt ...
    if (!SD.exists("LOG.txt")) {
      _logFileName = "LOG.txt";
    } else {
      int i = 1;
      while (true) {
        String name = "LOG" + String(i) + ".txt";
        if (!SD.exists(name.c_str())) { _logFileName = name; break; }
        i++;
        if (i > 999) { _logFileName = "LOG999.txt"; break; } // safety
      }
    }
    _logFile = SD.open(_logFileName.c_str(), FILE_WRITE);
    if (!_logFile) {
      Serial.print("[ERROR   ] Could not open log file: ");
      Serial.println(_logFileName);
      _sdReady = false;
    } else {
      Serial.print("[INFO    ] Logging to SD: ");
      Serial.println(_logFileName);
    }
  }

  void _writeBanner() {
    const char* banner[] = {
      "",
      "    ╔════════════════════════════════════════════════════════════════╗",
      "    ║                                                                ║",
      "    ║             ██████╗ ██████╗ ██╗███████╗███╗   ███╗             ║",
      "    ║             ██╔══██╗██╔══██╗██║██╔════╝████╗ ████║             ║",
      "    ║             ██████╔╝██████╔╝██║███████╗██╔████╔██║             ║",
      "    ║             ██╔═══╝ ██╔══██╗██║╚════██║██║╚██╔╝██║             ║",
      "    ║             ██║     ██║  ██║██║███████║██║ ╚═╝ ██║             ║",
      "    ║             ╚═╝     ╚═╝  ╚═╝╚═╝╚══════╝╚═╝     ╚═╝             ║",
      "    ║                                                                ║",
      "    ║        Proximity & Rendezvous Integrated Simulation Model      ║",
      "    ║                                                                ║",
      "    ║                       Author: Ryan Coder                       ║",
      "    ║                      Platform: Teensy 4.1                      ║",
      "    ║                                                                ║",
      "    ╚════════════════════════════════════════════════════════════════╝",
      "",
      NULL
    };
    for (int i = 0; banner[i] != NULL; i++) {
      Serial.println(banner[i]);
      if (_sdReady && _logFile) _logFile.println(banner[i]);
    }
    if (_sdReady && _logFile) _logFile.flush();

    char header[80];
    snprintf(header, sizeof(header), "[INFO    ] [%8lums] Log file: %s",
             millis(), _logFileName.c_str());
    Serial.println(header);
    if (_sdReady && _logFile) { _logFile.println(header); _logFile.flush(); }
  }
};

// Global logger instance — include this header wherever needed
extern Logger logger;
