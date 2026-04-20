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
// imu.h — BNO055 IMU management for PRISM MockSat
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <LiquidCrystal_I2C.h>
#include "config.h"
#include "logger.h"

extern Adafruit_BNO055 bno;
extern LiquidCrystal_I2C lcd;

// ====== IMU DATA (extern — defined in imu.cpp) ======
extern bool  imuAvailable;
extern float imu_x, imu_y, imu_z;
extern float gyro_x, gyro_y, gyro_z;
extern float accel_x, accel_y, accel_z;
extern float mag_x, mag_y, mag_z;
extern float linear_x, linear_y, linear_z;
extern float grav_x, grav_y, grav_z;
extern float imu_temp;
extern float x_offset, y_offset, z_offset;

extern unsigned long lastSensorUpdate;
extern unsigned long SENSOR_UPDATE_INTERVAL;

// Display state — needed to trigger redraws from sensor update
extern MenuState currentState;
extern bool      needsRedraw;

void initIMU();
void updateSensorData();
void CalibrateIMU();
