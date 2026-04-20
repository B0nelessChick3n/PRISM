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
// imu.cpp — BNO055 IMU management for PRISM MockSat
// ============================================================

#include "imu.h"

// ====== IMU DATA ======
bool  imuAvailable  = false;
float imu_x = 0, imu_y = 0, imu_z = 0;
float gyro_x = 0, gyro_y = 0, gyro_z = 0;
float accel_x = 0, accel_y = 0, accel_z = 0;
float mag_x = 0, mag_y = 0, mag_z = 0;
float linear_x = 0, linear_y = 0, linear_z = 0;
float grav_x = 0, grav_y = 0, grav_z = 0;
float imu_temp = 0;
float x_offset = 0, y_offset = 0, z_offset = 0;

unsigned long lastSensorUpdate      = 0;
unsigned long SENSOR_UPDATE_INTERVAL = 100;

// ====================================================
// INIT
// ====================================================
void initIMU() {
  if (bno.begin()) {
    imuAvailable = true;
    logger.log(LOG_PREFIX_BOOT, "IMU BNO055: OK");
    delay(500);
    bno.setExtCrystalUse(true);
  } else {
    imuAvailable = false;
    logger.log(LOG_PREFIX_BOOT, "IMU BNO055: Not detected");
  }
}

// ====================================================
// CALIBRATION — blocks until fully calibrated
// ====================================================
void CalibrateIMU() {
  bool isCalibrated = false;
  logger.log(LOG_PREFIX_IMU, "Calibration started — move sensor through all axes...");

  while (!isCalibrated) {
    uint8_t system, gyro, accel, mag;
    system = gyro = accel = mag = 0;
    bno.getCalibration(&system, &gyro, &accel, &mag);

    lcd.setCursor(0, 1);
    lcd.print("S:"); lcd.print(system);
    lcd.print(" G:"); lcd.print(gyro);
    lcd.print(" M:"); lcd.print(mag);
    lcd.print("   ");

    char buf[64];

    delay(BNO055_SAMPLERATE_DELAY_MS);

    if ((system == 3) && (gyro == 3) && (mag == 3)) {
      isCalibrated = true;
      sensors_event_t event;
      bno.getEvent(&event);
      x_offset = event.orientation.x;
      y_offset = event.orientation.y;
      z_offset = event.orientation.z;

      char msg[80];
      snprintf(msg, sizeof(msg), "Calibration complete. Zero X:%.2f Y:%.2f Z:%.2f",
               x_offset, y_offset, z_offset);
      logger.log(LOG_PREFIX_IMU, msg);
    }
  }
}

// ====================================================
// SENSOR UPDATE (non-blocking, call from loop)
// ====================================================
void updateSensorData() {
  if (!imuAvailable) return;
  if (millis() - lastSensorUpdate < SENSOR_UPDATE_INTERVAL) return;

  sensors_event_t orientationData, angVelocityData, linearAccelData,
                  magnetometerData, accelerometerData, gravityData;

  bno.getEvent(&orientationData,  Adafruit_BNO055::VECTOR_EULER);
  imu_x = orientationData.orientation.x - x_offset;
  imu_y = orientationData.orientation.y - y_offset;
  imu_z = orientationData.orientation.z - z_offset;
  if (imu_x >=  180) imu_x -= 360;
  else if (imu_x < -180) imu_x += 360;
  if (imu_z >=  180) imu_z -= 360;
  else if (imu_z < -180) imu_z += 360;

  bno.getEvent(&angVelocityData,  Adafruit_BNO055::VECTOR_GYROSCOPE);
  gyro_x = angVelocityData.gyro.x;
  gyro_y = angVelocityData.gyro.y;
  gyro_z = angVelocityData.gyro.z;

  bno.getEvent(&accelerometerData, Adafruit_BNO055::VECTOR_ACCELEROMETER);
  accel_x = accelerometerData.acceleration.x;
  accel_y = accelerometerData.acceleration.y;
  accel_z = accelerometerData.acceleration.z;

  bno.getEvent(&magnetometerData, Adafruit_BNO055::VECTOR_MAGNETOMETER);
  mag_x = magnetometerData.magnetic.x;
  mag_y = magnetometerData.magnetic.y;
  mag_z = magnetometerData.magnetic.z;

  bno.getEvent(&linearAccelData,  Adafruit_BNO055::VECTOR_LINEARACCEL);
  linear_x = linearAccelData.acceleration.x;
  linear_y = linearAccelData.acceleration.y;
  linear_z = linearAccelData.acceleration.z;

  bno.getEvent(&gravityData,      Adafruit_BNO055::VECTOR_GRAVITY);
  grav_x = gravityData.acceleration.x;
  grav_y = gravityData.acceleration.y;
  grav_z = gravityData.acceleration.z;

  imu_temp = bno.getTemp();
  lastSensorUpdate = millis();

  // Trigger display refresh when on any IMU-dependent diagnostics screen
  if (currentState == DIAGNOSTICS_IMU    ||
      currentState == DIAGNOSTICS_TEMP   ||
      currentState == DIAGNOSTICS_BATTERY ||
      currentState == DIAGNOSTICS_MOTORS) {
    needsRedraw = true;
  }
}
