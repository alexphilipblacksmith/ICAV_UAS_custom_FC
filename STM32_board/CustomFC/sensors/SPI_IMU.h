#ifndef SPI_IMU_H
#define SPI_IMU_H

#include <stdint.h>
#include "quaternion.h"

// Sensor-axis measurements. Acceleration is in m/s^2, angular rate in rad/s.
// The axis orientation is the package orientation; apply the board's axis map
// before using these values in the flight estimator.
typedef struct {
    float accelX, accelY, accelZ;
    float gyroX, gyroY, gyroZ;
    float temp;
} spiIMUData;

typedef struct {
    vector3 accelOffset; // [g]
    vector3 accelScale;  // [-], 1 = no correction
    float trimRoll;      // [rad]
    float trimPitch;     // [rad]
} imuCorrection;

// Board-to-sensor orientation. Default: sensor X forward, components up.
#define IMU_AXIS_X_SOURCE 0
#define IMU_AXIS_Y_SOURCE 1
#define IMU_AXIS_Z_SOURCE 2
#define IMU_AXIS_X_SIGN   ( 1.0f)
#define IMU_AXIS_Y_SIGN   (-1.0f)
#define IMU_AXIS_Z_SIGN   (-1.0f)

uint8_t spiImuInit(void);              // 1 on success, 0 on SPI/WHO_AM_I failure
void spiImuSetCorrection(const imuCorrection *corr); // NULL selects raw, uncorrected data
uint8_t spiImuCalibrateGyro(uint16_t samples); // Keep still; 0 on motion or SPI error
uint8_t spiImuRead(spiIMUData *data);  // Leaves data untouched on failure

#endif
