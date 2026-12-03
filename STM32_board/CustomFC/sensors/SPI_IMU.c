#include "SPI_IMU.h"
#include "spiBus.h"
#include <math.h>
#include <stddef.h>

#define ICM_REG_TEMP_DATA1       0x1D
#define ICM_REG_PWR_MGMT0        0x4E
#define ICM_REG_GYRO_CONFIG0     0x4F
#define ICM_REG_ACCEL_CONFIG0    0x50
#define ICM_REG_WHO_AM_I         0x75
#define ICM_REG_DEVICE_CONFIG    0x11
#define ICM_WHO_AM_I             0x47
#define ICM_ACCEL_LSB_PER_G      2048.0f  // +/-16 g
#define ICM_GYRO_LSB_PER_DPS     16.4f    // +/-2000 degrees/s
#define ICM_GRAVITY              9.80665f
#define ICM_DEG_TO_RAD           0.017453292519943295f
#define GYRO_CALIBRATION_MAX_SPREAD 0.035f

static float gyroBias[3];
static imuCorrection correction;
static uint8_t correctionOn;
static quaternion trimQuat = {1.0f, 0.0f, 0.0f, 0.0f};

static uint8_t readRegisters(uint8_t reg, uint8_t *data, uint16_t length)
{
    uint8_t address = reg | 0x80u;
    return spiBusTransfer(&address, 1, data, length);
}

static uint8_t writeRegister(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg & 0x7Fu, value};
    return spiBusTransfer(tx, sizeof(tx), NULL, 0);
}

static int16_t signedWord(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static void sensorToBody(const float sensor[3], float body[3])
{
    body[0] = IMU_AXIS_X_SIGN * sensor[IMU_AXIS_X_SOURCE];
    body[1] = IMU_AXIS_Y_SIGN * sensor[IMU_AXIS_Y_SOURCE];
    body[2] = IMU_AXIS_Z_SIGN * sensor[IMU_AXIS_Z_SOURCE];
}

static uint8_t readRaw(float accel[3], float gyro[3], float *temp)
{
    uint8_t raw[14];
    if (!readRegisters(ICM_REG_TEMP_DATA1, raw, sizeof(raw))) return 0;

    *temp = ((float)signedWord(&raw[0]) / 132.48f) + 25.0f;
    for (int i = 0; i < 3; i++) {
        accel[i] = (float)signedWord(&raw[2 + 2 * i]) / ICM_ACCEL_LSB_PER_G;
        gyro[i] = ((float)signedWord(&raw[8 + 2 * i]) / ICM_GYRO_LSB_PER_DPS) * ICM_DEG_TO_RAD;
    }
    return 1;
}

uint8_t spiImuInit(void)
{
    uint8_t whoAmI;

    spiBusInit();
    HAL_Delay(2); // Device startup time is 1 ms minimum.

    if (!readRegisters(ICM_REG_WHO_AM_I, &whoAmI, 1) || whoAmI != ICM_WHO_AM_I) {
        return 0;
    }

    // Soft reset, then configure +/-2000 dps and +/-16 g at 1 kHz.
    if (!writeRegister(ICM_REG_DEVICE_CONFIG, 0x01u)) return 0;
    HAL_Delay(2);
    if (!writeRegister(ICM_REG_GYRO_CONFIG0, 0x06u)) return 0;
    if (!writeRegister(ICM_REG_ACCEL_CONFIG0, 0x06u)) return 0;
    // Enable both sensors in low-noise mode.
    if (!writeRegister(ICM_REG_PWR_MGMT0, 0x0Fu)) return 0;
    HAL_Delay(50); // Sensor startup time after entering low-noise mode.

    if (!readRegisters(ICM_REG_WHO_AM_I, &whoAmI, 1) || whoAmI != ICM_WHO_AM_I) {
        return 0;
    }
    gyroBias[0] = gyroBias[1] = gyroBias[2] = 0.0f;
    return 1;
}

void spiImuSetCorrection(const imuCorrection *corr)
{
    if (corr == NULL) {
        correctionOn = 0;
        return;
    }
    correction = *corr;
    trimQuat = quaternionFromEuler(corr->trimRoll, corr->trimPitch, 0.0f);
    correctionOn = 1;
}

uint8_t spiImuCalibrateGyro(uint16_t samples)
{
    if (samples == 0u) return 0;

    float sum[3] = {0.0f, 0.0f, 0.0f};
    float minVal[3] = {1e9f, 1e9f, 1e9f};
    float maxVal[3] = {-1e9f, -1e9f, -1e9f};
    float accel[3], gyro[3], temp;

    for (uint16_t n = 0; n < samples; n++) {
        if (!readRaw(accel, gyro, &temp)) return 0;
        for (int axis = 0; axis < 3; axis++) {
            sum[axis] += gyro[axis];
            if (gyro[axis] < minVal[axis]) minVal[axis] = gyro[axis];
            if (gyro[axis] > maxVal[axis]) maxVal[axis] = gyro[axis];
        }
        HAL_Delay(1);
    }

    for (int axis = 0; axis < 3; axis++) {
        if (maxVal[axis] - minVal[axis] > GYRO_CALIBRATION_MAX_SPREAD) return 0;
    }
    for (int axis = 0; axis < 3; axis++) gyroBias[axis] = sum[axis] / (float)samples;
    return 1;
}

uint8_t spiImuRead(spiIMUData *data)
{
    float accel[3], gyro[3], temp;
    float bodyAccel[3], bodyGyro[3];
    spiIMUData sample;

    if (data == NULL || !readRaw(accel, gyro, &temp)) return 0;

    for (int axis = 0; axis < 3; axis++) gyro[axis] -= gyroBias[axis];
    sensorToBody(accel, bodyAccel);
    sensorToBody(gyro, bodyGyro);

    vector3 a = {bodyAccel[0], bodyAccel[1], bodyAccel[2]};
    vector3 w = {bodyGyro[0], bodyGyro[1], bodyGyro[2]};
    if (correctionOn) {
        a.x = correction.accelScale.x * (a.x - correction.accelOffset.x);
        a.y = correction.accelScale.y * (a.y - correction.accelOffset.y);
        a.z = correction.accelScale.z * (a.z - correction.accelOffset.z);
        a = quaternionRotate(trimQuat, a);
        w = quaternionRotate(trimQuat, w);
    }

    sample.temp = temp;
    sample.accelX = a.x * ICM_GRAVITY;
    sample.accelY = a.y * ICM_GRAVITY;
    sample.accelZ = a.z * ICM_GRAVITY;
    sample.gyroX = w.x;
    sample.gyroY = w.y;
    sample.gyroZ = w.z;
    *data = sample;
    return 1;
}
