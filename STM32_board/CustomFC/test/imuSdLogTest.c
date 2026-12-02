#include "imuSdLogTest.h"
#include "fcConfig.h"
#include "i2c_IMU.h"
#include "sdLogger.h"
#include "timing.h"
#include "motorOutput.h"
#include "imuCalibration.h"
#include "attitudeEstimator.h"
#include <stdbool.h>
#include <stdio.h>

#define IMU_SD_LOG_DURATION_MS 10000u

static uint32_t nextSampleUs;
static uint32_t startMs;
static uint32_t sampleCount;
static uint32_t failedReads;
static bool running;
static bool finished;
static attitudeEstimator attEst;
static uint32_t lastUs;

void imuSdLogTestInit(void){
    running = false;
    finished = false;
    sampleCount = 0;
    failedReads = 0;

    if (!i2cImuInit()) {
        printf("IMU SD test: MPU6050 init failed\r\n");
        return;
    }
    imuCalLoad();   // same accel corrections as in flight, if calibrated

    // Angles need the gyro bias removed and a starting attitude: keep the board still
    printf("IMU SD test: keep still, calibrating gyro\r\n");
    while (!i2cImuCalibrateGyro(1000)) {
        printf("IMU SD test: gyro calibration failed (moved?), retrying\r\n");
        HAL_Delay(500);
    }
    i2cIMUData first;
    attEst.initialised = false;
    if (i2cImuRead(&first)) attEstInit(&attEst, (vector3){first.accelX, first.accelY, first.accelZ});

    if (!sdLoggerInit()) {
        printf("IMU SD test: SD mount failed\r\n");
        return;
    }
    if (!sdLoggerStart()) {
        printf("IMU SD test: could not create log file\r\n");
        return;
    }

    startMs = HAL_GetTick();
    nextSampleUs = micros();
    lastUs = nextSampleUs;
    running = true;
    printf("IMU SD test logging for %u s at %u Hz; motors remain stopped\r\n",
           (unsigned)(IMU_SD_LOG_DURATION_MS / 1000u), IMU_SD_LOG_RATE_HZ);
}

void imuSdLogTestUpdate(void){
    if (!running) {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6);
        HAL_Delay(finished ? 1000 : 250);
        return;
    }

    if (HAL_GetTick() - startMs >= IMU_SD_LOG_DURATION_MS) {
        sdLoggerStop();
        running = false;
        finished = true;
        printf("IMU SD test complete: %lu samples logged, %lu IMU read failures. Safe to power off.\r\n",
               (unsigned long)sampleCount, (unsigned long)failedReads);
        return;
    }

    const uint32_t periodUs = 1000000u / IMU_SD_LOG_RATE_HZ;
    uint32_t nowUs = micros();
    if ((int32_t)(nowUs - nextSampleUs) >= 0) {
        nextSampleUs += periodUs;
        if ((int32_t)(nowUs - nextSampleUs) >= (int32_t)periodUs) nextSampleUs = nowUs + periodUs;

        i2cIMUData imu;
        if (i2cImuRead(&imu)) {
            vector3 gyro = {imu.gyroX, imu.gyroY, imu.gyroZ};
            vector3 accel = {imu.accelX, imu.accelY, imu.accelZ};
            if (attEst.initialised) attEstUpdate(&attEst, gyro, accel, (float)(nowUs - lastUs) * 1e-6f);
            else attEstInit(&attEst, accel);
            lastUs = nowUs;
            float roll = 0.0f, pitch = 0.0f;
            attEstGetRollPitch(&attEst, &roll, &pitch);

            LogRecord record = {
                .timestampUs = nowUs,
                .accelX = imu.accelX,
                .accelY = imu.accelY,
                .accelZ = imu.accelZ,
                .gyroX = imu.gyroX,
                .gyroY = imu.gyroY,
                .gyroZ = imu.gyroZ,
                .imuTemp = imu.temp,
                .motorPwm = {MOTOR_STOP_US, MOTOR_STOP_US, MOTOR_STOP_US, MOTOR_STOP_US},
                .roll = roll,
                .pitch = pitch,
                .yaw = quaternionYaw(attEst.q)
            };
            if (sdLoggerPush(&record)) sampleCount++;
        } else {
            failedReads++;
        }
    }

    sdLoggerProcess();

    static uint32_t lastReportMs;
    uint32_t nowMs = HAL_GetTick();
    if (nowMs - lastReportMs >= 1000u) {
        lastReportMs = nowMs;
        printf("IMU SD test: %lu samples written, %lu IMU read failures\r\n",
               (unsigned long)sampleCount, (unsigned long)failedReads);
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6);
    }
}
