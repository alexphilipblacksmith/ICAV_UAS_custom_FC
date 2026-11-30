#include "imuSdLogTest.h"
#include "fcConfig.h"
#include "i2c_IMU.h"
#include "sdLogger.h"
#include "timing.h"
#include "motorOutput.h"
#include <stdbool.h>
#include <stdio.h>

#define IMU_SD_LOG_DURATION_MS 10000u

static uint32_t nextSampleUs;
static uint32_t startMs;
static uint32_t sampleCount;
static uint32_t failedReads;
static bool running;
static bool finished;

void imuSdLogTestInit(void){
    running = false;
    finished = false;
    sampleCount = 0;
    failedReads = 0;

    if (!i2cImuInit()) {
        printf("IMU SD test: MPU6050 init failed\r\n");
        return;
    }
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
            LogRecord record = {
                .timestampUs = nowUs,
                .accelX = imu.accelX,
                .accelY = imu.accelY,
                .accelZ = imu.accelZ,
                .gyroX = imu.gyroX,
                .gyroY = imu.gyroY,
                .gyroZ = imu.gyroZ,
                .imuTemp = imu.temp,
                .motorPwm = {MOTOR_STOP_US, MOTOR_STOP_US, MOTOR_STOP_US, MOTOR_STOP_US}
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
