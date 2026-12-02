#ifndef SDLOGGER_H
#define SDLOGGER_H

#include <stdbool.h>
#include <stdint.h>

/* Non-blocking binary flight data logger for an onboard SD card (FatFs).
 *
 * The 500 Hz control loop pushes fixed-size 52-byte LogRecord structs into a
 * RAM ring buffer (< 1 us, never waits for the card). sdLoggerProcess() flushes
 * full 512-byte sectors to FatFs outside the time-critical path.
 *
 * Requires SDIO + FATFS enabled in STM32CubeMX (generates fatfs.h / ff.h). */

#pragma pack(push, 1)
typedef struct {
    uint32_t timestampUs;   // micros() timestamp [us]
    float    accelX;        // body frame [m/s^2]
    float    accelY;
    float    accelZ;
    float    gyroX;         // body frame [rad/s]
    float    gyroY;
    float    gyroZ;
    float    imuTemp;       // [degC]
    uint16_t motorPwm[4];   // motor outputs [us] (1000..2000)
    float    roll;          // estimated attitude, ZYX Euler [rad]. + = right side down
    float    pitch;         // + = nose up
    float    yaw;           // + = nose right. No magnetometer: starts at 0 and drifts
} LogRecord;
// Keep decode_sd_log.py in step with this layout
_Static_assert(sizeof(LogRecord) == 52, "LogRecord layout changed: update decode_sd_log.py");
#pragma pack(pop)

bool sdLoggerInit(void);
bool sdLoggerStart(void);
bool sdLoggerPush(const LogRecord *record);
void sdLoggerProcess(void);
void sdLoggerStop(void);
bool sdLoggerIsLogging(void);

#endif // SDLOGGER_H
