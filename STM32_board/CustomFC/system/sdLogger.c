#include "sdLogger.h"
#include <stdio.h>
#include <string.h>

#if defined(__has_include) && __has_include("fatfs.h")
#define SDLOGGER_HAS_FATFS 1
#include "fatfs.h"
#else
#define SDLOGGER_HAS_FATFS 0
#endif

#if SDLOGGER_HAS_FATFS

// 16 KB RAM ring buffer (~315 records). At 100 Hz (5.2 KB/s), absorbs ~3 seconds of SD card stalls.
#define LOG_BUFFER_SIZE 16384u
#define SECTOR_SIZE     512u

static uint8_t ringBuffer[LOG_BUFFER_SIZE];
static volatile uint16_t head = 0;
static volatile uint16_t tail = 0;

static FATFS fatfs;
static FIL   logFile;
static bool  fsMounted = false;
static bool  isLogging = false;

static inline uint16_t bufferAvailable(void){
    int32_t diff = (int32_t)head - (int32_t)tail;
    if(diff < 0) diff += (int32_t)LOG_BUFFER_SIZE;
    return (uint16_t)diff;
}

static inline uint16_t bufferFreeSpace(void){
    return (uint16_t)(LOG_BUFFER_SIZE - 1u) - bufferAvailable();
}

bool sdLoggerInit(void){
    FRESULT res = f_mount(&fatfs, "", 1);
    fsMounted = (res == FR_OK);
    return fsMounted;
}

bool sdLoggerStart(void){
    if(!fsMounted && !sdLoggerInit()) return false;
    if(isLogging) return true;

    head = 0;
    tail = 0;

    char filename[16];
    FILINFO fno;
    for(uint16_t idx = 1; idx < 9999; idx++){
        snprintf(filename, sizeof(filename), "LOG%04u.BIN", idx);
        if(f_stat(filename, &fno) != FR_OK) break;
    }

    if(f_open(&logFile, filename, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK){
        isLogging = true;
        return true;
    }

    return false;
}

bool sdLoggerPush(const LogRecord *record){
    if(!isLogging || record == NULL) return false;

    const uint16_t size = (uint16_t)sizeof(LogRecord);
    if(bufferFreeSpace() < size) return false;

    const uint8_t *src = (const uint8_t *)record;
    for(uint16_t i = 0; i < size; i++){
        ringBuffer[head] = src[i];
        head = (uint16_t)((head + 1u) % LOG_BUFFER_SIZE);
    }
    return true;
}

void sdLoggerProcess(void){
    if(!isLogging) return;

    // One sector per call keeps the time spent here short; 500 calls/s is far more than needed
    if(bufferAvailable() >= SECTOR_SIZE){
        uint8_t writeChunk[SECTOR_SIZE];
        for(uint16_t i = 0; i < SECTOR_SIZE; i++){
            writeChunk[i] = ringBuffer[tail];
            tail = (uint16_t)((tail + 1u) % LOG_BUFFER_SIZE);
        }

        UINT bytesWritten = 0;
        FRESULT res = f_write(&logFile, writeChunk, SECTOR_SIZE, &bytesWritten);
        if(res != FR_OK || bytesWritten != SECTOR_SIZE){
            isLogging = false;
            f_close(&logFile);
            return;
        }
    }
}

void sdLoggerStop(void){
    if(!isLogging) return;

    uint16_t remaining = bufferAvailable();
    if(remaining > 0){
        uint8_t writeChunk[SECTOR_SIZE];
        for(uint16_t i = 0; i < remaining; i++){
            writeChunk[i] = ringBuffer[tail];
            tail = (uint16_t)((tail + 1u) % LOG_BUFFER_SIZE);
        }
        UINT bytesWritten = 0;
        f_write(&logFile, writeChunk, remaining, &bytesWritten);
    }

    f_sync(&logFile);
    f_close(&logFile);
    isLogging = false;
}

bool sdLoggerIsLogging(void){
    return isLogging;
}

#else

// FatFs (fatfs.h) is not generated yet. Enable SDIO + FATFS in STM32CubeMX and regenerate code.
bool sdLoggerInit(void) { return false; }
bool sdLoggerStart(void) { return false; }
bool sdLoggerPush(const LogRecord *record) { (void)record; return false; }
void sdLoggerProcess(void) {}
void sdLoggerStop(void) {}
bool sdLoggerIsLogging(void) { return false; }

#endif // SDLOGGER_HAS_FATFS
