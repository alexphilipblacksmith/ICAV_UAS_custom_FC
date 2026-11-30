#ifndef IMUSDLOGTEST_H
#define IMUSDLOGTEST_H

/* Bench test: periodically write live MPU6050 readings to a new SD log file. */
void imuSdLogTestInit(void);
void imuSdLogTestUpdate(void);

#endif // IMUSDLOGTEST_H
