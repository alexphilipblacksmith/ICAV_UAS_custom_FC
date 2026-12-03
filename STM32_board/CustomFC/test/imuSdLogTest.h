#ifndef IMUSDLOGTEST_H
#define IMUSDLOGTEST_H

/* Bench test: periodically write live ICM42688P readings to a new SD log file. */
void imuSdLogTestInit(void);
void imuSdLogTestUpdate(void);

#endif // IMUSDLOGTEST_H
