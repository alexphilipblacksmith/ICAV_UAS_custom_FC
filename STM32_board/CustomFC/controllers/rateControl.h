#ifndef RATECONTROL_H
#define RATECONTROL_H

#include "PID.h"
#include <stdbool.h>

/* Body angular rate PID controller with optional feedforward.
 * Array convention for all 3-element arrays:
 *   [0] = roll rate  (p, body x)
 *   [1] = pitch rate (q, body y)
 *   [2] = yaw rate (r, body z)
 *
 * output = PID(setpoint - measured)
 *        + ffGain      * setpoint                (steady moment, e.g. yaw drag)
 *        + ffDerivGain * d(setpoint)/dt, filtered (moment to change rate, M = I * alpha)
 * then clamped to the PID's outputLimit. */
typedef struct {
    PIDController rollRatePID;
    PIDController pitchRatePID;
    PIDController yawRatePID;

    float ffGain[3];            // setpoint feedforward [moment per rad/s]
    float ffDerivGain[3];       // setpoint-derivative feedforward [moment per rad/s^2]
    float ffCutoffHz;           // low-pass on the setpoint derivative. <= 0 = no filter
    float prevSetpoint[3];
    float ffDeriv[3];           // filtered d(setpoint)/dt [rad/s^2]
    bool ffFirstRun;
} rateController;

/* Feedforward gains start at 0 (off); set them with rateCtrlSetFeedforward() */
void rateCtrlInit(rateController *rateCtrl, 
                  float kp[3], 
                  float ki[3], 
                  float kd[3], 
                  float integralLimit[3], 
                  float outputLimit[3]);

void rateCtrlSetFeedforward(rateController *rateCtrl,
                            const float ffGain[3],
                            const float ffDerivGain[3],
                            float ffCutoffHz);

/* Updates rate loops.
 * setpoint: desired body rates [p, q, r] [rad/s]
 * measuredValue: measured gyro rates [p, q, r] [rad/s]
 * outputs: normalised body moments [L, M, N] (see mixer.h) */
void rateCtrlUpdate(rateController *rateCtrl, 
                    float setpoint[3], 
                    float measuredValue[3], 
                    float dt, 
                    float outputs[3]);

void rateCtrlReset(rateController *rateCtrl);

#endif // RATECONTROL_H
