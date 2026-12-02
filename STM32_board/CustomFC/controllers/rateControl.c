#include "rateControl.h"

#define twoPi 6.28318530717959f

void rateCtrlInit(rateController *rateCtrl, float kp[3], float ki[3], float kd[3], float integralLimit[3], float outputLimit[3]) {

    // [0] = roll, [1] = pitch, [2] = yaw
    PIDInit(&rateCtrl->rollRatePID,  kp[0], ki[0], kd[0], integralLimit[0], outputLimit[0]);
    PIDInit(&rateCtrl->pitchRatePID, kp[1], ki[1], kd[1], integralLimit[1], outputLimit[1]);
    PIDInit(&rateCtrl->yawRatePID,   kp[2], ki[2], kd[2], integralLimit[2], outputLimit[2]);

    for (int i = 0; i < 3; i++) {
        rateCtrl->ffGain[i] = 0.0f;
        rateCtrl->ffDerivGain[i] = 0.0f;
    }
    rateCtrl->ffCutoffHz = 0.0f;
    rateCtrlReset(rateCtrl);
}

void rateCtrlSetFeedforward(rateController *rateCtrl, const float ffGain[3], const float ffDerivGain[3], float ffCutoffHz) {
    for (int i = 0; i < 3; i++) {
        rateCtrl->ffGain[i] = ffGain[i];
        rateCtrl->ffDerivGain[i] = ffDerivGain[i];
    }
    rateCtrl->ffCutoffHz = ffCutoffHz;
}

void rateCtrlUpdate(rateController *rateCtrl, float setpoint[3], float measuredValue[3], float dt, float outputs[3]) {

    PIDController *pids[3] = {&rateCtrl->rollRatePID, &rateCtrl->pitchRatePID, &rateCtrl->yawRatePID};

    // Output moments: [0] = L (roll), [1] = M (pitch), [2] = N (yaw), normalised
    for (int i = 0; i < 3; i++) {
        outputs[i] = PIDUpdate(pids[i], setpoint[i], measuredValue[i], dt);
    }
    if (dt <= 0.0f) return;

    // Setpoint derivative, first-order low-pass because the sticks arrive in steps
    if (rateCtrl->ffFirstRun) {
        for (int i = 0; i < 3; i++) {
            rateCtrl->prevSetpoint[i] = setpoint[i];
            rateCtrl->ffDeriv[i] = 0.0f;
        }
        rateCtrl->ffFirstRun = false;
    } else {
        float alpha = 1.0f;
        if (rateCtrl->ffCutoffHz > 0.0f) {
            float rc = 1.0f / (twoPi * rateCtrl->ffCutoffHz);
            alpha = dt / (rc + dt);
        }
        float invDt = 1.0f / dt;
        for (int i = 0; i < 3; i++) {
            float raw = (setpoint[i] - rateCtrl->prevSetpoint[i]) * invDt;
            rateCtrl->ffDeriv[i] += alpha * (raw - rateCtrl->ffDeriv[i]);
            rateCtrl->prevSetpoint[i] = setpoint[i];
        }
    }

    for (int i = 0; i < 3; i++) {
        outputs[i] += rateCtrl->ffGain[i] * setpoint[i] + rateCtrl->ffDerivGain[i] * rateCtrl->ffDeriv[i];
        // PIDUpdate already clamped its own part; clamp the sum too
        float limit = pids[i]->outputLimit;
        if (limit > 0.0f) {
            outputs[i] = clipVals(outputs[i], -limit, limit);
        }
    }
}

void rateCtrlReset(rateController *rateCtrl) {
    PIDReset(&rateCtrl->rollRatePID);
    PIDReset(&rateCtrl->pitchRatePID);
    PIDReset(&rateCtrl->yawRatePID);
    for (int i = 0; i < 3; i++) {
        rateCtrl->prevSetpoint[i] = 0.0f;
        rateCtrl->ffDeriv[i] = 0.0f;
    }
    rateCtrl->ffFirstRun = true;
}
