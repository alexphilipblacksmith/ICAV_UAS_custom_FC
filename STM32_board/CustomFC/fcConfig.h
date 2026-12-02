#ifndef FCCONFIG_H
#define FCCONFIG_H

/* All the tuning numbers in one place (like config.py in the simulation).
 * Gains are first guesses - tune them with the drone tied down. */

/* ---- Startup ----
 * true:  normal start-up: ESC calibration check, gyro calibration (drone must be still),
 *        accel calibration / level trim stick check, attitude init retried until it works.
 * false: bench test. Skips all of those and goes straight to the control loop and PWM outputs.
 *        The gyro bias isn't removed, so set this back to true before flying. */
#define RUN_STARTUP_CALIBRATIONS true

/* ---- Tests (CustomFC/test) ----
 * RUN_TESTS=1 builds the selected bench test instead of flight startup/control.
 * Enable one test below. Keep props off for RUN_PWM_TEST: it reaches full throttle.
 * Values are 1/0 because these are used by #if. */
#define RUN_TESTS           0
#define RUN_PWM_TEST        0
#define RUN_IMU_SD_LOG_TEST 0
#if RUN_TESTS && ((RUN_PWM_TEST + RUN_IMU_SD_LOG_TEST) != 1)
#error "Enable exactly one test when RUN_TESTS is enabled"
#endif
#define PWM_TEST_MIN_US     1000
#define PWM_TEST_MAX_US     2000
#define PWM_TEST_STEP_US    100
#define PWM_TEST_HOLD_MS    5000
#define IMU_SD_LOG_RATE_HZ  100

/* ---- Loop ---- */
#define LOOP_RATE_HZ        500         // main control loop
#define DEBUG_RATE_DIVIDER  50          // status print every 50 loops (10 Hz)
#define SD_LOG_RATE_DIVIDER 5           // SD log every 5 loops (100 Hz)

/* ---- I2C addresses (7-bit) ---- */
#define MPU6050_ADDRESS     0x68

/* ---- Limits (same as the simulation) ---- */
#define MAX_TILT_DEG        20.0f       // max roll/pitch from the sticks
#define MAX_RATE_ROLL       3.0f        // [rad/s]
#define MAX_RATE_PITCH      3.0f
#define MAX_RATE_YAW        2.0f

/* ---- Attitude estimator (Mahony, gyro + accel) ---- */
#define ATT_EST_KP          1.0f        // accel correction [1/s]. ~1 s time constant averages out vibration
#define ATT_EST_KI          0.02f       // gyro bias learning. 0 turns it off
#define ATT_EST_BIAS_LIMIT  0.05f       // max learnt bias [rad/s] (~3 deg/s)
#define ATT_EST_ACCEL_GATE  0.15f       // only use the accel when |a| is within 15% of 1 g
#define ATT_EST_INIT_SAMPLES 200        // accel samples averaged for the starting attitude

/* ---- Attitude loop: angle error [rad] -> rate [rad/s] ---- */
#define ATT_KP_ROLL         6.0f
#define ATT_KP_PITCH        6.0f
#define ATT_KP_YAW          3.0f

/* ---- Rate loop: rate error [rad/s] -> normalised moment (see mixer.h) ---- */
#define RATE_KP_ROLL        0.08f
#define RATE_KI_ROLL        0.10f
#define RATE_KD_ROLL        0.001f
#define RATE_KP_PITCH       0.08f
#define RATE_KI_PITCH       0.10f
#define RATE_KD_PITCH       0.001f
#define RATE_KP_YAW         0.15f
#define RATE_KI_YAW         0.10f
#define RATE_KD_YAW         0.0f
#define RATE_I_LIMIT        0.5f        // integral clamp
#define RATE_OUT_LIMIT      0.5f        // max moment command

/* ---- Rate loop feedforward, added to the PID output. All 0 = off ----
 * Tune after the PIDs fly well. Raise until stick response is crisp, back off at overshoot.
 * RATE_FF_*   : moment per rad/s of setpoint. Mainly yaw (prop drag needs a steady moment)
 * RATE_FF_D_* : moment per rad/s^2 of setpoint change (M = I*alpha). Mainly roll/pitch */
#define RATE_FF_ROLL        0.0f
#define RATE_FF_PITCH       0.0f
#define RATE_FF_YAW         0.0f
#define RATE_FF_D_ROLL      0.0f
#define RATE_FF_D_PITCH     0.0f
#define RATE_FF_D_YAW       0.0f
#define RATE_FF_D_CUTOFF_HZ 20.0f       // smooths the stepped RC setpoint before differentiating

/* ---- Throttle ---- */
#define HOVER_THROTTLE      0.5f        // thrust at mid stick. Raise/lower once you know the hover point
#define LOW_THROTTLE        0.05f       // below this we assume we're on the ground (integrators reset)

/* ---- Tilt compensation (feedforward) ---- */
// Tilted by angle a, only cos(a) of the thrust holds the drone up, so thrust is divided by cos(a)
#define TILT_COMP_ENABLE    1           // 1 = on, 0 = off
#define TILT_COMP_MIN_COS   0.7f        // cap the boost at 1/0.7 = 1.43x (about 45 deg of tilt)

/* ---- Safety ---- */
#define ARM_MAX_THROTTLE    0.05f       // throttle must be down to arm
#define ARM_MAX_TILT_DEG    25.0f       // must be roughly level to arm
#define CRASH_TILT_DEG      70.0f       // disarm if tilted past this...
#define CRASH_TIME_S        0.5f        // ...for this long
#define FAILSAFE_HOLD_S     1.0f        // after link loss: level and hold throttle this long, then cut motors
#define IMU_FAIL_LIMIT      50          // disarm after this many failed IMU reads in a row (0.1 s)

#endif // FCCONFIG_H
