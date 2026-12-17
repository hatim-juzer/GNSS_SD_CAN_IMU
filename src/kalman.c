/*
 * kalman.c - 2-state Kalman filter [angle, bias].
 *
 * State:   x = [angle; bias]
 * Model:   angle_k = angle_k-1 + dt*(gyro - bias),  bias_k = bias_k-1
 * Measure: z = angle from accelerometer
 */
#include "kalman.h"
#include "imu_math.h"

/* Starting tuning values - change them in Step 7 */
#define KF_Q_ANGLE   0.001f
#define KF_Q_BIAS    0.003f
#define KF_R_MEAS    0.03f

void kalman_init(kalman_t *k, float start_angle_deg)
{
    k->angle = start_angle_deg;   /* start at the accel angle, not 0 */
    k->bias  = 0.0f;              /* boot bias already subtracted     */
    k->P[0][0] = 0.0f; k->P[0][1] = 0.0f;
    k->P[1][0] = 0.0f; k->P[1][1] = 0.0f;
    k->Q_angle   = KF_Q_ANGLE;
    k->Q_bias    = KF_Q_BIAS;
    k->R_measure = KF_R_MEAS;
}

float kalman_step(kalman_t *k, float angle_acc_deg, float gyro_dps, float dt)
{
    /* ---------- PREDICT ---------- */
    float rate = gyro_dps - k->bias;
    k->angle += dt * rate;

    k->P[0][0] += dt * (dt * k->P[1][1] - k->P[0][1] - k->P[1][0] + k->Q_angle);
    k->P[0][1] -= dt * k->P[1][1];
    k->P[1][0] -= dt * k->P[1][1];
    k->P[1][1] += k->Q_bias * dt;

    /* ---------- UPDATE ---------- */
    float y  = angle_acc_deg - k->angle;      /* innovation */
    float S  = k->P[0][0] + k->R_measure;
    float K0 = k->P[0][0] / S;
    float K1 = k->P[1][0] / S;

    k->angle += K0 * y;
    k->bias  += K1 * y;                       /* online gyro calibration */

    float P00 = k->P[0][0];
    float P01 = k->P[0][1];
    k->P[0][0] -= K0 * P00;
    k->P[0][1] -= K0 * P01;
    k->P[1][0] -= K1 * P00;
    k->P[1][1] -= K1 * P01;

    return k->angle;
}

float kalman_adaptive_R(float acc_mag_g)
{
    float dev = imu_fabsf(acc_mag_g - 1.0f);
    if (dev < 0.05f) return KF_R_MEAS;   /* clean gravity: trust accel  */
    if (dev < 0.15f) return 1.0f;        /* doubtful                    */
    return 1000.0f;                      /* dynamic: run on gyro alone  */
}
