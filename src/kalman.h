/*
 * kalman.h - 2-state Kalman filter: [angle, gyro bias] for one tilt axis.
 * Use one instance for roll and one for pitch.
 */
#ifndef KALMAN_H
#define KALMAN_H

typedef struct {
    float angle;      /* deg  */
    float bias;       /* dps  - the online gyro bias estimate */
    float P[2][2];    /* covariance */
    float Q_angle;    /* process noise, angle */
    float Q_bias;     /* process noise, bias  */
    float R_measure;  /* accel angle noise    */
} kalman_t;

void  kalman_init(kalman_t *k, float start_angle_deg);
float kalman_step(kalman_t *k, float angle_acc_deg, float gyro_dps, float dt_s);

/* Raise R when the vehicle accelerates/brakes/turns (|a| != 1 g)
 * so the filter neither trusts the wrong accel angle nor learns a wrong bias. */
float kalman_adaptive_R(float acc_mag_g);

#endif
