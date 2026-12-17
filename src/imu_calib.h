/*
 * imu_calib.h - static calibration: gyro bias at boot + accel 6-position values.
 */
#ifndef IMU_CALIB_H
#define IMU_CALIB_H

#include "asm330.h"

typedef struct {
    float acc_off[3];     /* g          */
    float acc_scale[3];   /* unitless   */
    float gyro_bias[3];   /* raw LSB    */
} imu_cal_t;

/* Result of the gyro bias measurement */
typedef struct {
    float mean_lsb[3];
    float std_lsb[3];
    float acc_std_g;      /* movement check on accel magnitude */
    float temp_c;
} imu_gyro_cal_report_t;

#define IMU_CAL_OK         0
#define IMU_CAL_MOVED     -10
#define IMU_CAL_READ_ERR  -11

/* Load constants from imu_cal_values.h */
void imu_cal_load_defaults(imu_cal_t *cal);

/* Measure gyro bias. Board must be STILL. n_samples = 1000 (~10 s at 104 Hz).
 * On success writes cal->gyro_bias. On IMU_CAL_MOVED leaves it unchanged. */
int  imu_cal_gyro_bias(imu_cal_t *cal, int n_samples, imu_gyro_cal_report_t *rep);

/* raw -> calibrated accel [g] and gyro [dps] */
void imu_cal_apply(const imu_cal_t *cal, const asm330_raw_t *raw,
                   float acc_g[3], float gyro_dps[3]);

#endif
