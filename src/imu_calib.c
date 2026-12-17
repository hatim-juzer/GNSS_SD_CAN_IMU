/*
 * imu_calib.c - static calibration.
 */
#include "imu_calib.h"
#include "imu_math.h"
#include "imu_cal_values.h"

/* Stillness limits */
#define GYRO_STILL_STD_DPS   0.30f   /* per-axis std dev while "still"     */
#define ACC_STILL_STD_G      0.010f  /* std dev of |a| while "still" (10 mg) */

void imu_cal_load_defaults(imu_cal_t *cal)
{
    cal->acc_off[0]   = IMU_ACC_OFF_X;
    cal->acc_off[1]   = IMU_ACC_OFF_Y;
    cal->acc_off[2]   = IMU_ACC_OFF_Z;
    cal->acc_scale[0] = IMU_ACC_SCALE_X;
    cal->acc_scale[1] = IMU_ACC_SCALE_Y;
    cal->acc_scale[2] = IMU_ACC_SCALE_Z;
    cal->gyro_bias[0] = IMU_GYRO_BIAS_X_LSB;
    cal->gyro_bias[1] = IMU_GYRO_BIAS_Y_LSB;
    cal->gyro_bias[2] = IMU_GYRO_BIAS_Z_LSB;
}

int imu_cal_gyro_bias(imu_cal_t *cal, int n_samples, imu_gyro_cal_report_t *rep)
{
    /* Welford running mean / variance (numerically stable in float) */
    float mean[3] = {0}, m2[3] = {0};
    float amean = 0.0f, am2 = 0.0f, tsum = 0.0f;
    asm330_raw_t r;

    for (int n = 1; n <= n_samples; n++) {
        if (asm330_read_raw(&r)) return IMU_CAL_READ_ERR;

        for (int i = 0; i < 3; i++) {
            float x = (float)r.g[i];
            float d = x - mean[i];
            mean[i] += d / (float)n;
            m2[i]   += d * (x - mean[i]);
        }
        float ax = r.a[0] * ASM330_ACC_G_PER_LSB;
        float ay = r.a[1] * ASM330_ACC_G_PER_LSB;
        float az = r.a[2] * ASM330_ACC_G_PER_LSB;
        float am = imu_sqrtf(ax*ax + ay*ay + az*az);
        float d  = am - amean;
        amean += d / (float)n;
        am2   += d * (am - amean);
        tsum  += asm330_temp_c(r.temp);
    }

    float std_lim_lsb = GYRO_STILL_STD_DPS / ASM330_GYRO_DPS_PER_LSB;
    int moved = 0;
    for (int i = 0; i < 3; i++) {
        float sd = imu_sqrtf(m2[i] / (float)(n_samples - 1));
        if (rep) { rep->mean_lsb[i] = mean[i]; rep->std_lsb[i] = sd; }
        if (sd > std_lim_lsb) moved = 1;
    }
    float acc_sd = imu_sqrtf(am2 / (float)(n_samples - 1));
    if (rep) { rep->acc_std_g = acc_sd; rep->temp_c = tsum / (float)n_samples; }
    if (acc_sd > ACC_STILL_STD_G) moved = 1;

    if (moved) return IMU_CAL_MOVED;

    for (int i = 0; i < 3; i++) cal->gyro_bias[i] = mean[i];
    return IMU_CAL_OK;
}

void imu_cal_apply(const imu_cal_t *cal, const asm330_raw_t *raw,
                   float acc_g[3], float gyro_dps[3])
{
    for (int i = 0; i < 3; i++) {
        acc_g[i]    = ((float)raw->a[i] * ASM330_ACC_G_PER_LSB - cal->acc_off[i])
                      / cal->acc_scale[i];
        gyro_dps[i] = ((float)raw->g[i] - cal->gyro_bias[i]) * ASM330_GYRO_DPS_PER_LSB;
    }
}
