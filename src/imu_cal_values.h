/*
 * imu_cal_values.h - accelerometer calibration constants.
 *
 * This default file means "not calibrated yet" (offset 0, scale 1).
 * Run laptop/imu_6pos_cal.py: it OVERWRITES this file with your
 * board's measured values. Copy the new file here and rebuild.
 */
#ifndef IMU_CAL_VALUES_H
#define IMU_CAL_VALUES_H

#define IMU_CAL_VALID        0

/* accel offset in g (subtract), per axis X Y Z */
#define IMU_ACC_OFF_X        0.0f
#define IMU_ACC_OFF_Y        0.0f
#define IMU_ACC_OFF_Z        0.0f

/* accel scale (divide), per axis X Y Z; ideal = 1.0 */
#define IMU_ACC_SCALE_X      1.0f
#define IMU_ACC_SCALE_Y      1.0f
#define IMU_ACC_SCALE_Z      1.0f

/* fallback gyro bias in raw LSB, used if the boot-time measurement
 * fails (e.g. the vehicle is moving when the board powers up)       */
#define IMU_GYRO_BIAS_X_LSB  0.0f
#define IMU_GYRO_BIAS_Y_LSB  0.0f
#define IMU_GYRO_BIAS_Z_LSB  0.0f

#endif
