/*
 * imu_math.h - tiny replacements for sqrtf / atan2f / fabsf / lroundf so the
 * IMU code needs no libm and no stdio (your main.c uses neither).
 */
#ifndef IMU_MATH_H
#define IMU_MATH_H

float imu_sqrtf(float x);
float imu_atan2f(float y, float x);   /* radians, error < 0.001 degree */
float imu_fabsf(float x);
int   imu_iround(float x);            /* round half away from zero */

#endif
