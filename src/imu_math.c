/*
 * imu_math.c - see imu_math.h
 */
#include <stdint.h>
#include "imu_math.h"

#define IMU_PI_F      3.14159265f
#define IMU_HALF_PI_F 1.57079633f

float imu_fabsf(float x)
{
    return (x < 0.0f) ? -x : x;
}

int imu_iround(float x)
{
    return (int)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
}

float imu_sqrtf(float x)
{
    union { float f; uint32_t i; } u;
    float y;

    if (x <= 0.0f) {
        return 0.0f;
    }
    u.f = x;
    u.i = 0x1FBD1DF5u + (u.i >> 1);          /* first guess, about 3 % off */
    y = u.f;
    y = 0.5f * (y + x / y);                  /* three Newton steps = full */
    y = 0.5f * (y + x / y);                  /* float accuracy            */
    y = 0.5f * (y + x / y);
    return y;
}

/* atan(x) for x in [0,1], Abramowitz-Stegun 4.4.49, error about 1e-5 rad */
static float atan_unit(float x)
{
    float x2 = x * x;
    return x * (0.9998660f + x2 * (-0.3302995f + x2 * (0.1801410f +
           x2 * (-0.0851330f + x2 * 0.0208351f))));
}

float imu_atan2f(float y, float x)
{
    float ax = imu_fabsf(x);
    float ay = imu_fabsf(y);
    float a;

    if ((ax == 0.0f) && (ay == 0.0f)) {
        return 0.0f;
    }
    if (ay <= ax) {
        a = atan_unit(ay / ax);
    } else {
        a = IMU_HALF_PI_F - atan_unit(ax / ay);
    }
    if (x < 0.0f) { a = IMU_PI_F - a; }
    if (y < 0.0f) { a = -a; }
    return a;
}
