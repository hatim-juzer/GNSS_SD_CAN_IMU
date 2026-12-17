/*
 * imu_app.h - ties driver + calibration + Kalman together.
 *
 * Call imu_app_init() once after your clock/SPI/UART/GPIO init,
 * then imu_app_task() in your main loop.
 */
#ifndef IMU_APP_H
#define IMU_APP_H

/* Pick the mode, rebuild, flash:
 *   1 = WHO_AM_I test only           (Step 2)
 *   2 = RAW stream for 6-position    (Step 4)
 *   3 = gyro bias + calibrated data  (Step 5/6)
 *   4 = full: calibrated + Kalman    (Step 7)                       */
#ifndef IMU_APP_MODE
#define IMU_APP_MODE 2
#endif

int  imu_app_init(void);   /* 0 = OK, negative = error (also printed on UART) */
void imu_app_task(void);

#endif
