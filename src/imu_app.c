/*
 * imu_app.c - application flow for calibration and Kalman output.
 *
 * UART output lines (115200 baud recommended), integers only so you do
 * not need float printf support:
 *
 *   Mode 2  R,<gx>,<gy>,<gz>,<ax>,<ay>,<az>,<temp_raw>          raw LSB, 104 Hz
 *   Mode 3  C,<ax_mg>,<ay_mg>,<az_mg>,<amag_mg>,<gx_mdps>,<gy_mdps>,<gz_mdps>   26 Hz
 *   Mode 4  K,<roll_mdeg>,<pitch_mdeg>,<roll_acc_mdeg>,<pitch_acc_mdeg>,
 *             <bias_x_mdps>,<bias_y_mdps>,<amag_mg>,<gz_mdps>                    26 Hz
 *   Status  #<text>
 */
#include <stdarg.h>

#include "imu_app.h"
#include "imu_port.h"
#include "asm330.h"
#include "imu_calib.h"
#include "imu_cal_values.h"
#include "kalman.h"
#include "imu_math.h"

#define RAD2DEG        57.2957795f
#define PRINT_DIVIDER  4            /* 104 Hz / 4 = 26 Hz on UART */
#define WARMUP_S       180          /* let the die temperature settle */

static imu_cal_t cal;
#if IMU_APP_MODE == 4
static kalman_t  kf_roll, kf_pitch;
#endif
#if IMU_APP_MODE >= 3
static unsigned  sample_count;
#endif
static char      line[160];

static void say(const char *s) { imu_port_uart_puts(s); }

/* Minimal printf: only %d (int) and %02X (value & 0xFF). No stdio needed. */
static void imu_fmt(char *out, int max, const char *fmt, ...)
{
    va_list ap;
    int n = 0;

    va_start(ap, fmt);
    while ((*fmt != '\0') && (n < (max - 1))) {
        if (*fmt != '%') {
            out[n++] = *fmt++;
        } else if (fmt[1] == 'd') {
            int v = va_arg(ap, int);
            unsigned u = (v < 0) ? (0u - (unsigned)v) : (unsigned)v;
            char t[11];
            int k = 0;
            if (v < 0) { out[n++] = '-'; }
            do { t[k++] = (char)('0' + (u % 10u)); u /= 10u; } while (u != 0u);
            while ((k > 0) && (n < (max - 1))) { out[n++] = t[--k]; }
            fmt += 2;
        } else if ((fmt[1] == '0') && (fmt[2] == '2') && (fmt[3] == 'X')) {
            unsigned v = va_arg(ap, unsigned) & 0xFFu;
            out[n++] = "0123456789ABCDEF"[v >> 4];
            if (n < (max - 1)) { out[n++] = "0123456789ABCDEF"[v & 0xFu]; }
            fmt += 4;
        } else {
            out[n++] = *fmt++;       /* '%%' or unknown: copy the % */
            if (*fmt == '%') { fmt++; }
        }
    }
    out[n] = '\0';
    va_end(ap);
}


#if IMU_APP_MODE >= 3
static int i32(float x) { return imu_iround(x); }
#endif

static void print_init_error(int e)
{
    uint8_t id = 0;
    switch (e) {
    case ASM330_ERR_SPI:     say("#ERR SPI transfer failed - check LPSPI0 init / pins\r\n"); break;
    case ASM330_ERR_WHOAMI:
        (void)asm330_read_whoami(&id);
        imu_fmt(line, sizeof line,
                 "#ERR WHO_AM_I=0x%02X, expected 0x6B. 0x00/0xFF = MISO dead, CS or SPI mode wrong\r\n", id);
        say(line); break;
    case ASM330_ERR_RESET:   say("#ERR software reset never finished\r\n"); break;
    case ASM330_ERR_VERIFY:  say("#ERR CTRL1_XL/CTRL2_G readback mismatch - MOSI or write path\r\n"); break;
    case ASM330_ERR_TIMEOUT: say("#ERR no new data (STATUS_REG) - sensor not running\r\n"); break;
    default:                 say("#ERR unknown\r\n"); break;
    }
}

#if IMU_APP_MODE == 4
static void accel_angles(const float a[3], float *roll, float *pitch)
{
    *roll  = imu_atan2f(a[1], a[2]) * RAD2DEG;
    *pitch = imu_atan2f(-a[0], imu_sqrtf(a[1]*a[1] + a[2]*a[2])) * RAD2DEG;
}
#endif

#if IMU_APP_MODE >= 3
static void boot_gyro_bias(void)
{
    imu_gyro_cal_report_t rep;
    say("#Gyro bias: keep the board STILL for 10 s...\r\n");

    for (int attempt = 1; attempt <= 3; attempt++) {
        int r = imu_cal_gyro_bias(&cal, 1000, &rep);
        imu_fmt(line, sizeof line,
                 "#try %d: mean=%d,%d,%d LSB  std=%d,%d,%d LSB  accstd=%d mg  T=%d C\r\n",
                 attempt,
                 i32(rep.mean_lsb[0]), i32(rep.mean_lsb[1]), i32(rep.mean_lsb[2]),
                 i32(rep.std_lsb[0]),  i32(rep.std_lsb[1]),  i32(rep.std_lsb[2]),
                 i32(rep.acc_std_g * 1000.0f), i32(rep.temp_c));
        say(line);
        if (r == IMU_CAL_OK) {
            imu_fmt(line, sizeof line,
                     "#Gyro bias OK: %d,%d,%d mdps\r\n",
                     i32(cal.gyro_bias[0] * ASM330_GYRO_DPS_PER_LSB * 1000.0f),
                     i32(cal.gyro_bias[1] * ASM330_GYRO_DPS_PER_LSB * 1000.0f),
                     i32(cal.gyro_bias[2] * ASM330_GYRO_DPS_PER_LSB * 1000.0f));
            say(line);
            return;
        }
        if (r == IMU_CAL_READ_ERR) { say("#ERR read failed during gyro cal\r\n"); return; }
        say("#Board moved - retrying\r\n");
    }
    say("#Gyro bias FAILED 3x - using fallback values from imu_cal_values.h\r\n");
}
#endif

int imu_app_init(void)
{
    say("\r\n#ASM330LHHX calibration app\r\n");

    int e = asm330_init();
    if (e) { print_init_error(e); return e; }
    say("#WHO_AM_I = 0x6B OK, sensor configured 104 Hz, +-2 g, +-250 dps\r\n");

    imu_cal_load_defaults(&cal);

#if IMU_APP_MODE == 1
    return 0;
#elif IMU_APP_MODE == 2
    say("#RAW stream mode - run imu_6pos_cal.py on the laptop\r\n");
    return 0;
#else
    if (!IMU_CAL_VALID)
        say("#WARNING accel not calibrated yet (imu_cal_values.h is default)\r\n");

    imu_fmt(line, sizeof line, "#Warm-up %d s...\r\n", WARMUP_S);
    say(line);
    imu_port_delay_ms(WARMUP_S * 1000UL);

    boot_gyro_bias();

  #if IMU_APP_MODE == 4
    {
        asm330_raw_t r; float a[3], g[3], ro, pi;
        if (asm330_read_raw(&r)) return ASM330_ERR_TIMEOUT;
        imu_cal_apply(&cal, &r, a, g);
        accel_angles(a, &ro, &pi);
        kalman_init(&kf_roll, ro);
        kalman_init(&kf_pitch, pi);
        say("#Kalman running\r\n");
    }
  #endif
    return 0;
#endif
}

void imu_app_task(void)
{
#if IMU_APP_MODE == 1
    uint8_t id = 0;
    (void)asm330_read_whoami(&id);
    imu_fmt(line, sizeof line, "#WHO_AM_I=0x%02X\r\n", id);
    say(line);
    imu_port_delay_ms(500);

#elif IMU_APP_MODE == 2
    asm330_raw_t r;
    if (asm330_read_raw(&r)) { say("#ERR read\r\n"); return; }
    imu_fmt(line, sizeof line, "R,%d,%d,%d,%d,%d,%d,%d\r\n",
             r.g[0], r.g[1], r.g[2], r.a[0], r.a[1], r.a[2], r.temp);
    say(line);

#else
    asm330_raw_t r;
    float a[3], g[3];
    if (asm330_read_raw(&r)) { say("#ERR read\r\n"); return; }
    imu_cal_apply(&cal, &r, a, g);
    float amag = imu_sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);

  #if IMU_APP_MODE == 3
    if ((++sample_count % PRINT_DIVIDER) == 0) {
        imu_fmt(line, sizeof line, "C,%d,%d,%d,%d,%d,%d,%d\r\n",
                 i32(a[0]*1000), i32(a[1]*1000), i32(a[2]*1000), i32(amag*1000),
                 i32(g[0]*1000), i32(g[1]*1000), i32(g[2]*1000));
        say(line);
    }
  #else  /* mode 4 */
    float roll_acc, pitch_acc;
    accel_angles(a, &roll_acc, &pitch_acc);

    float R = kalman_adaptive_R(amag);
    kf_roll.R_measure  = R;
    kf_pitch.R_measure = R;

    float roll  = kalman_step(&kf_roll,  roll_acc,  g[0], ASM330_DT_S);
    float pitch = kalman_step(&kf_pitch, pitch_acc, g[1], ASM330_DT_S);

    if ((++sample_count % PRINT_DIVIDER) == 0) {
        imu_fmt(line, sizeof line, "K,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
                 i32(roll*1000), i32(pitch*1000),
                 i32(roll_acc*1000), i32(pitch_acc*1000),
                 i32(kf_roll.bias*1000), i32(kf_pitch.bias*1000),
                 i32(amag*1000), i32(g[2]*1000));
        say(line);
    }
  #endif
#endif
}
