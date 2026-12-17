/*
 * asm330.h - minimal ASM330LHHX driver (SPI) for calibration work.
 */
#ifndef ASM330_H
#define ASM330_H

#include <stdint.h>

/* ---------------- Registers ---------------- */
#define ASM330_WHO_AM_I      0x0F   /* reads 0x6B */
#define ASM330_CTRL1_XL      0x10   /* accel ODR + full scale */
#define ASM330_CTRL2_G       0x11   /* gyro ODR + full scale  */
#define ASM330_CTRL3_C       0x12   /* BDU, IF_INC, SW_RESET  */
#define ASM330_CTRL6_C       0x15   /* bit3 USR_OFF_W          */
#define ASM330_CTRL7_G       0x16   /* bit1 USR_OFF_ON_OUT     */
#define ASM330_STATUS_REG    0x1E   /* bit0 XLDA, bit1 GDA, bit2 TDA */
#define ASM330_OUT_TEMP_L    0x20   /* temp(2) gyro(6) accel(6) = 14 bytes */
#define ASM330_X_OFS_USR     0x73
#define ASM330_Y_OFS_USR     0x74
#define ASM330_Z_OFS_USR     0x75

#define ASM330_WHO_AM_I_VAL  0x6B

/* ---------------- Chosen configuration ----------------
 * CTRL1_XL = ODR_XL[7:4] | FS_XL[3:2] | LPF2_XL_EN[1]
 *   ODR 104 Hz = 0100
 *   FS: 00 = +-2 g (0.061 mg/LSB)   10 = +-4 g (0.122)
 *       11 = +-8 g (0.244)          01 = +-16 g (0.488)
 * CTRL2_G  = ODR_G[7:4] | FS_G[3:2] | FS_125[1] | FS_4000[0]
 *   ODR 104 Hz = 0100
 *   FS: 00 = +-250 dps (8.75 mdps/LSB)  01 = +-500 (17.5)
 *       10 = +-1000 (35)                11 = +-2000 (70)
 *
 * IMPORTANT: calibrate at the same full scale you will use in the vehicle.
 * If you change a value here, change the matching sensitivity too.     */
#define ASM330_CTRL1_XL_VAL     0x40        /* 104 Hz, +-2 g     */
#define ASM330_CTRL2_G_VAL      0x40        /* 104 Hz, +-250 dps */
#define ASM330_ACC_G_PER_LSB    0.000061f   /* g / LSB    */
#define ASM330_GYRO_DPS_PER_LSB 0.00875f    /* dps / LSB  */
#define ASM330_ODR_HZ           104.0f
#define ASM330_DT_S             (1.0f / ASM330_ODR_HZ)

/* ---------------- Data ---------------- */
typedef struct {
    int16_t temp;     /* 256 LSB / degC, 0 = 25 degC */
    int16_t g[3];     /* gyro  X Y Z raw */
    int16_t a[3];     /* accel X Y Z raw */
} asm330_raw_t;

/* Error codes */
#define ASM330_OK            0
#define ASM330_ERR_SPI      -1
#define ASM330_ERR_WHOAMI   -2
#define ASM330_ERR_RESET    -3
#define ASM330_ERR_VERIFY   -4
#define ASM330_ERR_TIMEOUT  -5

int   asm330_write_reg(uint8_t reg, uint8_t val);
int   asm330_read_regs(uint8_t reg, uint8_t *buf, uint16_t n);
int   asm330_read_whoami(uint8_t *id);
int   asm330_init(void);                    /* check, reset, configure */
int   asm330_read_raw(asm330_raw_t *out);   /* waits for new accel+gyro sample */
float asm330_temp_c(int16_t raw);

#endif
