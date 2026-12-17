/*
 * asm330.c - minimal ASM330LHHX SPI driver.
 *
 * SPI frame: first byte = register address, bit7 = 1 for READ, 0 for WRITE.
 * With IF_INC = 1 (CTRL3_C bit2) a burst read auto-increments the address.
 */
#include "asm330.h"
#include "imu_port.h"

#define ASM330_MAX_BURST 16

int asm330_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7F), val };
    uint8_t rx[2];
    return imu_port_spi_xfer(tx, rx, 2) ? ASM330_ERR_SPI : ASM330_OK;
}

int asm330_read_regs(uint8_t reg, uint8_t *buf, uint16_t n)
{
    uint8_t tx[1 + ASM330_MAX_BURST] = {0};
    uint8_t rx[1 + ASM330_MAX_BURST];

    if (n == 0 || n > ASM330_MAX_BURST) return ASM330_ERR_SPI;
    tx[0] = (uint8_t)(reg | 0x80);                 /* read bit */
    if (imu_port_spi_xfer(tx, rx, (uint16_t)(n + 1))) return ASM330_ERR_SPI;
    for (uint16_t i = 0; i < n; i++) buf[i] = rx[i + 1];   /* rx[0] is junk */
    return ASM330_OK;
}

int asm330_read_whoami(uint8_t *id)
{
    return asm330_read_regs(ASM330_WHO_AM_I, id, 1);
}

int asm330_init(void)
{
    uint8_t v;

    imu_port_delay_ms(20);                          /* power-up boot time */

    /* 1. Is the SPI link working? */
    if (asm330_read_whoami(&v)) return ASM330_ERR_SPI;
    if (v != ASM330_WHO_AM_I_VAL) return ASM330_ERR_WHOAMI;

    /* 2. Software reset (CTRL3_C bit0), wait until the bit clears */
    if (asm330_write_reg(ASM330_CTRL3_C, 0x01)) return ASM330_ERR_SPI;
    for (int i = 0; ; i++) {
        imu_port_delay_ms(1);
        if (asm330_read_regs(ASM330_CTRL3_C, &v, 1)) return ASM330_ERR_SPI;
        if ((v & 0x01) == 0) break;
        if (i > 50) return ASM330_ERR_RESET;
    }

    /* 3. BDU = 1 (bit6), IF_INC = 1 (bit2) */
    if (asm330_write_reg(ASM330_CTRL3_C, 0x44)) return ASM330_ERR_SPI;

    /* 4. Hardware user offset OFF: we calibrate in firmware only,
     *    so the offset can never be subtracted twice.               */
    if (asm330_write_reg(ASM330_CTRL6_C, 0x00)) return ASM330_ERR_SPI;
    if (asm330_write_reg(ASM330_CTRL7_G, 0x00)) return ASM330_ERR_SPI;
    if (asm330_write_reg(ASM330_X_OFS_USR, 0x00)) return ASM330_ERR_SPI;
    if (asm330_write_reg(ASM330_Y_OFS_USR, 0x00)) return ASM330_ERR_SPI;
    if (asm330_write_reg(ASM330_Z_OFS_USR, 0x00)) return ASM330_ERR_SPI;

    /* 5. Turn on accel and gyro */
    if (asm330_write_reg(ASM330_CTRL1_XL, ASM330_CTRL1_XL_VAL)) return ASM330_ERR_SPI;
    if (asm330_write_reg(ASM330_CTRL2_G,  ASM330_CTRL2_G_VAL))  return ASM330_ERR_SPI;

    /* 6. Read back to prove the writes landed */
    if (asm330_read_regs(ASM330_CTRL1_XL, &v, 1) || v != ASM330_CTRL1_XL_VAL) return ASM330_ERR_VERIFY;
    if (asm330_read_regs(ASM330_CTRL2_G,  &v, 1) || v != ASM330_CTRL2_G_VAL)  return ASM330_ERR_VERIFY;

    /* 7. Let the filters settle and throw away the first samples */
    imu_port_delay_ms(100);
    for (int i = 0; i < 20; i++) {
        asm330_raw_t dummy;
        if (asm330_read_raw(&dummy)) return ASM330_ERR_TIMEOUT;
    }
    return ASM330_OK;
}

int asm330_read_raw(asm330_raw_t *out)
{
    uint8_t st, b[14];
    uint32_t tries = 0;

    /* wait until both accel (bit0) and gyro (bit1) have a new sample */
    do {
        if (asm330_read_regs(ASM330_STATUS_REG, &st, 1)) return ASM330_ERR_SPI;
        if (++tries > 200000UL) return ASM330_ERR_TIMEOUT;
    } while ((st & 0x03) != 0x03);

    /* 0x20..0x2D: TEMP_L TEMP_H, GX GY GZ, AX AY AZ (little endian) */
    if (asm330_read_regs(ASM330_OUT_TEMP_L, b, 14)) return ASM330_ERR_SPI;

    out->temp = (int16_t)((uint16_t)b[0]  | ((uint16_t)b[1]  << 8));
    for (int i = 0; i < 3; i++) {
        out->g[i] = (int16_t)((uint16_t)b[2 + 2*i] | ((uint16_t)b[3 + 2*i] << 8));
        out->a[i] = (int16_t)((uint16_t)b[8 + 2*i] | ((uint16_t)b[9 + 2*i] << 8));
    }
    return ASM330_OK;
}

float asm330_temp_c(int16_t raw)
{
    return 25.0f + (float)raw / 256.0f;
}
