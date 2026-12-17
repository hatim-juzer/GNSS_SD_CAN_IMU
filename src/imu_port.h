/*
 * imu_port.h - the hardware layer. Everything else (asm330.c, imu_calib.c,
 * kalman.c, imu_app.c) is plain C and calls only these functions.
 */
#ifndef IMU_PORT_H
#define IMU_PORT_H

#include <stdint.h>

/* Start LPSPI1 for the IMU exactly like the IMU code in your main.c:
 * Lpspi_Ip_Init, polling mode, 8-bit frames, then wait for IMU power-up.
 * Call once after Clock_Ip_Init, OsIf_Init and Siul2_Port_Ip_Init. */
void imu_port_hw_init(void);

/* Full-duplex SPI transfer of len bytes. The chip select is driven by the
 * LPSPI1 PCS pin (hardware), exactly as in your main.c, so there is no GPIO
 * chip select here. Returns 0 on success, non-zero on error. */
int  imu_port_spi_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len);

/* Blocking delay in milliseconds (busy loop, same speed as your delay_loop). */
void imu_port_delay_ms(uint32_t ms);

/* Send a zero-terminated string out of LPUART3 (USB-UART TTL to the laptop). */
void imu_port_uart_puts(const char *s);

#endif
