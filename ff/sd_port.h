/*----------------------------------------------------------------------------
 * sd_port.h - Board/driver coupling layer. THIS IS THE ONLY FILE THAT TOUCHES
 *             LPSPI2 / GPIO / UART. Everything else is portable.
 *
 * Target : NXP S32K312 (S32K312MINI-EVB), LPSPI2, RTD / bare-metal
 * Wiring (merged firmware, LPSPI1 is the IMU):
 *          SCK  = PTB29                -> HW-125 SCK
 *          SIN  = PTB2                 <- HW-125 MISO
 *          SOUT = PTB3                 -> HW-125 MOSI
 *          CS   = PTA15                -> HW-125 CS   (plain GPIO, NOT LPSPI2_PCS3)
 *--------------------------------------------------------------------------*/
#ifndef SD_PORT_H
#define SD_PORT_H

#include <stdint.h>

/* --- SPI ---------------------------------------------------------------- */

/* One-time LPSPI2 setup. Call once at start-up (main.c, after Lpspi_Ip_Init of LPSPI2). */
void sd_port_spi_init(void);

/* Drive CS low (level=0) / high (level=1). Must stay asserted across a
 * whole command+response+data-block sequence, which is why PCS3 is not used. */
void sd_port_cs(uint8_t level);

/* Full-duplex exchange of one byte. Returns the byte clocked in on SIN. */
uint8_t sd_port_xfer(uint8_t out);

/* Full-duplex exchange of n bytes. tx==0 -> send 0xFF filler.
 * rx==0 -> discard received bytes. */
void sd_port_xfer_block(const uint8_t *tx, uint8_t *rx, uint32_t n);

/* 0 = card-identification speed (MUST be 100..400 kHz)
 * 1 = data speed (1..20 MHz). Safe to make both the same for a first test. */
void sd_port_spi_speed(uint8_t fast);

/* --- misc --------------------------------------------------------------- */

void sd_port_delay_ms(uint32_t ms);

/* Free-running millisecond counter, only used for log timestamps.
 * May return a simple incrementing value if no timer is available. */
uint32_t sd_port_millis(void);

/* --- console (UART) ----------------------------------------------------- */

void sd_port_uart_write(const char *buf, uint32_t len);

#endif /* SD_PORT_H */
