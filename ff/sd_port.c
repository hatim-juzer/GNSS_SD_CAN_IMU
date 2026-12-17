/*----------------------------------------------------------------------------
 * sd_port.c - S32K312 / LPSPI2 direct-register implementation (merged firmware).
 *
 * CHANGED for the GNSS + MQTT + IMU + CAN + SD firmware (main.c v13.x):
 *   - SPI instance LPSPI1 -> LPSPI2 (LPSPI1 is the IMU now). Only SD_SPI below changed;
 *     every register access uses SD_SPI.
 *   - CS PTB17 -> PTA15 (plain GPIO output, NOT LPSPI2_PCS3).
 *   Nothing else changed: same dividers, same 8-bit mode 0, same byte functions.
 *
 * Needs:
 *   - Clock_Ip_Init()        (LPSPI2 must be clocked - enable it in the Clocks tool)
 *   - Siul2_Port_Ip_Init()   (pins muxed: PTB29 LPSPI2_SCK, PTB2 LPSPI2_SIN,
 *                             PTB3 LPSPI2_SOUT, PTA15 = GPIO output, initial value high)
 *--------------------------------------------------------------------------*/
#include "sd_port.h"
#include "S32K312.h"          /* IP_LPSPI_2, IP_LPUART_3, IP_SIUL2 */
#include "Siul2_Dio_Ip.h"
#include "Siul2_Port_Ip_Defines.h"

/* SPI instance used for the SD card */
#define SD_SPI       IP_LPSPI_2

/* CS = PTA15 -> low half of port A (pins 0..15), index 15 (Siul2_Dio_Ip uses 0..15)
 * (the old PTB17 was PTB_H_HALF index 1, the same rule: pins 16..31 = H half) */
#define SD_CS_PORT   PTA_L_HALF
#define SD_CS_PIN    15u

/* Console: LPUART3, already initialised by your existing config */
#define SD_UART      IP_LPUART_3

/* SPI clock dividers.
 * SCK = fLPSPI2 / (2^PRESCALE * (SCKDIV + 2))
 * SLOW: 2^4 * 12 = /192   -> 80 MHz = 416 kHz, 40 MHz = 208 kHz  (SD needs <=400k)
 * FAST: 2^1 * 12 = /24    -> 80 MHz = 3.3 MHz, 40 MHz = 1.6 MHz  (always safe)
 */
#define PRESCALE_SLOW  4u
#define PRESCALE_FAST  1u
#define SCKDIV         10u

static uint32_t s_prescale = PRESCALE_SLOW;

/*--- SPI ------------------------------------------------------------------*/
static void spi_apply(void)
{
    SD_SPI->CR = 0u;                            /* disable to configure */
    SD_SPI->CFGR1 = LPSPI_CFGR1_MASTER(1u);     /* master, PCS unused */
    SD_SPI->FCR = 0u;                           /* watermarks = 0 */
    SD_SPI->CCR = LPSPI_CCR_SCKDIV(SCKDIV)
               | LPSPI_CCR_DBT(4u)
               | LPSPI_CCR_PCSSCK(4u)
               | LPSPI_CCR_SCKPCS(4u);
    SD_SPI->TCR = LPSPI_TCR_FRAMESZ(7u)         /* 8-bit frames */
               | LPSPI_TCR_PRESCALE(s_prescale);
                                               /* CPOL=0 CPHA=0 MSB first */
    SD_SPI->CR = LPSPI_CR_MEN(1u);              /* enable */
}

void sd_port_spi_init(void)
{
    s_prescale = PRESCALE_SLOW;
    spi_apply();
    sd_port_cs(1);
}

void sd_port_spi_speed(uint8_t fast)
{
    s_prescale = fast ? PRESCALE_FAST : PRESCALE_SLOW;
    spi_apply();
}

uint8_t sd_port_xfer(uint8_t out)
{
    SD_SPI->SR = 0x3F00u;                                       /* clear flags */
    while ((SD_SPI->SR & LPSPI_SR_TDF_MASK) == 0u) { }          /* Tx ready    */
    SD_SPI->TDR = out;
    while ((SD_SPI->SR & LPSPI_SR_RDF_MASK) == 0u) { }          /* Rx ready    */
    return (uint8_t)SD_SPI->RDR;
}

void sd_port_xfer_block(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    uint8_t d;
    while (n-- > 0u) {
        d = sd_port_xfer(tx ? *tx++ : 0xFFu);
        if (rx) *rx++ = d;
    }
}

/*--- CS -------------------------------------------------------------------*/
void sd_port_cs(uint8_t level)
{
    Siul2_Dio_Ip_WritePin(SD_CS_PORT, SD_CS_PIN,
                          (Siul2_Dio_Ip_PinsLevelType)(level ? 1u : 0u));
}

/*--- timing ---------------------------------------------------------------*/
#define NOPS_PER_MS  30000u
static volatile uint32_t s_ms;

void sd_port_delay_ms(uint32_t ms)
{
    while (ms-- > 0u) {
        volatile uint32_t i = NOPS_PER_MS;
        while (i-- > 0u) { __asm volatile ("nop"); }
        s_ms++;
    }
}

uint32_t sd_port_millis(void) { return ++s_ms; }

/*--- console --------------------------------------------------------------*/
void sd_port_uart_write(const char *buf, uint32_t len)
{
    while (len-- > 0u) {
        while ((SD_UART->STAT & LPUART_STAT_TDRE_MASK) == 0u) { }
        SD_UART->DATA = (uint8_t)*buf++;
    }
}
