/*
 * imu_port_s32k312.c - hardware layer for the IMU calibration firmware.
 *
 * Everything here is copied from your working main.c (v14):
 *   - IMU on LPSPI1, pins PTB14..PTB17, chip select = LPSPI1 PCS (hardware)
 *   - names IMU_SPI_INSTANCE / IMU_SPI_PHY_CONFIG / IMU_SPI_DEVICE as in main.c
 *   - LPSPI init: Lpspi_Ip_Init, polling mode, 8-bit frames, power-up wait
 *   - console = LPUART3, written through its registers like con_putc()
 */
#include "imu_port.h"

#include "Mcal.h"
#include "Lpspi_Ip.h"
#include "Lpspi_Ip_Sa_PBcfg.h"

/* ---- same defines as the IMU block of your main.c ---- */
#define IMU_SPI_INSTANCE    1u
#define IMU_SPI_PHY_CONFIG  (&Lpspi_Ip_PhyUnitConfig_SpiPhyUnit_0_Instance_1)
#define IMU_SPI_DEVICE      (&Lpspi_Ip_DeviceAttributes_SpiExternalDevice_0_Instance_1)
#define SPI_TIMEOUT         10000u

/* ---- same console registers as your main.c ---- */
#define LPUART3_BASE        0x40334000u
#define LPUART3_STAT        (*(volatile uint32 *)(LPUART3_BASE + 0x14u))
#define LPUART3_DATA        (*(volatile uint32 *)(LPUART3_BASE + 0x1Cu))
#define STAT_TDRE           (1u << 23)
#define TX_GUARD            2000000u

/* ~24 loop iterations per microsecond: your DELAY_1S is 24000000 */
#define LOOPS_PER_MS        24000u

/* watch these in the debugger Expressions tab */
volatile uint32_t g_imu_port_spi_ret   = 0xFFu;  /* last Lpspi_Ip_SyncTransmit, 0 = OK */
volatile uint32_t g_imu_port_init_ret  = 0xFFu;  /* Lpspi_Ip_Init */
volatile uint32_t g_imu_port_mode_ret  = 0xFFu;  /* Lpspi_Ip_UpdateTransferMode */
volatile uint32_t g_imu_port_frame_ret = 0xFFu;  /* Lpspi_Ip_UpdateFrameSize */

void imu_port_delay_ms(uint32_t ms)
{
    uint32_t i;
    volatile uint32_t j;
    for (i = 0u; i < ms; i++) {
        for (j = 0u; j < LOOPS_PER_MS; j++) { }
    }
}

void imu_port_hw_init(void)
{
    g_imu_port_init_ret  = (uint32_t)Lpspi_Ip_Init(IMU_SPI_PHY_CONFIG);
    g_imu_port_mode_ret  = (uint32_t)Lpspi_Ip_UpdateTransferMode(IMU_SPI_INSTANCE,
                                                                 LPSPI_IP_POLLING);
    g_imu_port_frame_ret = (uint32_t)Lpspi_Ip_UpdateFrameSize(IMU_SPI_DEVICE, 8u);
    imu_port_delay_ms(130u);        /* your delay(3000000u): let the IMU power up */
}

int imu_port_spi_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    g_imu_port_spi_ret = (uint32_t)Lpspi_Ip_SyncTransmit(IMU_SPI_DEVICE, tx, rx,
                                                         len, SPI_TIMEOUT);
    return (g_imu_port_spi_ret == (uint32_t)LPSPI_IP_STATUS_SUCCESS) ? 0 : -1;
}

void imu_port_uart_puts(const char *s)
{
    while (*s != '\0') {
        uint32_t guard = 0u;
        while (((LPUART3_STAT & STAT_TDRE) == 0u) && (guard < TX_GUARD)) {
            guard++;
        }
        LPUART3_DATA = (uint32)(uint8)*s;
        s++;
    }
}
