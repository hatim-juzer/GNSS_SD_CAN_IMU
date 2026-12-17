/*
 * main_imu.c - IMU calibration firmware (ASM330LHHX on LPSPI1)
 *
 * Build THIS file instead of main.c: exclude main.c from the build while
 * calibrating (only one main() can be built).
 *
 * Every name below is copied from your working main.c (v14), so nothing needs
 * to be filled in:
 *   - clock / OsIf / pin init, exactly as in main.c
 *   - LPUART3 = USB-UART console to the laptop (LPUART2 / SIM7600 not used)
 *   - IMU on LPSPI1 (PTB14..PTB17), chip select by the LPSPI1 PCS pin
 *
 * What it does is chosen in imu_app.h -> IMU_APP_MODE:
 *   1 = WHO_AM_I test    2 = raw stream for imu_6pos_cal.py
 *   3 = calibrated data  4 = Kalman roll / pitch
 */
#include <stdint.h>
#include "Mcal.h"
#include "Clock_Ip.h"
#include "Clock_Ip_Cfg.h"
#include "OsIf.h"
#include "Siul2_Port_Ip.h"
#include "Siul2_Port_Ip_Cfg.h"
#include "Lpspi_Ip.h"
#include "Lpspi_Ip_Sa_PBcfg.h"
#include "Lpuart_Uart_Ip.h"
#include "Lpuart_Uart_Ip_Types.h"
#include "Flexcan_Ip.h"

#include "imu_app.h"
#include "imu_port.h"

/* ---- names from your main.c ---- */
#define PORT_PIN_COUNT   NUM_OF_CONFIGURED_PINS_PortContainer_0_BOARD_InitPeripherals
#define PORT_PIN_CONFIG  g_pin_mux_InitConfigArr_PortContainer_0_BOARD_InitPeripherals

#define CONSOLE_INSTANCE 3u
#define LPUART3_BASE     0x40334000u
#define LPUART3_CTRL     (*(volatile uint32 *)(LPUART3_BASE + 0x18u))
#define CTRL_TE          (1u << 19)

/* Your generated CAN config (FlexCAN_Ip_Sa_PBcfg.c) points at CanCallback, which
 * is defined in main.c. main.c is not built here, so an empty one is needed to
 * link. The CAN controller is never started by this firmware.               */
void CanCallback(uint8_t instance,
                 Flexcan_Ip_EventType eventType,
                 uint32_t buffIdx,
                 const Flexcan_Ip_StateType *state)
{
    (void)instance;
    (void)eventType;
    (void)buffIdx;
    (void)state;
}

int main(void)
{
    /* 1. Clock + OsIf (OsIf is needed by the LPSPI sync driver's timeout) */
    Clock_Ip_Init(&Clock_Ip_aClockConfig[0]);
    OsIf_Init(NULL_PTR);

    /* 2. Pins: LPUART3 pins + LPSPI1 pins PTB14..PTB17 */
    Siul2_Port_Ip_Init(PORT_PIN_COUNT, PORT_PIN_CONFIG);

    /* 3. Console UART to the laptop (transmit only) */
    Lpuart_Uart_Ip_Init(CONSOLE_INSTANCE, &Lpuart_Uart_Ip_xHwConfigPB_3);
    LPUART3_CTRL |= CTRL_TE;

    imu_port_uart_puts("\r\n#=== IMU CALIBRATION FIRMWARE ===\r\n");

    /* 4. LPSPI1 for the IMU: init, polling, 8-bit frames, power-up wait */
    imu_port_hw_init();

    /* 5. Sensor check + configuration (prints the reason if it fails) */
    if (imu_app_init() != 0) {
        for (;;) {
            imu_port_delay_ms(2000u);
            imu_port_uart_puts("#retrying init...\r\n");
            if (imu_app_init() == 0) { break; }
        }
    }

    for (;;) {
        imu_app_task();
    }
}
