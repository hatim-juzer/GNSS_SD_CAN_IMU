/*----------------------------------------------------------------------------
 * systick.c - 1 ms tick used by main.c and can_tlm.c
 * Provides: g_msTick, SysTick_Setup_1ms()
 *--------------------------------------------------------------------------*/
#include <stdint.h>

/* ARM Cortex-M SysTick registers (fixed addresses, no header needed) */
#define SYST_CSR  (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR  (*(volatile uint32_t *)0xE000E014u)
#define SYST_CVR  (*(volatile uint32_t *)0xE000E018u)

/* >>> set this to your actual core clock. S32K312 default is 120 MHz. */
#define CORE_CLK_HZ   120000000u

volatile uint32_t g_msTick = 0u;

void SysTick_Setup_1ms(void)
{
    SYST_CSR = 0u;                              /* stop */
    SYST_RVR = (CORE_CLK_HZ / 1000u) - 1u;      /* 1 ms reload */
    SYST_CVR = 0u;                              /* clear current */
    SYST_CSR = (1u << 2) | (1u << 1) | 1u;      /* core clk | IRQ | enable */
}

void SysTick_Handler(void)
{
    g_msTick++;
}
