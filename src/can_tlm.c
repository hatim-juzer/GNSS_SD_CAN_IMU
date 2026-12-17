/*
 * can_tlm.c - UART telemetry for the CAN -> SD logger (see can_tlm.h)
 *
 * Sends status lines over LPUART, 115200 baud, 8N1.
 * Wiring: board TX -> converter RX, board RX -> converter TX, GND -> GND.
 *
 * INDEPENDENCE FROM SPI / SD (see can_tlm.h):
 *   t_send() is the ONLY place that touches the UART. It:
 *     1. returns at once if telemetry is already switched off;
 *     2. uses a bounded timeout, so it can never block forever;
 *     3. counts failures and switches telemetry off for good after
 *        TLM_MAX_FAILS of them.
 *   Worst case cost of a dead UART = TLM_MAX_FAILS * TLM_TIMEOUT, once.
 *   After that every Tlm_* call is a single flag test.
 *
 * FlexCAN registers are read directly by address (base + offset), so this file
 * does not depend on IP_FLEXCAN_0 / INST_FLEXCAN_0 names.
 */
#include "can_tlm.h"
#include "Lpuart_Uart_Ip.h"
#include "Flexcan_Ip.h"            /* may provide IP_FLEXCAN_0_BASE (used if present) */

/* ---------------- ADJUST: names from your generated config ---------------- */
/* LPUART instance that owns the TX/RX pins you wired - Config Tools -> Pins  */
#define TLM_UART_INSTANCE  3U
/* Config name from generate/include/Lpuart_Uart_Ip_Sa_PBcfg.h (or _PBcfg.h)  */
#define TLM_UART_CONFIG    Lpuart_Uart_Ip_xHwConfigPB_3
/* SyncSend timeout. RTD counts this in microseconds, so 100000 = 100 ms.
   One $STAT line is ~130 bytes = ~11 ms at 115200 baud, so this is ~9x the
   time a HEALTHY send needs: generous enough never to trip on a good UART.  */
#define TLM_TIMEOUT        100000U
/* Consecutive UART failures after which telemetry switches itself off.
   Bounds the total cost of a dead UART to 3 * 100 ms = 300 ms, once.        */
#define TLM_MAX_FAILS      3U

/* FlexCAN0 base address: from the device header if defined, otherwise the
   S32K3xx memory-map value for FlexCAN_0 (verify in the reference manual)    */
#ifdef IP_FLEXCAN_0_BASE
  #define TLM_CAN_BASE     ((uint32_t)IP_FLEXCAN_0_BASE)
#else
  #define TLM_CAN_BASE     0x40304000UL
#endif
/* -------------------------------------------------------------------------- */

/* Read one 32-bit FlexCAN register at base + offset */
#define TLM_REG(off)       (*(volatile const uint32_t *)(TLM_CAN_BASE + (uint32_t)(off)))

/* FlexCAN register offsets (S32K3 reference manual, FlexCAN chapter) */
#define TLM_OFF_MCR        0x00U   /* module config: freeze / not-ready / disable  */
#define TLM_OFF_CTRL1      0x04U   /* listen-only, loopback, clock source          */
#define TLM_OFF_ECR        0x1CU   /* TX / RX error counters                       */
#define TLM_OFF_ESR1       0x20U   /* error flags and error state                  */
#define TLM_OFF_CBT        0x50U   /* bit timing (prescaler, segments)             */

extern volatile uint32_t g_msTick;

volatile uint8_t  g_tlmOk    = 0U;   /* 0 until Tlm_Init() runs; 0 again if it gives up */
volatile uint32_t g_tlmFails = 0U;

/* ------------------------------ text helpers ------------------------------ */
static char *t_dec(char *p, uint32_t v)
{
    char t[10]; uint8_t n = 0U;
    do { t[n++] = (char)('0' + (v % 10U)); v /= 10U; } while (v != 0U);
    while (n != 0U) { *p++ = t[--n]; }
    return p;
}

static char *t_sdec(char *p, int32_t v)
{
    if (v < 0) { *p++ = '-'; return t_dec(p, (uint32_t)(-v)); }
    return t_dec(p, (uint32_t)v);
}

static char *t_hex(char *p, uint32_t v, uint8_t digits)
{
    static const char H[] = "0123456789ABCDEF";
    for (int8_t i = (int8_t)(digits - 1U); i >= 0; i--) { *p++ = H[(v >> (4 * i)) & 0xFU]; }
    return p;
}

static char *t_str(char *p, const char *s)
{
    while (*s != '\0') { *p++ = *s++; }
    return p;
}

/* The ONLY function that touches the UART. Bounded, self-disabling. */
static void t_send(char *buf, char *end)
{
    if (g_tlmOk == 0U) { return; }          /* telemetry off -> cost is one test */

    *end++ = '\r'; *end++ = '\n';

    if (Lpuart_Uart_Ip_SyncSend(TLM_UART_INSTANCE, (const uint8_t *)buf,
                                (uint32_t)(end - buf), TLM_TIMEOUT) != 0)
    {
        g_tlmFails++;
        if (g_tlmFails >= TLM_MAX_FAILS)
        {
            g_tlmOk = 0U;                   /* give up: never block the SD path again */
        }
    }
    else
    {
        g_tlmFails = 0U;                    /* only CONSECUTIVE failures count */
    }
}

/* ------------------------------ public API -------------------------------- */
void Tlm_Init(void)
{
    Lpuart_Uart_Ip_Init(TLM_UART_INSTANCE, &TLM_UART_CONFIG);
    g_tlmFails = 0U;
    g_tlmOk    = 1U;                        /* allow sending from here on */
}

/* $BOOT,<ms>,<STAGE>,<code> */
void Tlm_Boot(const char *stage, int32_t code)
{
    char b[48]; char *p = b;
    if (g_tlmOk == 0U) { return; }
    p = t_str(p, "$BOOT,"); p = t_dec(p, g_msTick); *p++ = ',';
    p = t_str(p, stage);    *p++ = ',';
    p = t_sdec(p, code);
    t_send(b, p);
}

/* $RX,<ms>,<ID hex>,<dlc>,<data hex> */
void Tlm_Frame(uint32_t ts_ms, uint32_t id, uint8_t dlc, const uint8_t *data)
{
    char b[64]; char *p = b;
    if (g_tlmOk == 0U) { return; }
    p = t_str(p, "$RX,"); p = t_dec(p, ts_ms); *p++ = ',';
    p = t_hex(p, id, (id > 0x7FFU) ? 8U : 3U); *p++ = ',';
    p = t_dec(p, dlc); *p++ = ',';
    for (uint8_t i = 0U; (i < dlc) && (i < 8U); i++) { p = t_hex(p, data[i], 2U); }
    t_send(b, p);
}

/* $WR,<ms>,<bytes>,<FRESULT> */
void Tlm_Write(uint32_t bytes, int32_t fr)
{
    char b[40]; char *p = b;
    if (g_tlmOk == 0U) { return; }
    p = t_str(p, "$WR,"); p = t_dec(p, g_msTick); *p++ = ',';
    p = t_dec(p, bytes); *p++ = ',';
    p = t_sdec(p, fr);
    t_send(b, p);
}

/* $SYNC,<ms>,<FRESULT>,<file size> */
void Tlm_Sync(int32_t fr, uint32_t fsize)
{
    char b[40]; char *p = b;
    if (g_tlmOk == 0U) { return; }
    p = t_str(p, "$SYNC,"); p = t_dec(p, g_msTick); *p++ = ',';
    p = t_sdec(p, fr); *p++ = ',';
    p = t_dec(p, fsize);
    t_send(b, p);
}

/* $STAT,ms,cb,rx,lastEvt,rxEvtVal,head,tail,dropped,sdOk,sdFr,wlen,fsize,
         MCR,CTRL1,CBT,ESR1,ECR   (order must match can_sd_pipeline.py) */
void Tlm_Status(const Tlm_Status_t *s)
{
    char b[200]; char *p = b;
    if (g_tlmOk == 0U) { return; }
    p = t_str(p, "$STAT,"); p = t_dec(p, g_msTick);
    *p++ = ','; p = t_dec(p, s->cb);
    *p++ = ','; p = t_dec(p, s->rx);
    *p++ = ','; p = t_dec(p, s->lastEvt);
    *p++ = ','; p = t_dec(p, s->rxEvtVal);
    *p++ = ','; p = t_dec(p, s->head);
    *p++ = ','; p = t_dec(p, s->tail);
    *p++ = ','; p = t_dec(p, s->dropped);
    *p++ = ','; p = t_dec(p, s->sdOk);
    *p++ = ','; p = t_sdec(p, s->sdFr);
    *p++ = ','; p = t_dec(p, s->wlen);
    *p++ = ','; p = t_dec(p, s->fsize);
    /* FlexCAN0 registers, read live by address */
    *p++ = ','; p = t_hex(p, TLM_REG(TLM_OFF_MCR),   8U);
    *p++ = ','; p = t_hex(p, TLM_REG(TLM_OFF_CTRL1), 8U);
    *p++ = ','; p = t_hex(p, TLM_REG(TLM_OFF_CBT),   8U);
    *p++ = ','; p = t_hex(p, TLM_REG(TLM_OFF_ESR1),  8U);
    *p++ = ','; p = t_hex(p, TLM_REG(TLM_OFF_ECR),   8U);
    t_send(b, p);
}
