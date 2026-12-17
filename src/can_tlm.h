/*
 * can_tlm.h - UART telemetry for the CAN -> SD logger (read by can_sd_pipeline.py)
 *
 * INDEPENDENCE GUARANTEE
 * ----------------------
 * Telemetry is a pure observer. It can never stop, delay or break the
 * CAN -> ring buffer -> SPI -> SD card path:
 *   - every Tlm_* call returns immediately once telemetry is disabled;
 *   - telemetry disables ITSELF after TLM_MAX_FAILS consecutive UART failures,
 *     so a dead/miswired UART costs a bounded amount of time ONCE, never again;
 *   - Tlm_Init() is called AFTER SPI, CAN and SD are already up (see main.c),
 *     so UART trouble cannot prevent them from starting.
 * Watch g_tlmOk / g_tlmFails in the debugger to see whether it switched off.
 *
 * Line formats (ASCII, CR LF). Every line starts with '$':
 *   $BOOT,<ms>,<STAGE>,<code>            one per init step, code 0 = OK
 *   $RX,<ms>,<ID hex>,<dlc>,<data hex>   every frame taken out of the ring buffer
 *   $WR,<ms>,<bytes>,<FRESULT>           every f_write() of the 512 B buffer
 *   $SYNC,<ms>,<FRESULT>,<file size>     every f_sync()
 *   $STAT,<ms>,cb,rx,lastEvt,rxEvtVal,head,tail,dropped,sdOk,sdFr,wlen,fsize,
 *         MCR,CTRL1,CBT,ESR1,ECR        every 500 ms (registers in hex)
 */
#ifndef CAN_TLM_H
#define CAN_TLM_H

#include <stdint.h>

typedef struct {
    uint32_t cb, rx, lastEvt, rxEvtVal;
    uint32_t head, tail, dropped;
    uint32_t sdOk;
    int32_t  sdFr;
    uint32_t wlen, fsize;
} Tlm_Status_t;

/* Watch these two in the Expressions view:
 *   g_tlmOk    1 = telemetry still sending, 0 = it switched itself off
 *   g_tlmFails number of UART send failures seen so far                */
extern volatile uint8_t  g_tlmOk;
extern volatile uint32_t g_tlmFails;

void Tlm_Init(void);
void Tlm_Boot(const char *stage, int32_t code);
void Tlm_Frame(uint32_t ts_ms, uint32_t id, uint8_t dlc, const uint8_t *data);
void Tlm_Write(uint32_t bytes, int32_t fr);
void Tlm_Sync(int32_t fr, uint32_t fsize);
void Tlm_Status(const Tlm_Status_t *s);

#endif
