/*----------------------------------------------------------------------------
 * can_log.h - Log record + CSV line format.
 *
 * THIS IS THE ONLY FILE TO CHANGE IF THE DASHBOARD TEAM WANTS A DIFFERENT
 * FIELD LIST. The firmware and the SD test do not care what the line says.
 *
 * File layout written to the card (CANLOGnn.CSV):
 *
 *   #FMT,ICAN-SDLOG,1
 *   #DEV,S32K312,SELFTEST
 *   #SRC,RANDOM
 *   #FIELDS,seq,t_ms,can_id,ide,rtr,dlc,data,crc8
 *   1,10,0CF00400,1,0,8,11223344556677AA,3C
 *   2,20,18FEF100,1,0,8,00FF8821004B0000,9E
 *   ...
 *   #END,rows=200,crc32=1A2B3C4D
 *
 * Field meaning
 *   seq    decimal, 1..N, no gaps -> a gap means a lost write
 *   t_ms   decimal ms since boot (monotonic)
 *   can_id 8 hex digits, no 0x prefix (29-bit value when ide=1)
 *   ide    0 = 11-bit identifier, 1 = 29-bit identifier
 *   rtr    0 = data frame, 1 = remote frame
 *   dlc    0..8
 *   data   2*dlc hex digits, MSB-first byte order as received
 *   crc8   CRC-8 poly 0x07, init 0x00, no reflect, no final xor,
 *          computed over 13 raw bytes: id[4] big-endian, dlc[1], data[8]
 *          (data padded with 0x00 beyond dlc)
 *   crc32  standard CRC-32 (poly 0xEDB88320 reflected, init 0xFFFFFFFF,
 *          final xor 0xFFFFFFFF) over every byte of the file BEFORE the
 *          "#END" line. Lets the software team prove the file is intact.
 *--------------------------------------------------------------------------*/
#ifndef CAN_LOG_H
#define CAN_LOG_H

#include <stdint.h>

typedef struct {
    uint32_t seq;
    uint32_t t_ms;
    uint32_t can_id;
    uint8_t  ide;
    uint8_t  rtr;
    uint8_t  dlc;
    uint8_t  data[8];
} can_rec_t;

/* Pseudo-random generator (xorshift32) - deterministic for a given seed so a
 * run can be reproduced on the bench. */
void     rnd_seed(uint32_t seed);
uint32_t rnd_next(void);

/* Fill rec with a plausible random frame from the project's ID pool. */
void can_rec_random(can_rec_t *rec, uint32_t seq, uint32_t t_ms);

/* Format rec as one CSV line (with trailing \n). Returns length written. */
uint32_t can_rec_to_csv(const can_rec_t *rec, char *out, uint32_t out_sz);

/* CRCs */
uint8_t  crc8_07(const uint8_t *p, uint32_t n);
uint32_t crc32_init(void);
uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n);
uint32_t crc32_final(uint32_t crc);

/* Small number->string helpers (no printf/newlib dependency) */
uint32_t u32_to_dec(uint32_t v, char *out);
uint32_t u32_to_hex(uint32_t v, uint8_t digits, char *out);

#endif /* CAN_LOG_H */
