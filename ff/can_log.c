/*----------------------------------------------------------------------------
 * can_log.c - record generation, CSV formatting, CRCs
 *--------------------------------------------------------------------------*/
#include "can_log.h"

/*--- RNG ------------------------------------------------------------------*/
static uint32_t s_rnd = 0x12345678u;

void rnd_seed(uint32_t seed) { s_rnd = seed ? seed : 0x12345678u; }

uint32_t rnd_next(void)
{
    uint32_t x = s_rnd;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    s_rnd = x;
    return x;
}

/*--- ID pool --------------------------------------------------------------
 * Representative of the frames the TCU sees. Edit freely - only affects what
 * the random data looks like, not the pipeline test itself.
 * ----------------------------------------------------------------------- */
typedef struct { uint32_t id; uint8_t ide; uint8_t dlc; } id_entry_t;

static const id_entry_t ID_POOL[] = {
    { 0x0CF00400u, 1u, 8u },   /* EEC1  - engine/motor speed      */
    { 0x18FEF100u, 1u, 8u },   /* CCVS  - vehicle speed           */
    { 0x18FEE000u, 1u, 8u },   /* VDHR  - odometer                */
    { 0x1806E5F4u, 1u, 8u },   /* BMS   - pack V / I / SOC        */
    { 0x18FF5000u, 1u, 8u },   /* proprietary - temps / faults    */
    { 0x00000100u, 0u, 8u },   /* std 11-bit - controller status   */
    { 0x00000101u, 0u, 4u },   /* std 11-bit - short frame         */
    { 0x00000200u, 0u, 2u }    /* std 11-bit - panic / IO bits     */
};
#define ID_POOL_N  (sizeof(ID_POOL)/sizeof(ID_POOL[0]))

void can_rec_random(can_rec_t *rec, uint32_t seq, uint32_t t_ms)
{
    uint32_t r = rnd_next();
    const id_entry_t *e = &ID_POOL[r % ID_POOL_N];
    uint8_t i;

    rec->seq    = seq;
    rec->t_ms   = t_ms;
    rec->can_id = e->id;
    rec->ide    = e->ide;
    rec->rtr    = 0u;
    rec->dlc    = e->dlc;

    for (i = 0; i < 8u; i++) {
        rec->data[i] = (i < e->dlc) ? (uint8_t)(rnd_next() >> 11) : 0x00u;
    }
}

/*--- number formatting ----------------------------------------------------*/
uint32_t u32_to_dec(uint32_t v, char *out)
{
    char tmp[10];
    uint32_t n = 0, i = 0;

    if (v == 0u) { out[0] = '0'; return 1u; }
    while (v > 0u) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0u) { out[i++] = tmp[--n]; }
    return i;
}

uint32_t u32_to_hex(uint32_t v, uint8_t digits, char *out)
{
    static const char HEX[] = "0123456789ABCDEF";
    uint8_t i;
    for (i = 0; i < digits; i++) {
        out[digits - 1u - i] = HEX[(v >> (4u * i)) & 0x0Fu];
    }
    return digits;
}

/*--- CRCs -----------------------------------------------------------------*/
uint8_t crc8_07(const uint8_t *p, uint32_t n)
{
    uint8_t crc = 0x00u;
    uint32_t i;
    uint8_t b;

    for (i = 0; i < n; i++) {
        crc ^= p[i];
        for (b = 0; b < 8u; b++) {
            crc = (crc & 0x80u) ? (uint8_t)((uint8_t)(crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

uint32_t crc32_init(void) { return 0xFFFFFFFFu; }

uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    uint32_t i;
    uint8_t b;
    for (i = 0; i < n; i++) {
        crc ^= p[i];
        for (b = 0; b < 8u; b++) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return crc;
}

uint32_t crc32_final(uint32_t crc) { return crc ^ 0xFFFFFFFFu; }

/*--- CSV line -------------------------------------------------------------*/
uint32_t can_rec_to_csv(const can_rec_t *rec, char *out, uint32_t out_sz)
{
    uint8_t raw[13];
    uint32_t p = 0;
    uint8_t i, c8;

    if (out_sz < 64u) return 0u;

    /* crc8 input: id big-endian, dlc, 8 data bytes */
    raw[0] = (uint8_t)(rec->can_id >> 24);
    raw[1] = (uint8_t)(rec->can_id >> 16);
    raw[2] = (uint8_t)(rec->can_id >> 8);
    raw[3] = (uint8_t)(rec->can_id);
    raw[4] = rec->dlc;
    for (i = 0; i < 8u; i++) raw[5u + i] = rec->data[i];
    c8 = crc8_07(raw, 13u);

    p += u32_to_dec(rec->seq,  out + p);  out[p++] = ',';
    p += u32_to_dec(rec->t_ms, out + p);  out[p++] = ',';
    p += u32_to_hex(rec->can_id, 8u, out + p); out[p++] = ',';
    out[p++] = (char)('0' + rec->ide);    out[p++] = ',';
    out[p++] = (char)('0' + rec->rtr);    out[p++] = ',';
    out[p++] = (char)('0' + rec->dlc);    out[p++] = ',';
    for (i = 0; i < rec->dlc; i++) p += u32_to_hex(rec->data[i], 2u, out + p);
    out[p++] = ',';
    p += u32_to_hex(c8, 2u, out + p);
    out[p++] = '\r';
    out[p++] = '\n';

    return p;
}
