/*----------------------------------------------------------------------------
 * sd_spi.c - MMC/SDC driver in SPI mode
 *
 * Single-block transfers only (CMD17/CMD24). Plenty for pipeline validation
 * and much easier to debug than CMD18/CMD25 streaming.
 *--------------------------------------------------------------------------*/
#include "sd_spi.h"
#include "sd_port.h"

/* SD/MMC command set */
#define CMD0    (0u)        /* GO_IDLE_STATE */
#define CMD1    (1u)        /* SEND_OP_COND (MMC) */
#define ACMD41  (41u|0x80u) /* SEND_OP_COND (SDC) */
#define CMD8    (8u)        /* SEND_IF_COND */
#define CMD9    (9u)        /* SEND_CSD */
#define CMD12   (12u)       /* STOP_TRANSMISSION */
#define CMD16   (16u)       /* SET_BLOCKLEN */
#define CMD17   (17u)       /* READ_SINGLE_BLOCK */
#define CMD24   (24u)       /* WRITE_BLOCK */
#define CMD55   (55u)       /* APP_CMD */
#define CMD58   (58u)       /* READ_OCR */

static uint8_t s_type;
static uint8_t s_r1;

uint8_t sd_type(void)    { return s_type; }
uint8_t sd_last_r1(void) { return s_r1; }

/*--------------------------------------------------------------------------*/
/* Low level helpers                                                        */
/*--------------------------------------------------------------------------*/

/* Wait until the card releases the DO line (returns 0xFF).
 * Each poll is one byte on the wire, so the wait self-scales with clock. */
static int wait_ready(uint32_t tries)
{
    uint8_t d;
    do {
        d = sd_port_xfer(0xFF);
        if (d == 0xFF) return 1;
    } while (--tries);
    return 0;
}

static void deselect(void)
{
    sd_port_cs(1);
    (void)sd_port_xfer(0xFF);   /* extra 8 clocks so the card releases DO */
}

static int select_card(void)
{
    sd_port_cs(0);
    (void)sd_port_xfer(0xFF);
    if (wait_ready(100000u)) return 1;
    deselect();
    return 0;
}

/* Send a command, return the R1 response byte (0xFF = no response) */
static uint8_t send_cmd(uint8_t cmd, uint32_t arg)
{
    uint8_t n, res;

    if (cmd & 0x80u) {              /* ACMDxx = CMD55 + CMDxx */
        cmd &= 0x7Fu;
        res = send_cmd(CMD55, 0);
        if (res > 1u) return res;
    }

    if (cmd != CMD12) {             /* CMD12 must not re-select */
        deselect();
        if (!select_card()) return 0xFF;
    }

    (void)sd_port_xfer(0x40u | cmd);
    (void)sd_port_xfer((uint8_t)(arg >> 24));
    (void)sd_port_xfer((uint8_t)(arg >> 16));
    (void)sd_port_xfer((uint8_t)(arg >> 8));
    (void)sd_port_xfer((uint8_t)arg);

    n = 0x01u;                      /* dummy CRC + stop bit */
    if (cmd == CMD0) n = 0x95u;     /* valid CRC for CMD0(0)      */
    if (cmd == CMD8) n = 0x87u;     /* valid CRC for CMD8(0x1AA)  */
    (void)sd_port_xfer(n);

    if (cmd == CMD12) (void)sd_port_xfer(0xFF);  /* discard stuff byte */

    n = 10u;                        /* response comes within 8 bytes */
    do {
        res = sd_port_xfer(0xFF);
    } while ((res & 0x80u) && --n);

    s_r1 = res;
    return res;
}

/* Receive one 512-byte data block (token 0xFE + data + 2 CRC bytes) */
static int rcvr_datablock(uint8_t *buf, uint32_t len)
{
    uint8_t token;
    uint32_t tries = 200000u;       /* ~200 ms worth of polls */

    do {
        token = sd_port_xfer(0xFF);
    } while (token == 0xFFu && --tries);

    if (token != 0xFEu) return 0;   /* timeout or error token */

    sd_port_xfer_block(0, buf, len);
    (void)sd_port_xfer(0xFF);       /* discard CRC */
    (void)sd_port_xfer(0xFF);
    return 1;
}

/* Send one 512-byte data block. token 0xFE = single block write */
static int xmit_datablock(const uint8_t *buf, uint8_t token)
{
    uint8_t resp;

    if (!wait_ready(100000u)) return 0;

    (void)sd_port_xfer(token);
    if (token == 0xFDu) return 1;   /* StopTran token, no data */

    sd_port_xfer_block(buf, 0, 512u);
    (void)sd_port_xfer(0xFF);       /* dummy CRC */
    (void)sd_port_xfer(0xFF);

    resp = sd_port_xfer(0xFF);      /* data response token */
    if ((resp & 0x1Fu) != 0x05u) return 0;  /* 0x05=accepted 0x0B=CRC 0x0D=write err */

    if (!wait_ready(200000u)) return 0;     /* wait out the programming time */
    return 1;
}

/*--------------------------------------------------------------------------*/
/* Public API                                                              */
/*--------------------------------------------------------------------------*/

sd_err_t sd_init(void)
{
    uint8_t n, ocr[4], ty = 0;
    uint32_t tries;

    s_type = 0;
    sd_port_spi_speed(0);               /* 400 kHz for identification */

    /* >=74 idle clocks with CS high so the card enters SPI mode */
    sd_port_cs(1);
    sd_port_xfer_block(0, 0, 16u);      /* 128 clocks */

    if (send_cmd(CMD0, 0) != 1u) { deselect(); return SD_ERR_CMD0; }

    if (send_cmd(CMD8, 0x1AAu) == 1u) {         /* --- SD v2+ --- */
        for (n = 0; n < 4u; n++) ocr[n] = sd_port_xfer(0xFF);
        if (ocr[2] != 0x01u || ocr[3] != 0xAAu) { deselect(); return SD_ERR_CMD8; }

        tries = 2000u;                          /* up to ~2 s */
        do {
            if (send_cmd(ACMD41, 0x40000000u) == 0u) break;  /* HCS = 1 */
            sd_port_delay_ms(1u);
        } while (--tries);
        if (tries == 0u) { deselect(); return SD_ERR_ACMD41; }

        if (send_cmd(CMD58, 0) != 0u) { deselect(); return SD_ERR_CMD58; }
        for (n = 0; n < 4u; n++) ocr[n] = sd_port_xfer(0xFF);
        ty = (ocr[0] & 0x40u) ? (CT_SD2 | CT_BLOCK) : CT_SD2;   /* CCS bit30 */

    } else {                                    /* --- SD v1 / MMC --- */
        uint8_t cmd;
        if (send_cmd(ACMD41, 0) <= 1u) { ty = CT_SD1; cmd = (uint8_t)ACMD41; }
        else                           { ty = CT_MMC; cmd = CMD1; }

        tries = 2000u;
        do {
            if (send_cmd(cmd, 0) == 0u) break;
            sd_port_delay_ms(1u);
        } while (--tries);
        if (tries == 0u) { deselect(); return (ty == CT_MMC) ? SD_ERR_CMD1 : SD_ERR_ACMD41; }

        if (send_cmd(CMD16, 512u) != 0u) { deselect(); return SD_ERR_CMD16; }
    }

    s_type = ty;
    deselect();
    sd_port_spi_speed(1);               /* switch to data speed */
    return SD_OK;
}

int sd_read(uint8_t *buf, uint32_t lba, uint32_t count)
{
    if (s_type == 0 || count == 0u) return 0;
    if (!(s_type & CT_BLOCK)) lba *= 512u;      /* byte addressing */

    while (count--) {
        if (send_cmd(CMD17, lba) != 0u) { deselect(); return 0; }
        if (!rcvr_datablock(buf, 512u)) { deselect(); return 0; }
        buf += 512;
        lba += (s_type & CT_BLOCK) ? 1u : 512u;
    }
    deselect();
    return 1;
}

int sd_write(const uint8_t *buf, uint32_t lba, uint32_t count)
{
    if (s_type == 0 || count == 0u) return 0;
    if (!(s_type & CT_BLOCK)) lba *= 512u;

    while (count--) {
        if (send_cmd(CMD24, lba) != 0u)      { deselect(); return 0; }
        if (!xmit_datablock(buf, 0xFEu))     { deselect(); return 0; }
        buf += 512;
        lba += (s_type & CT_BLOCK) ? 1u : 512u;
    }
    deselect();
    return 1;
}

int sd_sync(void)
{
    int ok;
    if (s_type == 0) return 0;
    ok = select_card();
    deselect();
    return ok;
}

int sd_sector_count(uint32_t *out)
{
    uint8_t csd[16];
    uint32_t cs;

    if (s_type == 0 || out == 0) return 0;
    if (send_cmd(CMD9, 0) != 0u || !rcvr_datablock(csd, 16u)) { deselect(); return 0; }
    deselect();

    if ((csd[0] >> 6) == 1u) {              /* CSD v2.0 (SDHC/SDXC) */
        cs = ((uint32_t)(csd[7] & 0x3Fu) << 16) | ((uint32_t)csd[8] << 8) | csd[9];
        *out = (cs + 1u) << 10;             /* (C_SIZE+1) * 512 KB / 512 B */
    } else {                                /* CSD v1.0 */
        uint8_t n = (uint8_t)((csd[5] & 0x0Fu) + ((csd[10] & 0x80u) >> 7)
                              + ((csd[9] & 0x03u) << 1) + 2u);
        cs = (uint32_t)((csd[8] >> 6) | ((uint32_t)csd[7] << 2)
                        | ((uint32_t)(csd[6] & 0x03u) << 10)) + 1u;
        *out = cs << (n - 9u);
    }
    return 1;
}
