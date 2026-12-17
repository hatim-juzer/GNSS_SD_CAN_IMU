/*----------------------------------------------------------------------------
 * sd_spi.h - MMC/SDC driver in SPI mode (card-protocol layer)
 *--------------------------------------------------------------------------*/
#ifndef SD_SPI_H
#define SD_SPI_H

#include <stdint.h>

/* Card type flags returned by sd_type() */
#define CT_MMC    0x01u   /* MMC v3            */
#define CT_SD1    0x02u   /* SD v1             */
#define CT_SD2    0x04u   /* SD v2+            */
#define CT_BLOCK  0x08u   /* block addressing (SDHC/SDXC) */

/* sd_init() result codes - printed by the test so you know WHERE it failed */
typedef enum {
    SD_OK = 0,
    SD_ERR_CMD0,      /* no response to GO_IDLE_STATE  -> wiring / power / CS */
    SD_ERR_CMD8,      /* bad voltage-range response                           */
    SD_ERR_ACMD41,    /* card never left idle          -> power / bad card    */
    SD_ERR_CMD58,     /* OCR read failed                                      */
    SD_ERR_CMD16,     /* block length set failed (SDv1/MMC)                   */
    SD_ERR_CMD1       /* MMC init failed                                      */
} sd_err_t;

sd_err_t sd_init(void);
uint8_t  sd_type(void);                 /* CT_* bitmask, 0 = not initialised */
int      sd_read(uint8_t *buf, uint32_t lba, uint32_t count);   /* 1 = ok */
int      sd_write(const uint8_t *buf, uint32_t lba, uint32_t count);
int      sd_sync(void);                 /* wait until card not busy */
int      sd_sector_count(uint32_t *out);/* capacity in 512-byte sectors */
uint8_t  sd_last_r1(void);              /* last R1 byte, for diagnostics */

#endif /* SD_SPI_H */
