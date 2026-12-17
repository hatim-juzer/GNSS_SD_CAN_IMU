/*----------------------------------------------------------------------------
 * diskio.c - FatFs <-> sd_spi glue. Single physical drive (pdrv 0).
 *--------------------------------------------------------------------------*/
#include "ff.h"
#include "diskio.h"
#include "sd_spi.h"

#define DEV_SD  0

DSTATUS disk_status (BYTE pdrv)
{
    if (pdrv != DEV_SD) return STA_NOINIT;
    return (sd_type() == 0) ? STA_NOINIT : 0;
}

DSTATUS disk_initialize (BYTE pdrv)
{
    if (pdrv != DEV_SD) return STA_NOINIT;
    if (sd_type() != 0) return 0;               /* already up */
    return (sd_init() == SD_OK) ? 0 : STA_NOINIT;
}

DRESULT disk_read (BYTE pdrv, BYTE* buff, LBA_t sector, UINT count)
{
    if (pdrv != DEV_SD) return RES_PARERR;
    if (sd_type() == 0) return RES_NOTRDY;
    return sd_read(buff, (uint32_t)sector, count) ? RES_OK : RES_ERROR;
}

DRESULT disk_write (BYTE pdrv, const BYTE* buff, LBA_t sector, UINT count)
{
    if (pdrv != DEV_SD) return RES_PARERR;
    if (sd_type() == 0) return RES_NOTRDY;
    return sd_write(buff, (uint32_t)sector, count) ? RES_OK : RES_ERROR;
}

DRESULT disk_ioctl (BYTE pdrv, BYTE cmd, void* buff)
{
    uint32_t n;

    if (pdrv != DEV_SD) return RES_PARERR;
    if (sd_type() == 0) return RES_NOTRDY;

    switch (cmd) {
    case CTRL_SYNC:
        return sd_sync() ? RES_OK : RES_ERROR;

    case GET_SECTOR_COUNT:
        if (!sd_sector_count(&n)) return RES_ERROR;
        *(LBA_t*)buff = (LBA_t)n;
        return RES_OK;

    case GET_SECTOR_SIZE:
        *(WORD*)buff = 512;
        return RES_OK;

    case GET_BLOCK_SIZE:
        *(DWORD*)buff = 1;
        return RES_OK;

    default:
        return RES_PARERR;
    }
}
