/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    user_diskio.c
  * @brief   SPI microSD disk I/O for FatFS (blocking, 512-byte sectors).
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "bsp.h"
#include "ff_gen_drv.h"
#include <string.h>

#define SD_CS_LOW()   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET)
#define SD_CS_HIGH()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET)

static volatile DSTATUS Stat = STA_NOINIT;
static uint32_t s_sectors;
static bool s_block_addressed;

static uint8_t spi_x(uint8_t out)
{
    uint8_t in = 0xFF;
    (void)HAL_SPI_TransmitReceive(&hspi2, &out, &in, 1, 100);
    return in;
}

static int sd_wait_ready(uint32_t timeout_ms)
{
    uint32_t t = HAL_GetTick();
    while (spi_x(0xFF) != 0xFFU) {
        if ((HAL_GetTick() - t) > timeout_ms) {
            return 1;
        }
    }
    return 0;
}

static uint8_t sd_cmd(uint8_t cmd, uint32_t arg, uint8_t crc)
{
    uint8_t r;
    uint8_t i;

    SD_CS_LOW();
    (void)spi_x(0xFF);
    (void)spi_x((uint8_t)(0x40U | cmd));
    (void)spi_x((uint8_t)(arg >> 24));
    (void)spi_x((uint8_t)(arg >> 16));
    (void)spi_x((uint8_t)(arg >> 8));
    (void)spi_x((uint8_t)arg);
    (void)spi_x(crc);

    r = 0xFF;
    for (i = 0; i < 8U; i++) {
        r = spi_x(0xFF);
        if (r != 0xFFU) {
            break;
        }
    }
    return r;
}

static bool sd_wait_token(uint8_t token, uint32_t timeout_ms)
{
    uint32_t t = HAL_GetTick();
    uint8_t r;
    while ((r = spi_x(0xFF)) == 0xFFU) {
        if ((HAL_GetTick() - t) > timeout_ms) {
            return false;
        }
    }
    return r == token;
}

static int sd_read_csd(void)
{
    uint8_t csd[16];
    uint8_t r;
    uint8_t i;
    uint32_t c_size;
    uint32_t c_size_mult;
    uint32_t blocknr;

    r = sd_cmd(9, 0, 0x01);
    if (r != 0x00U) {
        SD_CS_HIGH();
        return 1;
    }
    if (!sd_wait_token(0xFE, 100)) {
        SD_CS_HIGH();
        return 1;
    }
    for (i = 0; i < 16U; i++) {
        csd[i] = spi_x(0xFF);
    }
    (void)spi_x(0xFF);
    (void)spi_x(0xFF);
    SD_CS_HIGH();

    if ((csd[0] >> 6) == 1U) { /* CSD v2.0 */
        c_size = ((uint32_t)(csd[7] & 0x3FU) << 16)
               | ((uint32_t)csd[8] << 8)
               | (uint32_t)csd[9];
        s_sectors = (c_size + 1U) * 1024U;
    } else {
        c_size = ((uint32_t)(csd[6] & 0x03U) << 10)
               | ((uint32_t)csd[7] << 2)
               | ((uint32_t)csd[8] >> 6);
        c_size_mult = ((uint32_t)(csd[9] & 0x03U) << 1)
                    | ((uint32_t)csd[10] >> 7);
        blocknr = (c_size + 1U) << (c_size_mult + 2U);
        s_sectors = blocknr;
    }
    return 0;
}

static int sd_init(void)
{
    uint8_t r;
    uint8_t i;
    uint8_t ocr[4];
    uint32_t t;

    s_block_addressed = false;
    s_sectors = 0;
    BSP_SdSpiSpeed(false);
    SD_CS_HIGH();
    for (i = 0; i < 10U; i++) {
        (void)spi_x(0xFF);
    }

    r = sd_cmd(0, 0, 0x95);
    SD_CS_HIGH();
    (void)spi_x(0xFF);
    if (r != 0x01U) {
        return 1;
    }

    r = sd_cmd(8, 0x1AA, 0x87);
    if (r == 0x01U) {
        for (i = 0; i < 4U; i++) {
            ocr[i] = spi_x(0xFF);
        }
        SD_CS_HIGH();
        if (ocr[2] != 0x01U || ocr[3] != 0xAAU) {
            return 2;
        }
    } else if (r == 0x05U) {
        SD_CS_HIGH();
    } else {
        SD_CS_HIGH();
        return 3;
    }
    (void)spi_x(0xFF);

    t = HAL_GetTick();
    do {
        r = sd_cmd(55, 0, 0x01);
        SD_CS_HIGH();
        (void)spi_x(0xFF);
        if (r > 0x01U) {
            return 4;
        }
        r = sd_cmd(41, 0x40000000UL, 0x01);
        SD_CS_HIGH();
        (void)spi_x(0xFF);
        if ((HAL_GetTick() - t) > 2000U) {
            return 5;
        }
        HAL_Delay(10);
    } while (r != 0x00U);

    r = sd_cmd(58, 0, 0x01);
    if (r != 0x00U) {
        SD_CS_HIGH();
        return 6;
    }
    for (i = 0; i < 4U; i++) {
        ocr[i] = spi_x(0xFF);
    }
    SD_CS_HIGH();
    (void)spi_x(0xFF);

    s_block_addressed = (ocr[0] & 0x40U) != 0U;  /* CCS: SDHC/SDXC use block addresses. */
    if (!s_block_addressed) {
        r = sd_cmd(16, 512, 0x01);
        SD_CS_HIGH();
        (void)spi_x(0xFF);
        if (r != 0x00U) {
            return 7;
        }
    }

    (void)sd_read_csd();
    BSP_SdSpiSpeed(true);
    Stat = 0;
    return 0;
}

static int sd_read_sector(uint32_t sector, uint8_t *buf)
{
    uint32_t i;
    uint8_t dummy = 0xFF;
    uint8_t r;

    r = sd_cmd(17, s_block_addressed ? sector : sector << 9, 0x01);
    if (r != 0x00U) {
        SD_CS_HIGH();
        return 1;
    }
    if (!sd_wait_token(0xFE, 200)) {
        SD_CS_HIGH();
        return 2;
    }
    for (i = 0; i < 514U; i++) {
        /* Clock the sector and the two CRC bytes. Never accept a failed
           SPI transfer as valid sector data. */
        uint8_t *in = i < 512U ? &buf[i] : &r;
        if (HAL_SPI_TransmitReceive(&hspi2, &dummy, in, 1, 100) != HAL_OK) {
            SD_CS_HIGH();
            (void)spi_x(0xFF);
            return 3;
        }
    }
    SD_CS_HIGH();
    (void)spi_x(0xFF);
    return 0;
}

static int sd_write_sector(uint32_t sector, const uint8_t *buf)
{
    uint32_t i;
    uint8_t r;

    r = sd_cmd(24, s_block_addressed ? sector : sector << 9, 0x01);
    if (r != 0x00U) {
        SD_CS_HIGH();
        return 1;
    }
    (void)spi_x(0xFF);
    (void)spi_x(0xFE);
    for (i = 0; i < 512U; i++) {
        (void)spi_x(buf[i]);
    }
    (void)spi_x(0xFF);
    (void)spi_x(0xFF);
    r = spi_x(0xFF);
    if ((r & 0x1FU) != 0x05U) {
        SD_CS_HIGH();
        return 2;
    }
    if (sd_wait_ready(500) != 0) {
        SD_CS_HIGH();
        return 3;
    }
    SD_CS_HIGH();
    (void)spi_x(0xFF);
    return 0;
}

DSTATUS USER_initialize(BYTE pdrv)
{
    if (pdrv != 0U) {
        return STA_NOINIT;
    }
    if (sd_init() != 0) {
        Stat = STA_NOINIT;
    }
    return Stat;
}

DSTATUS USER_status(BYTE pdrv)
{
    (void)pdrv;
    return Stat;
}

DRESULT USER_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count)
{
    (void)pdrv;
    if ((Stat & STA_NOINIT) != 0U) {
        return RES_NOTRDY;
    }
    if (count == 0U) {
        return RES_PARERR;
    }
    while (count-- > 0U) {
        if (sd_read_sector(sector, buff) != 0) {
            return RES_ERROR;
        }
        sector++;
        buff += 512;
    }
    return RES_OK;
}

DRESULT USER_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count)
{
    (void)pdrv;
    if ((Stat & STA_NOINIT) != 0U) {
        return RES_NOTRDY;
    }
    if (count == 0U) {
        return RES_PARERR;
    }
    while (count-- > 0U) {
        if (sd_write_sector(sector, buff) != 0) {
            return RES_ERROR;
        }
        sector++;
        buff += 512;
    }
    return RES_OK;
}

DRESULT USER_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    (void)pdrv;
    switch (cmd) {
    case CTRL_SYNC:
        return RES_OK;
    case GET_SECTOR_COUNT:
        *(DWORD *)buff = s_sectors ? s_sectors : 0xFFFFFFFFUL;
        return RES_OK;
    case GET_SECTOR_SIZE:
        *(WORD *)buff = 512;
        return RES_OK;
    case GET_BLOCK_SIZE:
        *(DWORD *)buff = 1;
        return RES_OK;
    default:
        return RES_PARERR;
    }
}

Diskio_drvTypeDef USER_Driver = {
    USER_initialize,
    USER_status,
    USER_read,
    USER_write,
    USER_ioctl
};

