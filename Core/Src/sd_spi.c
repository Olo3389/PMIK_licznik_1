/**
 * @file    sd_spi.c
 * @brief   Sterownik karty SD/SDHC w trybie SPI (modul HW-125) dla FatFs
 *
 * Protokol wg "SD Physical Layer Simplified Specification" (tryb SPI).
 * Pojedyncze bajty (komendy, odpowiedzi) ida zwyklym HAL_SPI_TransmitReceive,
 * bloki danych po 512 B przez DMA.
 */
#include "sd_spi.h"
#include "diskio.h"
#include <string.h>

/* ---------- Komendy SD ---------- */

#define CMD0    0       /* GO_IDLE_STATE */
#define CMD1    1       /* SEND_OP_COND (MMC) */
#define CMD8    8       /* SEND_IF_COND */
#define CMD9    9       /* SEND_CSD */
#define CMD12   12      /* STOP_TRANSMISSION */
#define CMD16   16      /* SET_BLOCKLEN */
#define CMD17   17      /* READ_SINGLE_BLOCK */
#define CMD18   18      /* READ_MULTIPLE_BLOCK */
#define CMD24   24      /* WRITE_BLOCK */
#define CMD25   25      /* WRITE_MULTIPLE_BLOCK */
#define CMD55   55      /* APP_CMD */
#define CMD58   58      /* READ_OCR */
#define ACMD23  (0x80 | 23)   /* SET_WR_BLK_ERASE_COUNT (komenda aplikacyjna) */
#define ACMD41  (0x80 | 41)   /* SD_SEND_OP_COND (komenda aplikacyjna) */

/* Typ karty */
#define CT_MMC      0x01
#define CT_SD1      0x02
#define CT_SD2      0x04
#define CT_SDC      (CT_SD1 | CT_SD2)
#define CT_BLOCK    0x08    /* adresowanie numerem bloku (SDHC/SDXC) */

#define SD_BLOCK    512

/* ---------- Zmienne ---------- */

static volatile uint8_t stat = SD_STA_NOINIT;
static uint8_t card_type = 0;

static uint8_t ff_buf[SD_BLOCK];       /* same 0xFF - wysylane przy odczycie */
static uint8_t dummy_rx[SD_BLOCK];     /* smietnik na odbior przy zapisie */

static volatile uint8_t dma_done = 0;
static volatile uint8_t dma_error = 0;

/* ---------- SPI: niski poziom ---------- */

static inline void cs_low(void)
{
    HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_RESET);
}

static inline void cs_high(void)
{
    HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_SET);
}

static void set_prescaler(uint32_t prescaler)
{
    /* Predkosc mozna zmienic tylko przy wylaczonym SPI.
       HAL sam wlaczy SPI przy nastepnej transmisji. */
    __HAL_SPI_DISABLE(&SD_HSPI);
    MODIFY_REG(SD_HSPI.Instance->CR1, SPI_CR1_BR, prescaler);
    SD_HSPI.Init.BaudRatePrescaler = prescaler;
}

/* Wyslij jeden bajt i odbierz jeden bajt */
static uint8_t xchg(uint8_t tx)
{
    uint8_t rx = 0xFF;
    HAL_SPI_TransmitReceive(&SD_HSPI, &tx, &rx, 1, 10);
    return rx;
}

/* Blok danych przez DMA. Zwraca 1 = OK */
static uint8_t xchg_dma(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    dma_done = 0;
    dma_error = 0;

    if (HAL_SPI_TransmitReceive_DMA(&SD_HSPI, (uint8_t *)tx, rx, len) != HAL_OK)
        return 0;

    uint32_t t0 = HAL_GetTick();
    while (!dma_done)
    {
        if (dma_error || (HAL_GetTick() - t0) > 100)
        {
            HAL_SPI_Abort(&SD_HSPI);
            return 0;
        }
    }
    return 1;
}

/* Callbacki HAL - wywolywane z przerwania DMA */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &SD_HSPI)
        dma_done = 1;
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &SD_HSPI)
        dma_error = 1;
}

/* ---------- Karta: wybor, gotowosc ---------- */

/* Czekaj az karta skonczy prace (przestanie trzymac MISO w stanie 0) */
static uint8_t wait_ready(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    do
    {
        if (xchg(0xFF) == 0xFF)
            return 1;
    } while ((HAL_GetTick() - t0) < timeout_ms);
    return 0;
}

static void sd_deselect(void)
{
    cs_high();
    xchg(0xFF);     /* dodatkowe takty - karta zwalnia linie MISO */
}

static uint8_t sd_select(void)
{
    cs_low();
    xchg(0xFF);
    if (wait_ready(500))
        return 1;
    sd_deselect();
    return 0;
}

/* ---------- Bloki danych ---------- */

static uint8_t receive_block(uint8_t *buff, uint16_t len)
{
    uint8_t token;
    uint32_t t0 = HAL_GetTick();

    /* Czekaj na token startu danych 0xFE (do 200 ms) */
    do
    {
        token = xchg(0xFF);
    } while (token == 0xFF && (HAL_GetTick() - t0) < 200);

    if (token != 0xFE)
        return 0;

    if (len == SD_BLOCK)
    {
        if (!xchg_dma(ff_buf, buff, len))
            return 0;
    }
    else
    {
        for (uint16_t i = 0; i < len; i++)
            buff[i] = xchg(0xFF);
    }

    xchg(0xFF);     /* CRC - pomijamy */
    xchg(0xFF);
    return 1;
}

/* token: 0xFE = pojedynczy blok, 0xFC = kolejny blok z wielu, 0xFD = stop */
static uint8_t send_block(const uint8_t *buff, uint8_t token)
{
    if (!wait_ready(500))
        return 0;

    xchg(token);

    if (token != 0xFD)
    {
        if (!xchg_dma(buff, dummy_rx, SD_BLOCK))
            return 0;

        xchg(0xFF);     /* CRC - karta go nie sprawdza w SPI */
        xchg(0xFF);

        uint8_t resp = xchg(0xFF);
        if ((resp & 0x1F) != 0x05)  /* 0x05 = dane przyjete */
            return 0;
    }
    return 1;
}

/* ---------- Komendy ---------- */

static uint8_t send_cmd(uint8_t cmd, uint32_t arg)
{
    uint8_t res;

    /* Komenda aplikacyjna (ACMDx) = CMD55 + CMDx */
    if (cmd & 0x80)
    {
        cmd &= 0x7F;
        res = send_cmd(CMD55, 0);
        if (res > 1)
            return res;
    }

    if (cmd != CMD12)
    {
        sd_deselect();
        if (!sd_select())
            return 0xFF;
    }

    xchg(0x40 | cmd);
    xchg((uint8_t)(arg >> 24));
    xchg((uint8_t)(arg >> 16));
    xchg((uint8_t)(arg >> 8));
    xchg((uint8_t)arg);

    /* CRC jest sprawdzane tylko dla CMD0 i CMD8 */
    uint8_t crc = 0x01;
    if (cmd == CMD0) crc = 0x95;
    if (cmd == CMD8) crc = 0x87;
    xchg(crc);

    if (cmd == CMD12)
        xchg(0xFF);     /* bajt do pominiecia po CMD12 */

    /* Odpowiedz R1: pierwszy bajt z bitem 7 = 0 (max 10 prob) */
    uint8_t n = 10;
    do
    {
        res = xchg(0xFF);
    } while ((res & 0x80) && --n);

    return res;
}

/* ---------- Funkcje dla FatFs ---------- */

uint8_t SDCard_Initialize(void)
{
    uint8_t ocr[4];
    uint8_t type = 0;
    uint32_t t0;

    memset(ff_buf, 0xFF, sizeof(ff_buf));

    set_prescaler(SD_PRESCALER_SLOW);

    /* Po wlaczeniu zasilania: min. 74 takty zegara przy CS = 1 */
    HAL_Delay(10);
    cs_high();
    for (uint8_t i = 0; i < 10; i++)
        xchg(0xFF);

    /* CMD0: przejscie w tryb SPI (stan idle). Niektore karty chca kilku prob */
    uint8_t r = 0xFF;
    for (uint8_t i = 0; i < 5 && r != 0x01; i++)
        r = send_cmd(CMD0, 0);

    if (r == 0x01)
    {
        t0 = HAL_GetTick();

        if (send_cmd(CMD8, 0x1AA) == 0x01)
        {
            /* Karta SD v2 (SDSC v2 / SDHC / SDXC) */
            for (uint8_t i = 0; i < 4; i++)
                ocr[i] = xchg(0xFF);

            if (ocr[2] == 0x01 && ocr[3] == 0xAA)   /* napiecie 2,7-3,6 V ok */
            {
                /* ACMD41 z bitem HCS az karta wyjdzie z idle (do 1 s) */
                while ((HAL_GetTick() - t0) < 1000 && send_cmd(ACMD41, 1UL << 30))
                    ;

                if ((HAL_GetTick() - t0) < 1000 && send_cmd(CMD58, 0) == 0)
                {
                    for (uint8_t i = 0; i < 4; i++)
                        ocr[i] = xchg(0xFF);
                    /* bit CCS = 1: SDHC/SDXC, adres = numer bloku */
                    type = (ocr[0] & 0x40) ? (CT_SD2 | CT_BLOCK) : CT_SD2;
                }
            }
        }
        else
        {
            /* Karta SD v1 albo MMC */
            uint8_t cmd;
            if (send_cmd(ACMD41, 0) <= 1)
            {
                type = CT_SD1;
                cmd = ACMD41;
            }
            else
            {
                type = CT_MMC;
                cmd = CMD1;
            }

            while ((HAL_GetTick() - t0) < 1000 && send_cmd(cmd, 0))
                ;

            if ((HAL_GetTick() - t0) >= 1000 || send_cmd(CMD16, SD_BLOCK) != 0)
                type = 0;
        }
    }

    card_type = type;
    sd_deselect();

    if (type)
    {
        set_prescaler(SD_PRESCALER_FAST);
        stat &= (uint8_t)~SD_STA_NOINIT;
    }
    else
    {
        stat = SD_STA_NOINIT;
    }

    return stat;
}

uint8_t SDCard_Status(void)
{
    return stat;
}

uint8_t SDCard_Read(uint8_t *buff, uint32_t sector, uint32_t count)
{
    if (count == 0)
        return RES_PARERR;
    if (stat & SD_STA_NOINIT)
        return RES_NOTRDY;

    if (!(card_type & CT_BLOCK))
        sector *= SD_BLOCK;         /* stare karty: adres w bajtach */

    if (count == 1)
    {
        if (send_cmd(CMD17, sector) == 0 && receive_block(buff, SD_BLOCK))
            count = 0;
    }
    else
    {
        if (send_cmd(CMD18, sector) == 0)
        {
            do
            {
                if (!receive_block(buff, SD_BLOCK))
                    break;
                buff += SD_BLOCK;
            } while (--count);
            send_cmd(CMD12, 0);
        }
    }

    sd_deselect();
    return count ? RES_ERROR : RES_OK;
}

uint8_t SDCard_Write(const uint8_t *buff, uint32_t sector, uint32_t count)
{
    if (count == 0)
        return RES_PARERR;
    if (stat & SD_STA_NOINIT)
        return RES_NOTRDY;

    if (!(card_type & CT_BLOCK))
        sector *= SD_BLOCK;

    if (count == 1)
    {
        if (send_cmd(CMD24, sector) == 0 && send_block(buff, 0xFE))
            count = 0;
    }
    else
    {
        if (card_type & CT_SDC)
            send_cmd(ACMD23, count);    /* wstepne kasowanie blokow - szybciej */

        if (send_cmd(CMD25, sector) == 0)
        {
            do
            {
                if (!send_block(buff, 0xFC))
                    break;
                buff += SD_BLOCK;
            } while (--count);

            if (!send_block(NULL, 0xFD))
                count = 1;
        }
    }

    sd_deselect();
    return count ? RES_ERROR : RES_OK;
}

uint8_t SDCard_Ioctl(uint8_t cmd, void *buff)
{
    uint8_t res = RES_ERROR;
    uint8_t csd[16];

    if (stat & SD_STA_NOINIT)
        return RES_NOTRDY;

    switch (cmd)
    {
    case CTRL_SYNC:
        /* Czekaj az karta zapisze wszystko u siebie */
        if (sd_select())
            res = RES_OK;
        break;

    case GET_SECTOR_COUNT:
        if (send_cmd(CMD9, 0) == 0 && receive_block(csd, 16))
        {
            uint32_t sectors;
            if ((csd[0] >> 6) == 1)
            {
                /* CSD v2.0 (SDHC/SDXC) */
                uint32_t csize = csd[9] + ((uint32_t)csd[8] << 8)
                               + ((uint32_t)(csd[7] & 0x3F) << 16) + 1;
                sectors = csize << 10;
            }
            else
            {
                /* CSD v1.0 (SDSC, MMC) */
                uint8_t n = (uint8_t)((csd[5] & 15) + ((csd[10] & 128) >> 7)
                                    + ((csd[9] & 3) << 1) + 2);
                uint32_t csize = (csd[8] >> 6) + ((uint32_t)csd[7] << 2)
                               + ((uint32_t)(csd[6] & 3) << 10) + 1;
                sectors = csize << (n - 9);
            }
            *(DWORD *)buff = sectors;
            res = RES_OK;
        }
        break;

    case GET_SECTOR_SIZE:
        *(WORD *)buff = SD_BLOCK;
        res = RES_OK;
        break;

    case GET_BLOCK_SIZE:
        *(DWORD *)buff = 1;     /* rozmiar bloku kasowania nieznany */
        res = RES_OK;
        break;

    default:
        res = RES_PARERR;
        break;
    }

    sd_deselect();
    return res;
}

uint8_t SDCard_IsSDHC(void)
{
    return (card_type & CT_BLOCK) ? 1 : 0;
}
