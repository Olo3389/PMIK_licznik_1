/**
 * @file    sd_spi.h
 * @brief   Sterownik karty SD/SDHC w trybie SPI (modul HW-125) dla FatFs
 *
 * SPI2 + DMA (RX i TX). Linia CS sterowana programowo pinem z labelem SPI2_CS.
 * Ten plik to warstwa "dysku" dla FatFs - podpina sie ja w user_diskio.c.
 */
#ifndef INC_SD_SPI_H_
#define INC_SD_SPI_H_

#include "main.h"
#include <stdint.h>

/* ---------- Konfiguracja ---------- */

extern SPI_HandleTypeDef hspi2;
#define SD_HSPI                 hspi2

/* Pin CS z labelem "SPI2_CS" (GPIO_Output) - CubeMX tworzy te makra w main.h */
#define SD_CS_PORT              SPI2_CS_GPIO_Port
#define SD_CS_PIN               SPI2_CS_Pin

/* Zegar SPI2 = APB1 = 80 MHz.
   Inicjalizacja karty musi byc <= 400 kHz: 80 MHz / 256 = 312,5 kHz
   Praca: 80 MHz / 8 = 10 MHz (bezpiecznie na kabelkach z breadboardu) */
#define SD_PRESCALER_SLOW       SPI_BAUDRATEPRESCALER_256
#define SD_PRESCALER_FAST       SPI_BAUDRATEPRESCALER_8

/* Status w formacie FatFs (DSTATUS): bit 0 = STA_NOINIT */
#define SD_STA_NOINIT           0x01

/* ---------- Funkcje dla user_diskio.c ---------- */
/* Zwracane wartosci jak w FatFs: DSTATUS / DRESULT (0 = RES_OK) */

uint8_t SDCard_Initialize(void);
uint8_t SDCard_Status(void);
uint8_t SDCard_Read(uint8_t *buff, uint32_t sector, uint32_t count);
uint8_t SDCard_Write(const uint8_t *buff, uint32_t sector, uint32_t count);
uint8_t SDCard_Ioctl(uint8_t cmd, void *buff);

/* Informacje o karcie */
uint8_t SDCard_IsSDHC(void);         /* 1 = SDHC/SDXC (adresowanie blokami) */

#endif /* INC_SD_SPI_H_ */
