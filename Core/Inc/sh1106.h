/**
 * @file    sh1106.h
 * @brief   Prosty sterownik wyswietlacza OLED SH1106 128x64 (SPI)
 */
#ifndef SH1106_H
#define SH1106_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define SH1106_WIDTH   128
#define SH1106_HEIGHT  64

/* Uruchomienie wyswietlacza: reset i wyslanie polecen konfiguracyjnych */
void SH1106_Init(void);

/* Operacje na buforze w RAM (nie zmieniaja od razu obrazu) */
void SH1106_Fill(uint8_t color);                      /* 0 = czarny, 1 = bialy */
void SH1106_DrawPixel(uint8_t x, uint8_t y, uint8_t color);
void SH1106_FillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t color);

/* Tekst: scale = 1 daje znak 6x8 pikseli (z odstepem), 2 daje 12x16 itd. */
void SH1106_DrawChar(uint8_t x, uint8_t y, char c, uint8_t scale);
void SH1106_DrawString(uint8_t x, uint8_t y, const char *str, uint8_t scale);
uint8_t SH1106_StringWidth(const char *str, uint8_t scale);

/* Przeslanie calego bufora do wyswietlacza */
void SH1106_Update(void);

/* Wlaczenie / wylaczenie panelu (do usypiania) */
void SH1106_SetPower(bool on);

#endif /* SH1106_H */
