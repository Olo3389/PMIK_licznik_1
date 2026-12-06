/**
 * @file    sh1106.c
 * @brief   Prosty sterownik wyswietlacza OLED SH1106 128x64 (SPI)
 */
#include "sh1106.h"
#include "font5x7.h"
#include <string.h>

/* Uchwyt SPI3 jest zdefiniowany w main.c */
extern SPI_HandleTypeDef hspi3;

/* Piny sterujace (zgodnie z konfiguracja w CubeMX) */
#define CS_PORT   GPIOC
#define CS_PIN    GPIO_PIN_9
#define DC_PORT   GPIOC
#define DC_PIN    GPIO_PIN_8
#define RES_PORT  GPIOC
#define RES_PIN   GPIO_PIN_6

/* SH1106 ma 132 kolumny pamieci, a panel 128 pikseli,
   wiec obraz zaczyna sie od kolumny 2 */
#define COLUMN_OFFSET  2

/* Bufor obrazu: 128 kolumn x 8 stron, kazda strona to 8 wierszy pikseli */
static uint8_t buffer[SH1106_WIDTH * SH1106_HEIGHT / 8];

/* ---------- Funkcje niskiego poziomu ---------- */

static void SH1106_WriteCommand(uint8_t cmd)
{
    HAL_GPIO_WritePin(DC_PORT, DC_PIN, GPIO_PIN_RESET);  /* DC = 0: polecenie */
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET);  /* wybierz wyswietlacz */
    HAL_SPI_Transmit(&hspi3, &cmd, 1, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
}

static void SH1106_WriteData(uint8_t *data, uint16_t size)
{
    HAL_GPIO_WritePin(DC_PORT, DC_PIN, GPIO_PIN_SET);    /* DC = 1: dane obrazu */
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi3, data, size, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
}

/* ---------- Funkcje publiczne ---------- */

void SH1106_Init(void)
{
    /* Sprzetowy reset sterownika */
    HAL_GPIO_WritePin(RES_PORT, RES_PIN, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(RES_PORT, RES_PIN, GPIO_PIN_SET);
    HAL_Delay(10);

    SH1106_WriteCommand(0xAE);              /* wylacz panel na czas konfiguracji */
    SH1106_WriteCommand(0xD5);              /* czestotliwosc zegara wewnetrznego */
    SH1106_WriteCommand(0x80);
    SH1106_WriteCommand(0xA8);              /* liczba wierszy: 64 */
    SH1106_WriteCommand(0x3F);
    SH1106_WriteCommand(0xD3);              /* przesuniecie pionowe: 0 */
    SH1106_WriteCommand(0x00);
    SH1106_WriteCommand(0x40);              /* poczatek obrazu od wiersza 0 */
    SH1106_WriteCommand(0xAD);              /* wewnetrzna przetwornica DC-DC: wlaczona */
    SH1106_WriteCommand(0x8B);
    SH1106_WriteCommand(0xA1);              /* odbicie w poziomie */
    SH1106_WriteCommand(0xC8);              /* odbicie w pionie */
    SH1106_WriteCommand(0xDA);              /* uklad polaczen wierszy */
    SH1106_WriteCommand(0x12);
    SH1106_WriteCommand(0x81);              /* kontrast */
    SH1106_WriteCommand(0x80);
    SH1106_WriteCommand(0xD9);              /* czas ladowania pikseli */
    SH1106_WriteCommand(0x22);
    SH1106_WriteCommand(0xDB);              /* napiecie VCOMH */
    SH1106_WriteCommand(0x40);
    SH1106_WriteCommand(0xA4);              /* wyswietlaj zawartosc pamieci */
    SH1106_WriteCommand(0xA6);              /* normalne kolory (nie odwrocone) */

    SH1106_Fill(0);
    SH1106_Update();
    SH1106_WriteCommand(0xAF);              /* wlacz panel */
}

void SH1106_Fill(uint8_t color)
{
    memset(buffer, color ? 0xFF : 0x00, sizeof(buffer));
}

void SH1106_DrawPixel(uint8_t x, uint8_t y, uint8_t color)
{
    if (x >= SH1106_WIDTH || y >= SH1106_HEIGHT)
        return;

    /* Bajt w buforze: kolumna x na stronie y/8, bit y%8 w tym bajcie */
    if (color)
        buffer[x + (y / 8) * SH1106_WIDTH] |=  (1 << (y % 8));
    else
        buffer[x + (y / 8) * SH1106_WIDTH] &= ~(1 << (y % 8));
}

void SH1106_FillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t color)
{
    for (uint8_t i = 0; i < w; i++)
    {
        for (uint8_t j = 0; j < h; j++)
        {
            SH1106_DrawPixel(x + i, y + j, color);
        }
    }
}

void SH1106_DrawChar(uint8_t x, uint8_t y, char c, uint8_t scale)
{
    /* Znaki spoza czcionki (np. polskie litery) zastepujemy znakiem '?' */
    if (c < FONT_FIRST_CHAR || c > FONT_LAST_CHAR)
        c = '?';

    const uint8_t *glyph = font5x7[c - FONT_FIRST_CHAR];

    for (uint8_t col = 0; col < FONT_WIDTH; col++)
    {
        uint8_t bits = glyph[col];              /* jedna kolumna znaku */

        for (uint8_t row = 0; row < FONT_HEIGHT; row++)
        {
            /* Kazdy piksel czcionki to kwadrat scale x scale */
            uint8_t color = (bits >> row) & 0x01;
            SH1106_FillRect(x + col * scale, y + row * scale, scale, scale, color);
        }
    }

    /* Kolumna odstepu za znakiem i wiersz pod nim (czyszczenie tla) */
    SH1106_FillRect(x + FONT_WIDTH * scale, y, scale, (FONT_HEIGHT + 1) * scale, 0);
    SH1106_FillRect(x, y + FONT_HEIGHT * scale, FONT_WIDTH * scale, scale, 0);
}

void SH1106_DrawString(uint8_t x, uint8_t y, const char *str, uint8_t scale)
{
    while (*str != '\0')
    {
        SH1106_DrawChar(x, y, *str, scale);
        x += (FONT_WIDTH + 1) * scale;          /* 5 kolumn znaku + 1 kolumna odstepu */
        str++;
    }
}

uint8_t SH1106_StringWidth(const char *str, uint8_t scale)
{
    return strlen(str) * (FONT_WIDTH + 1) * scale;
}

void SH1106_Update(void)
{
    for (uint8_t page = 0; page < SH1106_HEIGHT / 8; page++)
    {
        SH1106_WriteCommand(0xB0 + page);                       /* numer strony */
        SH1106_WriteCommand(0x00 | (COLUMN_OFFSET & 0x0F));     /* kolumna: mlodsze 4 bity */
        SH1106_WriteCommand(0x10 | (COLUMN_OFFSET >> 4));       /* kolumna: starsze 4 bity */
        SH1106_WriteData(&buffer[page * SH1106_WIDTH], SH1106_WIDTH);
    }
}

void SH1106_SetPower(bool on)
{
    SH1106_WriteCommand(on ? 0xAF : 0xAE);
}
