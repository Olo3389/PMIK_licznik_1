/**
 * @file    gps.h
 * @brief   Sterownik odbiornika GPS GY-NEO6MV2 (u-blox NEO-6M), protokol NMEA
 *
 * Odbior: UART + DMA w trybie Circular. Bajty laduja w buforze kolowym
 * bez udzialu procesora, a GPS_Process() wywolywane w petli glownej
 * czyta nowe bajty i sklada z nich zdania NMEA ($GPRMC, $GPGGA).
 *
 * Wszystkie wartosci sa liczbami calkowitymi (bez float), zeby dalo sie
 * je wypisac przez snprintf bez wlaczania obslugi %f w newlib-nano.
 */

#ifndef INC_GPS_H_
#define INC_GPS_H_

#include "main.h"
#include <stdint.h>

/* ---------- Konfiguracja ---------- */

/* Uchwyt UART z CubeMX, do ktorego podlaczony jest GPS.
   UWAGA: USART2 (PA2/PA3, labele USART_TX/USART_RX) jest na Nucleo
   polaczony z ST-LINK (wirtualny port COM przez USB) - patrz opis. */
extern UART_HandleTypeDef huart1;
#define GPS_HUART               huart1

#define GPS_RX_BUF_SIZE         1024   /* ok. 1 s danych przy 9600 bit/s */
#define GPS_LINE_MAX            100    /* zdanie NMEA ma max 82 znaki */
#define GPS_TIMEOUT_MS          3000   /* brak RMC przez 3 s = GPS nie odpowiada */

/* ---------- Typy ---------- */

typedef struct
{
    uint16_t year;      /* 2026 */
    uint8_t  month;     /* 1..12 */
    uint8_t  day;       /* 1..31 */
    uint8_t  hour;      /* 0..23 */
    uint8_t  minute;    /* 0..59 */
    uint8_t  second;    /* 0..59 */
    uint16_t ms;        /* 0..999 */
} GPS_DateTime;

typedef struct
{
    /* Czas UTC z ostatniego zdania RMC */
    GPS_DateTime utc;
    uint8_t  time_valid;     /* 1 = czas i data sa znane (moga byc bez fixa) */

    /* Pozycja */
    uint8_t  fix;            /* 1 = pozycja wazna (RMC status 'A') */
    uint8_t  fix_quality;    /* GGA: 0 brak, 1 GPS, 2 DGPS */
    uint8_t  satellites;     /* GGA: liczba uzywanych satelitow */
    int32_t  lat_e7;         /* szerokosc w 1e-7 stopnia, + = N  (52.2297000 -> 522297000) */
    int32_t  lon_e7;         /* dlugosc w 1e-7 stopnia,   + = E */
    int32_t  alt_dm;         /* wysokosc n.p.m. w decymetrach */
    uint16_t hdop_x10;       /* HDOP * 10 */

    /* Ruch wg GPS */
    uint16_t speed_kmh_x10;  /* predkosc w 0,1 km/h */
    uint16_t course_x10;     /* kurs w 0,1 stopnia (0 = polnoc) */

    uint32_t last_rmc_tick;  /* HAL_GetTick() ostatniego poprawnego RMC */
} GPS_Data;

/* ---------- Funkcje ---------- */

/* Start odbioru DMA. Wywolac raz, po MX_USARTx_UART_Init(). */
void GPS_Init(void);

/* Wywolywac w kazdym obiegu petli glownej (min. co ~0,5 s). */
void GPS_Process(void);

/* Kopia aktualnych danych. */
void GPS_GetData(GPS_Data *out);

/* 1 = od ostatniego wywolania przyszlo nowe zdanie RMC (raz na sekunde). */
uint8_t GPS_NewData(void);

/* 1 = GPS nadaje (poprawne RMC w ciagu GPS_TIMEOUT_MS). */
uint8_t GPS_IsAlive(void);
uint8_t GPS_HasFix(void);
uint8_t GPS_HasTime(void);

/* Aktualny czas UTC: ostatni czas z GPS + czas, ktory minal od jego odebrania.
   Zwraca 0, gdy czas nie jest znany. */
uint8_t GPS_GetTimeNow(GPS_DateTime *out);

/* Przeliczenie UTC na czas polski (CET zima / CEST lato). */
void GPS_UtcToLocalPL(const GPS_DateTime *utc, GPS_DateTime *local);

/* Czas w formacie FatFs (do get_fattime() w fatfs.c), czas polski. */
uint32_t GPS_GetFatTime(void);

/* Liczba bledow sumy kontrolnej i restartow odbioru - do diagnostyki. */
uint32_t GPS_GetChecksumErrors(void);
uint32_t GPS_GetRxRestarts(void);

#endif /* INC_GPS_H_ */
