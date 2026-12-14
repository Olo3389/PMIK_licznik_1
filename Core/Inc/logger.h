/**
 * @file    logger.h
 * @brief   Zapis przejazdu na karte SD: pozycja i czas z GPS + predkosc z kontaktronu
 *
 * Kazdy przejazd (START -> STOP) to osobny plik CSV. Nazwa pliku:
 *   MMDDhhmm.CSV  - gdy GPS zna czas (czas polski, np. 12122048.CSV)
 *   RIDE0001.CSV  - gdy czasu jeszcze nie ma (kolejny wolny numer)
 *
 * Wiersze trafiaja najpierw do bufora w RAM, na karte zapisywane sa
 * porcjami (>= 512 B), a f_sync co LOG_SYNC_MS - przy wyrwaniu karty
 * albo odlaczeniu zasilania traci sie najwyzej kilka ostatnich sekund.
 */
#ifndef INC_LOGGER_H_
#define INC_LOGGER_H_

#include <stdint.h>

#define LOG_PERIOD_MS     1000    /* co ile zapisywac wiersz */
#define LOG_SYNC_MS       5000    /* co ile utrwalac plik na karcie (f_sync) */
#define LOG_BUF_SIZE      1024

typedef enum
{
    LOG_IDLE = 0,       /* karta zamontowana, nic nie zapisujemy */
    LOG_RECORDING,      /* plik otwarty, trwa zapis */
    LOG_NO_CARD,        /* nie udalo sie zamontowac karty */
    LOG_ERROR           /* blad zapisu - plik zamkniety */
} Logger_State;

/* Montowanie karty. Wywolac raz, po MX_FATFS_Init() i GPS_Init(). */
void Logger_Init(void);

/* Nowy plik przejazdu. Zwraca 1 = OK. Gdy karty nie bylo, probuje ja zamontowac. */
uint8_t Logger_Start(void);

/* Dopisanie zaleglych danych i zamkniecie pliku. */
void Logger_Stop(void);

/* Wywolywac w kazdym obiegu petli glownej. */
void Logger_Process(void);

Logger_State Logger_GetState(void);
const char  *Logger_GetFileName(void);   /* nazwa aktualnego/ostatniego pliku */
uint32_t     Logger_GetLineCount(void);  /* wiersze w biezacym pliku */

#endif /* INC_LOGGER_H_ */
