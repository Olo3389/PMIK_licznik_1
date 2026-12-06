/**
 * @file    buttons.h
 * @brief   Obsluga przyciskow: eliminacja drgan styków, krotkie i dlugie nacisniecie
 */
#ifndef BUTTONS_H
#define BUTTONS_H

#include "main.h"
#include <stdint.h>

/* Numery przyciskow. Sa to indeksy w tablicy buttons[] w buttons.c,
   dlatego zaczynaja sie od 0 i ida po kolei. */
#define BTN_MODE    0    /* zmiana trybu wyswietlania, PB4 */
#define BTN_START   1    /* start / stop pomiaru, PB5 */
#define BTN_COUNT   2    /* liczba przyciskow: rozmiar tablicy i granica petli */

/* Zdarzenia zglaszane przez przycisk */
#define BTN_EVENT_NONE   0    /* nic sie nie wydarzylo (0 = falsz w warunkach if) */
#define BTN_EVENT_SHORT  1    /* krotkie klikniecie, zglaszane po puszczeniu */
#define BTN_EVENT_LONG   2    /* przytrzymanie przez BTN_LONG_MS, zglaszane od razu */

/* Czasy w milisekundach */
#define BTN_DEBOUNCE_MS  30      /* czas ustalenia stanu styku */
#define BTN_LONG_MS      1500    /* czas przytrzymania dla zdarzenia LONG */

/* Wywolywac w petli glownej jak najczesciej (co kilka ms) */
void Button_Update(void);

/* Zwraca zdarzenie przycisku (BTN_EVENT_...) i je kasuje */
uint8_t Button_GetEvent(uint8_t btn);

/* Czas trzymania przycisku w ms (0, gdy nie jest wcisniety) */
uint32_t Button_HeldTime(uint8_t btn);

#endif /* BUTTONS_H */
