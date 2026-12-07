/**
 * @file    wheel.h
 * @brief   Pomiar predkosci, dystansu i predkosci sredniej na podstawie obrotow kola
 *
 * Zrodlo impulsow (przycisk B1 lub kontaktron) wywoluje Wheel_Pulse()
 * w swoim przerwaniu. Reszta programu korzysta tylko z funkcji Wheel_Get...().
 */
#ifndef WHEEL_H
#define WHEEL_H

#include "main.h"
#include <stdint.h>

#define WHEEL_DEFAULT_DIAMETER_MM  700    /* kolo 28 cali (700c) */
#define WHEEL_MIN_PERIOD_MS        60     /* krotsze odstepy to drgania styku */
#define WHEEL_STOP_MS              3000   /* brak impulsu przez 3 s = postoj */

/* Wywolywac w przerwaniu przy kazdym obrocie kola */
void Wheel_Pulse(void);

/* Poczatek i koniec pomiaru (przejazdu) */
void Wheel_TripStart(void);
void Wheel_TripStop(void);

/* Wyniki: predkosci w dziesiatych czesciach km/h (235 = 23,5 km/h) */
uint16_t Wheel_GetSpeed_x10(void);
uint16_t Wheel_GetAvgSpeed_x10(void);
uint32_t Wheel_GetDistance_m(void);
uint32_t Wheel_GetPulseCount(void);

#endif /* WHEEL_H */
