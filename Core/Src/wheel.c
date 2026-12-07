/**
 * @file    wheel.c
 * @brief   Pomiar predkosci, dystansu i predkosci sredniej na podstawie obrotow kola
 */
#include "wheel.h"

/* Obwod kola w mm: pi * d, pi zapisane jako 314159 / 100000 */
static uint32_t circumference_mm =
    (uint32_t)WHEEL_DEFAULT_DIAMETER_MM * 314159UL / 100000UL;

/* Zmienne zapisywane w przerwaniu: volatile = zawsze czytaj z pamieci */
static volatile uint32_t pulse_count = 0;     /* wszystkie obroty od uruchomienia */
static volatile uint32_t last_pulse_ms = 0;   /* czas ostatniego obrotu (moment od poczatku programu, HAL_GetTick() */
static volatile uint32_t period_ms = 0;       /* czas ostatniego obrotu kola (odstep miedzy impulsami), 0 = nieznany */

static volatile uint8_t  trip_active = 0;     /* 1 = pomiar trwa */
static volatile uint32_t trip_pulses = 0;     /* obroty w czasie pomiaru */
static volatile uint32_t trip_moving_ms = 0;  /* czas jazdy bez postojow */
static volatile uint32_t trip_moving_pulses = 0; /* obroty ze zmierzonym czasem */

/* ---------- Wywolywane w przerwaniu ---------- */

void Wheel_Pulse(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t interval = now - last_pulse_ms;

    /* Zbyt krotki odstep: drganie styku, nie nowy obrot */
    if (interval < WHEEL_MIN_PERIOD_MS)
        return;

    last_pulse_ms = now;
    pulse_count++;

    if (interval > WHEEL_STOP_MS)
    {
        /* Pierwszy obrot po postoju: czasu obrotu jeszcze nie znamy */
        period_ms = 0;
    }
    else
    {
        period_ms = interval;
    }

    if (trip_active)
    {
        trip_pulses++;
        if (period_ms != 0)
        {
            trip_moving_ms += period_ms;   /* postojow nie liczymy */
            trip_moving_pulses++;
        }
    }
}

/* ---------- Sterowanie pomiarem ---------- */

void Wheel_TripStart(void)
{
    __disable_irq();
    trip_pulses = 0;
    trip_moving_ms = 0;
    trip_moving_pulses = 0;
    trip_active = 1;
    __enable_irq();
}

void Wheel_TripStop(void)
{
    trip_active = 0;
}

/* ---------- Wyniki ---------- */

uint16_t Wheel_GetSpeed_x10(void)
{
    /* Kopia zmiennych z przerwania, zeby nie zmienily sie w trakcie obliczen */
    __disable_irq();
    uint32_t period = period_ms;
    uint32_t last = last_pulse_ms;
    __enable_irq();

    uint32_t elapsed = HAL_GetTick() - last;

    if (period == 0 || elapsed > WHEEL_STOP_MS)
        return 0;                      /* postoj albo za malo danych */

    /* Kolo zwalnia: od ostatniego impulsu minelo wiecej niz jeden obrot,
       wiec predkosc jest co najwyzej taka, jakby obrot trwal 'elapsed' */
    if (elapsed > period)
        period = elapsed;

    /* v [0,1 km/h] = 36 * obwod [mm] / czas obrotu [ms], z zaokragleniem */
    return (uint16_t)((36UL * circumference_mm + period / 2) / period);
}

uint32_t Wheel_GetDistance_m(void)
{
    return trip_pulses * circumference_mm / 1000UL;
}

uint16_t Wheel_GetAvgSpeed_x10(void)
{
    __disable_irq();
    uint32_t pulses = trip_moving_pulses;
    uint32_t moving = trip_moving_ms;
    __enable_irq();

    if (moving == 0)
        return 0;

    /* v_sr [0,1 km/h] = 36 * dystans [mm] / czas jazdy [ms]
       Liczymy tylko obroty ze zmierzonym czasem, czyli bez pierwszego po postoju */
    uint64_t distance_mm = (uint64_t)pulses * circumference_mm;
    return (uint16_t)((36ULL * distance_mm + moving / 2) / moving);
}

uint32_t Wheel_GetPulseCount(void)
{
    return pulse_count;
}
