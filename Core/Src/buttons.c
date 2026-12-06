/**
 * @file    buttons.c
 * @brief   Obsluga przyciskow: eliminacja drgan styków, krotkie i dlugie nacisniecie
 */
#include "buttons.h"

/* Stan jednego przycisku */
typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;

    uint8_t  raw;            /* ostatni odczyt pinu (moze drgac) */
    uint32_t raw_changed;    /* kiedy odczyt ostatnio sie zmienil */
    uint8_t  stable;         /* stan po eliminacji drgan: 1 = wcisniety */
    uint32_t press_start;    /* kiedy przycisk zostal wcisniety */
    uint8_t  long_sent;      /* czy zdarzenie LONG juz zostalo zgloszone */
    uint8_t  event;          /* zdarzenie czekajace na odczyt (BTN_EVENT_...) */
} ButtonState_t;

/*Każdy przycisk ma własny zestaw tych zmiennych.
 * Struktura grupuje je pod jedną nazwą,
 * a tablica buttons[BTN_COUNT] trzyma oba przyciski: */

static ButtonState_t buttons[BTN_COUNT] =
{
    [BTN_MODE]  = { .port = GPIOB, .pin = GPIO_PIN_4 },
    [BTN_START] = { .port = GPIOB, .pin = GPIO_PIN_5 },
};

/*Wpisujemy tylko port i pin. Pozostałe pola struktury wypełnia zerami.*/

void Button_Update(void)
{
    uint32_t now = HAL_GetTick();

    /*HAL_GetTick() zwraca liczbę milisekund od uruchomienia programu.
     * Wszystkie czasy liczymy jako różnicę now - zapisany_czas.*/

    for (uint8_t i = 0; i < BTN_COUNT; i++)
    {
        /* Przycisk zwiera pin do masy, wiec wcisniety = stan niski */
        uint8_t raw = (HAL_GPIO_ReadPin(buttons[i].port, buttons[i].pin) == GPIO_PIN_RESET);
        // raw = 1 gdy przycisk jest wcisniety, raw = 0 gdzy przycisk jest puszczony

        /* 1. Kazda zmiana odczytu zeruje odliczanie czasu */
        if (raw != buttons[i].raw)
        {
            buttons[i].raw = raw;
            buttons[i].raw_changed = now;
        }

        /* 2. Odczyt bez zmian przez BTN_DEBOUNCE_MS = styk sie uspokoil */
        if ((now - buttons[i].raw_changed) >= BTN_DEBOUNCE_MS
            && buttons[i].raw != buttons[i].stable)
        {
            buttons[i].stable = buttons[i].raw;

            if (buttons[i].stable)
            {
                /* Wlasnie wcisniety */
                buttons[i].press_start = now;
                buttons[i].long_sent = 0;
            }
            else if (!buttons[i].long_sent)
            {
                /* Wlasnie puszczony, a LONG nie wystapil: to bylo klikniecie */
                buttons[i].event = BTN_EVENT_SHORT;
            }
        }

        /* 3. Trzymany dostatecznie dlugo: zglos LONG (tylko raz) */
        if (buttons[i].stable && !buttons[i].long_sent
            && (now - buttons[i].press_start) >= BTN_LONG_MS)
        {
            buttons[i].event = BTN_EVENT_LONG;
            buttons[i].long_sent = 1;
        }
    }
}

uint8_t Button_GetEvent(uint8_t btn)
{
    uint8_t e = buttons[btn].event;
    buttons[btn].event = BTN_EVENT_NONE;
    return e;
}

uint32_t Button_HeldTime(uint8_t btn)
{
    if (!buttons[btn].stable)
        return 0;
    return HAL_GetTick() - buttons[btn].press_start;
}
