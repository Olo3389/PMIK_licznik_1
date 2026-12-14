/**
 * @file    gps.c
 * @brief   Sterownik odbiornika GPS GY-NEO6MV2 (u-blox NEO-6M), protokol NMEA
 *
 * NEO-6M po wlaczeniu nadaje sam z siebie, 9600 bit/s 8N1, raz na sekunde:
 * RMC, VTG, GGA, GSA, GSV, GLL. Uzywamy tylko:
 *   RMC - czas, data, status pozycji, szerokosc, dlugosc, predkosc, kurs
 *   GGA - jakosc fixa, liczba satelitow, HDOP, wysokosc
 */
#include "gps.h"
#include <string.h>

/* RMC przychodzi okolo 100 ms po chwili, ktorej dotyczy jego czas */
#define GPS_RX_DELAY_MS   100

/* ---------- Zmienne ---------- */

static uint8_t  rx_buf[GPS_RX_BUF_SIZE];  /* bufor kolowy wypelniany przez DMA */
static uint16_t rx_rd = 0;                /* miejsce, do ktorego juz przeczytalismy */

static char     line[GPS_LINE_MAX + 1];   /* skladane zdanie NMEA */
static uint16_t line_len = 0;
static uint8_t  line_active = 0;          /* 1 = jestesmy miedzy '$' a koncem linii */

static GPS_Data gps;
static uint8_t  new_data = 0;
static uint32_t checksum_errors = 0;
static uint32_t rx_restarts = 0;

/* ---------- Pomocnicze: liczby ---------- */

static uint8_t hex_value(char c)
{
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
    if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return (uint8_t)(c - 'a' + 10);
    return 0xFF;
}

/* n cyfr dziesietnych -> liczba */
static uint32_t parse_digits(const char *s, uint8_t n)
{
    uint32_t v = 0;
    for (uint8_t i = 0; i < n; i++)
    {
        if (s[i] < '0' || s[i] > '9')
            return 0;
        v = v * 10 + (uint32_t)(s[i] - '0');
    }
    return v;
}

/* "123.456" -> liczba przemnozona przez 10^decimals (np. decimals=1 -> 1234).
   Nadmiarowe miejsca po przecinku sa obcinane. Zwraca 0, gdy pole jest puste. */
static uint8_t parse_fixed(const char *s, uint8_t decimals, int32_t *out)
{
    int32_t v = 0;
    int8_t  sign = 1;
    uint8_t got_digit = 0;
    uint8_t frac = 0;
    uint8_t in_frac = 0;

    if (*s == '-') { sign = -1; s++; }

    for (; *s; s++)
    {
        if (*s == '.')
        {
            in_frac = 1;
        }
        else if (*s >= '0' && *s <= '9')
        {
            if (in_frac)
            {
                if (frac >= decimals)
                    continue;           /* za duzo miejsc po przecinku */
                frac++;
            }
            v = v * 10 + (*s - '0');
            got_digit = 1;
        }
        else
        {
            break;
        }
    }

    if (!got_digit)
        return 0;

    while (frac < decimals)              /* dopelnij brakujace miejsca */
    {
        v *= 10;
        frac++;
    }

    *out = sign * v;
    return 1;
}

/* NMEA "ddmm.mmmmm" / "dddmm.mmmmm" + 'N'/'S'/'E'/'W' -> stopnie * 1e7 */
static uint8_t parse_coord(const char *s, const char *hemi, int32_t *out_e7)
{
    const char *dot = strchr(s, '.');
    if (dot == NULL || (dot - s) < 3)
        return 0;

    uint8_t  deg_digits = (uint8_t)((dot - s) - 2);   /* 2 dla szer., 3 dla dl. */
    uint32_t deg = parse_digits(s, deg_digits);

    int32_t min_e5;                                    /* minuty * 100000 */
    if (!parse_fixed(s + deg_digits, 5, &min_e5))
        return 0;

    /* minuty -> stopnie: min / 60, z zaokragleniem */
    int32_t value = (int32_t)(deg * 10000000UL)
                  + (int32_t)(((uint32_t)min_e5 * 100UL + 30UL) / 60UL);

    if (hemi[0] == 'S' || hemi[0] == 'W')
        value = -value;

    *out_e7 = value;
    return 1;
}

/* ---------- Pomocnicze: kalendarz ---------- */

static uint8_t days_in_month(uint16_t year, uint8_t month)
{
    static const uint8_t days[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
    if (month == 2 && (year % 4 == 0) && (year % 100 != 0 || year % 400 == 0))
        return 29;
    return days[month - 1];
}

/* Dzien tygodnia: 0 = niedziela (algorytm Sakamoto) */
static uint8_t day_of_week(uint16_t y, uint8_t m, uint8_t d)
{
    static const uint8_t t[12] = {0,3,2,5,0,3,5,1,4,6,2,4};
    if (m < 3) y--;
    return (uint8_t)((y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7);
}

/* Dodaje milisekundy do daty i czasu (z przejsciem przez polnoc, miesiac, rok) */
static void datetime_add_ms(GPS_DateTime *t, uint32_t add_ms)
{
    uint32_t ms = t->ms + add_ms;
    uint32_t sec = t->second + ms / 1000;
    uint32_t min = t->minute + sec / 60;
    uint32_t hour = t->hour + min / 60;
    uint32_t days = hour / 24;

    t->ms = (uint16_t)(ms % 1000);
    t->second = (uint8_t)(sec % 60);
    t->minute = (uint8_t)(min % 60);
    t->hour = (uint8_t)(hour % 24);

    while (days--)
    {
        t->day++;
        if (t->day > days_in_month(t->year, t->month))
        {
            t->day = 1;
            t->month++;
            if (t->month > 12)
            {
                t->month = 1;
                t->year++;
            }
        }
    }
}

/* ---------- Zdania NMEA ---------- */

#define MAX_FIELDS 20

/* Dzieli zdanie (bez '$' i bez "*hh") na pola. Puste pola -> "" */
static uint8_t split_fields(char *s, char *fields[])
{
    uint8_t n = 0;
    fields[n++] = s;
    while (*s && n < MAX_FIELDS)
    {
        if (*s == ',')
        {
            *s = '\0';
            fields[n++] = s + 1;
        }
        s++;
    }
    return n;
}

static void parse_rmc(char *f[], uint8_t n)
{
    if (n < 10)
        return;

    /* Czas i data - podawane takze bez fixa, gdy odbiornik juz je zna */
    if (strlen(f[1]) >= 6 && strlen(f[9]) == 6)
    {
        GPS_DateTime t;
        int32_t sec_e3;

        t.hour   = (uint8_t)parse_digits(f[1], 2);
        t.minute = (uint8_t)parse_digits(f[1] + 2, 2);
        if (!parse_fixed(f[1] + 4, 3, &sec_e3))
            sec_e3 = 0;
        t.second = (uint8_t)(sec_e3 / 1000);
        t.ms     = (uint16_t)(sec_e3 % 1000);

        t.day    = (uint8_t)parse_digits(f[9], 2);
        t.month  = (uint8_t)parse_digits(f[9] + 2, 2);
        t.year   = (uint16_t)(2000 + parse_digits(f[9] + 4, 2));

        /* Przed synchronizacja z satelitami modul potrafi podac date
           z 1980 lub 2080 roku - takiej nie uznajemy */
        if (t.year >= 2024 && t.year < 2080 && t.month >= 1 && t.month <= 12 &&
            t.day >= 1 && t.hour < 24 && t.minute < 60 && t.second < 60)
        {
            gps.utc = t;
            gps.time_valid = 1;
        }
    }

    gps.fix = (f[2][0] == 'A');

    if (gps.fix)
    {
        int32_t v;

        parse_coord(f[3], f[4], &gps.lat_e7);
        parse_coord(f[5], f[6], &gps.lon_e7);

        /* predkosc w wezlach * 1000 -> km/h * 10:  1 wezel = 1,852 km/h */
        if (parse_fixed(f[7], 3, &v))
            gps.speed_kmh_x10 = (uint16_t)(((uint32_t)v * 1852UL + 50000UL) / 100000UL);
        else
            gps.speed_kmh_x10 = 0;

        if (parse_fixed(f[8], 1, &v))
            gps.course_x10 = (uint16_t)v;
    }
    else
    {
        gps.speed_kmh_x10 = 0;
    }

    gps.last_rmc_tick = HAL_GetTick();
    new_data = 1;
}

static void parse_gga(char *f[], uint8_t n)
{
    if (n < 10)
        return;

    int32_t v;

    gps.fix_quality = (uint8_t)parse_digits(f[6], 1);
    gps.satellites  = (uint8_t)(parse_fixed(f[7], 0, &v) ? v : 0);
    gps.hdop_x10    = (uint16_t)(parse_fixed(f[8], 1, &v) ? v : 0);

    if (gps.fix_quality > 0 && parse_fixed(f[9], 1, &v))
        gps.alt_dm = v;
}

/* Cale zdanie bez '$', np. "GPRMC,....*6A" */
static void process_line(char *s)
{
    /* Suma kontrolna: XOR wszystkich znakow miedzy '$' a '*' */
    char *star = strrchr(s, '*');
    if (star == NULL || star[1] == '\0' || star[2] == '\0')
    {
        checksum_errors++;
        return;
    }

    uint8_t sum = 0;
    for (char *p = s; p < star; p++)
        sum ^= (uint8_t)*p;

    uint8_t hi = hex_value(star[1]);
    uint8_t lo = hex_value(star[2]);
    if (hi == 0xFF || lo == 0xFF || sum != (uint8_t)((hi << 4) | lo))
    {
        checksum_errors++;
        return;
    }
    *star = '\0';

    char *f[MAX_FIELDS];
    uint8_t n = split_fields(s, f);

    /* f[0] = "GPRMC" / "GNRMC" itd. - pomijamy 2 litery nadawcy */
    if (strlen(f[0]) != 5)
        return;

    if (strcmp(f[0] + 2, "RMC") == 0)
        parse_rmc(f, n);
    else if (strcmp(f[0] + 2, "GGA") == 0)
        parse_gga(f, n);
}

static void process_byte(uint8_t c)
{
    if (c == '$')
    {
        line_len = 0;
        line_active = 1;
        return;
    }

    if (!line_active)
        return;

    if (c == '\r' || c == '\n')
    {
        line[line_len] = '\0';
        line_active = 0;
        if (line_len > 0)
            process_line(line);
        return;
    }

    if (line_len < GPS_LINE_MAX)
        line[line_len++] = (char)c;
    else
        line_active = 0;            /* za dlugie - smieci, czekamy na '$' */
}

/* ---------- Odbior UART ---------- */

static void start_rx(void)
{
    HAL_UART_AbortReceive(&GPS_HUART);
    __HAL_UART_CLEAR_FLAG(&GPS_HUART, UART_CLEAR_OREF | UART_CLEAR_NEF |
                                      UART_CLEAR_FEF | UART_CLEAR_PEF);
    rx_rd = 0;
    line_active = 0;
    HAL_UART_Receive_DMA(&GPS_HUART, rx_buf, GPS_RX_BUF_SIZE);
}

void GPS_Init(void)
{
    memset(&gps, 0, sizeof(gps));
    start_rx();
}

void GPS_Process(void)
{
    /* Blad UART (np. przepelnienie) zatrzymuje DMA w HAL - wtedy restart */
    if (GPS_HUART.RxState != HAL_UART_STATE_BUSY_RX)
    {
        rx_restarts++;
        start_rx();
        return;
    }

    /* Pozycja zapisu DMA = rozmiar bufora - ile jeszcze zostalo do konca */
    uint16_t wr = (uint16_t)(GPS_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(GPS_HUART.hdmarx));
    if (wr >= GPS_RX_BUF_SIZE)
        wr = 0;

    while (rx_rd != wr)
    {
        process_byte(rx_buf[rx_rd]);
        rx_rd++;
        if (rx_rd >= GPS_RX_BUF_SIZE)
            rx_rd = 0;
    }
}

/* ---------- Odczyt danych ---------- */

void GPS_GetData(GPS_Data *out)
{
    *out = gps;
}

uint8_t GPS_NewData(void)
{
    uint8_t r = new_data;
    new_data = 0;
    return r;
}

uint8_t GPS_IsAlive(void)
{
    return (gps.last_rmc_tick != 0) &&
           (HAL_GetTick() - gps.last_rmc_tick < GPS_TIMEOUT_MS);
}

uint8_t GPS_HasFix(void)
{
    return GPS_IsAlive() && gps.fix;
}

uint8_t GPS_HasTime(void)
{
    return gps.time_valid;
}

uint8_t GPS_GetTimeNow(GPS_DateTime *out)
{
    if (!gps.time_valid)
        return 0;

    *out = gps.utc;
    datetime_add_ms(out, (HAL_GetTick() - gps.last_rmc_tick) + GPS_RX_DELAY_MS);
    return 1;
}

void GPS_UtcToLocalPL(const GPS_DateTime *utc, GPS_DateTime *local)
{
    /* Czas letni: od ostatniej niedzieli marca 01:00 UTC
                   do ostatniej niedzieli pazdziernika 01:00 UTC */
    uint8_t mar_last_sun = (uint8_t)(31 - day_of_week(utc->year, 3, 31));
    uint8_t oct_last_sun = (uint8_t)(31 - day_of_week(utc->year, 10, 31));

    /* Porownanie jako liczba MMDDhh */
    uint32_t now   = (uint32_t)utc->month * 10000 + utc->day * 100 + utc->hour;
    uint32_t start = 3UL  * 10000 + mar_last_sun * 100 + 1;
    uint32_t end   = 10UL * 10000 + oct_last_sun * 100 + 1;

    uint8_t summer = (now >= start && now < end);

    *local = *utc;
    datetime_add_ms(local, summer ? 2UL * 3600000UL : 1UL * 3600000UL);
}

uint32_t GPS_GetFatTime(void)
{
    GPS_DateTime utc, t;

    if (!GPS_GetTimeNow(&utc))
    {
        /* Czas nieznany: 2026-01-01 00:00:00 */
        return ((uint32_t)(2026 - 1980) << 25) | (1UL << 21) | (1UL << 16);
    }

    GPS_UtcToLocalPL(&utc, &t);

    return ((uint32_t)(t.year - 1980) << 25) |
           ((uint32_t)t.month  << 21) |
           ((uint32_t)t.day    << 16) |
           ((uint32_t)t.hour   << 11) |
           ((uint32_t)t.minute << 5)  |
           ((uint32_t)t.second / 2);
}

uint32_t GPS_GetChecksumErrors(void)
{
    return checksum_errors;
}

uint32_t GPS_GetRxRestarts(void)
{
    return rx_restarts;
}
