/**
 * @file    logger.c
 * @brief   Zapis przejazdu na karte SD: pozycja i czas z GPS + predkosc z kontaktronu
 */
#include "logger.h"
#include "main.h"
#include "fatfs.h"      /* USERPath, FatFs - generowane przez CubeMX */
#include "gps.h"
#include "wheel.h"
#include <stdio.h>
#include <string.h>

/* ---------- Zmienne ---------- */

static FATFS fs;
static FIL   file;
static uint8_t mounted = 0;

static Logger_State state = LOG_NO_CARD;
static char     file_name[20] = "";
static uint32_t line_count = 0;

static char     buf[LOG_BUF_SIZE];
static uint16_t buf_len = 0;

static uint32_t start_tick = 0;
static uint32_t last_log = 0;
static uint32_t last_sync = 0;

static const char CSV_HEADER[] =
    "czas_utc,czas_od_startu_s,gps_fix,satelity,szerokosc,dlugosc,"
    "wysokosc_m,hdop,v_gps_kmh,kurs_st,v_kolo_kmh,dystans_m,v_sr_kmh,obroty\r\n";

/* ---------- Pomocnicze ---------- */

static uint8_t mount(void)
{
    if (!mounted)
        mounted = (f_mount(&fs, USERPath, 1) == FR_OK);
    return mounted;
}

static void fail(void)
{
    f_close(&file);
    f_mount(NULL, USERPath, 0);     /* przy nastepnym starcie montuj od nowa */
    mounted = 0;
    buf_len = 0;
    state = LOG_ERROR;
}

/* Zapis bufora z RAM na karte */
static uint8_t flush(void)
{
    if (buf_len == 0)
        return 1;

    UINT written;
    if (f_write(&file, buf, buf_len, &written) != FR_OK || written != buf_len)
        return 0;

    buf_len = 0;
    return 1;
}

static uint8_t append(const char *s, uint16_t len)
{
    if (buf_len + len > LOG_BUF_SIZE)
    {
        if (!flush())
            return 0;
    }
    memcpy(&buf[buf_len], s, len);
    buf_len += len;
    return 1;
}

/* Liczba w 1e-7 stopnia -> "52.2297000" */
static int fmt_coord(char *out, size_t size, int32_t v_e7)
{
    uint32_t a = (v_e7 < 0) ? (uint32_t)(-v_e7) : (uint32_t)v_e7;
    return snprintf(out, size, "%s%lu.%07lu", (v_e7 < 0) ? "-" : "",
                    (unsigned long)(a / 10000000UL), (unsigned long)(a % 10000000UL));
}

/* Wartosc * 10 -> "23.5" (takze ujemne) */
static int fmt_x10(char *out, size_t size, int32_t v_x10)
{
    uint32_t a = (v_x10 < 0) ? (uint32_t)(-v_x10) : (uint32_t)v_x10;
    return snprintf(out, size, "%s%lu.%lu", (v_x10 < 0) ? "-" : "",
                    (unsigned long)(a / 10), (unsigned long)(a % 10));
}

static uint8_t file_exists(const char *path)
{
    FILINFO fno;
    return f_stat(path, &fno) == FR_OK;
}

/* Wybor nazwy pliku i pelnej sciezki "0:/MMDDhhmm.CSV" */
static uint8_t make_path(char *path, size_t size)
{
    GPS_DateTime utc, t;

    if (GPS_GetTimeNow(&utc))
    {
        GPS_UtcToLocalPL(&utc, &t);
        snprintf(file_name, sizeof(file_name), "%02u%02u%02u%02u.CSV",
                 t.month, t.day, t.hour, t.minute);
        snprintf(path, size, "%s%s", USERPath, file_name);
        if (!file_exists(path))
            return 1;
    }

    /* Bez czasu (albo taka nazwa juz jest): pierwszy wolny numer */
    for (uint16_t n = 1; n <= 9999; n++)
    {
        snprintf(file_name, sizeof(file_name), "RIDE%04u.CSV", n);
        snprintf(path, size, "%s%s", USERPath, file_name);
        if (!file_exists(path))
            return 1;
    }
    return 0;
}

/* Jeden wiersz CSV z aktualnymi pomiarami */
static uint8_t write_row(uint32_t now)
{
    char line[200];
    char tmp[24];
    int  n = 0;
    GPS_Data g;
    GPS_DateTime t;

    GPS_GetData(&g);
    uint8_t fix = GPS_HasFix();

    /* czas_utc w formacie ISO 8601, pusty gdy GPS jeszcze nie zna czasu */
    if (GPS_GetTimeNow(&t))
        n += snprintf(line + n, sizeof(line) - n,
                      "%04u-%02u-%02uT%02u:%02u:%02u.%03uZ,",
                      t.year, t.month, t.day, t.hour, t.minute, t.second, t.ms);
    else
        n += snprintf(line + n, sizeof(line) - n, ",");

    /* czas od startu przejazdu w sekundach z dokladnoscia do 0,001 s */
    uint32_t el = now - start_tick;
    n += snprintf(line + n, sizeof(line) - n, "%lu.%03lu,%u,%u,",
                  (unsigned long)(el / 1000), (unsigned long)(el % 1000),
                  fix, g.satellites);

    /* pozycja - tylko przy fixie */
    if (fix)
    {
        fmt_coord(tmp, sizeof(tmp), g.lat_e7);
        n += snprintf(line + n, sizeof(line) - n, "%s,", tmp);
        fmt_coord(tmp, sizeof(tmp), g.lon_e7);
        n += snprintf(line + n, sizeof(line) - n, "%s,", tmp);
        fmt_x10(tmp, sizeof(tmp), g.alt_dm);
        n += snprintf(line + n, sizeof(line) - n, "%s,", tmp);
        fmt_x10(tmp, sizeof(tmp), g.hdop_x10);
        n += snprintf(line + n, sizeof(line) - n, "%s,", tmp);
        fmt_x10(tmp, sizeof(tmp), g.speed_kmh_x10);
        n += snprintf(line + n, sizeof(line) - n, "%s,", tmp);
        fmt_x10(tmp, sizeof(tmp), g.course_x10);
        n += snprintf(line + n, sizeof(line) - n, "%s,", tmp);
    }
    else
    {
        n += snprintf(line + n, sizeof(line) - n, ",,,,,,");
    }

    /* kontaktron */
    fmt_x10(tmp, sizeof(tmp), Wheel_GetSpeed_x10());
    n += snprintf(line + n, sizeof(line) - n, "%s,%lu,", tmp,
                  (unsigned long)Wheel_GetDistance_m());
    fmt_x10(tmp, sizeof(tmp), Wheel_GetAvgSpeed_x10());
    n += snprintf(line + n, sizeof(line) - n, "%s,%lu\r\n", tmp,
                  (unsigned long)Wheel_GetPulseCount());

    if (n <= 0 || n >= (int)sizeof(line))
        return 1;   /* nie powinno sie zdarzyc - pomijamy wiersz */

    line_count++;
    return append(line, (uint16_t)n);
}

/* ---------- Funkcje publiczne ---------- */

void Logger_Init(void)
{
    state = mount() ? LOG_IDLE : LOG_NO_CARD;
}

uint8_t Logger_Start(void)
{
    char path[24];

    /* Zapis juz trwa - nie zakladaj nowego pliku */
    if (state == LOG_RECORDING)
        return 1;

    if (!mount())
    {
        state = LOG_NO_CARD;
        return 0;
    }

    if (!make_path(path, sizeof(path)) ||
        f_open(&file, path, FA_CREATE_NEW | FA_WRITE) != FR_OK)
    {
        fail();
        return 0;
    }

    buf_len = 0;
    line_count = 0;
    start_tick = HAL_GetTick();
    last_log = start_tick - LOG_PERIOD_MS;  /* pierwszy wiersz od razu */
    last_sync = start_tick;

    if (!append(CSV_HEADER, sizeof(CSV_HEADER) - 1) || !flush() ||
        f_sync(&file) != FR_OK)
    {
        fail();
        return 0;
    }

    state = LOG_RECORDING;
    return 1;
}

void Logger_Stop(void)
{
    if (state != LOG_RECORDING)
        return;

    write_row(HAL_GetTick());   /* ostatni stan na koniec przejazdu */

    if (!flush() || f_close(&file) != FR_OK)
    {
        fail();
        return;
    }
    state = LOG_IDLE;
}

void Logger_Process(void)
{
    if (state != LOG_RECORDING)
        return;

    uint32_t now = HAL_GetTick();

    if (now - last_log >= LOG_PERIOD_MS)
    {
        last_log += LOG_PERIOD_MS;
        if (now - last_log >= LOG_PERIOD_MS)
            last_log = now;             /* dlugi przestoj (np. zapis na karte) */

        if (!write_row(now))
        {
            fail();
            return;
        }

        /* Pelny sektor w buforze -> na karte */
        if (buf_len >= 512 && !flush())
        {
            fail();
            return;
        }
    }

    if (now - last_sync >= LOG_SYNC_MS)
    {
        last_sync = now;
        if (!flush() || f_sync(&file) != FR_OK)
            fail();
    }
}

Logger_State Logger_GetState(void)
{
    return state;
}

const char *Logger_GetFileName(void)
{
    return file_name;
}

uint32_t Logger_GetLineCount(void)
{
    return line_count;
}
