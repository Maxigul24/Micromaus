/*
 * vl53l0x.c - Minimaltreiber VL53L0X
 *
 * ST veroeffentlicht kein Registerhandbuch. Die Sequenzen stammen aus
 * der ST-API bzw. der Pololu-Bibliothek und muessen so bleiben.
 */
#include "vl53l0x.h"
#include "platform.h"

#define DEFAULT_ADDR 0x29
#define TIMEOUT_MS  100

static bool ok;             /* false sobald ein I2C-Zugriff scheitert */
volatile uint8_t vl53_last_err; /* 0=ok, 1=id, 2=spad_wait, 3=b0_rd, 4=b0_wr, 5=vhv, 6=phase, 7=ok, 8=addr */

static void wr(vl53l0x_t *sensor, uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    if (!i2c_write(sensor->address, b, 2)) ok = false;
}

static uint8_t rd(vl53l0x_t *sensor, uint8_t reg)
{
    uint8_t v = 0;
    if (!i2c_read(sensor->address, reg, &v, 1)) ok = false;
    return v;
}

/* Wartet bis (reg & mask) != 0 */
static bool wait_set(vl53l0x_t *sensor, uint8_t reg, uint8_t mask)
{
    uint32_t t = millis();
    while (!(rd(sensor, reg) & mask))
        if (!ok || millis() - t > TIMEOUT_MS) return false;
    return true;
}

/* Zugriff auf versteckte Register ein-/ausschalten */
static void hidden_open(vl53l0x_t *sensor)
{
    wr(sensor, 0x80, 0x01);
    wr(sensor, 0xFF, 0x01);
    wr(sensor, 0x00, 0x00);
}

static void hidden_close(vl53l0x_t *sensor)
{
    wr(sensor, 0x00, 0x01);
    wr(sensor, 0xFF, 0x00);
    wr(sensor, 0x80, 0x00);
}

static bool calibrate(vl53l0x_t *sensor, uint8_t vhv)
{
    wr(sensor, 0x00, 0x01 | vhv);
    if (!wait_set(sensor, 0x13, 0x07)) return false;
    wr(sensor, 0x0B, 0x01);
    wr(sensor, 0x00, 0x00);
    return ok;
}

/* Tuning-Werte von ST: {Register, Wert} */
static const uint8_t tuning[][2] =
{
    {0xFF,0x01}, {0x00,0x00}, {0xFF,0x00}, {0x09,0x00}, {0x10,0x00},
    {0x11,0x00}, {0x24,0x01}, {0x25,0xFF}, {0x75,0x00}, {0xFF,0x01},
    {0x4E,0x2C}, {0x48,0x00}, {0x30,0x20}, {0xFF,0x00}, {0x30,0x09},
    {0x54,0x00}, {0x31,0x04}, {0x32,0x03}, {0x40,0x83}, {0x46,0x25},
    {0x60,0x00}, {0x27,0x00}, {0x50,0x06}, {0x51,0x00}, {0x52,0x96},
    {0x56,0x08}, {0x57,0x30}, {0x61,0x00}, {0x62,0x00}, {0x64,0x00},
    {0x65,0x00}, {0x66,0xA0}, {0xFF,0x01}, {0x22,0x32}, {0x47,0x14},
    {0x49,0xFF}, {0x4A,0x00}, {0xFF,0x00}, {0x7A,0x0A}, {0x7B,0x00},
    {0x78,0x21}, {0xFF,0x01}, {0x23,0x34}, {0x42,0x00}, {0x44,0xFF},
    {0x45,0x26}, {0x46,0x05}, {0x40,0x40}, {0x0E,0x06}, {0x20,0x1A},
    {0x43,0x40}, {0xFF,0x00}, {0x34,0x03}, {0x35,0x44}, {0xFF,0x01},
    {0x31,0x04}, {0x4B,0x09}, {0x4C,0x05}, {0x4D,0x04}, {0xFF,0x00},
    {0x44,0x00}, {0x45,0x20}, {0x47,0x08}, {0x48,0x28}, {0x67,0x00},
    {0x70,0x04}, {0x71,0x01}, {0x72,0xFE}, {0x76,0x00}, {0x77,0x00},
    {0xFF,0x01}, {0x0D,0x01}, {0xFF,0x00}, {0x80,0x01}, {0x01,0xF8},
    {0xFF,0x01}, {0x8E,0x01}, {0x00,0x01}, {0xFF,0x00}, {0x80,0x00},
};

bool vl53l0x_init(vl53l0x_t *sensor, uint8_t address)
{
    if (sensor == 0 || address < 0x08 || address > 0x77) return false;

    sensor->address = DEFAULT_ADDR;
    sensor->stop_var = 0;
    ok = true;
    vl53_last_err = 0;
    if (rd(sensor, 0xC0) != 0xEE) { vl53_last_err = 1; return false; }  /* Model-ID pruefen */

    wr(sensor, 0x89, rd(sensor, 0x89) | 0x01);   /* I/O 2V8-Modus */
    wr(sensor, 0x88, 0x00);                      /* Standard-I2C */

    /* stop_variable + Referenz-SPAD-Info aus dem NVM lesen */
    hidden_open(sensor);
    sensor->stop_var = rd(sensor, 0x91);
    wr(sensor, 0xFF, 0x06); wr(sensor, 0x83, rd(sensor, 0x83) | 0x04);
    wr(sensor, 0xFF, 0x07); wr(sensor, 0x81, 0x01); wr(sensor, 0x80, 0x01); wr(sensor, 0x94, 0x6B); wr(sensor, 0x83, 0x00);
    if (!wait_set(sensor, 0x83, 0xFF)) { vl53_last_err = 2; return false; }
    wr(sensor, 0x83, 0x01);
    uint8_t info = rd(sensor, 0x92);             /* Bit7: Aperture, Bit0-6: Anzahl */
    wr(sensor, 0x81, 0x00); wr(sensor, 0xFF, 0x06); wr(sensor, 0x83, rd(sensor, 0x83) & ~0x04);
    wr(sensor, 0xFF, 0x01);
    hidden_close(sensor);

    /* Nur die ersten 'count' SPADs (ab 'first') aktiv lassen */
    uint8_t map[7] = { 0xB0 };                   /* map[0] = Registeradresse */
    if (!i2c_read(sensor->address, 0xB0, &map[1], 6)) { vl53_last_err = 3; return false; }
    wr(sensor, 0xFF, 0x01); wr(sensor, 0x4F, 0x00); wr(sensor, 0x4E, 0x2C); wr(sensor, 0xFF, 0x00); wr(sensor, 0xB6, 0xB4);

    uint8_t count = info & 0x7F;
    uint8_t first = (info & 0x80) ? 12 : 0;
    uint8_t n     = 0;
    for (uint8_t i = 0; i < 48; i++)
    {
        uint8_t *byte = &map[1 + i / 8];
        uint8_t  bit  = (uint8_t)(1U << (i % 8));
        if (i < first || n == count) *byte &= (uint8_t)~bit;
        else if (*byte & bit)        n++;
    }
    if (!i2c_write(sensor->address, map, 7)) { vl53_last_err = 4; return false; }

    for (uint32_t i = 0; i < sizeof(tuning) / 2; i++)
        wr(sensor, tuning[i][0], tuning[i][1]);

    wr(sensor, 0x0A, 0x04);                      /* Status "Messung fertig" in 0x13 */
    wr(sensor, 0x0B, 0x01);

    wr(sensor, 0x01, 0x01); if (!calibrate(sensor, 0x40)) { vl53_last_err = 5; return false; } /* VHV */
    wr(sensor, 0x01, 0x02); if (!calibrate(sensor, 0x00)) { vl53_last_err = 6; return false; } /* Phase */
    wr(sensor, 0x01, 0xE8);                      /* normale Mess-Sequenz */
    if (!ok) { vl53_last_err = 7; return false; }

    wr(sensor, 0x8A, address);                   /* neue 7-Bit-I2C-Adresse */
    if (!ok) { vl53_last_err = 8; return false; }
    sensor->address = address;
    return true;
}

bool vl53l0x_start(vl53l0x_t *sensor)
{
    if (sensor == 0) return false;
    ok = true;
    hidden_open(sensor);
    wr(sensor, 0x91, sensor->stop_var);
    hidden_close(sensor);
    wr(sensor, 0x00, 0x01);                      /* Einzelmessung starten */
    return ok;
}

bool vl53l0x_read_if_ready(vl53l0x_t *sensor, uint16_t *mm, bool *ready)
{
    if (sensor == 0 || mm == 0 || ready == 0) return false;
    *ready = false;
    ok = true;
    if (!(rd(sensor, 0x13) & 0x07)) return ok;

    uint8_t b[2];
    if (!i2c_read(sensor->address, 0x1E, b, 2)) return false;
    *mm = (uint16_t)(b[0] << 8 | b[1]);

    wr(sensor, 0x0B, 0x01);                      /* Status loeschen */
    *ready = ok;
    return ok;
}
