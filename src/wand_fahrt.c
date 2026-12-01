/*
 * wand_fahrt.c - Wandfolger (100 mm Abstand) mit PD-Regler und 90-Grad-Eckendrehung
 *
 * Ablauf:
 *   1. Fahren entlang der naechsten Seitenwand (Sollabstand 100 mm) per PD-Regler.
 *   2. Trifft vorne eine Wand auf (<= ECKE_VORNE_MM), haelt die Maus an, prueft
 *      welcher Seitensensor ausser Reichweite (>= WAND_FREI_MM) ist und dreht
 *      um 90 Grad in diese Richtung (Gyro LSM6DSOX, Fallback auf Encoder).
 *   3. Danach wieder mit dem PD-Regler an der Wand entlang weiterfahren.
 */
#include "wand_fahrt.h"
#include "distance_sensors.h"
#include "encoder.h"
#include "lsm6dsox.h"
#include "micromaus_config.h"
#include "motor_control.h"
#include "platform.h"

/* Motor-Zuordnung: falls die Maus falschrum lenkt oder dreht, beide tauschen. */
#define MOTOR_LINKS            MOTOR_2
#define MOTOR_RECHTS           MOTOR_1

/* Fahr- und Sensorparameter */
#define FAHR_RPM               60   /* Grundgeschwindigkeit (~190 mm/s bei 60 mm Rad) */
#define DREH_RPM               35   /* Drehgeschwindigkeit auf der Stelle */
#define WAND_SOLL_MM           100  /* gewuenschter Wandabstand */
#define ECKE_VORNE_MM          100  /* ab hier vorne Ecke erkannt -> anhalten & drehen */
#define WAND_FREI_MM           250  /* darueber gilt Sensor als "ausser Reichweite" / offen */
#define SENSOR_WARTEZEIT_MS    300  /* frische Werte aller ToF-Sensoren abwarten */

/* PD-Regler fuer Wandabstand (Fehler in mm, positiv = nach links lenken).
 * Einstellen: erst KP erhoehen bis die Maus leicht pendelt, dann KD erhoehen. */
#define PD_INTERVALL_MS        100U
#define KP_X10                 4    /* 0,4 RPM pro mm Fehler */
#define KD_X100                10    /* 0,08 RPM pro mm/s */
#define PD_MAX_RPM             25   /* maximale Lenkkorrektur pro Rad */

/* 90 Grad auf der Stelle: Bogen pi * Spur / 4 (pi kuerzt sich heraus). */
#define TICKS_90GRAD  ((int32_t)((int64_t)SPURWEITE_MM * ENCODER_COUNTS_PER_REV / \
                                 (4 * RAD_DURCHMESSER_MM)))

typedef enum {
    WAND_KEINE = 0,
    WAND_LINKS = 1,
    WAND_RECHTS = 2
} wand_seite_t;

typedef struct {
    uint32_t letzte_ms;
    int32_t fehler_alt;
    wand_seite_t seite_alt;
} wand_pd_t;

static bool gyro_ok;
static int32_t gyro_bias;

static int32_t betrag(int32_t v)
{
    return v < 0 ? -v : v;
}

static bool lese_sensor(distance_sensor_id_t id, uint16_t *mm)
{
    distance_reading_t r;
    if (!distance_sensors_get(id, &r) || !r.initialized || !r.valid) {
        return false;
    }
    *mm = r.distance_mm;
    return true;
}

static bool ist_wand(distance_sensor_id_t id, uint16_t *mm)
{
    uint16_t d;
    if (!lese_sensor(id, &d) || d >= WAND_FREI_MM) {
        return false;
    }
    if (mm != 0) {
        *mm = d;
    }
    return true;
}

static bool ist_ausser_reichweite(distance_sensor_id_t id)
{
    uint16_t d;
    return lese_sensor(id, &d) && d >= WAND_FREI_MM;
}

static void warte_ms(uint32_t ms)
{
    uint32_t start = millis();
    while (millis() - start < ms) {
        distance_sensors_update(millis());
    }
}

static void stoppen(void)
{
    motor_control_set_speed(MOTOR_LINKS, 0);
    motor_control_set_speed(MOTOR_RECHTS, 0);
    motor_control_status_t l, r;
    do {
        distance_sensors_update(millis());
        motor_control_get_status(MOTOR_LINKS, &l);
        motor_control_get_status(MOTOR_RECHTS, &r);
    } while (l.target_rpm != 0 || r.target_rpm != 0);
}

static bool gyro_integrieren(int64_t *summe)
{
    int16_t raw;
    bool neu;
    if (!lsm6dsox_gyro_z(&raw, &neu)) {
        return false;
    }
    if (neu) {
        *summe += raw - gyro_bias;
    }
    return true;
}

static int32_t gyro_winkel_mdeg(int64_t summe)
{
    int64_t mdeg = summe * LSM6DSOX_MDPS_PRO_LSB_X10 / (10 * LSM6DSOX_ODR_HZ);
    return (int32_t)(mdeg < 0 ? -mdeg : mdeg);
}

static void gyro_kalibrieren(void)
{
    int64_t summe = 0;
    int32_t n = 0;
    uint32_t start = millis();
    while (n < LSM6DSOX_ODR_HZ) {
        int16_t raw;
        bool neu;
        if (!lsm6dsox_gyro_z(&raw, &neu) || millis() - start > 3000U) {
            gyro_ok = false;
            return;
        }
        if (neu) {
            summe += raw;
            n++;
        }
    }
    gyro_bias = (int32_t)(summe / n);
}

/* Dreht auf der Stelle um 'winkel_grad' (90 oder 180).
 * richtung: -1 = links, +1 = rechts. */
static void drehe_grad(int32_t richtung, int32_t winkel_grad)
{
    int32_t links_rpm = richtung > 0 ? DREH_RPM : -DREH_RPM;
    int32_t rechts_rpm = -links_rpm;
    int32_t ziel_ticks = (int32_t)((int64_t)TICKS_90GRAD * winkel_grad / 90);
    int32_t brems_ticks = (int32_t)((int64_t)DREH_RPM * DREH_RPM * ENCODER_COUNTS_PER_REV /
                                    (2 * RAMPE_ABTRIEB_RPM_PRO_S * 60));
    int32_t ziel_mdeg = winkel_grad * 1000;
    int32_t brems_mdeg = (int32_t)((int64_t)brems_ticks * 90000 / TICKS_90GRAD);
    uint32_t max_ms = (uint32_t)((int64_t)ziel_ticks * 60000 * 3 /
                                 ((int64_t)DREH_RPM * ENCODER_COUNTS_PER_REV)) + 2000U;

    int64_t gyro_summe = 0;
    int32_t l0 = encoder_left_get_ticks();
    int32_t r0 = encoder_right_get_ticks();
    uint32_t start = millis();

    motor_control_set_speed(MOTOR_LINKS, links_rpm);
    motor_control_set_speed(MOTOR_RECHTS, rechts_rpm);

    while (1) {
        if (gyro_ok) {
            if (!gyro_integrieren(&gyro_summe)) {
                uart_print("Wandfahrt: Gyro ausgefallen, Abbruch Drehung\r\n");
                break;
            }
            if (gyro_winkel_mdeg(gyro_summe) >= ziel_mdeg - brems_mdeg) {
                break;
            }
        } else {
            int32_t dl = betrag(encoder_left_get_ticks() - l0);
            int32_t dr = betrag(encoder_right_get_ticks() - r0);
            /* Falls nur ein Encoder zaehlt, dessen Wert nehmen, sonst Mittelwert. */
            int32_t weg = (dl > 0 && dr > 0) ? (dl + dr) / 2 : (dl > dr ? dl : dr);
            if (weg >= ziel_ticks - brems_ticks) {
                break;
            }
            distance_sensors_update(millis());
        }

        if (millis() - start > max_ms) {
            uart_print("Wandfahrt: Timeout bei Drehung\r\n");
            break;
        }
    }

    stoppen();
    if (gyro_ok) {
        uart_print("Drehung fertig: Ist=");
        uart_print_number((uint32_t)gyro_winkel_mdeg(gyro_summe) / 1000U);
        uart_print(" Soll=");
        uart_print_number((uint32_t)winkel_grad);
        uart_print(" Grad\r\n");
    }
}

/* PD-Regler auf 100 mm Wandabstand. Liefert Korrektur in RPM (+ = nach links lenken). */
static int32_t pd_berechnen(wand_pd_t *pd, uint32_t now)
{
    uint16_t dl = 0, dr = 0;
    bool wl = ist_wand(DISTANCE_SENSOR_LEFT, &dl);
    bool wr = ist_wand(DISTANCE_SENSOR_RIGHT, &dr);

    wand_seite_t seite = WAND_KEINE;
    int32_t fehler = 0;

    /* Bei zwei Waenden die bisherige halten, sonst die naehere waehlen. */
    if (wl && wr) {
        if (pd->seite_alt == WAND_LINKS || pd->seite_alt == WAND_RECHTS) {
            seite = pd->seite_alt;
        } else {
            seite = dl <= dr ? WAND_LINKS : WAND_RECHTS;
        }
    } else if (wl) {
        seite = WAND_LINKS;
    } else if (wr) {
        seite = WAND_RECHTS;
    }

    if (seite == WAND_LINKS) {
        /* Zu weit von linker Wand weg -> links > 100 -> Fehler > 0 -> nach links lenken */
        fehler = (int32_t)dl - WAND_SOLL_MM;
    } else if (seite == WAND_RECHTS) {
        /* Zu nah an rechter Wand -> rechts < 100 -> Fehler > 0 -> nach links lenken */
        fehler = WAND_SOLL_MM - (int32_t)dr;
    } else {
        pd->seite_alt = WAND_KEINE;
        pd->fehler_alt = 0;
        pd->letzte_ms = now;
        return 0;
    }

    uint32_t dt = now - pd->letzte_ms;
    if (seite != pd->seite_alt || dt == 0U) {
        pd->fehler_alt = fehler; /* kein D-Sprung beim Seitenwechsel */
    }

    int32_t p_anteil = (fehler * KP_X10) / 10;
    int32_t d_anteil = dt ? ((fehler - pd->fehler_alt) * KD_X100 * 10) / (int32_t)dt : 0;
    int32_t korrektur = p_anteil + d_anteil;

    pd->fehler_alt = fehler;
    pd->seite_alt = seite;
    pd->letzte_ms = now;

    if (korrektur > PD_MAX_RPM) korrektur = PD_MAX_RPM;
    if (korrektur < -PD_MAX_RPM) korrektur = -PD_MAX_RPM;
    return korrektur;
}

void wand_fahren(void)
{
    uart_print("Wandfahrt: Start (Sollabstand 100 mm, PD-Regler)\r\n");

    gyro_ok = lsm6dsox_init();
    if (gyro_ok) {
        gyro_kalibrieren();
    }
    uart_print(gyro_ok ? "Wandfahrt: Gyro ok\r\n"
                       : "Wandfahrt: kein Gyro, drehe per Encoder\r\n");

    warte_ms(SENSOR_WARTEZEIT_MS);

    wand_pd_t pd = { millis(), 0, WAND_KEINE };

    while (1) {
        uint32_t now = millis();
        distance_sensors_update(now);

        /* 1. Ecke voraus? */
        uint16_t vorne_mm = 0;
        if (lese_sensor(DISTANCE_SENSOR_FRONT, &vorne_mm) &&
            vorne_mm <= ECKE_VORNE_MM) {
            stoppen();
            warte_ms(SENSOR_WARTEZEIT_MS);

            bool links_frei = ist_ausser_reichweite(DISTANCE_SENSOR_LEFT);
            bool rechts_frei = ist_ausser_reichweite(DISTANCE_SENSOR_RIGHT);

            if (links_frei && !rechts_frei) {
                uart_print("Ecke: links frei -> 90 Grad links\r\n");
                drehe_grad(-1, 90);
            } else if (rechts_frei && !links_frei) {
                uart_print("Ecke: rechts frei -> 90 Grad rechts\r\n");
                drehe_grad(+1, 90);
            } else if (links_frei && rechts_frei) {
                /* Beide Seiten offen: bevorzugt nach links drehen */
                uart_print("Ecke: beide frei -> 90 Grad links\r\n");
                drehe_grad(-1, 90);
            } else {
                /* Sackgasse: wenden */
                uart_print("Ecke: Sackgasse -> 180 Grad wenden\r\n");
                drehe_grad(+1, 180);
            }

            warte_ms(SENSOR_WARTEZEIT_MS);
            pd.letzte_ms = millis();
            pd.fehler_alt = 0;
            pd.seite_alt = WAND_KEINE;
            continue;
        }

        /* 2. Geradeaus an der Wand entlang mit PD-Regler */
        if (now - pd.letzte_ms >= PD_INTERVALL_MS) {
            int32_t k = pd_berechnen(&pd, now);
            motor_control_set_speed(MOTOR_LINKS, FAHR_RPM - k);
            motor_control_set_speed(MOTOR_RECHTS, FAHR_RPM + k);
        }
    }
}
