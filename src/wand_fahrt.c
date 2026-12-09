/*
 * wand_fahrt.c - Wandfolger mit PD-Regler und 90-Grad-Eckendrehung
 *
 * Ablauf:
 *   1. Immer der naechstgelegenen Seitenwand (Sollabstand 150 mm) per PD-Regler
 *      (im LiDAR-Modus zusaetzlich mit Wand-Schraege-Korrektur) folgen.
 *   2. Ist vorne eine Wand (<= ECKE_VORNE_MM), haelt die Maus an, holt frische
 *      Abstandswerte im Stillstand, prueft in welche Richtung frei ist (groesserer
 *      Seitenabstand) und dreht um 90 Grad dorthin.
 *   3. Danach folgt sie sofort wieder konstant der naechstgelegenen Seitenwand.
 */
#include "wand_fahrt.h"
#include "distance_sensors.h"
#include "encoder.h"
#include "lsm6dsox.h"
#include "micromaus_config.h"
#include "motor_control.h"
#include "platform.h"
#include "rplidar_c1.h"

/* Motor-Zuordnung: falls die Maus falschrum lenkt oder dreht, beide tauschen. */
#define MOTOR_LINKS            MOTOR_2
#define MOTOR_RECHTS           MOTOR_1

/* Fahr- und Sensorparameter */
#define FAHR_RPM               75   /* Grundgeschwindigkeit (~235 mm/s bei 60 mm Rad) */
#define DREH_RPM               40   /* Drehgeschwindigkeit auf der Stelle */
#define WAND_SOLL_MM           150  /* gewuenschter Wandabstand (15 cm) */
#define ECKE_VORNE_MM          210  /* abzgl. ~70 mm Bremsweg haelt sie ~14-15 cm vor der Wand */
#define ECKE_TREFFER_MIN       2U   /* mind. 2 Messungen in Folge <= ECKE_VORNE_MM */
#define WAND_SICHT_MM          650  /* bis 65 cm sieht der PD die naechste Wand und zieht sanft hin */
#define WAND_FREI_MM           300  /* ab 30 cm gilt eine Seite an einer Ecke als frei/offen */
#define WAND_FEHLER_MAX_MM     120  /* begrenzt den Einlaufwinkel, wenn die Wand noch weit weg ist */
#define WAND_WECHSEL_HYST_MM   20   /* Hysterese beim Wechsel auf die naehere Seitenwand */
#define SENSOR_WARTEZEIT_MS    300U /* frische Werte nach Stopp/Drehung abwarten */

/* PD-Regler fuer Wandabstand (Fehler in mm, positiv = nach links lenken). */
#define PD_INTERVALL_MS        100U
#define KP_X10                 3    /* 0,3 RPM pro mm Abstandsfehler */
#define KD_X100                14   /* 0,14 RPM pro mm/s (Daempfung) */
#define KW_X10                 5    /* nur LiDAR: 0,5 RPM pro mm Wand-Schraege (+/-20 Grad) */
#define PD_MAX_RPM             22   /* maximale Lenkkorrektur pro Rad */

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
    if (!lese_sensor(id, &d) || d >= WAND_SICHT_MM) {
        return false;
    }
    if (mm != 0) {
        *mm = d;
    }
    return true;
}

static void warte_ms(uint32_t ms)
{
    uint32_t start = millis();
    while (millis() - start < ms) {
        distance_sensors_update(millis());
    }
}

/* Wartet im Stillstand auf mindestens eine komplett neue LiDAR-Umdrehung
 * (ohne den Paketstrom zu zerreissen) bzw. auf neue ToF-Messungen. */
static void frische_sensoren_abwarten(uint32_t max_warte_ms)
{
    distance_sensors_update(millis());
    distance_sensors_flush();
    uint32_t ziel_scans = rplidar_c1_get_scan_count() + 2U;
    uint32_t start = millis();
    while (millis() - start < max_warte_ms) {
        distance_sensors_update(millis());
        if (distance_sensors_get_modus() == SENSOR_MODUS_LIDAR &&
            rplidar_c1_get_scan_count() >= ziel_scans) {
            break;
        }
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

/* Dreht auf der Stelle um 'winkel_grad' (z. B. 90 Grad).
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
    /* Enge Zeitbegrenzung (~1,3 s fuer 90 Grad), damit sie sich nie im Kreis dreht,
     * falls Gyro/Encoder einmal ausfallen. */
    uint32_t max_ms = (uint32_t)((int64_t)ziel_ticks * 60000 * 2 /
                                 ((int64_t)DREH_RPM * ENCODER_COUNTS_PER_REV)) + 300U;
    bool ist_lidar = distance_sensors_get_modus() == SENSOR_MODUS_LIDAR;

    int64_t gyro_summe = 0;
    int32_t l0 = encoder_left_get_ticks();
    int32_t r0 = encoder_right_get_ticks();
    uint32_t start = millis();

    motor_control_set_speed(MOTOR_LINKS, links_rpm);
    motor_control_set_speed(MOTOR_RECHTS, rechts_rpm);

    while (1) {
        /* Im LiDAR-Modus Ringpuffer weiter leeren (nicht-blockierend, <20 us),
         * damit der UART-Puffer waehrend der Drehung nicht ueberlaeuft. */
        if (ist_lidar) {
            distance_sensors_update(millis());
        }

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
            int32_t weg = (dl > 0 && dr > 0) ? (dl + dr) / 2 : (dl > dr ? dl : dr);
            if (weg >= ziel_ticks - brems_ticks) {
                break;
            }
            if (!ist_lidar) {
                distance_sensors_update(millis());
            }
        }

        motor_control_status_t l, r;
        motor_control_get_status(MOTOR_LINKS, &l);
        motor_control_get_status(MOTOR_RECHTS, &r);
        if (l.blocked || r.blocked) {
            uart_print("Wandfahrt: Rad blockiert bei Drehung\r\n");
            break;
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

/* PD-Regler auf WAND_SOLL_MM zur jeweils naeheren Wand.
 * Liefert Drehzahlkorrektur in RPM (+ = nach links lenken). */
static int32_t pd_berechnen(wand_pd_t *pd, uint32_t now)
{
    uint16_t dl = 0, dr = 0;
    bool wl = ist_wand(DISTANCE_SENSOR_LEFT, &dl);
    bool wr = ist_wand(DISTANCE_SENSOR_RIGHT, &dr);

    wand_seite_t seite = WAND_KEINE;
    int32_t fehler = 0;

    /* Immer der naeheren Wand folgen (mit kleiner Hysterese gegen Flattern in der Mitte). */
    if (wl && wr) {
        if (pd->seite_alt == WAND_LINKS) {
            seite = ((int32_t)dr + WAND_WECHSEL_HYST_MM < (int32_t)dl) ? WAND_RECHTS : WAND_LINKS;
        } else if (pd->seite_alt == WAND_RECHTS) {
            seite = ((int32_t)dl + WAND_WECHSEL_HYST_MM < (int32_t)dr) ? WAND_LINKS : WAND_RECHTS;
        } else {
            seite = (dl <= dr) ? WAND_LINKS : WAND_RECHTS;
        }
    } else if (wl) {
        seite = WAND_LINKS;
    } else if (wr) {
        seite = WAND_RECHTS;
    }

    if (seite == WAND_LINKS) {
        /* Zu weit von linker Wand weg -> dl > Soll -> Fehler > 0 -> nach links lenken */
        fehler = (int32_t)dl - WAND_SOLL_MM;
    } else if (seite == WAND_RECHTS) {
        /* Zu nah an rechter Wand -> dr < Soll -> Fehler > 0 -> nach links lenken */
        fehler = WAND_SOLL_MM - (int32_t)dr;
    } else {
        pd->seite_alt = WAND_KEINE;
        pd->fehler_alt = 0;
        pd->letzte_ms = now;
        return 0;
    }

    uint32_t dt = now - pd->letzte_ms;
    if (seite != pd->seite_alt || dt == 0U) {
        pd->fehler_alt = fehler; /* kein D-Sprung beim Wechsel auf die naehere Wand */
    }

    /* Abstandsfehler fuer P begrenzen, damit die Maus aus grosser Entfernung
     * in einem flachen Winkel (~15 Grad) sanft an die Wand herangleitet. */
    int32_t fehler_p = fehler;
    if (fehler_p > WAND_FEHLER_MAX_MM) fehler_p = WAND_FEHLER_MAX_MM;
    if (fehler_p < -WAND_FEHLER_MAX_MM) fehler_p = -WAND_FEHLER_MAX_MM;

    int32_t p_anteil = (fehler_p * KP_X10) / 10;
    int32_t d_anteil = dt ? ((fehler - pd->fehler_alt) * KD_X100 * 10) / (int32_t)dt : 0;
    int32_t w_anteil = 0;

    /* Im LiDAR-Modus zusaetzlich den Schraege-Winkel zur aktiven Wand ausregeln. */
    if (distance_sensors_get_modus() == SENSOR_MODUS_LIDAR) {
        int32_t tilt_mm = 0;
        distance_sensor_id_t s_id = (seite == WAND_LINKS) ? DISTANCE_SENSOR_LEFT
                                                          : DISTANCE_SENSOR_RIGHT;
        if (rplidar_c1_get_wall_tilt(s_id, &tilt_mm)) {
            w_anteil = (tilt_mm * KW_X10) / 10;
        }
    }

    int32_t korrektur = p_anteil + d_anteil + w_anteil;

    pd->fehler_alt = fehler;
    pd->seite_alt = seite;
    pd->letzte_ms = now;

    if (korrektur > PD_MAX_RPM) korrektur = PD_MAX_RPM;
    if (korrektur < -PD_MAX_RPM) korrektur = -PD_MAX_RPM;
    return korrektur;
}

void wand_fahren(void)
{
    uart_print("Wandfahrt: Start (Sollabstand 150 mm, PD-Regler)\r\n");

    gyro_ok = lsm6dsox_init();
    if (gyro_ok) {
        gyro_kalibrieren();
    }
    uart_print(gyro_ok ? "Wandfahrt: Gyro ok\r\n"
                       : "Wandfahrt: kein Gyro, drehe per Encoder\r\n");

    warte_ms(SENSOR_WARTEZEIT_MS);

    /* Im LiDAR-Modus warten, bis der Rotor hochgelaufen ist und echte Scans kommen. */
    if (distance_sensors_get_modus() == SENSOR_MODUS_LIDAR) {
        uint32_t warte_start = millis();
        uint16_t dummy = 0;
        while (!lese_sensor(DISTANCE_SENSOR_FRONT, &dummy) &&
               millis() - warte_start < 5000U) {
            distance_sensors_update(millis());
        }
    }

    wand_pd_t pd = { millis(), 0, WAND_KEINE };
    uint32_t letzte_vorne_pruef_ms = 0;
    uint8_t vorne_treffer = 0;

    while (1) {
        uint32_t now = millis();
        distance_sensors_update(now);

        /* Falls ein Rad blockiert war: kurz auf 0 setzen, um Blockade freizugeben. */
        motor_control_status_t ml, mr;
        motor_control_get_status(MOTOR_LINKS, &ml);
        motor_control_get_status(MOTOR_RECHTS, &mr);
        if (ml.blocked || mr.blocked) {
            stoppen();
            warte_ms(200U);
            pd.letzte_ms = millis();
            pd.fehler_alt = 0;
            continue;
        }

        /* 1. Wand voraus? Erst ausloesen, wenn vorne mehrfach in Folge <= ECKE_VORNE_MM */
        if (now - letzte_vorne_pruef_ms >= 50U) {
            letzte_vorne_pruef_ms = now;
            uint16_t vorne_mm = 0;
            if (lese_sensor(DISTANCE_SENSOR_FRONT, &vorne_mm) &&
                vorne_mm <= ECKE_VORNE_MM) {
                vorne_treffer++;
            } else {
                vorne_treffer = 0;
            }
        }

        if (vorne_treffer >= ECKE_TREFFER_MIN) {
            vorne_treffer = 0;
            wand_seite_t vorige_wand = pd.seite_alt;
            stoppen();

            /* Frische Messung im Stillstand holen (keine alten Punkte aus der Fahrt). */
            frische_sensoren_abwarten(SENSOR_WARTEZEIT_MS);

            uint16_t dl = 0, dr = 0;
            bool have_l = lese_sensor(DISTANCE_SENSOR_LEFT, &dl);
            bool have_r = lese_sensor(DISTANCE_SENSOR_RIGHT, &dr);
            bool links_frei = have_l && dl >= WAND_FREI_MM;
            bool rechts_frei = have_r && dr >= WAND_FREI_MM;
            int32_t dreh_richtung; /* -1 = links, +1 = rechts */

            if (links_frei && !rechts_frei) {
                dreh_richtung = -1;
            } else if (rechts_frei && !links_frei) {
                dreh_richtung = +1;
            } else if (have_l && have_r) {
                /* Beide frei oder beide nah: in die Richtung mit mehr Platz drehen. */
                dreh_richtung = (dl >= dr) ? -1 : +1;
            } else if (vorige_wand == WAND_LINKS || (have_l && !links_frei)) {
                /* Nur linker Sensor aktiv und Wand links -> 90 Grad nach rechts. */
                dreh_richtung = +1;
            } else {
                dreh_richtung = -1;
            }

            uart_print(dreh_richtung < 0 ? "Ecke: 90 Grad links\r\n"
                                         : "Ecke: 90 Grad rechts\r\n");
            drehe_grad(dreh_richtung, 90);

            /* Nach der Drehung Teil-Scans aus der Drehbewegung verwerfen und
             * frische Werte abwarten, damit der PD sofort die neue naechste Wand greift. */
            frische_sensoren_abwarten(SENSOR_WARTEZEIT_MS);
            pd.letzte_ms = millis();
            pd.fehler_alt = 0;
            pd.seite_alt = WAND_KEINE;
            continue;
        }

        /* 2. Konstant der naechstgelegenen Wand entlang fahren (PD-Regler) */
        if (now - pd.letzte_ms >= PD_INTERVALL_MS) {
            int32_t k = pd_berechnen(&pd, now);
            motor_control_set_speed(MOTOR_LINKS, FAHR_RPM - k);
            motor_control_set_speed(MOTOR_RECHTS, FAHR_RPM + k);
        }
    }
}
