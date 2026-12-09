/*
 * wand_fahrt.c - Fluessiger Micromaus-Wandfolger (LiDAR + IMU + Encoder)
 *
 * Verhalten:
 *   1. WAND_FOLGEN:
 *      - Folgt konstant der naechstgelegenen Seitenwand im Sollabstand (150 mm)
 *        per PD-Regler + LiDAR-Schraege-Korrektur (flacher Einlaufwinkel).
 *      - Naehert sich vorne eine Wand, bremst sie sanft ab statt abrupt zu stoppen.
 *   2. INNENECKE (Wand vorne <= INNENECKE_MM):
 *      - Waehlt anhand der LiDAR-Sektoren (L/R + 45-Grad-Diagonalen) die freie Seite.
 *      - Faehrt eine fluessige 90-Grad-Kurve (Radius ~80 mm, ohne Stillstand!) exakt
 *        ueber die Z-Achse der IMU (LSM6DSOX, Fallback auf Encoder-Bogenweg).
 *      - Nur bei sehr nahem Hindernis (<= NOTSTOPP_MM) dreht sie sauber auf der Stelle.
 *   3. AUSSENECKE (verfolgte Seitenwand endet ploetzlich >= AUSSENECKE_FREI_MM):
 *      - Faehrt NICHT geradeaus weiter, sondern schwenkt in einem fluessigen
 *        150-mm-Bogen (90 Grad per IMU) um die Aussenecke herum und faengt
 *        direkt wieder die Wand dahinter ein.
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
#define MOTOR_LINKS              MOTOR_2
#define MOTOR_RECHTS             MOTOR_1

/* Geschwindigkeiten (in Rad-RPM; bei 60 mm Rad ist 1 RPM = 3,14 mm/s) */
#define FAHR_RPM                 80   /* normale Fahrt (~251 mm/s) */
#define BREMS_MIN_RPM            40   /* sanftes Abbremsen vor einer Innenecke */
#define INNEN_AUSSEN_RPM         60   /* geschlossene Innenecke: enger Schwenk (R = 50 mm) */
#define INNEN_INNEN_RPM          0    /* inneres Rad bremst -> kein Anschlagen an der Wand */
#define AUSSEN_AUSSEN_RPM        70   /* Aussenecke fluessig: aeusseres Rad (R ~ 150 mm) */
#define AUSSEN_INNEN_RPM         35   /* Aussenecke fluessig: inneres Rad */
#define NOTDREH_RPM              35   /* Drehen auf der Stelle wenn sehr nah vor der Wand */

/* Abstands- und Eckenschwellen (mm) */
#define WAND_SOLL_MM             150  /* Sollabstand zur Seitenwand (15 cm) */
#define WAND_SICHT_MM            800  /* bis 80 cm wird die naehere Seitenwand verfolgt */
#define WAND_STABIL_MM           260  /* darunter gilt Wand als sicher verfolgt */
#define WAND_STABIL_ZEIT_MS      400U /* so lange stabil an Wand -> Aussenecke scharf */
#define WAND_WECHSEL_HYST_MM     25   /* Hysterese beim Wechsel auf die naehere Wand */

#define VORNE_BREMS_MM           480  /* ab 48 cm sanft Tempo reduzieren */
#define INNENECKE_MM             270  /* ab 27 cm enge 90-Grad-Kurve einleiten */
#define NOTSTOPP_MM              160  /* darunter sofort auf der Stelle 90 Grad drehen */
#define AUSSENECKE_FREI_MM       360  /* verfolgte Wand springt darueber -> Aussenecke! */
#define WAND_FREI_MM             320  /* ab hier gilt Richtung an einer Innenecke als offen */
#define TREFFER_MIN              2U   /* Entprellung Innenecke */
#define AUSSEN_TREFFER_MIN       3U   /* Entprellung Aussenecke (gegen kurzes Rauschen) */

/* PD + LiDAR-Schraege fuer ruhige Wandfahrt */
#define PD_INTERVALL_MS          50U
#define WAND_FEHLER_MAX_MM       100  /* begrenzt Einlaufwinkel bei grossem Abstand */
#define KP_X10                   3    /* 0,3 RPM pro mm Abstandsfehler */
#define KD_X100                  12   /* 0,12 RPM pro mm/s */
#define KW_X10                   5    /* LiDAR: 0,5 RPM pro mm Wand-Schraege (+/-20 Grad) */
#define PD_MAX_RPM               24   /* maximale Lenkkorrektur pro Rad */

/* 90 Grad auf der Stelle: Bogen pi * Spur / 4 (pi kuerzt sich heraus). */
#define TICKS_90GRAD  ((int32_t)((int64_t)SPURWEITE_MM * ENCODER_COUNTS_PER_REV / \
                                 (4 * RAD_DURCHMESSER_MM)))

typedef enum {
    WAND_KEINE = 0,
    WAND_LINKS = 1,
    WAND_RECHTS = 2
} wand_seite_t;

typedef enum {
    ZUSTAND_WAND_FOLGEN = 0,
    ZUSTAND_INNENECKE   = 1,
    ZUSTAND_AUSSENECKE  = 2
} fahrt_zustand_t;

typedef struct {
    uint32_t letzte_ms;
    int32_t fehler_alt;
    wand_seite_t seite_alt;
} wand_pd_t;

/* Non-static fuer direkten Einblick im PIO-Debugger (Watch-Fenster). */
volatile bool wand_gyro_ok;
volatile int32_t wand_gyro_bias;
volatile uint8_t wand_zustand;
volatile int32_t wand_winkel_grad;
volatile uint8_t wand_start_seite; /* 1=Links, 2=Rechts (erkannte Referenzwand beim Start) */
volatile uint16_t wand_start_l;
volatile uint16_t wand_start_v;
volatile uint16_t wand_start_r;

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

static bool ist_wand_sichtbar(distance_sensor_id_t id, uint16_t *mm)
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
        *summe += (int64_t)raw - wand_gyro_bias;
    }
    return true;
}

static int32_t gyro_winkel_mdeg(int64_t summe)
{
    int64_t mdeg = summe * LSM6DSOX_MDPS_PRO_LSB_X10 / (10 * LSM6DSOX_ODR_HZ);
    return (int32_t)(mdeg < 0 ? -mdeg : mdeg);
}

/* Kalibriert den Gyro-Nullpunkt erst, wenn die Maus wirklich ruhig steht
 * (z. B. nachdem sie auf den Boden gestellt wurde). */
static void gyro_kalibrieren(void)
{
    uint32_t gesamt_start = millis();

    while (millis() - gesamt_start < 4000U) {
        int64_t summe = 0;
        int16_t min_v = 32767;
        int16_t max_v = -32768;
        int32_t n = 0;
        uint32_t fenster_start = millis();

        /* 52 Messwerte (~0,5 s bei 104 Hz) sammeln und auf Stillstand pruefen. */
        while (n < 52) {
            int16_t raw;
            bool neu;
            distance_sensors_update(millis());
            if (!lsm6dsox_gyro_z(&raw, &neu) || millis() - fenster_start > 1500U) {
                wand_gyro_ok = false;
                return;
            }
            if (neu) {
                summe += raw;
                if (raw < min_v) min_v = raw;
                if (raw > max_v) max_v = raw;
                n++;
            }
        }

        /* Schwankung < 250 LSB (~4,4 Grad/s): Maus steht ruhig -> Bias uebernehmen. */
        if ((int32_t)max_v - (int32_t)min_v < 250) {
            wand_gyro_bias = (int32_t)(summe / n);
            return;
        }
    }

    /* Falls die Maus waehrend 4 s bewegt wurde, sicherheitshalber Fallback nutzen. */
    wand_gyro_ok = false;
}

/*
 * Fluessige Kurve oder Drehung um 'ziel_grad' (Standard 90 Grad), exakt ueber IMU.
 *   richtung:      -1 = links, +1 = rechts
 *   v_aussen:      Soll-RPM des aeusseren Rades (> 0)
 *   v_innen:       Soll-RPM des inneren Rades (> 0 = fluessiger Bogen, < 0 = auf der Stelle)
 *   wand_fang:     falls != WAND_KEINE (Aussenecke): ab 65 Grad frueh beenden,
 *                  sobald die Wand auf dieser Seite wieder nah (< 220 mm) erkannt wird.
 *   front_abbruch: falls true (Aussenecke): sofort abbrechen, wenn vorne <= 170 mm.
 * Rueckgabe: true = normal fertig, false = wegen Hindernis vorne abgebrochen.
 */
static bool fahre_kurve_90(int32_t richtung, int32_t v_aussen, int32_t v_innen,
                           wand_seite_t wand_fang, bool front_abbruch)
{
    bool auf_stelle = (v_innen < 0);
    int32_t links_rpm  = (richtung > 0) ? v_aussen : v_innen;
    int32_t rechts_rpm = (richtung > 0) ? v_innen  : v_aussen;
    int32_t v_diff = v_aussen - v_innen; /* > 0 */
    if (v_diff < 10) {
        v_diff = 10;
    }

    /* Zielwinkel inkl. Auslauf beim Hochrampen des inneren Rades:
     * Beim 60/0-Schwenk dreht sie waehrend des Hochrampens (0 -> 60 RPM) noch ~16 Grad weiter,
     * also bei ~74 Grad ausleiten -> landet sauber bei 90 Grad parallel zur neuen Wand! */
    int32_t ziel_mdeg = auf_stelle ? 76000 : 74000;

    /* Exakter Encoder-Fallback fuer beliebige Bogenradien (funktioniert auch mit nur 1 Encoder):
     * Ticks am linken Rad fuer 90 Grad = TICKS_90GRAD * 2 * |links_rpm| / (v_aussen - v_innen). */
    int32_t abs_l = betrag(links_rpm);
    int32_t ziel_ticks_l = (int32_t)((int64_t)TICKS_90GRAD * 2 * abs_l / v_diff);
    if (auf_stelle) {
        int32_t brems_ticks = (int32_t)((int64_t)abs_l * abs_l * ENCODER_COUNTS_PER_REV /
                                        (2 * RAMPE_ABTRIEB_RPM_PRO_S * 60));
        if (ziel_ticks_l > brems_ticks + 200) {
            ziel_ticks_l -= brems_ticks;
        }
    }

    /* Enge Zeitbegrenzung aus theoretischer 90-Grad-Dauer + 600 ms Reserve ->
     * macht unkontrolliertes Im-Kreis-Drehen physisch unmoeglich. */
    uint32_t soll_ms = (uint32_t)((int64_t)TICKS_90GRAD * 2 * 60000 /
                                  ((int64_t)v_diff * ENCODER_COUNTS_PER_REV));
    uint32_t max_ms = soll_ms + 700U;

    int64_t gyro_summe = 0;
    int32_t l0 = encoder_left_get_ticks();
    int32_t r0 = encoder_right_get_ticks();
    uint32_t start = millis();
    bool abgebrochen_vorne = false;

    wand_winkel_grad = 0;
    motor_control_set_speed(MOTOR_LINKS, links_rpm);
    motor_control_set_speed(MOTOR_RECHTS, rechts_rpm);

    while (1) {
        uint32_t now = millis();
        distance_sensors_update(now);

        /* Aktuellen Drehwinkel bestimmen (primaer IMU, Fallback Encoder). */
        int32_t winkel_mdeg = 0;
        if (wand_gyro_ok) {
            if (!gyro_integrieren(&gyro_summe)) {
                wand_gyro_ok = false; /* nahtlos auf Encoder-Fallback wechseln */
            } else {
                winkel_mdeg = gyro_winkel_mdeg(gyro_summe);
            }
        }
        if (!wand_gyro_ok) {
            int32_t dl = betrag(encoder_left_get_ticks() - l0);
            int32_t dr = betrag(encoder_right_get_ticks() - r0);
            /* Exakter Differenzwinkel ueber beide 8192-CPR-Encoder (unabhaengig davon,
             * welches Rad innen/aussen ist und funktioniert auch bei v_innen = 0):
             *   auf der Stelle: (dl + dr) / (2 * TICKS_90GRAD) * 90 Grad
             *   Vorwaertsbogen: |dl - dr| / (2 * TICKS_90GRAD) * 90 Grad */
            int32_t diff_ticks = auf_stelle ? (dl + dr) : betrag(dl - dr);
            if (diff_ticks > 0) {
                winkel_mdeg = (int32_t)((int64_t)diff_ticks * 90000 / (2 * TICKS_90GRAD));
            } else if (ziel_ticks_l > 0) {
                winkel_mdeg = (int32_t)((int64_t)dl * 90000 / ziel_ticks_l);
            }
        }
        wand_winkel_grad = winkel_mdeg / 1000;

        /* Sanftes Ausleiten im letzten Stueck (ab 64 Grad). */
        if (!auf_stelle && winkel_mdeg > 64000 && winkel_mdeg < ziel_mdeg) {
            int32_t fortschritt = (winkel_mdeg - 64000) * 100 / (ziel_mdeg - 64000);
            int32_t v_in_blend = v_innen + (v_aussen - v_innen) * fortschritt / 200;
            motor_control_set_speed(MOTOR_LINKS,  (richtung > 0) ? v_aussen : v_in_blend);
            motor_control_set_speed(MOTOR_RECHTS, (richtung > 0) ? v_in_blend : v_aussen);
        }

        if (winkel_mdeg >= ziel_mdeg) {
            break;
        }

        /* Aussenecke: ab 65 Grad frueh in Wandfolge wechseln, sobald die neue Wand da ist. */
        if (wand_fang != WAND_KEINE && winkel_mdeg >= 65000) {
            distance_sensor_id_t sid = (wand_fang == WAND_LINKS) ? DISTANCE_SENSOR_LEFT
                                                                 : DISTANCE_SENSOR_RIGHT;
            uint16_t d_wand = 0;
            if (lese_sensor(sid, &d_wand) && d_wand <= 220U) {
                break;
            }
        }

        /* Sicherheit bei Aussenecke: falls ploetzlich eine Wand direkt voraus auftaucht. */
        if (front_abbruch && winkel_mdeg >= 20000) {
            uint16_t vf = 0;
            if (lese_sensor(DISTANCE_SENSOR_FRONT, &vf) && vf <= 170U) {
                abgebrochen_vorne = true;
                break;
            }
        }

        motor_control_status_t ml, mr;
        motor_control_get_status(MOTOR_LINKS, &ml);
        motor_control_get_status(MOTOR_RECHTS, &mr);
        if (ml.blocked || mr.blocked) {
            stoppen();
            break;
        }

        if (now - start > max_ms) {
            break;
        }
    }

    if (auf_stelle) {
        stoppen();
    } else {
        /* Fluessiger Uebergang: direkt geradeaus weiterfahren ohne abzubremsen! */
        int32_t weiter_rpm = (v_aussen + v_innen) / 2;
        motor_control_set_speed(MOTOR_LINKS, weiter_rpm);
        motor_control_set_speed(MOTOR_RECHTS, weiter_rpm);
    }

    return !abgebrochen_vorne;
}

/* Waehlt an einer Innenecke die freie Seite (-1 = links, +1 = rechts) anhand von
 * Seiten- und 45-Grad-Diagonalsektoren des LiDAR (bzw. ToF). */
static int32_t freie_richtung_waehlen(wand_seite_t vorige_wand)
{
    uint16_t dl = 0, dr = 0;
    bool have_l = lese_sensor(DISTANCE_SENSOR_LEFT, &dl);
    bool have_r = lese_sensor(DISTANCE_SENSOR_RIGHT, &dr);

    int32_t platz_links = have_l ? (int32_t)dl : 0;
    int32_t platz_rechts = have_r ? (int32_t)dr : 0;

    /* Im LiDAR-Modus die 45-Grad-Diagonalen mit einbeziehen fuer klarere Entscheidung. */
    uint16_t fl = 0, fr = 0;
    if (distance_sensors_get_modus() == SENSOR_MODUS_LIDAR &&
        rplidar_c1_get_diag(&fl, &fr)) {
        if (fl < 8000U && platz_links < 8000) {
            platz_links = (platz_links * 2 + (int32_t)fl) / 3;
        }
        if (fr < 8000U && platz_rechts < 8000) {
            platz_rechts = (platz_rechts * 2 + (int32_t)fr) / 3;
        }
    }

    if (have_l && have_r) {
        if (platz_links >= WAND_FREI_MM && platz_rechts < WAND_FREI_MM) {
            return -1;
        }
        if (platz_rechts >= WAND_FREI_MM && platz_links < WAND_FREI_MM) {
            return +1;
        }
        if (betrag(platz_links - platz_rechts) > 40) {
            return (platz_links > platz_rechts) ? -1 : +1;
        }
    }

    /* Gleichstand oder nur ein Sensor aktiv: von der bisherigen Wand wegdrehen,
     * sodass die vordere Wand die neue Seitenwand wird. */
    if (vorige_wand == WAND_LINKS) {
        return +1;
    }
    if (vorige_wand == WAND_RECHTS) {
        return -1;
    }
    return (platz_links >= platz_rechts) ? -1 : +1;
}

/* PD + LiDAR-Schraege-Regler auf WAND_SOLL_MM zur naechstgelegenen Wand.
 * Liefert Lenkkorrektur in RPM (+ = nach links lenken). */
static int32_t pd_berechnen(wand_pd_t *pd, uint32_t now, uint16_t *akt_abstand_mm)
{
    uint16_t dl = 0, dr = 0;
    bool wl = ist_wand_sichtbar(DISTANCE_SENSOR_LEFT, &dl);
    bool wr = ist_wand_sichtbar(DISTANCE_SENSOR_RIGHT, &dr);

    wand_seite_t seite = WAND_KEINE;
    int32_t fehler = 0;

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
        fehler = (int32_t)dl - WAND_SOLL_MM;
        *akt_abstand_mm = dl;
    } else if (seite == WAND_RECHTS) {
        fehler = WAND_SOLL_MM - (int32_t)dr;
        *akt_abstand_mm = dr;
    } else {
        *akt_abstand_mm = 8190U;
        pd->seite_alt = WAND_KEINE;
        pd->fehler_alt = 0;
        pd->letzte_ms = now;
        return 0;
    }

    uint32_t dt = now - pd->letzte_ms;
    if (seite != pd->seite_alt || dt == 0U) {
        pd->fehler_alt = fehler;
    }

    int32_t fehler_p = fehler;
    if (fehler_p > WAND_FEHLER_MAX_MM) fehler_p = WAND_FEHLER_MAX_MM;
    if (fehler_p < -WAND_FEHLER_MAX_MM) fehler_p = -WAND_FEHLER_MAX_MM;

    int32_t p_anteil = (fehler_p * KP_X10) / 10;
    int32_t d_anteil = dt ? ((fehler - pd->fehler_alt) * KD_X100 * 10) / (int32_t)dt : 0;
    int32_t w_anteil = 0;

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
    uart_print("Wandfahrt: Start (fluessiger Wandfolger, IMU + LiDAR/ToF)\r\n");

    wand_gyro_ok = lsm6dsox_init();
    if (wand_gyro_ok) {
        gyro_kalibrieren();
    }
    uart_print(wand_gyro_ok ? "Wandfahrt: IMU LSM6DSOX aktiv\r\n"
                            : "Wandfahrt: kein Gyro, nutze Encoder\r\n");

    /* Im LiDAR-Modus warten, bis der Rotor hochgelaufen ist und 2 volle 360-Grad-Scans
     * vorliegen (unabhaengig davon, ob vorne eine Wand zu sehen ist). */
    if (distance_sensors_get_modus() == SENSOR_MODUS_LIDAR) {
        uint32_t warte_start = millis();
        while (rplidar_c1_get_scan_count() < 2U &&
               millis() - warte_start < 5000U) {
            distance_sensors_update(millis());
        }
    } else {
        warte_ms(300U);
    }

    /* Referenzwand sofort aus den beiden Seitensensoren (L vs. R) waehlen:
     * die Maus steht beim Einschalten mit einer Seite zur Wand -> immer die naehere
     * Seite als Startwand uebernehmen und sofort daran entlang losfahren! */
    uint16_t start_l = 8190U, start_v = 8190U, start_r = 8190U;
    lese_sensor(DISTANCE_SENSOR_LEFT, &start_l);
    lese_sensor(DISTANCE_SENSOR_FRONT, &start_v);
    lese_sensor(DISTANCE_SENSOR_RIGHT, &start_r);
    wand_start_l = start_l;
    wand_start_v = start_v;
    wand_start_r = start_r;

    wand_seite_t ref_wand = WAND_KEINE;
    if (start_l < 8000U || start_r < 8000U) {
        ref_wand = (start_l <= start_r) ? WAND_LINKS : WAND_RECHTS;
    }
    wand_start_seite = (uint8_t)ref_wand;

    uint32_t fahrt_start_ms = millis();
    wand_pd_t pd = { fahrt_start_ms, 0, ref_wand };
    wand_seite_t stabile_wand = ref_wand;
    uint32_t wand_stabil_seit_ms = fahrt_start_ms;
    uint32_t wand_zuletzt_nah_ms = fahrt_start_ms;
    uint32_t letzte_scan_pruef_ms = fahrt_start_ms;
    /* Erste 800 ms keine Aussenecke ausloesen, damit sie sauber an der Startwand anfaehrt. */
    uint32_t letzte_kurve_ms = fahrt_start_ms + 400U;
    uint32_t letzter_lidar_scan = rplidar_c1_get_scan_count();
    uint32_t min_scan_fuer_ecke = letzter_lidar_scan;
    uint8_t vorne_treffer = 0;
    uint8_t aussen_treffer = 0;

    /* Sofort an der Referenzwand losfahren (keine Wartezeit auf Vorne-Sensor). */
    motor_control_set_speed(MOTOR_LINKS, FAHR_RPM);
    motor_control_set_speed(MOTOR_RECHTS, FAHR_RPM);

    wand_zustand = ZUSTAND_WAND_FOLGEN;

    while (1) {
        uint32_t now = millis();
        distance_sensors_update(now);

        /* Blockade-Erholung: falls ein Rad kurz haengt, freigeben. */
        motor_control_status_t ml, mr;
        motor_control_get_status(MOTOR_LINKS, &ml);
        motor_control_get_status(MOTOR_RECHTS, &mr);
        if (ml.blocked || mr.blocked) {
            stoppen();
            warte_ms(150U);
            pd.letzte_ms = millis();
            pd.fehler_alt = 0;
            continue;
        }

        /* Sensorpruefung fuer Innen- und Aussenecken: im LiDAR-Modus NUR einmal pro
         * wirklich neuem 360-Grad-Scan zaehlen (nie denselben alten Scan doppelt!),
         * im ToF-Modus alle 80 ms. Nach einer Kurve erst 2 neue Scans abwarten! */
        uint16_t vorne_mm = 8190U;
        bool hat_vorne = lese_sensor(DISTANCE_SENSOR_FRONT, &vorne_mm);
        bool ist_lidar = (distance_sensors_get_modus() == SENSOR_MODUS_LIDAR);
        uint32_t akt_scan = rplidar_c1_get_scan_count();
        bool neuer_messwert = ist_lidar ? (akt_scan != letzter_lidar_scan)
                                        : (now - letzte_scan_pruef_ms >= 80U);

        if (neuer_messwert) {
            letzter_lidar_scan = akt_scan;
            letzte_scan_pruef_ms = now;

            /* Innenecke erst pruefen, wenn nach einer Kurve 2 frische Scans da sind */
            bool ecke_freigegeben = ist_lidar ? (akt_scan >= min_scan_fuer_ecke)
                                              : (now >= letzte_kurve_ms);
            if (ecke_freigegeben && hat_vorne && vorne_mm <= INNENECKE_MM) {
                vorne_treffer++;
            } else {
                vorne_treffer = 0;
            }

            /* Aussenecke zaehlen: nur wenn wir zuvor stabil an einer Wand waren
             * und nicht gerade erst gestartet / aus einer Kurve gekommen sind. */
            if (stabile_wand != WAND_KEINE &&
                now >= letzte_kurve_ms &&
                now - wand_stabil_seit_ms >= WAND_STABIL_ZEIT_MS &&
                now - letzte_kurve_ms >= 400U &&
                (!hat_vorne || vorne_mm > INNENECKE_MM + 30U)) {
                distance_sensor_id_t sid = (stabile_wand == WAND_LINKS)
                                               ? DISTANCE_SENSOR_LEFT
                                               : DISTANCE_SENSOR_RIGHT;
                uint16_t d_seite = 0;
                if (lese_sensor(sid, &d_seite) && d_seite >= AUSSENECKE_FREI_MM) {
                    aussen_treffer++;
                } else {
                    aussen_treffer = 0;
                }
            } else {
                aussen_treffer = 0;
            }
        }

        /* === 1. INNENECKE: fluessige 90-Grad-Kurve in die freie Richtung === */
        if (vorne_treffer >= TREFFER_MIN) {
            vorne_treffer = 0;
            aussen_treffer = 0;
            wand_zustand = ZUSTAND_INNENECKE;

            int32_t richtung = freie_richtung_waehlen(pd.seite_alt);

            if (hat_vorne && vorne_mm <= NOTSTOPP_MM) {
                /* Zu nah fuer Bogen -> kurz stoppen und exakt 90 Grad auf der Stelle drehen */
                stoppen();
                fahre_kurve_90(richtung, NOTDREH_RPM, -NOTDREH_RPM, WAND_KEINE, false);
            } else {
                /* Fluessiger 80-mm-Bogen ohne anzuhalten! */
                fahre_kurve_90(richtung, INNEN_AUSSEN_RPM, INNEN_INNEN_RPM, WAND_KEINE, false);
            }

            /* Die bisherige vordere Wand liegt jetzt links (bei Rechtskurve) bzw. rechts. */
            pd.seite_alt = (richtung > 0) ? WAND_LINKS : WAND_RECHTS;
            pd.fehler_alt = 0;
            pd.letzte_ms = millis();
            stabile_wand = WAND_KEINE;
            letzte_kurve_ms = pd.letzte_ms + 300U;
            letzter_lidar_scan = rplidar_c1_get_scan_count();
            /* 2 frische Scans im Geradeauslauf abwarten, damit der alte Scan aus der Kurve
             * keine zweite/dritte Drehung (360 Grad!) ausloest. */
            min_scan_fuer_ecke = letzter_lidar_scan + 2U;
            wand_zustand = ZUSTAND_WAND_FOLGEN;
            continue;
        }

        /* === 2. AUSSENECKE: fluessiger 150-mm-Bogen um die Ecke herum === */
        if (aussen_treffer >= AUSSEN_TREFFER_MIN) {
            aussen_treffer = 0;
            vorne_treffer = 0;
            wand_zustand = ZUSTAND_AUSSENECKE;

            /* Links-Wand endet -> 90 Grad links herum; Rechts-Wand endet -> 90 Grad rechts herum. */
            int32_t richtung = (stabile_wand == WAND_LINKS) ? -1 : +1;
            wand_seite_t ziel_wand = stabile_wand;

            bool ok = fahre_kurve_90(richtung, AUSSEN_AUSSEN_RPM, AUSSEN_INNEN_RPM,
                                     ziel_wand, true);

            pd.seite_alt = ziel_wand;
            pd.fehler_alt = 0;
            pd.letzte_ms = millis();
            stabile_wand = WAND_KEINE;
            letzte_kurve_ms = pd.letzte_ms + 300U;
            letzter_lidar_scan = rplidar_c1_get_scan_count();
            min_scan_fuer_ecke = ok ? (letzter_lidar_scan + 2U) : letzter_lidar_scan;
            wand_zustand = ZUSTAND_WAND_FOLGEN;
            if (!ok) {
                /* Falls waehrend des Aussenecken-Bogens vorne eine Wand auftauchte -> sofort Innenecke */
                vorne_treffer = TREFFER_MIN;
            }
            continue;
        }

        /* === 3. WAND_FOLGEN: dynamisches Tempo + PD/Schraege an der naechsten Wand === */
        if (now - pd.letzte_ms >= PD_INTERVALL_MS) {
            uint16_t akt_abstand = 8190U;
            int32_t k = pd_berechnen(&pd, now, &akt_abstand);

            /* Stabil verfolgte Wand fuer Aussenecken-Erkennung merken.
             * Wichtig: nicht sofort loeschen wenn die Wand verschwindet, damit
             * aussen_treffer (2x in Folge offen) die Aussenecke ausloesen kann! */
            if (pd.seite_alt != WAND_KEINE && akt_abstand <= WAND_STABIL_MM) {
                if (stabile_wand != pd.seite_alt) {
                    stabile_wand = pd.seite_alt;
                    wand_stabil_seit_ms = now;
                }
                wand_zuletzt_nah_ms = now;
            } else if (stabile_wand != WAND_KEINE && now - wand_zuletzt_nah_ms > 1000U) {
                stabile_wand = WAND_KEINE;
            }

            /* Tempo vor einer naeher kommenden Wand sanft reduzieren (kein hartes Abbremsen). */
            int32_t basis_rpm = FAHR_RPM;
            if (hat_vorne && vorne_mm < VORNE_BREMS_MM) {
                if (vorne_mm <= INNENECKE_MM) {
                    basis_rpm = BREMS_MIN_RPM;
                } else {
                    int32_t span = VORNE_BREMS_MM - INNENECKE_MM;
                    int32_t rest = (int32_t)vorne_mm - INNENECKE_MM;
                    basis_rpm = BREMS_MIN_RPM +
                                rest * (FAHR_RPM - BREMS_MIN_RPM) / span;
                }
            }

            motor_control_set_speed(MOTOR_LINKS, basis_rpm - k);
            motor_control_set_speed(MOTOR_RECHTS, basis_rpm + k);
        }
    }
}
