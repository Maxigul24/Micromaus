/*
 * rplidar_c1.c - Treiber fuer SLAMTEC RPLIDAR C1 (Modell C1M1)
 *
 * Schnittstelle: USART6 (PC6=TX -> LiDAR RX gruen, PC7=RX <- LiDAR TX gelb)
 *                460800 Baud, 8N1, 3,3V TTL.
 *
 * Koordinatensystem (Datenblatt S. 11, Uhrzeigersinn):
 *   0 Grad = vorne, 90 Grad = rechts, 180 Grad = hinten, 270 Grad = links.
 */
#include "rplidar_c1.h"
#include "micromaus_config.h"
#include "platform.h"

#define LIDAR_SEKTOR_HALB_GRAD     8U     /* +/- 8 Grad fuer L / V / R */
#define LIDAR_MIN_DIST_MM          60U    /* unter 60 mm: Blindbereich (50 mm) / eigenes Chassis */
#define LIDAR_MIN_PUNKTE           3U     /* mind. 3 Strahlen pro Sektor gegen Einzel-Ausreisser */
#define LIDAR_TILT_MAX_MM          650U   /* Reichweite fuer Wand-Schraege-Berechnung */
#define LIDAR_TILT_CLAMP_MM        120    /* begrenzt Schraege-Sprung an Wandkanten */
#define LIDAR_OUT_OF_RANGE_MM      8190U  /* kompatibel zu VL53L0X "ausser Reichweite" */
#define LIDAR_TIMEOUT_MS           1000U
#define LIDAR_SCAN_PUBLISH_MS      200U   /* Fallback falls S-Bit einmal verpasst wurde */
#define LIDAR_DESC_TIMEOUT_MS      1200U

/* 4 Teilsektoren fuer Wand-Schraege:
 * 0 = L vorne (285..295), 1 = L hinten (245..255),
 * 2 = R vorne (65..75),   3 = R hinten (105..115) */
#define TILT_L_FWD                 0U
#define TILT_L_BWD                 1U
#define TILT_R_FWD                 2U
#define TILT_R_BWD                 3U
#define TILT_COUNT                 4U

static const uint8_t cmd_stop[2] = { 0xA5U, 0x25U };
static const uint8_t cmd_scan[2] = { 0xA5U, 0x20U };
static const uint8_t expected_desc[7] = {
    0xA5U, 0x5AU, 0x05U, 0x00U, 0x00U, 0x40U, 0x81U
};

static bool lidar_initialized;
volatile bool lidar_valid; /* non-static fuer direkten Zugriff im PIO-Debugger (Watch) */
static bool lidar_got_sample;
static uint32_t lidar_scan_count;
static uint32_t last_packet_ms;
static uint32_t last_publish_ms;
static uint32_t last_retry_ms;

static uint32_t cur_sum_mm[DISTANCE_SENSOR_COUNT];
static uint16_t cur_cnt[DISTANCE_SENSOR_COUNT];
volatile uint16_t pub_dist_mm[DISTANCE_SENSOR_COUNT]; /* [0]=L, [1]=V, [2]=R in mm */

static uint32_t tilt_sum_mm[TILT_COUNT];
static uint16_t tilt_cnt[TILT_COUNT];
static uint16_t pub_tilt_mm[TILT_COUNT];

/* Diagonalsektoren vorne: [0]=vorne-links (315 Grad), [1]=vorne-rechts (45 Grad) */
static uint32_t diag_sum_mm[2];
static uint16_t diag_cnt[2];
volatile uint16_t pub_diag_mm[2];

static uint8_t pkt[5];
static uint8_t pkt_len;

static void reset_current_scan(void)
{
    for (uint8_t i = 0; i < DISTANCE_SENSOR_COUNT; i++) {
        cur_sum_mm[i] = 0;
        cur_cnt[i] = 0;
    }
    for (uint8_t i = 0; i < TILT_COUNT; i++) {
        tilt_sum_mm[i] = 0;
        tilt_cnt[i] = 0;
    }
    for (uint8_t i = 0; i < 2U; i++) {
        diag_sum_mm[i] = 0;
        diag_cnt[i] = 0;
    }
}

static void publish_scan(uint32_t now)
{
    for (uint8_t i = 0; i < DISTANCE_SENSOR_COUNT; i++) {
        pub_dist_mm[i] = (cur_cnt[i] < LIDAR_MIN_PUNKTE)
                             ? LIDAR_OUT_OF_RANGE_MM
                             : (uint16_t)(cur_sum_mm[i] / cur_cnt[i]);
    }
    for (uint8_t i = 0; i < TILT_COUNT; i++) {
        pub_tilt_mm[i] = (tilt_cnt[i] < 2U)
                             ? LIDAR_OUT_OF_RANGE_MM
                             : (uint16_t)(tilt_sum_mm[i] / tilt_cnt[i]);
    }
    for (uint8_t i = 0; i < 2U; i++) {
        pub_diag_mm[i] = (diag_cnt[i] < 2U)
                             ? LIDAR_OUT_OF_RANGE_MM
                             : (uint16_t)(diag_sum_mm[i] / diag_cnt[i]);
    }
    lidar_valid = true;
    lidar_scan_count++;
    last_publish_ms = now;
    reset_current_scan();
}

static bool wait_scan_descriptor(uint32_t timeout_ms)
{
    uint32_t start = millis();
    uint8_t matched = 0;

    while (millis() - start < timeout_ms) {
        uint8_t b;
        if (!usart6_read_byte(&b)) {
            continue;
        }
        if (b == expected_desc[matched]) {
            matched++;
            if (matched == sizeof(expected_desc)) {
                return true;
            }
        } else {
            matched = (b == expected_desc[0]) ? 1U : 0U;
        }
    }
    return false;
}

static bool packet_sync_ok(uint8_t b0, uint8_t b1)
{
    uint8_t s = b0 & 0x01U;
    uint8_t s_inv = (b0 >> 1) & 0x01U;
    uint8_t check = b1 & 0x01U;
    return (s != s_inv) && (check == 1U);
}

static void process_sample(uint8_t b0, uint8_t b1, uint8_t b2,
                           uint8_t b3, uint8_t b4, uint32_t now)
{
    bool new_scan = (b0 & 0x01U) != 0U;
    uint8_t quality = b0 >> 2;
    uint16_t angle_q6 = (uint16_t)((((uint16_t)b2 << 8) | b1) >> 1);
    uint16_t angle_deg = (uint16_t)((angle_q6 / 64U + LIDAR_WINKEL_OFFSET_GRAD) % 360U);
    uint16_t dist_q2 = (uint16_t)(((uint16_t)b4 << 8) | b3);
    uint16_t dist_mm = dist_q2 >> 2;

    if (new_scan && lidar_got_sample) {
        publish_scan(now);
    }

    lidar_got_sample = true;
    last_packet_ms = now;

    /* Ungueltige Punkte sowie Nahreflexionen (< 60 mm am eigenen Chassis) ignorieren. */
    if (quality == 0U || dist_mm < LIDAR_MIN_DIST_MM) {
        return;
    }

    /* Hauptsektoren: Vorne (0 Grad), Rechts (90 Grad), Links (270 Grad) */
    if (angle_deg <= LIDAR_SEKTOR_HALB_GRAD ||
        angle_deg >= (360U - LIDAR_SEKTOR_HALB_GRAD)) {
        cur_sum_mm[DISTANCE_SENSOR_FRONT] += dist_mm;
        cur_cnt[DISTANCE_SENSOR_FRONT]++;
    } else if (angle_deg >= (90U - LIDAR_SEKTOR_HALB_GRAD) &&
               angle_deg <= (90U + LIDAR_SEKTOR_HALB_GRAD)) {
        cur_sum_mm[DISTANCE_SENSOR_RIGHT] += dist_mm;
        cur_cnt[DISTANCE_SENSOR_RIGHT]++;
    } else if (angle_deg >= (270U - LIDAR_SEKTOR_HALB_GRAD) &&
               angle_deg <= (270U + LIDAR_SEKTOR_HALB_GRAD)) {
        cur_sum_mm[DISTANCE_SENSOR_LEFT] += dist_mm;
        cur_cnt[DISTANCE_SENSOR_LEFT]++;
    }

    /* Teilsektoren fuer Wand-Schraege (+/-20 Grad um 90 bzw. 270 Grad) */
    if (angle_deg >= 285U && angle_deg <= 295U) {
        tilt_sum_mm[TILT_L_FWD] += dist_mm;
        tilt_cnt[TILT_L_FWD]++;
    } else if (angle_deg >= 245U && angle_deg <= 255U) {
        tilt_sum_mm[TILT_L_BWD] += dist_mm;
        tilt_cnt[TILT_L_BWD]++;
    } else if (angle_deg >= 65U && angle_deg <= 75U) {
        tilt_sum_mm[TILT_R_FWD] += dist_mm;
        tilt_cnt[TILT_R_FWD]++;
    } else if (angle_deg >= 105U && angle_deg <= 115U) {
        tilt_sum_mm[TILT_R_BWD] += dist_mm;
        tilt_cnt[TILT_R_BWD]++;
    }

    /* Vordere Diagonalsektoren: 315 +/- 10 Grad (links) und 45 +/- 10 Grad (rechts) */
    if (angle_deg >= 305U && angle_deg <= 325U) {
        diag_sum_mm[0] += dist_mm;
        diag_cnt[0]++;
    } else if (angle_deg >= 35U && angle_deg <= 55U) {
        diag_sum_mm[1] += dist_mm;
        diag_cnt[1]++;
    }
}

bool rplidar_c1_init(void)
{
    usart6_lidar_init();

    lidar_initialized = false;
    lidar_valid = false;
    lidar_got_sample = false;
    lidar_scan_count = 0;
    pkt_len = 0;
    reset_current_scan();
    for (uint8_t i = 0; i < DISTANCE_SENSOR_COUNT; i++) {
        pub_dist_mm[i] = LIDAR_OUT_OF_RANGE_MM;
    }
    for (uint8_t i = 0; i < TILT_COUNT; i++) {
        pub_tilt_mm[i] = LIDAR_OUT_OF_RANGE_MM;
    }
    pub_diag_mm[0] = LIDAR_OUT_OF_RANGE_MM;
    pub_diag_mm[1] = LIDAR_OUT_OF_RANGE_MM;

    delay_ms(500);

    for (uint8_t versuch = 0; versuch < 2U; versuch++) {
        usart6_write(cmd_stop, sizeof(cmd_stop));
        delay_ms(20);
        usart6_flush_rx();

        usart6_write(cmd_scan, sizeof(cmd_scan));
        if (wait_scan_descriptor(LIDAR_DESC_TIMEOUT_MS)) {
            lidar_initialized = true;
            last_packet_ms = millis();
            last_publish_ms = last_packet_ms;
            return true;
        }
    }

    last_retry_ms = millis();
    return false;
}

void rplidar_c1_update(uint32_t now)
{
    if (!lidar_initialized) {
        if (now - last_retry_ms >= 1500U) {
            last_retry_ms = now;
            usart6_write(cmd_stop, sizeof(cmd_stop));
            delay_ms(20);
            usart6_flush_rx();
            pkt_len = 0;
            usart6_write(cmd_scan, sizeof(cmd_scan));
            if (wait_scan_descriptor(200U)) {
                lidar_initialized = true;
                last_packet_ms = millis();
                last_publish_ms = last_packet_ms;
            }
        }
        return;
    }

    uint8_t b;
    while (usart6_read_byte(&b)) {
        if (pkt_len == 0U) {
            uint8_t s = b & 0x01U;
            uint8_t s_inv = (b >> 1) & 0x01U;
            if (s != s_inv) {
                pkt[0] = b;
                pkt_len = 1U;
            }
        } else if (pkt_len == 1U) {
            if (packet_sync_ok(pkt[0], b)) {
                pkt[1] = b;
                pkt_len = 2U;
            } else {
                uint8_t s = b & 0x01U;
                uint8_t s_inv = (b >> 1) & 0x01U;
                if (s != s_inv) {
                    pkt[0] = b;
                    pkt_len = 1U;
                } else {
                    pkt_len = 0U;
                }
            }
        } else {
            pkt[pkt_len++] = b;
            if (pkt_len == 5U) {
                process_sample(pkt[0], pkt[1], pkt[2], pkt[3], pkt[4], now);
                pkt_len = 0U;
            }
        }
    }

    if (!lidar_got_sample || now - last_packet_ms > LIDAR_TIMEOUT_MS) {
        lidar_valid = false;
    } else if (now - last_publish_ms >= LIDAR_SCAN_PUBLISH_MS) {
        publish_scan(now);
    }
}

void rplidar_c1_flush_scan(void)
{
    /* KEIN usart6_flush_rx(), damit die 5-Byte-Paketsynchronisation erhalten bleibt!
     * Nur laufende Sektor-Summen leeren; die naechste volle Umdrehung liefert frische Werte. */
    reset_current_scan();
    last_publish_ms = millis();
}

uint32_t rplidar_c1_get_scan_count(void)
{
    return lidar_scan_count;
}

bool rplidar_c1_get(distance_sensor_id_t id, distance_reading_t *reading)
{
    if (reading == 0 || (uint32_t)id >= DISTANCE_SENSOR_COUNT) {
        return false;
    }
    reading->initialized = lidar_initialized;
    reading->valid = lidar_valid;
    reading->distance_mm = pub_dist_mm[id];
    return true;
}

bool rplidar_c1_get_wall_tilt(distance_sensor_id_t side, int32_t *tilt_mm)
{
    if (!lidar_initialized || !lidar_valid || tilt_mm == 0) {
        return false;
    }
    int32_t diff;
    if (side == DISTANCE_SENSOR_LEFT) {
        uint16_t fwd = pub_tilt_mm[TILT_L_FWD];
        uint16_t bwd = pub_tilt_mm[TILT_L_BWD];
        if (fwd >= LIDAR_TILT_MAX_MM || bwd >= LIDAR_TILT_MAX_MM) {
            return false;
        }
        diff = (int32_t)fwd - (int32_t)bwd;
    } else if (side == DISTANCE_SENSOR_RIGHT) {
        uint16_t fwd = pub_tilt_mm[TILT_R_FWD];
        uint16_t bwd = pub_tilt_mm[TILT_R_BWD];
        if (fwd >= LIDAR_TILT_MAX_MM || bwd >= LIDAR_TILT_MAX_MM) {
            return false;
        }
        diff = (int32_t)bwd - (int32_t)fwd;
    } else {
        return false;
    }

    if (diff > LIDAR_TILT_CLAMP_MM) diff = LIDAR_TILT_CLAMP_MM;
    if (diff < -LIDAR_TILT_CLAMP_MM) diff = -LIDAR_TILT_CLAMP_MM;
    *tilt_mm = diff;
    return true;
}

bool rplidar_c1_get_diag(uint16_t *fl_mm, uint16_t *fr_mm)
{
    if (!lidar_initialized || !lidar_valid || fl_mm == 0 || fr_mm == 0) {
        return false;
    }
    *fl_mm = pub_diag_mm[0];
    *fr_mm = pub_diag_mm[1];
    return true;
}
