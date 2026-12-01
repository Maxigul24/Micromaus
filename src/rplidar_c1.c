/*
 * rplidar_c1.c - Treiber fuer SLAMTEC RPLIDAR C1 (Modell C1M1)
 *
 * Schnittstelle: USART6 (PC6=TX -> LiDAR RX gruen, PC7=RX <- LiDAR TX gelb)
 *                460800 Baud, 8N1, 3,3V TTL.
 *
 * Protokoll (Standard-SCAN 0xA5 0x20):
 *   Antwort-Deskriptor (7 Bytes): A5 5A 05 00 00 40 81
 *   Danach fortlaufend 5-Byte-Messpakete (Little Endian):
 *     Byte 0: Bit 0 = S (neuer Scan), Bit 1 = !S, Bits 7..2 = Quality
 *     Byte 1..2: Bit 0 = Checkbit (muss 1 sein), Bits 15..1 = angle_q6 (Grad * 64)
 *     Byte 3..4: distance_q2 (mm * 4, 0 = ungueltig / ausser Reichweite)
 *
 * Koordinatensystem (Datenblatt S. 11, Uhrzeigersinn):
 *   0 Grad = vorne, 90 Grad = rechts, 180 Grad = hinten, 270 Grad = links.
 */
#include "rplidar_c1.h"
#include "micromaus_config.h"
#include "platform.h"

#define LIDAR_SEKTOR_HALB_GRAD     8U     /* +/- 8 Grad Fenster um 0 / 90 / 270 Grad */
#define LIDAR_OUT_OF_RANGE_MM      8190U  /* kompatibel zu VL53L0X "ausser Reichweite" */
#define LIDAR_TIMEOUT_MS           1000U
#define LIDAR_SCAN_PUBLISH_MS      200U   /* Fallback-Veroeffentlichung falls S-Bit fehlt */
#define LIDAR_DESC_TIMEOUT_MS      1200U

static const uint8_t cmd_stop[2] = { 0xA5U, 0x25U };
static const uint8_t cmd_scan[2] = { 0xA5U, 0x20U };
static const uint8_t expected_desc[7] = {
    0xA5U, 0x5AU, 0x05U, 0x00U, 0x00U, 0x40U, 0x81U
};

static bool lidar_initialized;
static bool lidar_valid;
static uint32_t last_packet_ms;
static uint32_t last_publish_ms;

/* Aktuell laufender Scan (Minimum pro Sektor) und veroeffentlichte Werte */
static uint16_t cur_min_mm[DISTANCE_SENSOR_COUNT];
static uint16_t pub_dist_mm[DISTANCE_SENSOR_COUNT];

/* 5-Byte-Synchronisationspuffer fuer den Paketstream */
static uint8_t pkt[5];
static uint8_t pkt_len;

static void reset_current_scan(void)
{
    for (uint8_t i = 0; i < DISTANCE_SENSOR_COUNT; i++) {
        cur_min_mm[i] = 0xFFFFU;
    }
}

static void publish_scan(uint32_t now)
{
    for (uint8_t i = 0; i < DISTANCE_SENSOR_COUNT; i++) {
        pub_dist_mm[i] = (cur_min_mm[i] == 0xFFFFU) ? LIDAR_OUT_OF_RANGE_MM : cur_min_mm[i];
    }
    lidar_valid = true;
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

    if (new_scan) {
        publish_scan(now);
    }

    last_packet_ms = now;

    if (quality == 0U || dist_mm == 0U) {
        return;
    }

    int8_t sektor = -1;
    if (angle_deg <= LIDAR_SEKTOR_HALB_GRAD ||
        angle_deg >= (360U - LIDAR_SEKTOR_HALB_GRAD)) {
        sektor = (int8_t)DISTANCE_SENSOR_FRONT;
    } else if (angle_deg >= (90U - LIDAR_SEKTOR_HALB_GRAD) &&
               angle_deg <= (90U + LIDAR_SEKTOR_HALB_GRAD)) {
        sektor = (int8_t)DISTANCE_SENSOR_RIGHT;
    } else if (angle_deg >= (270U - LIDAR_SEKTOR_HALB_GRAD) &&
               angle_deg <= (270U + LIDAR_SEKTOR_HALB_GRAD)) {
        sektor = (int8_t)DISTANCE_SENSOR_LEFT;
    }

    if (sektor >= 0 && dist_mm < cur_min_mm[sektor]) {
        cur_min_mm[sektor] = dist_mm;
    }
}

bool rplidar_c1_init(void)
{
    usart6_lidar_init();

    lidar_initialized = false;
    lidar_valid = false;
    pkt_len = 0;
    reset_current_scan();
    for (uint8_t i = 0; i < DISTANCE_SENSOR_COUNT; i++) {
        pub_dist_mm[i] = LIDAR_OUT_OF_RANGE_MM;
    }

    /* RPLIDAR C1 benoetigt nach dem Einschalten kurz Zeit zum Hochfahren. */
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

    return false;
}

void rplidar_c1_update(uint32_t now)
{
    if (!lidar_initialized) {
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
                /* Resynchronisieren: aktuelles Byte koennte Byte 0 sein. */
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

    if (now - last_packet_ms > LIDAR_TIMEOUT_MS) {
        lidar_valid = false;
    } else if (now - last_publish_ms >= LIDAR_SCAN_PUBLISH_MS) {
        publish_scan(now);
    }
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
