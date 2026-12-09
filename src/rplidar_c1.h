/* Treiber fuer SLAMTEC RPLIDAR C1 (Standard-Scan-Protokoll, 460800 Baud). */
#ifndef RPLIDAR_C1_H
#define RPLIDAR_C1_H

#include "distance_sensors.h"
#include <stdbool.h>
#include <stdint.h>

bool rplidar_c1_init(void);
void rplidar_c1_update(uint32_t now);
void rplidar_c1_flush_scan(void);
uint32_t rplidar_c1_get_scan_count(void);
bool rplidar_c1_get(distance_sensor_id_t id, distance_reading_t *reading);

/* Schraege zur Seitenwand (LEFT oder RIGHT) in mm aus +/-20-Grad-Teilsektoren.
 * > 0: nach links lenken, < 0: nach rechts lenken. */
bool rplidar_c1_get_wall_tilt(distance_sensor_id_t side, int32_t *tilt_mm);

/* Vordere Diagonalsektoren: vorne-links (315 Grad) und vorne-rechts (45 Grad) in mm. */
bool rplidar_c1_get_diag(uint16_t *fl_mm, uint16_t *fr_mm);

#endif
