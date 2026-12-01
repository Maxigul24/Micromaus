/* Treiber fuer SLAMTEC RPLIDAR C1 (Standard-Scan-Protokoll, 460800 Baud). */
#ifndef RPLIDAR_C1_H
#define RPLIDAR_C1_H

#include "distance_sensors.h"
#include <stdbool.h>
#include <stdint.h>

bool rplidar_c1_init(void);
void rplidar_c1_update(uint32_t now);
bool rplidar_c1_get(distance_sensor_id_t id, distance_reading_t *reading);

#endif
