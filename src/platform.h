/* platform.h - Hardware-Funktionen fuer STM32F401 */
#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    TOF_SENSOR_LEFT,
    TOF_SENSOR_FRONT,
    TOF_SENSOR_RIGHT,
    TOF_SENSOR_COUNT
} tof_sensor_id_t;

void     platform_init(void);
uint32_t millis(void);
void     delay_ms(uint32_t ms);
void     tof_xshut_set(tof_sensor_id_t sensor, bool enabled);

/* I2C Zugriff */
bool i2c_write(uint8_t addr, const uint8_t *data, uint8_t len);
bool i2c_read(uint8_t addr, uint8_t reg, uint8_t *data, uint8_t len);

/* Debug UART (PC6, 115200 Baud) */
void uart_print(const char *s);
void uart_print_number(uint32_t n);
void uart_print_int(int32_t n);

/* USART6 im LiDAR-Modus (PC6=TX, PC7=RX, 460800 Baud, RX-Ringpuffer per IRQ) */
void usart6_lidar_init(void);
void usart6_write(const uint8_t *data, uint16_t len);
bool usart6_read_byte(uint8_t *byte);
void usart6_flush_rx(void);

/* Signalausgang PC13 (HIGH wenn < 30mm, sonst LOW) */
void pc13_set(bool high);

#endif
