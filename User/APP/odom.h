#ifndef ODOM_H
#define ODOM_H

#include <stdint.h>

typedef struct
{
    float x_mm;
    float y_mm;
    float yaw_deg;
    float gyro_dps;
    float vx_mps;
    float vy_mps;
    uint16_t can_id;
    uint8_t data_len;
    uint8_t valid;
    uint32_t last_update_tick;
    uint8_t raw[28];
} odom_data_t;

void odom_can_rx(uint16_t can_id, const uint8_t *data, uint8_t len, uint32_t timestamp);
const odom_data_t *odom_get_data(void);

#endif
