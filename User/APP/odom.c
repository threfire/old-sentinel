#include "odom.h"
#include <string.h>

#define ODOM_FRAME_LEN 28U

static odom_data_t odom_data;

static uint16_t odom_crc16(const uint8_t *data, uint8_t len)
{
    uint16_t crc = 0xFFFFU;
    for (uint8_t i = 0U; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            crc = (crc & 1U) != 0U ? (uint16_t)((crc >> 1) ^ 0xA001U) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

void odom_can_rx(uint16_t can_id, const uint8_t *data, uint8_t len, uint32_t timestamp)
{
    if (data == NULL || len < ODOM_FRAME_LEN || data[0] != 0xA5U || data[1] != 0x5AU ||
        odom_crc16(data, 26U) != (uint16_t)data[26] + ((uint16_t)data[27] << 8))
    {
        return;
    }

    odom_data.can_id = can_id;
    odom_data.data_len = len;
    memcpy(odom_data.raw, data, sizeof(odom_data.raw));
    memcpy(&odom_data.x_mm, &data[2], sizeof(float));
    memcpy(&odom_data.y_mm, &data[6], sizeof(float));
    memcpy(&odom_data.yaw_deg, &data[10], sizeof(float));
    memcpy(&odom_data.gyro_dps, &data[14], sizeof(float));
    memcpy(&odom_data.vx_mps, &data[18], sizeof(float));
    memcpy(&odom_data.vy_mps, &data[22], sizeof(float));
    odom_data.vx_mps *= 0.001f;
    odom_data.vy_mps *= 0.001f;
    odom_data.last_update_tick = timestamp;
    odom_data.valid = 1U;
}

const odom_data_t *odom_get_data(void)
{
    return &odom_data;
}
