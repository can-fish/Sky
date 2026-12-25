#include "imu660ra_mock.h"
#include <string.h>

mock_imu_t mock_imu;

#if SKY_IMU_ENABLED
/* 模拟丝印对应的 SPI 器件。异常帧通过 ERROR 返回给真正的驱动。 */
static const uint8_t expected_image[] = {
#include "code/bsp/sky_imu660ra_init.inc"
};

uint8_t sky_imu_port_init(void)
{
    if (!mock_imu.online) { return 0u; }
    mock_imu = (mock_imu_t){
        .online = 1u, .id = 0x24u, .init_status = 1u, .ready = 0xC0u,
        .raw = {41, -82, 4137, 16, -8, 0}
    };
    return 1u;
}

void sky_imu_port_abort(void)
{
    mock_imu.aborted = 1u;
    mock_imu.left = 0u;
}

uint8_t sky_imu_port_start(uint8_t *frame, uint8_t length)
{
    if (mock_imu.left || length < 2u) { return 0u; }
    mock_imu.frame = frame;
    mock_imu.length = mock_imu.left = length;
    return 1u;
}

sky_imu_transfer_t sky_imu_port_step(void)
{
    mock_imu_t *m = &mock_imu;
    if (!m->left) { return SKY_IMU_ERROR; }
    if (m->hang || --m->left) { return SKY_IMU_PENDING; }
    uint8_t *f = m->frame;
    uint8_t n = m->length;
    uint8_t reg = f[0];
    if (reg & 0x80u) { f[1] = 0xAAu; } /* dummy 不可当有效数据 */
    switch (reg)
    {
        case 0x80u:
            if (n != 3u && n != 26u) { return SKY_IMU_ERROR; }
            f[2] = m->id;
            if (n == 26u)
            {
                if (!m->power) { return SKY_IMU_ERROR; }
                f[5] = m->ready;
                for (unsigned i = 0u; i < 6u; ++i)
                {
                    f[14u + 2u * i] = (uint8_t)m->raw[i];
                    f[15u + 2u * i] = (uint8_t)((uint16_t)m->raw[i] >> 8);
                }
            }
            break;
        case 0x7Eu: m->reset = n == 2u && f[1] == 0xB6u; break;
        case 0x7Cu: if (!m->reset || f[1] != 0u) { return SKY_IMU_ERROR; } break;
        case 0x59u:
            if (f[1] == 0u) { m->prepared = 1u; }
            else if (f[1] == 1u && m->bytes == 8192u && !m->committed) { m->committed = 1u; }
            else { return SKY_IMU_ERROR; }
            break;
        case 0x5Bu:
            if (!m->prepared || n != 3u || f[1] > 15u) { return SKY_IMU_ERROR; }
            m->addr = (uint16_t)(2u * (f[1] + 16u * f[2]));
            break;
        case 0x5Eu:
            if (n != 33u || m->addr != m->bytes || m->bytes > 8160u ||
                memcmp(&f[1], &expected_image[m->addr], 32u)) { return SKY_IMU_ERROR; }
            m->bytes += 32u;
            break;
        case 0xA1u:
            if (!m->committed || n != 3u) { return SKY_IMU_ERROR; }
            f[2] = m->init_status;
            break;
        case 0x40u:
            if (n != 5u || !m->committed) { return SKY_IMU_ERROR; }
            memcpy(m->setup, &f[1], 4u);
            break;
        case 0x7Du: m->power = f[1]; break;
        case 0xC0u:
            if (n != 6u) { return SKY_IMU_ERROR; }
            memcpy(&f[2], m->setup, 4u);
            if (m->corrupt_readback) { f[3] ^= 1u; }
            break;
        case 0xFDu: f[2] = m->power; break;
        default: return SKY_IMU_ERROR;
    }
    return SKY_IMU_COMPLETE;
}
#endif
