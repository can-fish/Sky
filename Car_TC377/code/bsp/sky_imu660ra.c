#include "code/bsp/sky_imu660ra.h"
#include "code/services/sky_periodic.h"
#include <string.h>

#if SKY_IMU_ENABLED
/* 逐飞 IMU660RA，ID 0x24。按 BMI270 寄存器协议分块加载，读帧跳过地址与 dummy。 */
static const uint8_t init_image[] = {
#include "code/bsp/sky_imu660ra_init.inc"
};
typedef char imu_image_size_check[(sizeof(init_image) == 8192u) ? 1 : -1];

#define BLOCK_BYTES 32u
#define FRAME_TIMEOUT_US 2000u
#define CHIP_ID 0x24u
#define READ_REG 0x80u
#define DATA_START 0x0Cu
#define DATA_END   0x17u

/* ACC_CONF, ACC_RANGE, GYR_CONF, GYR_RANGE */
static const uint8_t settings[] = {0xABu, 0x02u, 0xABu, 0x00u};
enum {
    SELECT_SPI, IDENTIFY, SOFT_RESET, RESELECT, RECHECK, DISABLE_APS,
    PREPARE, BLOCK_ADDRESS, BLOCK_WRITE, COMMIT, INTERNAL_STATUS,
    CONFIGURE, ENABLE_AXES, VERIFY_SETTINGS, VERIFY_POWER, SAMPLE
};

static uint8_t prepare(sky_imu660ra_t *d)
{
    uint8_t *f = d->frame;
    uint16_t word = d->offset / 2u;
    memset(f, 0, sizeof(d->frame));
    switch (d->phase)
    {
        case SELECT_SPI:
        case IDENTIFY:
        case RESELECT:
        case RECHECK:        f[0] = READ_REG; return 3u;
        case SOFT_RESET:     f[0] = 0x7Eu; f[1] = 0xB6u; return 2u;
        case DISABLE_APS:    f[0] = 0x7Cu; return 2u;
        case PREPARE:        f[0] = 0x59u; return 2u;
        case BLOCK_ADDRESS:
            f[0] = 0x5Bu;
            f[1] = (uint8_t)(word & 0x0Fu);
            f[2] = (uint8_t)(word >> 4);
            return 3u;
        case BLOCK_WRITE:
            f[0] = 0x5Eu;
            memcpy(&f[1], &init_image[d->offset], BLOCK_BYTES);
            return BLOCK_BYTES + 1u;
        case COMMIT:          f[0] = 0x59u; f[1] = 1u; return 2u;
        case INTERNAL_STATUS: f[0] = READ_REG | 0x21u; return 3u;
        case CONFIGURE:
            f[0] = 0x40u;
            memcpy(&f[1], settings, sizeof(settings));
            return 5u;
        case ENABLE_AXES:     f[0] = 0x7Du; f[1] = 0x0Eu; return 2u;
        case VERIFY_SETTINGS: f[0] = READ_REG | 0x40u; return 6u;
        case VERIFY_POWER:    f[0] = READ_REG | 0x7Du; return 3u;
        case SAMPLE:
            /* 同一片选下读取 ID、错误、就绪标志和六轴，防止拔线后把全 FF 当新样本。 */
            f[0] = READ_REG;
            return 2u + DATA_END + 1u;
        default: return 0u;
    }
}

static uint8_t finish(sky_imu660ra_t *d, uint32_t now_us)
{
    const uint8_t *r = &d->frame[2];
    d->delay_us = 500u; /* 兼容挂起模式下的写间隔 */
    switch (d->phase)
    {
        case IDENTIFY:
        case RECHECK:
            if (r[0] != CHIP_ID) { d->state = SKY_IMU_ID; }
            break;
        case SOFT_RESET: d->delay_us = 20000u; break;
        case BLOCK_WRITE:
            d->offset += BLOCK_BYTES;
            if (d->offset < sizeof(init_image))
            {
                d->phase = BLOCK_ADDRESS;
                return 0u;
            }
            break;
        case COMMIT: d->delay_us = 21000u; break;
        case INTERNAL_STATUS:
            if ((r[0] & 0x0Fu) != 1u) { d->state = SKY_IMU_CONFIG; }
            break;
        case ENABLE_AXES: d->delay_us = 80000u; break;
        case VERIFY_SETTINGS:
            if (memcmp(r, settings, sizeof(settings)) != 0) { d->state = SKY_IMU_CONFIG; }
            break;
        case VERIFY_POWER:
            if (r[0] != 0x0Eu) { d->state = SKY_IMU_CONFIG; break; }
            d->state = SKY_IMU_WAIT;
            d->base_us = now_us;
            d->enabled_us = now_us;
            break;
        case SAMPLE:
            if (r[0] != CHIP_ID || r[2] != 0u) { d->state = SKY_IMU_IO; return 0u; }
            if ((r[3] & 0xC0u) != 0xC0u) { return 0u; }
            for (unsigned i = 0u; i < 6u; ++i)
            {
                unsigned k = DATA_START + i * 2u;
                d->raw[i] = (int16_t)((uint16_t)r[k] | ((uint16_t)r[k + 1u] << 8));
            }
            d->t_sample_us = now_us;
            ++d->seq;
            d->state = SKY_IMU_OK;
            return 1u;
        default: break;
    }
    ++d->phase;
    return 0u;
}
#endif

void sky_imu660ra_init(sky_imu660ra_t *d, uint32_t now_us)
{
    *d = (sky_imu660ra_t){ .start_us = now_us, .delay_us = 20000u };
#if SKY_IMU_ENABLED
    d->state = sky_imu_port_init() ? SKY_IMU_BOOT : SKY_IMU_IO;
#endif
}

uint8_t sky_imu660ra_poll(sky_imu660ra_t *d, uint32_t now_us)
{
#if SKY_IMU_ENABLED
    if (d->state == SKY_IMU_OFF || d->state >= SKY_IMU_ID) { return 0u; }
    if ((d->state == SKY_IMU_OK && !sky_fresh_ms(now_us, d->t_sample_us, SKY_AGE_CONTROL_MS)) ||
        (d->state == SKY_IMU_WAIT && !sky_fresh_ms(now_us, d->enabled_us, SKY_AGE_CONTROL_MS)))
    {
        d->state = SKY_IMU_STALE;
    }
    if (d->pending)
    {
        sky_imu_transfer_t result = sky_age_us(now_us, d->start_us) > FRAME_TIMEOUT_US ?
                                    SKY_IMU_ERROR : sky_imu_port_step();
        if (result == SKY_IMU_PENDING) { return 0u; }
        d->pending = 0u;
        if (result == SKY_IMU_ERROR)
        {
            sky_imu_port_abort();
            d->state = SKY_IMU_IO;
            return 0u;
        }
        d->start_us = now_us;
        return finish(d, now_us);
    }
    if (d->phase == SAMPLE)
    {
        if (!sky_periodic_take(&d->base_us, now_us, SKY_IMU_PERIOD_US)) { return 0u; }
    }
    else if (sky_age_us(now_us, d->start_us) < d->delay_us) { return 0u; }

    d->start_us = now_us;
    uint8_t length = prepare(d);
    if (!length || !sky_imu_port_start(d->frame, length))
    {
        sky_imu_port_abort();
        d->state = SKY_IMU_IO;
        return 0u;
    }
    d->pending = 1u;
#else
    (void)d;
    (void)now_us;
#endif
    return 0u;
}
