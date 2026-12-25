#include "code/bsp/sky_mini_z129.h"
#include "code/common/sky_stamp.h"

#if SKY_Z129_MODE != SKY_Z129_OFF
#define SAMPLE_US 5000u
enum { IDLE, ANGLE, READ_REG6, RESPONSE };

uint8_t sky_z129_init(sky_z129_t *device)
{
    *device = (sky_z129_t){0};
    return sky_z129_port_init();
}

sky_z129_result_t sky_z129_poll(sky_z129_t *device, uint32_t now_us)
{
    uint32_t age = sky_age_us(now_us, device->started_us);
    if (device->phase == IDLE)
    {
        if (age < SAMPLE_US)
        {
            return SKY_Z129_NONE;
        }
        device->started_us = now_us;
#if SKY_Z129_MODE == SKY_Z129_SPI
        if (!sky_z129_port_send(0u))
        {
            return SKY_Z129_IO;
        }
        device->phase = ANGLE;
        return SKY_Z129_NONE;
#else
        return sky_z129_port_read(&device->raw);
#endif
    }

#if SKY_Z129_MODE == SKY_Z129_SPI
    /* 16 位角度帧、读寄存器 6 命令、回读帧分三个节拍完成。只读，不改芯片零点。
     * 先核对寄存器再发布，防止把断线时全零/全一误认成跨零点。 */
    uint16_t word = 0u;
    sky_z129_result_t result = sky_z129_port_read(&word);
    if (result == SKY_Z129_NONE)
    {
        return age > SAMPLE_US ? SKY_Z129_STALE : SKY_Z129_NONE;
    }
    uint8_t phase = device->phase;
    device->phase = IDLE;
    if (result != SKY_Z129_DATA || age > SAMPLE_US)
    {
        return age > SAMPLE_US ? SKY_Z129_STALE : SKY_Z129_IO;
    }
    if (phase == RESPONSE)
    {
        device->reg6 = (uint8_t)(word >> 8);
        return device->reg6 == SKY_Z129_REG6_EXPECTED ? SKY_Z129_DATA : SKY_Z129_CHECK;
    }
    if (phase == ANGLE)
    {
        device->raw = word >> 4;
    }
    if (!sky_z129_port_send(phase == ANGLE ? 0x4600u : 0u))
    {
        return SKY_Z129_IO;
    }
    device->phase = phase == ANGLE ? READ_REG6 : RESPONSE;
#endif
    return SKY_Z129_NONE;
}
#endif
