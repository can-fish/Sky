#include "code/actuator/sky_steer_angle.h"
#include "code/common/sky_stamp.h"

#if SKY_Z129_MODE != SKY_Z129_OFF
#define MAX_AGE_MS  15u
#define SETTLE_US   100000u

/* SPI 按单圈回绕，增量版按 16 位计数器回绕。 */
static int32_t delta(uint16_t raw, uint16_t zero)
{
    int32_t d = (int32_t)raw - (int32_t)zero;
    const int32_t wrap = (int32_t)SKY_Z129_MODULUS;
    if (d >= wrap / 2)
    {
        d -= wrap;
    }
    else if (d < -wrap / 2)
    {
        d += wrap;
    }
    return d;
}

static void collect_zero(sky_steer_angle_t *angle)
{
    if (!angle->cal_count)
    {
        angle->cal_anchor = angle->raw;
    }
    int32_t d = delta(angle->raw, angle->cal_anchor);
    if (d < -SKY_Z129_STABLE_COUNTS || d > SKY_Z129_STABLE_COUNTS)
    {
        angle->cal = SKY_CAL_REJECT;
        return;
    }
    angle->cal_sum += d;
    if (++angle->cal_count == SKY_Z129_ZERO_SAMPLES)
    {
        int32_t n = (int32_t)angle->cal_count;
        int32_t mean = (angle->cal_sum + (angle->cal_sum < 0 ? -n / 2 : n / 2)) / n;
        /* 只在整窗合格后提交新零位，失败保留上次标定。 */
        angle->zero = (uint16_t)((uint32_t)((int32_t)angle->cal_anchor + mean) % SKY_Z129_MODULUS);
        angle->calibrated = 1u;
        angle->cal = SKY_CAL_DONE;
    }
}

static sky_angle_state_t convert(sky_steer_angle_t *angle)
{
    if (!angle->calibrated)
    {
        return SKY_ANGLE_NO_ZERO;
    }
#if SKY_Z129_CPR == 0
    return SKY_ANGLE_SCALE;
#else
    int32_t counts = delta(angle->raw, angle->zero);
#if SKY_Z129_REVERSED
    counts = -counts;
#endif
    int64_t num = (int64_t)counts * 36000 * SKY_Z129_RATIO_NUM;
    int64_t den = (int64_t)SKY_Z129_CPR * SKY_Z129_RATIO_DEN;
    int64_t cdeg = (num + (num < 0 ? -den / 2 : den / 2)) / den;
    if (cdeg < -(int32_t)SKY_Z129_LIMIT_CDEG || cdeg > (int32_t)SKY_Z129_LIMIT_CDEG)
    {
        return SKY_ANGLE_RANGE;
    }
    angle->angle_cdeg = (int16_t)cdeg;
    return SKY_ANGLE_OK;
#endif
}

void sky_steer_angle_init(sky_steer_angle_t *angle)
{
    *angle = (sky_steer_angle_t){ .state = SKY_ANGLE_OFF };
    angle->state = sky_z129_init(&angle->device) ? SKY_ANGLE_WAIT : SKY_ANGLE_OFF;
#if SKY_Z129_ZERO_RAW >= 0
    angle->zero = SKY_Z129_ZERO_RAW;
    angle->calibrated = 1u;
#endif
}

void sky_steer_angle_poll(sky_steer_angle_t *angle, uint32_t now_us, uint8_t request, uint8_t allowed)
{
    if (angle->state == SKY_ANGLE_OFF)
    {
        return;
    }
    sky_z129_result_t result = sky_z129_poll(&angle->device, now_us);
    if (request)
    {
        angle->cal = allowed ? SKY_CAL_BUSY : SKY_CAL_REJECT;
        angle->cal_count = 0u;
        angle->cal_sum = 0;
        angle->cal_start_us = now_us;
    }
    if (angle->cal == SKY_CAL_BUSY && !allowed)
    {
        angle->cal = SKY_CAL_REJECT;
    }

    if (result == SKY_Z129_DATA)
    {
        angle->raw = angle->device.raw;
        angle->t_sample_us = angle->device.started_us;
        ++angle->seq;
        if (angle->cal == SKY_CAL_BUSY && sky_age_us(now_us, angle->cal_start_us) >= SETTLE_US)
        {
            collect_zero(angle);
        }
        angle->state = convert(angle);
    }
    else if (result == SKY_Z129_NONE)
    {
        if (angle->state < SKY_ANGLE_NO_ZERO || sky_fresh_ms(now_us, angle->t_sample_us, MAX_AGE_MS))
        {
            return;
        }
        angle->state = SKY_ANGLE_STALE;
    }
    else
    {
        angle->state = result == SKY_Z129_CHECK ? SKY_ANGLE_CHECK :
                       (result == SKY_Z129_STALE ? SKY_ANGLE_STALE : SKY_ANGLE_IO);
    }

    angle->valid = angle->state == SKY_ANGLE_OK;
    if (!angle->valid)
    {
        angle->angle_cdeg = 0;
    }
    if (angle->state < SKY_ANGLE_NO_ZERO && angle->cal == SKY_CAL_BUSY)
    {
        angle->cal = SKY_CAL_REJECT;
    }
}
#endif
