#include "code/estimator/sky_imu.h"
#include "code/common/sky_stamp.h"

#define ACC_LSB_G 4096
#define GYRO_LSB_10DPS 164
#define MAX_GYRO_RAW 49     /* 约 3 °/s */
#define ACC_SPAN_RAW 246    /* 峰峰值约 60 mg */
#define GYRO_SPAN_RAW 24    /* 峰峰值约 1.46 °/s */
#define SETTLE_US 250000u   /* 留出短按 S5 后的机械振动衰减时间 */

static int32_t rounded(int32_t value, int32_t divisor)
{
    return (value + (value < 0 ? -divisor / 2 : divisor / 2)) / divisor;
}

static int32_t gravity(unsigned axis)
{
    int32_t n = (int32_t)axis + 1;
    if (SKY_IMU_GRAVITY_AXIS == n) { return ACC_LSB_G; }
    if (SKY_IMU_GRAVITY_AXIS == -n) { return -ACC_LSB_G; }
    return 0;
}

static void cancel(sky_imu_t *imu)
{
    imu->samples = 0u;
    if (imu->cal == SKY_IMU_CAL_BUSY) { imu->cal = SKY_IMU_CAL_REJECT; }
    else if (imu->cal == SKY_IMU_CAL_AUTO) { imu->cal = SKY_IMU_CAL_WAIT; }
}

static uint8_t stationary(sky_imu_t *imu)
{
    const int16_t *r = imu->device.raw;
    int32_t norm2 = 0;
    for (unsigned i = 0u; i < 3u; ++i)
    {
        int32_t acc = r[i];
        int32_t gyro = r[i + 3u];
        if (acc < -4600 || acc > 4600 || gyro < -MAX_GYRO_RAW || gyro > MAX_GYRO_RAW)
        {
            return 0u;
        }
        norm2 += acc * acc;
        if (imu->cal == SKY_IMU_CAL_BUSY)
        {
            int32_t error = acc - gravity(i);
            if (error < -328 || error > 328) { return 0u; }
        }
    }
    /* 静止模长约 0.9..1.1 g。自动校陀螺时无需假定模块朝向。 */
    if (norm2 < 3686 * 3686 || norm2 > 4506 * 4506) { return 0u; }
    for (unsigned i = 0u; i < 6u; ++i)
    {
        if (!imu->samples || r[i] < imu->low[i]) { imu->low[i] = r[i]; }
        if (!imu->samples || r[i] > imu->high[i]) { imu->high[i] = r[i]; }
        if (imu->high[i] - imu->low[i] > (i < 3u ? ACC_SPAN_RAW : GYRO_SPAN_RAW))
        {
            return 0u;
        }
    }
    return 1u;
}

static void calibrate(sky_imu_t *imu)
{
    if (!stationary(imu)) { cancel(imu); return; }
    for (unsigned i = 0u; i < 6u; ++i)
    {
        if (!imu->samples) { imu->sum[i] = 0; }
        imu->sum[i] += imu->device.raw[i];
    }
    if (++imu->samples < SKY_IMU_CAL_SAMPLES) { return; }

    /* 整窗通过后一次提交，失败不改旧零偏。保留静止时的 1 g。 */
    for (unsigned i = 0u; i < 3u; ++i)
    {
        imu->gyro_bias_mdps[i] = rounded(imu->sum[i + 3u] * 10000, GYRO_LSB_10DPS * (int32_t)imu->samples);
        if (imu->cal == SKY_IMU_CAL_BUSY)
        {
            int32_t diff = imu->sum[i] - gravity(i) * imu->samples;
            imu->acc_bias_mg[i] = rounded(diff * 1000, ACC_LSB_G * (int32_t)imu->samples);
        }
        imu->rest_mg[i] = rounded(imu->sum[i] * 1000, ACC_LSB_G * (int32_t)imu->samples) -
                          imu->acc_bias_mg[i];
    }
    if (imu->cal == SKY_IMU_CAL_BUSY) { imu->acc_zero = 1u; }
    imu->zero_seq = imu->seq;
    imu->gyro_zero = 1u;
    imu->cal = SKY_IMU_CAL_DONE;
}

void sky_imu_init(sky_imu_t *imu, uint32_t now_us)
{
    *imu = (sky_imu_t){ .cal = SKY_IMU_CAL_WAIT };
    sky_imu660ra_init(&imu->device, now_us);
}

void sky_imu_update(sky_imu_t *imu, uint8_t request, uint8_t allowed)
{
    const sky_imu660ra_t *d = &imu->device;
    imu->valid = d->state == SKY_IMU_OK;
    if (!imu->valid || !allowed ||
        (imu->samples && sky_age_us(d->t_sample_us, imu->t_sample_us) > SKY_IMU_PERIOD_US + 2500u))
    {
        if (imu->cal == SKY_IMU_CAL_AUTO || imu->cal == SKY_IMU_CAL_BUSY) { cancel(imu); }
    }
    if (request && d->state != SKY_IMU_BOOT && d->state != SKY_IMU_WAIT)
    {
        imu->samples = 0u;
        imu->request_us = d->t_sample_us;
        imu->cal = allowed && imu->valid ? SKY_IMU_CAL_BUSY : SKY_IMU_CAL_REJECT;
    }
    if (!imu->valid || imu->seq == d->seq) { return; }
    imu->seq = d->seq;
    imu->t_sample_us = d->t_sample_us;
    /* 首次校零前若 S5 被拒绝，停车后仍允许自动校陀螺，避免姿态一直等待。 */
    if (allowed && !request && !imu->gyro_zero &&
        (imu->cal == SKY_IMU_CAL_WAIT || imu->cal == SKY_IMU_CAL_REJECT))
    {
        imu->cal = SKY_IMU_CAL_AUTO;
    }
    if (imu->cal == SKY_IMU_CAL_AUTO ||
        (imu->cal == SKY_IMU_CAL_BUSY && sky_age_us(d->t_sample_us, imu->request_us) >= SETTLE_US))
    {
        calibrate(imu);
    }
    for (unsigned i = 0u; i < 3u; ++i)
    {
        imu->acc_mg[i] = rounded((int32_t)d->raw[i] * 1000, ACC_LSB_G) - imu->acc_bias_mg[i];
        imu->gyro_mdps[i] = rounded((int32_t)d->raw[i + 3u] * 10000, GYRO_LSB_10DPS) - imu->gyro_bias_mdps[i];
    }
}
