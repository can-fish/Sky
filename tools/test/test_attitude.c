#include "sky_test.h"
#include "code/estimator/sky_attitude.h"
#include "code/estimator/sky_attitude_config.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static sky_attitude_t att;
static sky_imu_t imu;

/* 将独立的车体前右下测试向量转为模块读数，支持不同安装方向。 */
static void sensor(int32_t out[3], double front, double right, double down)
{
    int x = SKY_ATT_FORWARD_AXIS, z = -SKY_IMU_GRAVITY_AXIS;
    int ix = abs(x) - 1, iz = abs(z) - 1, iy = 3 - ix - iz;
    int sx = x > 0 ? 1 : -1, sz = z > 0 ? 1 : -1;
    int sy = ((ix + 1) % 3 == iy ? 1 : -1) * sx * sz;
    out[ix] = (int32_t)lround(front * 1000.0 * sx);
    out[iy] = (int32_t)lround(right * 1000.0 * sy);
    out[iz] = (int32_t)lround(down * 1000.0 * sz);
}

/* 已知欧拉角和欧拉角速率，生成比力和车体三轴角速度。 */
static void pose(double roll, double pitch, double dr, double dp, double dy, double lateral)
{
    const double rad = 0.017453292519943295;
    double sr = sin(roll*rad), cr = cos(roll*rad), sp = sin(pitch*rad), cp = cos(pitch*rad);
    sensor(imu.acc_mg, sp, -sr*cp + lateral, -cr*cp);
    sensor(imu.gyro_mdps, dr - sp*dy, cr*dp + sr*cp*dy, -sr*dp + cr*cp*dy);
}

static void step(uint32_t us, uint8_t can_align)
{
    ++imu.seq;
    imu.t_sample_us += us;
    sky_attitude_update(&att, &imu, imu.t_sample_us, can_align);
}

static void start(double roll, double pitch)
{
    memset(&att, 0, sizeof(att));
    memset(&imu, 0, sizeof(imu));
    imu.t_sample_us = UINT32_MAX - 490000u;
    imu.valid = 1u;
    pose(roll, pitch, 0, 0, 0, 0);
    step(5000u, 1u);
    CHECK(!att.valid, "no angles before gyro zero");
    imu.gyro_zero = 1u;
    imu.zero_seq = imu.seq + 1u;
    memcpy(imu.rest_mg, imu.acc_mg, sizeof(imu.rest_mg));
    step(5000u, 1u);
    CHECK(att.valid && att.yaw_ref == 1u && att.yaw_cdeg == 0, "align using calibration mean");
}

static void check_angles(double roll, double pitch, double yaw, double tolerance)
{
    printf("  roll=%7.2f pitch=%7.2f yaw=%7.2f  weight=%u%%\n",
           att.roll_cdeg/100.0, att.pitch_cdeg/100.0, att.yaw_cdeg/100.0, (unsigned)att.acc_weight_pct);
    CHECK(att.valid, "attitude valid");
    CHECK(fabs(att.roll_cdeg/100.0 - roll) < tolerance, "roll in degrees");
    CHECK(fabs(att.pitch_cdeg/100.0 - pitch) < tolerance, "pitch in degrees");
    CHECK(fabs(att.yaw_cdeg/100.0 - yaw) < tolerance, "yaw in degrees");
}

static void test_road(void)
{
    start(0, 0);
    for (int i = 1; i <= 200; ++i)
    {
        pose(0, i*0.06, 0, 12, 0, 0);
        step(5000u, 0u);
    }
    check_angles(0, 12, 0, 0.08);
    for (int i = 1; i <= 200; ++i)
    {
        pose(-i*0.05, 12, -10, 0, 0, 0);
        step(5000u, 0u);
    }
    check_angles(-10, 12, 0, 0.08);
    /* 在倾斜坡面绕竖直轴转弯，叠加 0.25 g，不能仅积车体 Z 轴。 */
    pose(-10, 12, 0, 0, 45, 0.25);
    for (int i = 0; i < 400; ++i) { step(5000u, 0u); }
    check_angles(-10, 12, 90, 0.15);
    CHECK(att.acc_weight_pct == 0 && abs(att.lateral_mg - 250) < 3, "turn rejects lateral force");
    pose(-10, 12, 0, 0, 0, 0);
    for (int i = 0; i < 200; ++i) { step(5000u, 0u); }
    CHECK(att.acc_weight_pct == 100 && abs(att.lateral_mg) < 2, "restore gravity correction after turn");

    start(0, 0);
    sensor(imu.acc_mg, 0.2, 0, -1);
    for (int i = 0; i < 400; ++i) { step(5000u, 0u); }
    CHECK(!att.pitch_cdeg && !att.acc_weight_pct, "longitudinal acceleration is not a slope");
    sensor(imu.acc_mg, 0, -0.2, -1);
    for (int i = 0; i < 400; ++i) { step(5000u, 0u); }
    CHECK(!att.roll_cdeg && att.lateral_mg == -200, "lateral acceleration near 1 g magnitude");
    sensor(imu.acc_mg, 0.2, 0, -2.5);
    step(5000u, 0u);
    CHECK(!att.acc_weight_pct && att.vertical_mg == -1500, "one-sample road shock");
    sensor(imu.acc_mg, 0, 0, 0);
    for (int i = 0; i < 20; ++i) { step(5000u, 0u); }
    check_angles(0, 0, 0, 0.01);
    CHECK(!att.acc_weight_pct, "near-zero specific force only propagates gyro");
    pose(0, 0, 0, 0, 0, 0);
    step(5000u, 0u);
    CHECK(att.acc_weight_pct == 2, "gradual return of gravity weight");

    start(20, -12);
    check_angles(20, -12, 0, 0.08);
    CHECK(abs(att.vertical_mg) <= 1 && !att.lateral_mg, "gravity removed on a slope");
    start(0, 0);
    pose(1, -1, 0, 0, 0, 0);
    for (int i = 0; i < 800; ++i) { step(5000u, 0u); }
    check_angles(1, -1, 0, 0.05);
}

static void test_timing(void)
{
    start(0, 0);
    pose(0, 0, 0, 0, 100, 0);
    for (int i = 0; i < 400; ++i)
    {
        step(i % 2 ? 6000u : 4000u, 0u);
        int16_t before = att.yaw_cdeg;
        sky_attitude_update(&att, &imu, imu.t_sample_us + 1000u, 0u);
        CHECK(att.yaw_cdeg == before, "duplicate timestamp sample must not be integrated twice");
    }
    check_angles(0, 0, -160, 0.05);
    CHECK(fabs(att.yaw_rate_dps - 100.0) < 0.1, "mapped right turn in body axes, independent of mounting");
    pose(0, 0, 0, 0, -100, 0);
    step(5000u, 0u);
    CHECK(att.yaw_rate_dps > 0 && att.yaw_rate_dps < 100, "filter attenuates one opposite sample");
    for (int i = 1; i < 100; ++i) { step(5000u, 0u); }
    CHECK(fabs(att.yaw_rate_dps + 100.0) < 0.1, "left yaw rate is negative");
    check_angles(0, 0, 150, 0.05);
    sky_attitude_update(&att, &imu, imu.t_sample_us + 20001u, 1u);
    CHECK(!att.valid, "expired sample suppresses old angles");
    pose(0, 0, 0, 0, 0, 0);
    step(25000u, 0u);
    for (int i = 0; i < 60; ++i) { step(5000u, 0u); }
    CHECK(!att.valid, "no silent restart while running");
    for (unsigned i = 1u; i < SKY_ATT_RELOCK_SAMPLES; ++i) { step(5000u, 1u); }
    CHECK(!att.valid, "need continuous stopped samples to restore reference");
    step(5000u, 1u);
    CHECK(att.yaw_ref == 2u && att.valid && !att.yaw_cdeg, "relock creates new heading reference");
    step(21000u, 1u);
    CHECK(!att.valid, "large timestamp gap invalidates even when current data is fresh");
    start(0, 0);
    sensor(imu.gyro_mdps, 1999, 0, 0);
    step(5000u, 0u);
    CHECK(!att.valid, "saturated gyroscope invalidates tracking");
}

int main(void)
{
    puts("== V0.9 road attitude, wrap, dynamic acceleration and recovery ==");
    test_road();
    test_timing();
    return sky_test_result();
}
