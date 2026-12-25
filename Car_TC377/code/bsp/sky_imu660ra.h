#ifndef SKY_IMU660RA_H
#define SKY_IMU660RA_H

#include <stdint.h>
#include "code/bsp/sky_imu660ra_config.h"

typedef enum {
    SKY_IMU_OFF = 0, SKY_IMU_BOOT, SKY_IMU_WAIT, SKY_IMU_OK, SKY_IMU_STALE,
    SKY_IMU_ID, SKY_IMU_CONFIG, SKY_IMU_IO
} sky_imu_state_t;

typedef struct {
    sky_imu_state_t state;
    uint32_t t_sample_us; /* 读取本帧的本地时间，不等于传感器的中断时间 */
    uint32_t seq;
    int16_t raw[6];       /* ax, ay, az, gx, gy, gz，±8 g、±2000 °/s */
    uint32_t start_us;
    uint32_t delay_us;
    uint32_t base_us;
    uint32_t enabled_us;
    uint16_t offset;
    uint8_t phase;
    uint8_t pending;
    uint8_t frame[33];
} sky_imu660ra_t;

void sky_imu660ra_init(sky_imu660ra_t *dev, uint32_t now_us);
/* 每次只推进一小步。仅取得一组新的六轴数据时返回 1。 */
uint8_t sky_imu660ra_poll(sky_imu660ra_t *dev, uint32_t now_us);

/* 一次交换持有 CS，首字节为地址。读操作覆盖传入缓冲，直到完成前保持其生命周期。 */
typedef enum { SKY_IMU_PENDING, SKY_IMU_COMPLETE, SKY_IMU_ERROR } sky_imu_transfer_t;
uint8_t sky_imu_port_init(void);
uint8_t sky_imu_port_start(uint8_t *frame, uint8_t length);
sky_imu_transfer_t sky_imu_port_step(void);
void sky_imu_port_abort(void);

#endif
