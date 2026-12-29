#ifndef SKY_GPS_H
#define SKY_GPS_H

#include "code/bsp/sky_tau1201.h"

/* 同一 UTC 的 GGA/RMC 分句等待上限，从首句接收时刻起算。 */
#define SKY_GPS_PAIR_US 30000u

typedef enum {
    SKY_GPS_OFF = 0, SKY_GPS_WAIT, SKY_GPS_NOFIX, SKY_GPS_OK, SKY_GPS_STALE, SKY_GPS_BAD, SKY_GPS_IO
} sky_gps_state_t;

/* CPU2 解析，CPU0 使用快照。时间戳是收到该 UTC 定位第一条有效语句的时刻。 */
typedef struct {
    sky_gps_fix_t fix;
    sky_gps_state_t state;
    uint32_t seq;
    uint32_t t_sample_us;
    uint32_t rx_bytes;
    uint32_t bad_frames;
    uint32_t io_errors;
    uint32_t poll_base_us;
    sky_tau1201_t rx;
    uint8_t have_gga;
    uint8_t have_rmc;
} sky_gps_t;

void sky_gps_init(sky_gps_t *gps, uint32_t now_us);
void sky_gps_poll(sky_gps_t *gps, uint32_t now_us);

#endif
