#ifndef CAR_CODE_SERVICES_SKY_TICK_H
#define CAR_CODE_SERVICES_SKY_TICK_H

#include <stdint.h>

/*
 * 10 ms 节拍（STM0 硬件计数，主循环轮询，无中断）。
 * W3 板级 bring-up 的临时节拍源；正式控制节拍按架构 §4.2 走
 * user/isr_config.h 登记表 + 中断实现。
 */

void sky_tick_reset(void);

/* 返回 1 = 距最近一次返回 1 已满 10 ms（基准随之重置）；0 = 未到 */
int sky_tick_10ms_elapsed(void);

/* 当前时刻，u32 微秒（约 71 分钟回绕，年龄计算一律走 sky_age_us） */
uint32_t sky_tick_now_us(void);

#endif /* CAR_CODE_SERVICES_SKY_TICK_H */
