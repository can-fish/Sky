#ifndef CAR_CODE_CONTROL_SKY_SPEED_PI_H
#define CAR_CODE_CONTROL_SKY_SPEED_PI_H

#include <stdint.h>

/*
 * 速度环 PI（架构 §4.2：六步基线的速度外环在 TC377 侧）。
 *
 * 输入目标转速与实测转速（同单位、同符号约定），输出油门千分比。
 * 本模块无芯片依赖：接口只有入参与自身状态，主机回放与实车复用同一份
 * 代码（铁律 3：control/ 不引用逐飞库或 iLLD）。
 *
 * 单位由调用方约定，模块内部不做换算。台架阶段转速取 SPDOUT 脉冲
 * 频率（Hz），标定出“脉冲 ↔ 车速”系数后再换成 mm/s：
 *   转速   台架阶段为 Hz，有符号
 *   油门   千分比，1000 = 100%
 *   时间   秒
 */

typedef struct {
    float    kp;        /* 比例增益：每 1 单位误差当期给出的油门千分比 */
    float    ki;        /* 积分增益：每 1 单位误差每秒累积的油门千分比 */
    float    out_min;   /* 油门下限，千分比 */
    float    out_max;   /* 油门上限，千分比 */
    float    i_min;     /* 积分项下限，千分比 */
    float    i_max;     /* 积分项上限，千分比 */
} sky_speed_pi_cfg_t;

typedef struct {
    sky_speed_pi_cfg_t cfg;
    float              integ;   /* 积分项累积量，千分比 */
} sky_speed_pi_t;

/* 写入配置并清零积分。调用方保证各下限小于对应上限。 */
void sky_speed_pi_init(sky_speed_pi_t *pi, const sky_speed_pi_cfg_t *cfg);

/* 清零积分（停车、换向、重新起步时调用）。 */
void sky_speed_pi_reset(sky_speed_pi_t *pi);

/* 执行一个控制周期，返回油门千分比。
 * 抗积分饱和：输出已顶到上/下限且误差仍向外推时，本周期不累积。 */
float sky_speed_pi_step(sky_speed_pi_t *pi, float target, float measured,
                        float dt_s);

#endif /* CAR_CODE_CONTROL_SKY_SPEED_PI_H */
