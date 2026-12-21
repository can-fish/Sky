#ifndef CAR_CODE_ACTUATOR_SKY_ESC_GTM_H
#define CAR_CODE_ACTUATOR_SKY_ESC_GTM_H

#include "code/safety/sky_gate.h"

#include <stdint.h>

/*
 * 阶段 1 成品电调适配（占空比直通版）：逐飞 GTM BLDC 驱动板，
 * 固件 gitee seekfree/TC264_GTM_BLDC_Project V1.1.0（霍尔六步，非 FOC）。
 *
 * 走逐飞“TC264/TC3xx 通用主板”的无刷电机接口（主板原理图 V3.2.3.0
 * 第 5 页 P17，Header-D-M 2x3P）：
 *   PWM  → 核心板 P02.5（本层输出油门，1 kHz）
 *   DIR  → 核心板 P02.4（264 固件 PIT 1 ms 轮询 motor_set_dir()，
 *         电平变化触发 advance_switch() 翻转换相方向，本层输出）
 *   A    → 核心板 P33.7（驱动板转速反馈 SPDOUT；SKY_ESC_GTM_SPEED_FB
 *         打开时由本层读取）
 *   B    → 核心板 P33.6（对应驱动板方向反馈 DIROUT，本层暂不读）
 *   GND×2
 *
 * 使能（EN）不在主板 6 针内：驱动板 EN 低有效（TC264 侧 P20.2），
 * 由驱动板板载“使能开关/跳线”物理控制，软件不可及；
 * 上电前人工确认使能开关闭合（ENLED 亮）。
 *
 * 油门口径（2026-12-16 按 gitee 源码核实）：TC264 侧 P20_14 / GTM TIM2.2
 * 捕获，按实测周期算占空比，对频率不挑。
 *
 * 台架注意（§3.6.1 逐针表核对前的过渡状态）：TC264 固件输入断线 3 拍后
 * 按引脚电平取极值——断线停在【高电平】会被当成 100% 油门。
 * 必须架空轮子测试，手边保留物理断电手段。
 */

/* ---------- 引脚与通道：主板 P17 固定配对，勿随意改 ---------- */
#define SKY_ESC_GTM_PWM_PIN      (&IfxGtm_TOM0_13_TOUT5_P02_5_OUT)   /* P02.5 */
#define SKY_ESC_GTM_TOM          (IfxGtm_Tom_0)
#define SKY_ESC_GTM_TOM_CH       (IfxGtm_Tom_Ch_13)
#define SKY_ESC_GTM_TGC_IDX      (1u)   /* TOM 通道 8..15 归 TGC1 管理 */

/* 方向脚：主板 P17 DIR 针 = 核心板 P02.4 → 驱动板 DIRIN。
 * 264 固件在 PIT 1 ms 中断里调 motor_set_dir()，检测到电平变化即
 * advance_switch() 翻转方向（2026-12-16 台架实测有效）。 */
#define SKY_ESC_GTM_DIR_PORT     (&MODULE_P02)
#define SKY_ESC_GTM_DIR_PIN      (4u)

/* ---------- 电调参数 ---------- */
#define SKY_ESC_GTM_PWM_FREQ_HZ      (1000u)     /* 264 按实测周期算占空比，频率不挑 */
#define SKY_ESC_GTM_GCLK_FREQ_HZ     (20000000u) /* TOM 计数时钟：FXCLK0=GCLK，1 kHz→20000 tick */

/* 上电即调用：油门 0%。此后仅本模块写电调 PWM（铁律 1） */
void sky_esc_gtm_init(void);

/* 油门千分比（0..1000），超范围限幅 */
void sky_esc_gtm_set_duty(int permille);

/* 方向电平：非 0 = 高。264 侧按“电平变化”翻向，上电初值保持低，
 * 需要反向时在运行中翻一次即可（1 ms 内被 264 轮询捕获）。 */
void sky_esc_gtm_set_dir(int level);

/* ---------- 转速反馈：SPDOUT → P33.7，GTM TIM0 通道 3 输入捕获 ----------
 * 测相邻两个脉冲的间隔，换算成每秒脉冲数（不带方向）。
 * SKY_ESC_GTM_SPEED_FB = 0 时下面两个函数为空实现，不碰 P33.7；
 * 首次带板验证通过前保持关闭。 */
#ifndef SKY_ESC_GTM_SPEED_FB
#define SKY_ESC_GTM_SPEED_FB         (0)
#endif
#define SKY_ESC_GTM_TICK_HZ          (20000000.0f)  /* 捕获计数时钟，CMU CLK0 */
#define SKY_ESC_GTM_SPEED_TIMEOUT_MS (150u)         /* 超过此时间无新脉冲视为 0 */
#define SKY_ESC_GTM_SPEED_MAX_HZ     (32000)        /* int16 上限 */

/* 照安全层的放行结果写引脚：enable = 0 时油门 0（驱动板侧即刹车） */
void sky_esc_gtm_apply(const sky_gate_out_t *out);

/* 须在 sky_esc_gtm_init() 之后调用 */
void sky_esc_gtm_speed_init(void);

/* 每个控制周期调用一次，结果写入 fb，t_us = now_us */
void sky_esc_gtm_read_speed(sky_gate_fb_t *fb, uint32_t now_us);

#endif /* CAR_CODE_ACTUATOR_SKY_ESC_GTM_H */
