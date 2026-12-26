#ifndef CAR_USER_ISR_CONFIG_H
#define CAR_USER_ISR_CONFIG_H

#include <stdint.h>

/*
 * 中断绑核、优先级与 DMA 归属的唯一集中登记表（架构 §4.1.1）。
 * 任何 ISR 不得绕过本文件在别处写优先级/绑核；新增中断先登记再实现。
 *
 * 当前为占位骨架（模板期无中断源）。W3 板级 bring-up 时按
 * 《项目总体架构》§4.2 逐项定值并实测：IMU 数据就绪、相机行/场同步、
 * 电调 UART RX、GNSS UART RX、SysTick/看门狗喂狗节拍。
 * ISR 内只做采集、确认与有界入队（架构 §4 第 7 条）。
 */

/* 占位：0 = 未启用；定值遵循 TC37x 手册优先级范围，避免与 iLLD 默认冲突 */
#define SKY_IRQ_PRIO_NONE        0u

/* CPU1 camera, PCLK through ERU OGU0 to DMA. Frame sync is polled on CPU1. */
#define SKY_DMA_CAMERA           5u

/* W3 起逐项登记（示例行，定值前保持 NONE）：
 *   #define SKY_IRQ_PRIO_ESC_RX      …    电调 UART RX（CPU2）
 *   #define SKY_IRQ_PRIO_GNSS_RX     …    GNSS UART RX（CPU2）
 *   #define SKY_IRQ_PRIO_IMU_DRDY    …    IMU 数据就绪（CPU2）
 *   #define SKY_IRQ_PRIO_CAM_VSYNC   …    相机场同步（CPU1）
 *   #define SKY_IRQ_PRIO_SYSTICK     …    10 ms 控制节拍（CPU0）
 */

#endif /* CAR_USER_ISR_CONFIG_H */
