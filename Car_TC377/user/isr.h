#ifndef CAR_USER_ISR_H
#define CAR_USER_ISR_H

/*
 * 中断入口集中声明（user/ 只做初始化、调度与绑核，不写算法）。
 * 具体服务例程由 bring-up 按 isr_config.h 登记表逐一接入。
 */

/* 上电初始化中断框架；W3 前为空实现 */
void sky_isr_init(void);

#endif /* CAR_USER_ISR_H */
