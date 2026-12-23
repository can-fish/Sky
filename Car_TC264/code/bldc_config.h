/*********************************************************************************************************************
* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC264 开源库的一部分
*
* TC264 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          bldc_config
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.8.0
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2023-02-01       pudding             first version
********************************************************************************************************************/

#ifndef _BLDC_CONFIG_H_
#define _BLDC_CONFIG_H_


#define  DRIVER_ENABLE                  (1)             // 使能

#define  DRIVER_DISABLE                 (0)             // 失能

/************************** 驱动模式配置 **************************/
// 定义电机型号
// 1：R车 博思无刷电机
// 2：L车 科宇无刷电机
// 3：N车 飞轮无刷电机
// 4：N车 行进无刷电机
// 5：本队无刷电机（A-A/B-B/C-C 直连即正转）
#define  BLDC_MOTOR_TYPE                (5)             // 默认驱动本队无刷电机


#define  BLDC_BRAKE_ENABLE              DRIVER_ENABLE   // 电机刹车功能 利用三相下桥全开来迫使电机刹车 0占空比 则为 刹车状态  DRIVER_ENABLE: 开启刹车功能  DRIVER_DISABLE: 不开启刹车功能
/************************** 驱动模式配置 **************************/


/**************************** 电池保护 ****************************/
#define  BATTERY_PROTECT_DISPOSE        (1)             // 电池保护处理方法    0: 触发后关闭所有输出 电机滑行  1: 触发后电机直接刹车  2:限幅20%输出

#define  BATTERY_PROTECT                DRIVER_ENABLE   // 是否开启电池保护功能(默认开启)      DRIVER_ENABLE: 开启电池保护    DRIVER_DISABLE: 不开启电池保护

#define  BATTERY_CELL_NUM               (3)             // 电池电芯数量 如果使用其他电芯数量的电池需要在这里修改 默认为3S电池

#define  BATTERY_PROTECT_VALUE_MAX      (4.4f)          // 允许的单节电芯最大电压  高于此值并且使能电池保护功能 将直接关闭电机  驱动板ERR灯高频闪烁(100ms）

#define  BATTERY_PROTECT_VALUE_MIN      (3.5f)          // 允许的单节电芯最小电压  低于此值并且使能电池保护功能 将直接关闭电机  驱动板ERR灯高频闪烁(100ms）

#define  BATTERY_RECTIFY_COEFFICIENT    (0.9959968)     // 电池电压校准系数 根据实际硬件调整
/**************************** 电池保护 ****************************/


/**************************** 过流保护 ****************************/
#define  OVER_CURRENT_DISPOSE           (1)             // 过流保护处理方法    0: 触发后关闭所有输出 电机滑行  1: 触发后电机直接刹车  2:限幅20%输出

#define  HARDWARE_OVER_CURRENT          DRIVER_ENABLE   // 是否开启硬件过流保护功能(默认开启)   DRIVER_ENABLE: 开启硬件过流保护  DRIVER_DISABLE: 不开启硬件过流保护

#define  HARDWARE_OVER_DISPOSE          (1)             // 硬件过流保护处理    0: 触发后持续关闭输出(需复位重置)  1: 仅触发时关闭输出

#define  SOFTWARE_OVER_CURRENT          DRIVER_ENABLE   // 是否开启软件过流保护功能(默认开启)   DRIVER_ENABLE: 开启软件过流保护  DRIVER_DISABLE: 不开启软件过流保护

#define  SOFTWARE_CURRENT_MAX           (20.0f)         // 软件过流保护触发电流阈值 默认20A 若超过此值并且持续以下时间 将直接关闭电机 驱动板ERR灯低频闪烁(500ms）

#define  SOFTWARE_CHECK_TIME            (200)           // 软件过流保护检测时长(默认200ms)
/**************************** 过流保护 ****************************/


/**************************** 过热保护 ****************************/
#define  OVERHEAT_PROTECTION_DISPOSE    (1)             // 过热保护处理方法    0: 触发后关闭所有输出 电机滑行  1: 触发后电机直接刹车  2:限幅20%输出

#define  OVERHEAT_PROTECTION            DRIVER_DISABLE  // 是否开启电机过热保护功能(默认关闭)   DRIVER_ENABLE: 开启电机过热保护  DRIVER_DISABLE: 不开启电机过热保护

#define  OVERHEAT_TEMPERATURE_MAX       (60.0f)         // 电机过热保护触发温度 默认60摄氏度 若超过此值将触发过热保护功能并执行对应处理方法 驱动板ERR灯低频闪烁(500ms）
/**************************** 过热保护 ****************************/

#endif
