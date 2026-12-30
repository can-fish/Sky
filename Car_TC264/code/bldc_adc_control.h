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
* 文件名称          bldc_adc_control
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.8.0
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2025-06-30       pudding             first version
********************************************************************************************************************/
#ifndef _BLDC_ADC_CONTROL_H_
#define _BLDC_ADC_CONTROL_H_

#include "zf_common_headfile.h"
#include "bldc_monitor.h"

#define POTENTIOMETER_PORT      (ADC2_CH11_A45)     // 板载电位器读取通道
#define BATTERY_PHASE_PORT      (ADC2_CH12_A46)     // 电源电压读取通道
#define MOTOR_NTC_PORT          (ADC2_CH10_A44)     // 电机温度读取通道

#define A_PHASE_PORT            (ADC2_CH3_A35 )     // A相电流读取通道
#define B_PHASE_PORT            (ADC2_CH4_A36 )     // B相电流读取通道
#define C_PHASE_PORT            (ADC2_CH5_A37 )     // C相电流读取通道
#define BUS_PHASE_PORT          (ADC2_CH6_A38 )     // 母线电流读取通道
#define VREF_PORT               (ADC2_CH7_A39)      // 参考电压读取通道

// 运放的放大倍数为 ABC_ENLARGEMENT_FACTOR 倍   采样电阻为2mΩ  运放有参考电压1.65V 因此计算实际电流公式如下：
// I = ((ADC - 2048) / 4096) * 3.3) / ABC_ENLARGEMENT_FACTOR / 0.002
#define ABC_ENLARGEMENT_FACTOR  (25.5)              // A B C 三相的电流采样放大倍数  根据自己的原理图电路数据计算

// 刹车功能通过比较器实现  根据原理图得知比较基准为2.55V 因此计算刹车电流公式如下：
// I = (2.55 - 1.65) / BUS_ENLARGEMENT_FACTOR / 0.002 = 30A
// 如需修改刹车电流阈值，可通过更改硬件实现
#define BUS_ENLARGEMENT_FACTOR  (15)                // 母线的电流采样放大倍数  根据自己的原理图电路数据计算


typedef struct
{
    float battery_voltage;                          // 电池电压
    float potentiometer_value;                      // 板载电位器数值 范围 0 ~ 1
    uint16 motor_ntc_raw;
    float motor_ntc_value;                          // 电机温度数值

    float current_bus;                              // 母线电流
    float current_a;                                // A相电流
    float current_b;                                // B相电流
    float current_c;                                // C相电流

    float current_bus_filter;                       // 母线电流滤波

}bldc_adc_struct;

extern bldc_adc_struct adc_information;
extern volatile bldc_phase_peaks_t phase_peaks;

void bldc_adc_loop(void);

void bldc_adc_init(void);

#endif
