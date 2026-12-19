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

#include "bldc_adc_control.h"


bldc_adc_struct adc_information;

float abc_conversion_fraction = 0;

float bus_conversion_fraction = 0;

void bldc_adc_init(void)
{
    adc_init(POTENTIOMETER_PORT , ADC_12BIT);                   // 初始化板载电位器采集端口

    adc_init(BATTERY_PHASE_PORT , ADC_12BIT);                   // 初始化电源电压采集端口

    adc_init(MOTOR_NTC_PORT     , ADC_12BIT);                   // 初始化电机温度采集端口


    adc_init(A_PHASE_PORT       , ADC_12BIT);                   // 初始化A相电流采集端口

    adc_init(B_PHASE_PORT       , ADC_12BIT);                   // 初始化B相电流采集端口

    adc_init(C_PHASE_PORT       , ADC_12BIT);                   // 初始化C相电流采集端口

    adc_init(BUS_PHASE_PORT     , ADC_12BIT);                   // 初始化母线电流采集端口

    adc_init(VREF_PORT          , ADC_12BIT);                   // 初始化参考电压采集端口

    abc_conversion_fraction = 3.3f / 4096.0f / ABC_ENLARGEMENT_FACTOR / 0.002f;     // 计算ABC三相电流采样转换系数  降低算力损耗

    bus_conversion_fraction = 3.3f / 4096.0f / BUS_ENLARGEMENT_FACTOR / 0.002f;     // 计算母线电流采样转换系数     降低算力损耗

}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电池电压检查
// 参数说明     void
// 返回参数     battery_state_enum
// 使用示例     battery_check();
// 备注信息     返回当前电压对应的电池状态
//-------------------------------------------------------------------------------------------------------------------
battery_state_enum battery_check(float voltage_data)
{
    battery_state_enum battery_state = NORMAL_VOLTAGE;                              // 定义临时状态

    static uint32 error_count_num = 0;                                              // 报错计次变量

    static float protect_voltage_min = 3.5 * BATTERY_CELL_NUM;                      // 电池电压最小值

    static float protect_voltage_max = 4.4 * BATTERY_CELL_NUM;                      // 电池电压最大值

    if(voltage_data > protect_voltage_min && voltage_data < protect_voltage_max)    // 判断电池电压范围是否适合
    {
        battery_state = NORMAL_VOLTAGE;                                             // 在正常范围内  状态设置为   NORMAL_VOLTAGE

        error_count_num = 0;                                                        // 清空报错计次
    }
    else
    {
        if(++ error_count_num > 1000)                                                // 不在正常范围内 开始计次 连续检测超过1000次 则认为电池电压异常
        {
            battery_state = LOW_VOLTAGE;                                            // 状态设置为   LOW_VOLTAGE

            error_count_num = 1000;
        }
    }

    return battery_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机温度计算
// 参数说明     adc_val     NTC引脚采样值
// 返回参数     float       电机当前温度
// 使用示例     calculate_motor_temperature(1800);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
float calculate_motor_temperature(uint16 adc_val)
{
    const float R0 = 10000.0f;          // 25摄氏度 时阻值

    const float B = 3950.0f;            // 热敏指数

    const float T0_kelvin = 298.15f;    // 25摄氏度 = 298.15K

    float temperature = 0.0f;

    if(adc_val != 0)
    {
        float Rt = 10000.0f * (4095.0f / (4095.0f - (float)adc_val) - 1.0f);    // 计算NTC电阻值

        if(Rt >= 0)
        {
            temperature = 1.0f / (1.0f/T0_kelvin + log(Rt/R0)/B);
        }
        else
        {
            temperature = 300.0f;       // 返回错误值
        }
    }
    else
    {
        temperature = 300.0f;           // 返回错误值
    }

    return temperature - 273.15f;       // 开尔文 → 摄氏度
}


void bldc_adc_loop(void)
{
    uint16 adc_value_a_phase            = 0;

    uint16 adc_value_b_phase            = 0;

    uint16 adc_value_c_phase            = 0;

    uint16 adc_value_bus_phase          = 0;

    uint16 adc_value_battery            = 0;

    uint16 adc_value_potentiometer      = 0;

    uint16 adc_value_ntc                = 0;

    uint16 adc_value_vref               = 0;


    adc_value_battery                   = adc_convert(BATTERY_PHASE_PORT    );                              // 读取电源电压 采集端口的值

    adc_value_potentiometer             = adc_convert(POTENTIOMETER_PORT    );                              // 读取板载电位器电压 采集端口的值

    adc_value_ntc                       = adc_convert(MOTOR_NTC_PORT        );                              // 读取电机温度 采集端口的值

    adc_value_a_phase                   = adc_convert(A_PHASE_PORT          );                              // 读取A相电流 采集端口的值

    adc_value_b_phase                   = adc_convert(B_PHASE_PORT          );                              // 读取A相电流 采集端口的值

    adc_value_c_phase                   = adc_convert(C_PHASE_PORT          );                              // 读取A相电流 采集端口的值

    adc_value_bus_phase                 = adc_convert(BUS_PHASE_PORT        );                              // 读取母线电流 采集端口的值

    adc_value_vref                      = adc_convert(VREF_PORT             );                              // 读取运放参考电压 采集端口的值

    adc_information.potentiometer_value = (float)adc_value_potentiometer / 4096.0f;                                   // 获取板载电位器数值

    adc_information.current_a           = (float)(adc_value_a_phase   - adc_value_vref) * abc_conversion_fraction;    // 计算A相电流

    adc_information.current_b           = (float)(adc_value_b_phase   - adc_value_vref) * abc_conversion_fraction;    // 计算B相电流

    adc_information.current_c           = (float)(adc_value_c_phase   - adc_value_vref) * abc_conversion_fraction;    // 计算C相电流

    adc_information.current_bus         = (float)(adc_value_bus_phase - adc_value_vref) * bus_conversion_fraction;    // 计算母线电流

    adc_information.current_bus_filter  = (adc_information.current_bus_filter * 19 + adc_information.current_bus) / 20;

    adc_information.battery_voltage     = (float)adc_value_battery / 4096 * 3.3 * 11;                                 // 计算电池电压

    adc_information.battery_voltage     = adc_information.battery_voltage * BATTERY_RECTIFY_COEFFICIENT;              // 电池电压数据矫正

    adc_information.motor_ntc_value     = calculate_motor_temperature(adc_value_ntc);                                 // 计算电机温度

    motor_control.battery_state         = battery_check(adc_information.battery_voltage);                             // 电池电压状态检测
}


