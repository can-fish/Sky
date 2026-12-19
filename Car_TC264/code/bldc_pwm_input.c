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
* 文件名称          bldc_pwm_input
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

#include "bldc_pwm_input.h"

uint16 pwm_in_duty;

IfxGtm_Tim_In pwm_in_capture;

IFX_INTERRUPT(gtm_pwm_in_isr, 0, GTM_PWM_IN_PRIORITY);

void gtm_pwm_in_isr(void)
{
    static int16 new_data_filter = 0;               // 定义新数据滤波计次变量

    IfxGtm_Tim_In_update(&pwm_in_capture);          // 调用数据更新函数

    if(FALSE == pwm_in_capture.newData)             // 若未更新数据(未正常捕获 意味着输入为常高电平 或者 常低电平)
    {
        if(++ new_data_filter >= 3)                 // 连续 n 次均未更新数据 认为当前确实没有 pwm 控制信号
        {
            pwm_in_capture.periodTick       = 20000;// 周期值设置为 20000

            if(gpio_get_level(MOTOR_PWM_IN_PIN))    // 获取捕获引脚电平状态
            {
                pwm_in_capture.pulseLengthTick  = 20000;    // 若为常高电平 则当前可能是拉满占空比
            }
            else
            {
                pwm_in_capture.pulseLengthTick = 0;         // 若为常低电平 则当前可能是 0 占空比
            }

            new_data_filter = 3;                    // 滤波计次数据限幅
        }
    }
    else
    {
        new_data_filter = 0;
    }

    pwm_in_duty = (uint16)func_limit_ab((pwm_in_capture.pulseLengthTick * PWM_PRIOD_LOAD / pwm_in_capture.periodTick), 0, PWM_PRIOD_LOAD);

    if(gpio_get_level(EN_PIN))      // 使能无效 占空比强制清除
    {
        pwm_in_duty = 0;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     输入捕获初始化
// 参数说明     void
// 使用示例     pwm_input_init
// 备注信息     调用初始化后，在捕获中断内完成数据读取
//-------------------------------------------------------------------------------------------------------------------
void pwm_input_init(void)
{
    IfxGtm_enable(&MODULE_GTM);                                                 // 使能GTM模块

    if(!(MODULE_GTM.CMU.CLK_EN.U & 0x2))                                        // 检查时钟通道是否使能
    {
        IfxGtm_Cmu_setClkFrequency(&MODULE_GTM, IfxGtm_Cmu_Clk_1, (float)FCY);  // 配置时钟频率 100Mhz

        IfxGtm_Cmu_enableClocks(&MODULE_GTM, IFXGTM_CMU_CLKEN_CLK0);            // 使能时钟
    }

    IfxGtm_Tim_In_Config config;                                                // 定义配置参数结构体

    IfxGtm_Tim_In_initConfig(&config, &MODULE_GTM);                             // 写入默认配置

    config.timIndex                     = IfxGtm_Tim_2;                         // 选择GTM内的定时器模块

    config.channelIndex                 = IfxGtm_Tim_Ch_2;                      // 选择模块通道号

    config.isrPriority                  = GTM_PWM_IN_PRIORITY;                  // 选择中断优先级

    config.capture.irqOnNewVal          = TRUE;                                 // 使能数据更新中断

    config.capture.irqOnCntOverflow     = TRUE;                                 // 使能计数溢出中断

    config.timeout.clock                = IfxGtm_Cmu_Clk_1;                     // 选择时钟通道

    config.filter.inputPin              = &IfxGtm_TIM2_2_TIN70_P20_14_IN;       // 选择实际引脚

    config.filter.inputPinMode          = IfxPort_InputMode_pullDown;           // 选择引脚工作模式

    IfxGtm_Tim_In_init(&pwm_in_capture, &config);                               // 定时器输入捕获参数配置

    pwm_in_capture.periodTick           = 20000;                                // 配置输入捕获定时器周期值

    gpio_init(MOTOR_DIR_IN_PIN, GPI, 0, GPI_PULL_DOWN);                         // 初始化方向设置引脚
}
