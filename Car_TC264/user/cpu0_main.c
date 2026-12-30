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
* 文件名称          cpu0_main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.8.0
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-15       pudding            first version
********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "bldc_pwm_guard.h"
extern volatile pwm_guard_t pwm_in_guard;
extern volatile uint8 driver_diag;
#pragma section all "cpu0_dsram"
// 将本语句与#pragma section all restore语句之间的全局变量都放在CPU0的RAM中


// 工程导入到软件之后，应该选中工程然后点击refresh刷新一下之后再编译
// 工程默认设置为关闭优化，可以自己右击工程选择properties->C/C++ Build->Setting
// 然后在右侧的窗口中找到C/C++ Compiler->Optimization->Optimization level处设置优化等级
// 一般默认新建立的工程都会默认开2级优化，因此大家也可以设置为2级优化

// 对于TC系列默认是不支持中断嵌套的，希望支持中断嵌套需要在中断内使用 interrupt_global_enable(0); 来开启中断嵌套
// 简单点说实际上进入中断后TC系列的硬件自动调用了 interrupt_global_disable(); 来拒绝响应任何的中断，因此需要我们自己手动调用 interrupt_global_enable(0); 来开启中断的响应。

// 本程序为英飞凌GTM无刷驱动程序，可以基于本程序学习研究无刷电机的六步换相驱动原理，使用前请务必阅读无刷驱动说明书
// 本程序为英飞凌GTM无刷驱动程序，可以基于本程序学习研究无刷电机的六步换相驱动原理，使用前请务必阅读无刷驱动说明书
// 本程序为英飞凌GTM无刷驱动程序，可以基于本程序学习研究无刷电机的六步换相驱动原理，使用前请务必阅读无刷驱动说明书

// **************************** 代码区域 ****************************

int core0_main(void)
{
    clock_init();                   // 获取时钟频率<务必保留>
    debug_init();                   // 初始化默认调试串口
    // 此处编写用户代码 例如外设初始化代码等

    interrupt_global_disable();     // 关闭全局中断

    bldc_gpio_init();               // 初始化板载 GPIO 引脚功能 包括：按键、led

    bldc_adc_init();                // AD采值引脚初始化

    pwm_input_init();               // 初始化输入捕获

    motor_init();                   // 电机初始参数配置

    pit_ms_init(CCU61_CH1, 1);      // 周期中断初始化

    interrupt_global_enable(0);     // 打开全局中断

    // 此处编写用户代码 例如外设初始化代码等
    cpu_wait_event_ready();         // 等待所有核心初始化完毕
    while (TRUE)
    {
        // 此处编写需要循环执行的代码

        /* Snapshot and clear only the sample window, never print with IRQs masked. */
        uint32 saved = interrupt_global_disable();
        bldc_phase_peaks_t peaks = phase_peaks;
        phase_peaks = (bldc_phase_peaks_t){0};
        uint16 ntc = adc_information.motor_ntc_raw;
        float temperature = adc_information.motor_ntc_value;
        uint8 bridge = motor_control.brake_flag;
        interrupt_global_enable(saved);
        printf("%f,%f,%f,%f,%f,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%f,%f,%f,%u,%u,%u\r\n", (float)motor_control.motor_speed_filter,              // 电机当前转速
                                     (float)spe_g.speed.duty,                              // 设置占空比
                                     adc_information.current_bus_filter,                   // 母线电流(单位A)
                                     adc_information.battery_voltage,                      // 电池电压(单位V)
                                     temperature,
                                     (unsigned)motor_control.run_model, (unsigned)motor_control.en_pin_state,
                                     (unsigned)(adc_information.potentiometer_value*4096.0f),
                                     (unsigned)driver_diag, (unsigned)pwm_in_guard.phase,
                                     (unsigned)pwm_in_guard.fault, (unsigned)pwm_in_guard.accepted,
                                     (unsigned)pwm_in_guard.period, (unsigned)pwm_in_guard.high,
                                     (unsigned)pwm_in_guard.quiet, (unsigned)pwm_in_guard.heartbeat_seen,
                                     peaks.a, peaks.b, peaks.c, (unsigned)ntc,
                                     (unsigned)bldc_ntc_valid(ntc), (unsigned)bridge);

        system_delay_ms(10);
        // 此处编写需要循环执行的代码
    }
}

#pragma section all restore
// **************************** 代码区域 ****************************

