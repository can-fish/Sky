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
#include "bldc_pwm_guard.h"
#include "IfxStm.h"

#include "bldc_pot.h"
volatile pwm_guard_t pwm_in_guard;
volatile uint8 driver_diag;
static volatile uint8 edge_seen;
static bldc_pot_t pot;

uint16 pwm_in_duty;
uint8 pwm_coast_allowed;

IfxGtm_Tim_In pwm_in_capture;

IFX_INTERRUPT(gtm_pwm_in_isr, 0, GTM_PWM_IN_PRIORITY);

void gtm_pwm_in_isr(void)
{
    uint32 now = IfxStm_getLower(&MODULE_STM0);
    edge_seen=1u;
    IfxGtm_Tim_In_update(&pwm_in_capture);

    // 仅处理本次捕获，禁止从引脚电平推断油门或沿用旧寄存器。
    uint8 coherent = pwm_in_capture.newData && pwm_in_capture.dataCoherent &&
                     !pwm_in_capture.dataLost && !pwm_in_capture.overflowCnt &&
                     !pwm_in_capture.glitch;
    pwm_guard_capture(&pwm_in_guard, now, pwm_in_capture.periodTick,
                      pwm_in_capture.pulseLengthTick, coherent);
}

// CPU0 的 1 ms 任务独立检查超时。仅在读取输入和更新保护状态时屏蔽嵌套中断。
void pwm_input_step(void)
{
    /* motor_init() reconfigures GTM after pwm_input_init(). Check the final
       TIM clock before accepting EN, not the provisional setup clock. */
    static uint8 checked;
    if (!checked) {
        checked = 1u;
        float32 hz = IfxGtm_Cmu_getClkFrequency(&MODULE_GTM, IfxGtm_Cmu_Clk_0, FALSE);
        if (!(hz >= 99990000.0f && hz <= 100010000.0f)) {
            uint32 key = interrupt_global_disable();
            pwm_guard_init(&pwm_in_guard, 0u, IfxStm_getLower(&MODULE_STM0));
            interrupt_global_enable(key);
        }
    }
    uint32 mask = interrupt_global_disable();
    uint8 enabled = !gpio_get_level(EN_PIN);
    uint8 adc = motor_control.run_model == BOARD_POTENTIOMET;
    uint8 dir = gpio_get_level(MOTOR_DIR_IN_PIN);
    uint8 brake = enabled && motor_control.brake_pin_state;
    uint8 blocked = motor_control.protect_state != NORMAL_RUN || brake || dir;
    uint8 high = gpio_get_level(MOTOR_PWM_IN_PIN);
    uint8 conflict = high || edge_seen;
    edge_seen=0;
    uint32 now=IfxStm_getLower(&MODULE_STM0);
    uint32 elapsed=now-pwm_in_guard.last_service;
    uint8 bad_service=!elapsed || elapsed>=pwm_in_guard.timeout_ticks;
    uint16 remote = pwm_guard_service(&pwm_in_guard, now, enabled, high,
                                      blocked || motor_control.run_model != USER_INPUT);
    pwm_phase_t phase=pwm_in_guard.phase;
    pwm_fault_t fault=pwm_in_guard.fault;
    interrupt_global_enable(mask);

    uint16 local=bldc_pot_step(&pot,adc,enabled,blocked || bad_service ||
                              fault==PWM_FAULT_CLOCK,conflict,adc_information.potentiometer_value);
    pwm_in_duty=adc ? local : remote;
    pwm_coast_allowed = !adc && enabled && !blocked && (phase == PWM_ACTIVE || phase == PWM_READY);

    if (motor_control.protect_state==OVER_CURRENT) { driver_diag=DD_OVERCURRENT; }
    else if (motor_control.protect_state==BETTERY_ERR) { driver_diag=DD_BATTERY; }
    else if (motor_control.protect_state==OVERHEAT) { driver_diag=DD_HOT; }
    else if (brake) { driver_diag=DD_BRAKE; }
    else if (dir) { driver_diag=DD_DIR; }
    else if (fault==PWM_FAULT_CLOCK) { driver_diag=DD_CLOCK; }
    else if (adc) { driver_diag=pot.code; }
    else if (!enabled) { driver_diag=DD_EN_OFF; }
    else if (phase==PWM_LOCKED) { driver_diag=fault ? (uint8)fault : DD_REARM; }
    else if (phase==PWM_READY) { driver_diag=DD_READY; }
    else { driver_diag=remote ? DD_ACTIVE : DD_SYNC; }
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
        IfxGtm_Cmu_setClkFrequency(&MODULE_GTM, IfxGtm_Cmu_Clk_0, (float)FCY);  // 配置时钟频率 100Mhz

        IfxGtm_Cmu_enableClocks(&MODULE_GTM, IFXGTM_CMU_CLKEN_CLK0);            // 使能时钟
    }

    IfxGtm_Tim_In_Config config;                                                // 定义配置参数结构体

    IfxGtm_Tim_In_initConfig(&config, &MODULE_GTM);                             // 写入默认配置

    config.timIndex                     = IfxGtm_Tim_2;                         // 选择GTM内的定时器模块

    config.channelIndex                 = IfxGtm_Tim_Ch_2;                      // 选择模块通道号

    config.isrPriority                  = GTM_PWM_IN_PRIORITY;                  // 选择中断优先级

    config.capture.irqOnNewVal          = TRUE;                                 // 使能数据更新中断

    config.capture.irqOnCntOverflow     = FALSE;                                // 静态低电平时无捕获中断，超时由 STM 判断

    config.capture.clock                = IfxGtm_Cmu_Clk_0;                     // TIM 与周期校验均按 100 MHz

    config.filter.inputPin              = &IfxGtm_TIM2_2_TIN70_P20_14_IN;       // 选择实际引脚

    config.filter.inputPinMode          = IfxPort_InputMode_pullDown;           // 选择引脚工作模式

    sint32 ticks = IfxStm_getTicksFromMilliseconds(&MODULE_STM0, 1u);
    boolean ready = IfxGtm_Tim_In_init(&pwm_in_capture, &config);
    pwm_in_duty = 0u;
    ready = ready && FCY == 100000000u && PWM_PRIOD_LOAD == 5000u;
    pwm_guard_init(&pwm_in_guard, ready && ticks > 0 ? (uint32)ticks : 0u,
                   IfxStm_getLower(&MODULE_STM0));

    gpio_init(MOTOR_DIR_IN_PIN, GPI, 0, GPI_PULL_DOWN);                         // 初始化方向设置引脚
}
