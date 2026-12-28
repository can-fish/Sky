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
* 文件名称          bldc_motor_control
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

#include "bldc_motor_control.h"
#include "IfxGtm_Atom.h"
#include "../../Common/protocol/sky_driver_diag.h"
extern volatile uint8 driver_diag;

motor_struct motor_control;
static volatile bldc_hall_t speed_hall;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机转速信息输出引脚初始化
// 参数说明     void
// 使用示例     motor_information_out_init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void motor_information_out_init(void)
{
    pwm_init(MOTOR_SPEED_OUT_PIN, 50 , 0);                  // 初始化电机速度输出引脚，输出为频率变化的信号，例如电机转速为每分钟5000转，则引脚上的频率为5000Hz

    gpio_init(MOTOR_DIR_OUT_PIN , GPO, 0, GPO_PUSH_PULL);   // 初始化电机方向输出引脚（用户端接收）
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置旋转方向
// 参数说明     void
// 使用示例     motor_set_dir();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void motor_set_dir(void)
{
    // V0.13 配对台架固定 DIR 低。高电平由接收保护锁止，不在运行中切换换相表。
    motor_dir_out();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     换相处理 保存在上一相位等待的时间
// 参数说明     void
// 使用示例     phase_change_manage();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void phase_change_manage(void)
{
    int32 speed_temp;

    uint32 commutation_time_save;

    commutation_time_save = system_getval();

    system_start();

    // 电机转速计算说明
    // 2.commutation_time_save是统计电机单次换相使用了多少时间
    // 3.通常电机转速我们都用RPM表示，RPM表示每分钟电机的转速
    // 3.电机转一圈需要换相的次数等于 电机极对数*6
    // 4.因此电机转速等于 模块时钟/单次换相时间/(电机极对数 * 6) * 60，这样可以得到电机每分钟的转速

    speed_temp = (int32)bldc_hall_edge(&speed_hall, commutation_time_save);

    // 电机反转的时候需要对速度取反
    if(FORWARD == motor_control.spin_dir)
    {
        motor_control.motor_speed = speed_temp;
    }
    else
    {
        motor_control.motor_speed = -speed_temp;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     换相超时处理
// 参数说明     void
// 使用示例     phase_change_time_check();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void phase_change_time_check(void)
{
    /* Keep the timer snapshot and timeout decision atomic with the SPE ISR. */
    uint32 mask = interrupt_global_disable();
    if (bldc_hall_expired(&speed_hall, system_getval()))
    {
        motor_control.motor_speed = 0;

        motor_control.run_state = MOTOR_STOP;
    }
    else
    {
        motor_control.run_state = MOTOR_RUN;
    }
    interrupt_global_enable(mask);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机转动方向输出
// 参数说明     void
// 使用示例     motor_dir_out();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void motor_dir_out(void)
{
    switch(spe_g.hall_now)
    {
        case 1:
        {
            if      (spe_g.hall_last == 3) motor_control.spin_dir = FORWARD;
            else if (spe_g.hall_last == 5) motor_control.spin_dir = REVERSE;
            break;
        }
        case 2:
        {
            if      (spe_g.hall_last == 6) motor_control.spin_dir = FORWARD;
            else if (spe_g.hall_last == 3) motor_control.spin_dir = REVERSE;
            break;
        }
        case 3:
        {
            if      (spe_g.hall_last == 2) motor_control.spin_dir = FORWARD;
            else if (spe_g.hall_last == 1) motor_control.spin_dir = REVERSE;
            break;
        }
        case 4:
        {
            if      (spe_g.hall_last == 5) motor_control.spin_dir = FORWARD;
            else if (spe_g.hall_last == 6) motor_control.spin_dir = REVERSE;
            break;
        }
        case 5:
        {
            if      (spe_g.hall_last == 1) motor_control.spin_dir = FORWARD;
            else if (spe_g.hall_last == 4) motor_control.spin_dir = REVERSE;
            break;
        }
        case 6:
        {
            if      (spe_g.hall_last == 4) motor_control.spin_dir = FORWARD;
            else if (spe_g.hall_last == 2) motor_control.spin_dir = REVERSE;
            break;
        }
    }

    gpio_set_level(MOTOR_DIR_OUT_PIN, motor_control.spin_dir);
}


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机速度输出
// 参数说明     void
// 使用示例     motor_speed_out();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void motor_speed_out(void)
{
    motor_control.motor_speed_filter = bldc_speed_signal(motor_control.motor_speed);

    /* P21.4 / ATOM1 CH2. Stage both compares before allowing a period
       boundary to transfer either one. Never mix speed and status widths. */
    uint8 status = driver_diag;
    uint32 rpm_hz = (uint32)func_abs(motor_control.motor_speed_filter);
    uint32 hz = rpm_hz ? rpm_hz : driver_diag_hz(status);
    uint32 period = 100000000u / hz;
    uint32 width = rpm_hz ? period / 2u : (status ? period / 5u : 0u);
    Ifx_GTM_ATOM *atom = &MODULE_GTM.ATOM[1];
    IfxGtm_Atom_Ch channel = (IfxGtm_Atom_Ch)2;
    IfxGtm_Atom_Agc_enableChannelUpdate(&atom->AGC, channel, FALSE);
    IfxGtm_Atom_Ch_setCompareShadow(atom, channel, period, width);
    IfxGtm_Atom_Agc_enableChannelUpdate(&atom->AGC, channel, TRUE);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机状态检测
// 参数说明     void
// 使用示例     motor_check();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void motor_check(void)
{
    static int32 current_protect_count = 0;

    static uint8 last_brake_flag = 0;
    static protect_state_enum last_protect_state = 0;

    last_protect_state  = motor_control.protect_state;          // 保存上一次的保护状态

    last_brake_flag     = motor_control.brake_flag;             // 保存上一次的刹车状态

#if HARDWARE_OVER_CURRENT == DRIVER_ENABLE

    if(HARDWARE_OVER_DISPOSE == 0)
    {
        if(motor_control.brake_pin_state == 1 && motor_control.en_pin_state == 0)// 硬件刹车触发(高电平)并且使能开关有效(低电平)
        {
            motor_control.protect_state = OVER_CURRENT;         // 触发过流保护 将保护状态更新
        }
    }

#endif

#if SOFTWARE_OVER_CURRENT == DRIVER_ENABLE

    if(adc_information.current_bus_filter > SOFTWARE_CURRENT_MAX)// 母线电流超过堵转阈值
    {
        if(++ current_protect_count > SOFTWARE_CHECK_TIME)      // 持续设定的时间则触发保护
        {
            motor_control.protect_state = OVER_CURRENT;         // 触发过流保护 将保护状态更新
        }
    }
    else
    {
        current_protect_count = 0;                              // 清除保护计数
    }

#endif

#if BATTERY_PROTECT == DRIVER_ENABLE                            // 启动电池电压保护功能

    if(motor_control.battery_state == LOW_VOLTAGE)              // 当电压异常时 将保护状态更新
    {
        motor_control.protect_state = BETTERY_ERR;
    }

#endif

#if OVERHEAT_PROTECTION == DRIVER_ENABLE                        // 启动电机过热保护功能

    if(adc_information.motor_ntc_value >= OVERHEAT_TEMPERATURE_MAX) // 当温度超过阈值时 将保护状态更新
    {
        motor_control.protect_state = OVERHEAT;
    }

#endif

    // 先取本周期的受保护请求，再按同一份请求决定刹车和换相表。
    pwm_input_step();
    spe_g.speed.duty = pwm_in_duty;

#if BLDC_BRAKE_ENABLE == DRIVER_ENABLE
    if(spe_g.speed.duty <= 10)                                  // 当占空比极小时 将刹车标志位 置位
    {
        motor_control.brake_flag = 1;                           // 刹车标志位置位
    }
    else
    {
        motor_control.brake_flag = 0;                           // 刹车标志位清除
    }

#endif

    if(last_brake_flag != motor_control.brake_flag || last_protect_state != motor_control.protect_state)   // 如果刹车状态 或者 保护状态 有变化 则更新换相表
    {
        advance_switch();                                       // 更新换相表
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机占空比输出
// 参数说明     void
// 使用示例     motor_duty_output();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void motor_duty_output(void)
{
    // 配对台架只接受受保护的 PWM，板载电位器不能绕过使能与限幅。
    uint32 ouput_duty = spe_g.speed.duty;

    if(motor_control.protect_state != NORMAL_RUN)
    {
        if(motor_control.protect_state == OVER_CURRENT && OVER_CURRENT_DISPOSE == 2)
        {
            ouput_duty = func_limit_ab(ouput_duty, 0, PWM_PRIOD_LOAD * 20 / 100);
        }
        else if(motor_control.protect_state == BETTERY_ERR && BATTERY_PROTECT_DISPOSE == 2)
        {
            ouput_duty = func_limit_ab(ouput_duty, 0, PWM_PRIOD_LOAD * 20 / 100);
        }
        else if(motor_control.protect_state == OVERHEAT && OVERHEAT_PROTECTION_DISPOSE == 2)
        {
            ouput_duty = func_limit_ab(ouput_duty, 0, PWM_PRIOD_LOAD * 20 / 100);
        }
        else
        {
            ouput_duty = 5;
        }
    }
    if(motor_control.brake_flag == 1)
    {
        ouput_duty = 5;
    }


    // 占空比不能大于周期值
    if(ouput_duty <= spe_g.speed.period)
    {
        GTM_TOM0_CH0_SR1.U = ouput_duty           & 0xFFFF;
        GTM_TOM0_CH0_SR0.U = spe_g.speed.period   & 0xFFFF;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机参数初始化
// 参数说明     void
// 使用示例     motor_init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void motor_init(void)
{
    motor_control.en_status  = gpio_get_level(EN_PIN);              // 读取当前使能状态

    motor_control.run_model  = USER_INPUT;                          // 初始默认为用户输入模式

    motor_control.set_dir    = REVERSE;                             // 与 TC377 固定的 P02.4 低电平一致

    motor_information_out_init();                                   // 初始化运行信息输出端口

    gtm_bldc_init();                                                // 初始化GTM模块
}
