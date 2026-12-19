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
* 文件名称          bldc_gpio_control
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

#include "bldc_gpio_control.h"

void led_output(void)
{
    static uint32 led_count = 0;

    led_count ++;

    if(motor_control.run_state == MOTOR_RUN)                // 根据电机状态开启运行灯
    {
        gpio_set_level(LED_RUN_PIN, 0);                     // 开启运行灯
    }
    else
    {
        gpio_set_level(LED_RUN_PIN, 1);                     // 关闭运行灯
    }

    if(motor_control.protect_state == BETTERY_ERR)
    {
        if(led_count % 100 == 0)
        {
            gpio_toggle_level(LED_ERR_PIN);                     // 电池电压异常 故障灯高频闪烁 默认100ms
        }
    }
    else if(motor_control.brake_pin_state == 1 && motor_control.en_pin_state == 0)
    {
        gpio_set_level(LED_ERR_PIN, 0);                         // 触发硬件过流保护 故障灯直接亮起
    }
    else if(motor_control.protect_state == OVER_CURRENT)
    {
        if(led_count % 500 == 0)
        {
            gpio_toggle_level(LED_ERR_PIN);                     // 触发软件过流保护 故障灯低频闪烁 默认500ms
        }
    }
    else if(motor_control.protect_state == OVERHEAT)
    {
        if(led_count % 500 == 0)
        {
            gpio_toggle_level(LED_ERR_PIN);                     // 触发电机过热保护 故障灯低频闪烁 默认500ms
        }
    }
    else
    {
        gpio_set_level(LED_ERR_PIN, 1);                         // 关闭故障灯
    }


    gpio_set_level(LED_MODEL_PIN, (uint8)motor_control.run_model);      // 根据用户选择的控制模式 亮起对应的模式灯

}

void bldc_gpio_init(void)
{
    gpio_init(LED_RUN_PIN   , GPO, 1, GPO_PUSH_PULL);       // 初始化运行指示灯

    gpio_init(LED_ERR_PIN   , GPO, 1, GPO_PUSH_PULL);       // 初始化故障指示灯

    gpio_init(LED_MODEL_PIN , GPO, 1, GPO_PUSH_PULL);       // 初始化模式指示灯

    gpio_init(EN_PIN        , GPI, 1, GPI_PULL_UP);         // 初始化使能开关

    key_init(1);                                            // 板载按键初始化
}



void bldc_gpio_loop(void)
{


    key_scanner();                                          // 按键扫描

    if(key_get_state(KEY_1) == KEY_SHORT_PRESS)             // 按键短按 执行对应功能
    {
        key_clear_state(KEY_1);                             // 清除按键状态

        if(motor_control.run_model == USER_INPUT)           // 切换模式
        {
            motor_control.run_model = BOARD_POTENTIOMET;
        }
        else
        {
            motor_control.run_model = USER_INPUT;
        }
    }

#if HARDWARE_OVER_CURRENT == DRIVER_ENABLE

    motor_control.brake_pin_state = gpio_get_level(BREAK_PIN);

#endif
    motor_control.en_pin_state    = gpio_get_level(EN_PIN);

    led_output();                                           // LED输出控制
}


