#include "code/actuator/sky_esc_gtm.h"

#include "code/common/sky_stamp.h"

#include "Gtm/Std/IfxGtm.h"
#include "Gtm/Std/IfxGtm_Cmu.h"
#include "Gtm/Std/IfxGtm_Tim.h"
#include "Gtm/Std/IfxGtm_Tom.h"
#include "_PinMap/IfxGtm_PinMap.h"
#include "IfxPort.h"

/*
 * 说明：ADS 向导工程的默认编译清单不含 iLLD Driver 层源文件
 * （Libraries/.../Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.c、Gtm/Tim/In/IfxGtm_Tim_In.c），
 * 且按仓库铁则“Libraries 整份不动”，不扩充构建清单。因此本文件按
 * IfxGtm_Tom_Pwm_init（异步更新、立即启动路径）与 IfxGtm_Tim_In_init
 * （PWM 测量、无中断、无滤波）的同一序列直接调用 Gtm/Std 与 _PinMap 层
 * （均为内联或已纳入构建），行为与驱动一致。
 */

static Ifx_GTM_TOM *s_tom;
static uint16_t    s_period_ticks;

void sky_esc_gtm_init(void)
{
    Ifx_GTM_TOM_TGC *tgc;

    s_tom = &MODULE_GTM.TOM[SKY_ESC_GTM_TOM];
    tgc   = IfxGtm_Tom_Ch_getTgcPointer(s_tom, SKY_ESC_GTM_TGC_IDX);

    /* GTM 使能与计数时钟：TOM 用 FXCLK0，FXCLK_SEL 默认 0 → FXCLK0=GCLK */
    IfxGtm_enable(&MODULE_GTM);
    IfxGtm_Cmu_setGclkFrequency(&MODULE_GTM, (float32)SKY_ESC_GTM_GCLK_FREQ_HZ);
    IfxGtm_Cmu_enableClocks(&MODULE_GTM, IFXGTM_CMU_CLKEN_FXCLK);

    /* 初始化序列 = IfxGtm_Tom_Pwm_init（synchronousUpdateEnabled=FALSE、
     * immediateStartEnabled=TRUE） */
    IfxGtm_Tom_Ch_setClockSource(s_tom, SKY_ESC_GTM_TOM_CH,
                                 IfxGtm_Tom_Ch_ClkSrc_cmuFxclk0);
    IfxGtm_Tom_Tgc_setChannelForceUpdate(tgc, SKY_ESC_GTM_TOM_CH, TRUE, TRUE);
    IfxGtm_Tom_Ch_setSignalLevel(s_tom, SKY_ESC_GTM_TOM_CH, Ifx_ActiveState_high);
    IfxGtm_PinMap_setTomTout(SKY_ESC_GTM_PWM_PIN,
                             IfxPort_OutputMode_pushPull,
                             IfxPort_PadDriver_cmosAutomotiveSpeed1);

    s_period_ticks = (uint16_t)(SKY_ESC_GTM_GCLK_FREQ_HZ / SKY_ESC_GTM_PWM_FREQ_HZ);
    IfxGtm_Tom_Ch_setCompareZero(s_tom, SKY_ESC_GTM_TOM_CH, s_period_ticks);
    IfxGtm_Tom_Ch_setCompareOne(s_tom, SKY_ESC_GTM_TOM_CH, 0u);   /* 上电 0% 油门 */

    IfxGtm_Tom_Tgc_enableChannel(tgc, SKY_ESC_GTM_TOM_CH, TRUE, FALSE);
    IfxGtm_Tom_Tgc_enableChannelOutput(tgc, SKY_ESC_GTM_TOM_CH, TRUE, FALSE);
    IfxGtm_Tom_Tgc_trigger(tgc);

    /* DIR 上电保持低：与 264 侧下拉初值一致，方向翻转由 app 层择时触发，
     * 保证 264 的 motor_set_dir() 轮询把翻转当作一次电平“变化”捕获 */
    IfxPort_setPinModeOutput(SKY_ESC_GTM_DIR_PORT, SKY_ESC_GTM_DIR_PIN,
                             IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);
    IfxPort_setPinLow(SKY_ESC_GTM_DIR_PORT, SKY_ESC_GTM_DIR_PIN);
}

void sky_esc_gtm_set_duty(int permille)
{
    uint32_t duty;

    if (permille < 0)
    {
        permille = 0;
    }
    if (permille > 1000)
    {
        permille = 1000;
    }
    duty = ((uint32_t)permille * s_period_ticks) / 1000u;

    /* TOM 非影子更新模式：直接写 SR1，下个周期边界生效 */
    IfxGtm_Tom_Ch_setCompareOne(s_tom, SKY_ESC_GTM_TOM_CH, (uint16_t)duty);
}

void sky_esc_gtm_set_dir(int level)
{
    if (level != 0)
    {
        IfxPort_setPinHigh(SKY_ESC_GTM_DIR_PORT, SKY_ESC_GTM_DIR_PIN);
    }
    else
    {
        IfxPort_setPinLow(SKY_ESC_GTM_DIR_PORT, SKY_ESC_GTM_DIR_PIN);
    }
}

void sky_esc_gtm_apply(const sky_gate_out_t *out)
{
    sky_esc_gtm_set_dir((int)out->dir_level);
    sky_esc_gtm_set_duty((out->enable != 0u) ? (int)out->duty_pm : 0);
}

#if SKY_ESC_GTM_SPEED_FB != 0

static Ifx_GTM_TIM_CH *s_speed_ch;
static float           s_tick_hz;
static uint32_t        s_period_ticks;
static uint32_t        s_last_pulse_us;
static uint8_t         s_have_pulse;

/* 初始化序列 = IfxGtm_Tim_In_init（PWM 测量、无中断、无滤波、当前通道输入） */
void sky_esc_gtm_speed_init(void)
{
    Ifx_GTM_TIM *tim = &MODULE_GTM.TIM[IfxGtm_Tim_0];

    /* 捕获计数时钟：CMU CLK0 = 20 MHz，与油门 PWM 用的 FXCLK0 互不影响 */
    IfxGtm_Cmu_setClkFrequency(&MODULE_GTM, IfxGtm_Cmu_Clk_0,
                               SKY_ESC_GTM_TICK_HZ);
    IfxGtm_Cmu_enableClocks(&MODULE_GTM, 1u << (uint32_t)IfxGtm_Cmu_Clk_0);

    s_speed_ch = IfxGtm_Tim_getChannel(tim, IfxGtm_Tim_Ch_3);

    s_speed_ch->CTRL.B.TIM_MODE = IfxGtm_Tim_Mode_pwmMeasurement;
    IfxGtm_Tim_Ch_setClockSource(s_speed_ch, IfxGtm_Cmu_Clk_0);
    s_speed_ch->CTRL.B.DSL      = 1;      /* 左对齐：相邻两个上升沿为一个周期 */
    s_speed_ch->CTRL.B.CNTS_SEL = IfxGtm_Tim_CntsSel_cntReg;
    s_speed_ch->CTRL.B.GPR0_SEL = IfxGtm_Tim_GprSel_cnts;
    s_speed_ch->CTRL.B.GPR1_SEL = IfxGtm_Tim_GprSel_cnts;

    /* 输入取本通道对应的引脚 P33.7，下拉：线没接时读到常低 = 无脉冲 */
    tim->IN_SRC.U = 1u << (IFX_GTM_TIM_IN_SRC_VAL_0_OFF
                           + 3u * (IFX_GTM_TIM_IN_SRC_VAL_1_OFF
                                   - IFX_GTM_TIM_IN_SRC_VAL_0_OFF));
    s_speed_ch->CTRL.B.CICTRL = IfxGtm_Tim_Input_currentChannel;
    IfxGtm_PinMap_setTimTin(&IfxGtm_TIM0_3_P33_7_IN, IfxPort_InputMode_pullDown);

    s_tick_hz       = IfxGtm_Tim_Ch_getCaptureClockFrequency(&MODULE_GTM, s_speed_ch);
    s_period_ticks  = 0u;
    s_last_pulse_us = 0u;
    s_have_pulse    = 0u;

    s_speed_ch->CTRL.B.TIM_EN = 1;
}

void sky_esc_gtm_read_speed(sky_gate_fb_t *fb, uint32_t now_us)
{
    if (IfxGtm_Tim_Ch_isNewValueEvent(s_speed_ch))
    {
        Ifx_GTM_TIM_CH_GPR1 gpr1;
        int                 overflow;

        overflow = (IfxGtm_Tim_Ch_isCntOverflowEvent(s_speed_ch) != 0) ? 1 : 0;
        gpr1.U   = s_speed_ch->GPR1.U;
        if ((overflow == 0) && (gpr1.B.GPR1 != 0u))
        {
            s_period_ticks  = gpr1.B.GPR1;
            s_last_pulse_us = now_us;
            s_have_pulse    = 1u;
        }
        if (overflow != 0)
        {
            IfxGtm_Tim_Ch_clearCntOverflowEvent(s_speed_ch);
        }
        IfxGtm_Tim_Ch_clearNewValueEvent(s_speed_ch);
    }

    fb->speed_valid = 1u;
    fb->t_us        = now_us;
    if ((s_have_pulse == 0u)
        || (sky_age_us(now_us, s_last_pulse_us)
            > SKY_ESC_GTM_SPEED_TIMEOUT_MS * 1000u))
    {
        fb->speed = 0;      /* 没有脉冲 = 电机不转 */
    }
    else
    {
        float hz = s_tick_hz / (float)s_period_ticks;

        if (hz > (float)SKY_ESC_GTM_SPEED_MAX_HZ)
        {
            hz = (float)SKY_ESC_GTM_SPEED_MAX_HZ;
        }
        fb->speed = (int16_t)hz;
    }
}

#else /* SKY_ESC_GTM_SPEED_FB == 0：空实现，不碰 P33.7 */

void sky_esc_gtm_speed_init(void)
{
}

void sky_esc_gtm_read_speed(sky_gate_fb_t *fb, uint32_t now_us)
{
    fb->speed_valid = 0u;   /* 无转速反馈：安全检查按油门为 0 判停稳 */
    fb->speed       = 0;
    fb->t_us        = now_us;
}

#endif /* SKY_ESC_GTM_SPEED_FB */
