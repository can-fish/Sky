#include "code/bsp/sky_speed_capture.h"
#include "Gtm/Std/IfxGtm_Tim.h"
#include "Gtm/Std/IfxGtm_Cmu.h"
#include "_PinMap/IfxGtm_PinMap.h"
#include "IfxPort.h"

/* 主板 P1-1 SPDOUT -> P33.7 TIM0_CH3，P1-5 DIROUT -> P33.6。 */
#define SPEED_TIM      (&MODULE_GTM.TIM[0])
#define SPEED_CH       IfxGtm_Tim_Ch_3
#define DIR_PORT       (&MODULE_P33)
#define DIR_PIN        6u

uint32_t sky_speed_capture_init(void)
{
    /* 复用 PWM 初始化的 GTM 和 GCLK，不重配 TOM、FXCLK 或全局时钟。 */
    if (!IfxGtm_isEnabled(&MODULE_GTM))
    {
        return 0u;
    }
    if (!IfxGtm_Cmu_isClkClockEnabled(&MODULE_GTM, IfxGtm_Cmu_Clk_0))
    {
        IfxGtm_Cmu_setClkFrequency(&MODULE_GTM, IfxGtm_Cmu_Clk_0,
                                  IfxGtm_Cmu_getGclkFrequency(&MODULE_GTM));
        IfxGtm_Cmu_enableClocks(&MODULE_GTM, IFXGTM_CMU_CLKEN_CLK0);
        for (uint32_t i = 0u; !IfxGtm_Cmu_isClkClockEnabled(&MODULE_GTM, IfxGtm_Cmu_Clk_0); ++i)
        {
            if (i >= 10000u)
            {
                return 0u;
            }
        }
    }

    Ifx_GTM_TIM_CH *ch = IfxGtm_Tim_getChannel(SPEED_TIM, SPEED_CH);
    ch->CTRL.B.TIM_EN = 0u;
    ch->IRQ.EN.U = 0u;
    ch->EIRQ_EN.U = 0u;
    IfxPort_setPinModeInput(DIR_PORT, DIR_PIN, IfxPort_InputMode_pullDown);
    IfxGtm_PinMap_setTimTin(&IfxGtm_TIM0_3_P33_7_IN, IfxPort_InputMode_pullDown);
    /* IN_SRC 双位命令 01 选择本通道输入，其他通道写 00 保持原值。 */
    SPEED_TIM->IN_SRC.U = (1u << IFX_GTM_TIM_IN_SRC_MODE_3_OFF) |
                          (1u << IFX_GTM_TIM_IN_SRC_VAL_3_OFF);

    /* TPWM 硬件测量相邻上升沿间隔及高电平宽度，CPU0 轮询 NEWVAL。 */
    const IfxGtm_Tim_ChannelControl config = {
        .mode = IfxGtm_Tim_Mode_pwmMeasurement,
        .channelInputControl = IfxGtm_Tim_Input_currentChannel,
        .gpr0Sel = IfxGtm_Tim_GprSel_cnts,
        .gpr1Sel = IfxGtm_Tim_GprSel_cnts,
        .cntsSel = IfxGtm_Tim_CntsSel_cntReg,
        .signalLevelControl = TRUE,
        .clkSel = IfxGtm_Cmu_Clk_0
    };
    IfxGtm_Tim_Ch_setControl(ch, config);
    ch->IRQ.NOTIFY.U = ch->IRQ.NOTIFY.U;
    ch->CTRL.B.TIM_EN = 1u;
    return (uint32_t)IfxGtm_Tim_Ch_getCaptureClockFrequency(&MODULE_GTM, ch);
}

sky_speed_capture_t sky_speed_capture_read(void)
{
    Ifx_GTM_TIM_CH *ch = IfxGtm_Tim_getChannel(SPEED_TIM, SPEED_CH);
    sky_speed_capture_t sample = { .status = SKY_CAPTURE_NONE };
    sample.dir_high = IfxPort_getPinState(DIR_PORT, DIR_PIN) ? 1u : 0u;
    Ifx_GTM_TIM_CH_IRQ_NOTIFY flags;
    flags.U = ch->IRQ.NOTIFY.U;
    if (flags.B.NEWVAL)
    {
        Ifx_GTM_TIM_CH_GPR0 high;
        Ifx_GTM_TIM_CH_GPR1 period;
        high.U = ch->GPR0.U;
        period.U = ch->GPR1.U;
        /* 两次总线读取之间可能恰好完成新周期。只重读一次，仍须同一
         * ECNT，且保留两次读取期间的溢出和毛刺标志。 */
        if (high.B.ECNT != period.B.ECNT)
        {
            high.U = ch->GPR0.U;
            period.U = ch->GPR1.U;
            flags.U |= ch->IRQ.NOTIFY.U;
        }
        /* 高频时 GPROFL 仅表示跳过旧周期。必须确认新的一对寄存器来自同一次捕获。 */
        if (flags.B.CNTOFL || flags.B.GLITCHDET || high.B.ECNT != period.B.ECNT ||
            sample.dir_high != (IfxPort_getPinState(DIR_PORT, DIR_PIN) ? 1u : 0u))
        {
            sample.status = SKY_CAPTURE_ERROR;
        }
        else
        {
            sample.high_ticks = high.B.GPR0;
            sample.period_ticks = period.B.GPR1;
            sample.status = SKY_CAPTURE_NEW;
        }
    }
    /* W1C，仅确认本次看到的标志，不把之前的寄存器值当成新样本。 */
    ch->IRQ.NOTIFY.U = flags.U;
    return sample;
}
