#include "code/bsp/sky_servo_pwm.h"
#include "Gtm/Std/IfxGtm_Tom.h"
#include "_PinMap/IfxGtm_PinMap.h"
#include "IfxPort.h"

/* 与电机 TOM0_CH13 / TGC1 分离，禁止重置全局 GTM 或更改 CMU 分频。 */
#define SERVO_TOM (&MODULE_GTM.TOM[1])
#define SERVO_CH  IfxGtm_Tom_Ch_1

static uint32_t clock_hz;
static uint16_t period_ticks;

uint8_t sky_servo_pwm_init(uint32_t frequency_hz, uint16_t center_us)
{
    period_ticks = 0u;
    IfxPort_setPinLow(&MODULE_P33, 9u);
    IfxPort_setPinModeOutput(&MODULE_P33, 9u, IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);
    if (!frequency_hz || !IfxGtm_isEnabled(&MODULE_GTM))
    {
        return 0u;
    }

    clock_hz = (uint32_t)IfxGtm_Cmu_getFxClkFrequency(&MODULE_GTM, IfxGtm_Cmu_Fxclk_2, FALSE);
    uint32_t period = (clock_hz + frequency_hz / 2u) / frequency_hz;
    uint32_t compare = sky_servo_pwm_ticks(clock_hz, center_us);
    if (!compare || compare >= period || period > UINT16_MAX)
    {
        return 0u;
    }

    /* 先装入中位，再将引脚复用为 TOUT31。后续只更新本通道的比较影子寄存器。 */
    Ifx_GTM_TOM_TGC *tgc = IfxGtm_Tom_Ch_getTgcPointer(SERVO_TOM, 0u);
    IfxGtm_Tom_Ch_setClockSource(SERVO_TOM, SERVO_CH, IfxGtm_Tom_Ch_ClkSrc_cmuFxclk2);
    IfxGtm_Tom_Ch_setSignalLevel(SERVO_TOM, SERVO_CH, Ifx_ActiveState_high);
    IfxGtm_Tom_Ch_setCompareShadow(SERVO_TOM, SERVO_CH, (uint16)period, (uint16)compare);
    IfxGtm_Tom_Tgc_enableChannelUpdate(tgc, SERVO_CH, TRUE);
    IfxGtm_Tom_Tgc_setChannelForceUpdate(tgc, SERVO_CH, TRUE, TRUE);
    IfxGtm_Tom_Tgc_enableChannel(tgc, SERVO_CH, TRUE, FALSE);
    IfxGtm_Tom_Tgc_enableChannelOutput(tgc, SERVO_CH, TRUE, FALSE);
    IfxGtm_Tom_Tgc_trigger(tgc);
    IfxGtm_PinMap_setTomTout(&IfxGtm_TOM1_1_TOUT31_P33_9_OUT, IfxPort_OutputMode_pushPull,
                             IfxPort_PadDriver_cmosAutomotiveSpeed1);
    period_ticks = (uint16_t)period;
    return 1u;
}

void sky_servo_pwm_write_us(uint16_t pulse_us)
{
    uint32_t compare = sky_servo_pwm_ticks(clock_hz, pulse_us);
    if (compare > 0u && compare < period_ticks)
    {
        IfxGtm_Tom_Ch_setCompareOneShadow(SERVO_TOM, SERVO_CH, (uint16)compare);
    }
}
