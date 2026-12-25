#include "code/bsp/sky_asclin.h"

#define BRG_MAX          4095u
#define INIT_POLLS       100000u

/* 仅在初始化等待时钟切换，限制轮询次数，串口故障不会卡在上电流程。 */
static uint8_t select_clock(Ifx_ASCLIN *uart, IfxAsclin_ClockSource source)
{
    uart->CSR.B.CLKSEL = source;
    for (uint32_t n = 0u; n < INIT_POLLS; ++n)
    {
        if (IfxAsclin_getClockStatus(uart) == (source != IfxAsclin_ClockSource_noClock))
        {
            return 1u;
        }
    }
    return 0u;
}

uint8_t sky_asclin_init_8n1(Ifx_ASCLIN *uart, uint32_t baud)
{
    if (!baud || baud > 115200u) { return 0u; }
    uint32_t oversample_hz = baud * 16u;
    uint32_t freq = (uint32_t)IfxScuCcu_getAsclinFFrequency();
    if (freq < oversample_hz)
    {
        return 0u;
    }
    /* prescaler=1。选用较大的 12 位分母以减小舍入误差。
     * baud = fASCLINF * numerator / denominator / 16。 */
    uint32_t numerator = (uint32_t)(((uint64_t)BRG_MAX * oversample_hz) / freq);
    uint32_t denominator = (uint32_t)(((uint64_t)freq * numerator + oversample_hz / 2u)
                                      / oversample_hz);
    if (!numerator || denominator > BRG_MAX || !denominator)
    {
        return 0u;
    }

    uint16 password = IfxScuWdt_getCpuWatchdogPassword();
    IfxScuWdt_clearCpuEndinit(password);
    IfxAsclin_setEnableModuleRequest(uart);
    IfxScuWdt_setCpuEndinit(password);
    for (uint32_t n = 0u; uart->CLC.B.DISS; ++n)
    {
        if (n >= INIT_POLLS)
        {
            return 0u;
        }
    }
    if (!select_clock(uart, IfxAsclin_ClockSource_noClock))
    {
        return 0u;
    }

    IfxAsclin_setFrameMode(uart, IfxAsclin_FrameMode_initialise);
    IfxAsclin_setPrescaler(uart, 1u);
    IfxAsclin_setNumerator(uart, (uint16)numerator);
    IfxAsclin_setDenominator(uart, (uint16)denominator);
    IfxAsclin_setOversampling(uart, IfxAsclin_OversamplingFactor_16);
    IfxAsclin_setSamplePointPosition(uart, IfxAsclin_SamplePointPosition_8);
    IfxAsclin_enableLoopBackMode(uart, FALSE);
    IfxAsclin_enableParity(uart, FALSE);
    IfxAsclin_setStopBit(uart, IfxAsclin_StopBit_1);
    IfxAsclin_setShiftDirection(uart, IfxAsclin_ShiftDirection_lsbFirst);
    IfxAsclin_setDataLength(uart, IfxAsclin_DataLength_8);
    IfxAsclin_setIdleDelay(uart, IfxAsclin_IdleDelay_0);
    IfxAsclin_setTxFifoInletWidth(uart, IfxAsclin_TxFifoInletWidth_1);
    IfxAsclin_setRxFifoOutletWidth(uart, IfxAsclin_RxFifoOutletWidth_1);
    IfxAsclin_setRxBufferMode(uart, IfxAsclin_ReceiveBufferMode_rxFifo);
    IfxAsclin_setFrameMode(uart, IfxAsclin_FrameMode_asc);
    if (!select_clock(uart, IfxAsclin_ClockSource_ascFastClock))
    {
        return 0u;
    }
    IfxAsclin_disableAllFlags(uart);
    IfxAsclin_clearAllFlags(uart);
    IfxAsclin_enableRxFifoInlet(uart, FALSE);
    IfxAsclin_enableTxFifoOutlet(uart, FALSE);
    return 1u;
}
