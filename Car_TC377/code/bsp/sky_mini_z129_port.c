#include "code/bsp/sky_mini_z129.h"
#include "IfxPort.h"
#include "IfxScuWdt.h"

#if SKY_Z129_MODE == SKY_Z129_SPI
#include "Qspi/Std/IfxQspi.h"

/* P4 独占 QSPI0。硬件片选 SLSO2，Mode 0，MSB first。无 DMA、无中断。 */
#define BUS (&MODULE_QSPI0)
#define ENCODER_CS 2u
static uint32_t frame;

uint8_t sky_z129_port_init(void)
{
    IfxPort_setPinHigh(&MODULE_P20, 13u);
    IfxPort_setPinModeOutput(&MODULE_P20, 13u, IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);
    uint16 password = IfxScuWdt_getCpuWatchdogPassword();
    IfxScuWdt_clearCpuEndinit(password);
    IfxQspi_setEnableModuleRequest(BUS);
    IfxScuWdt_setCpuEndinit(password);
    for (uint32_t i = 0u; !IfxQspi_isModuleEnabled(BUS); ++i)
    {
        if (i >= 10000u)
        {
            return 0u;
        }
    }

    /* 每位 4 个时间量子，向上取整分频以保持 SCLK 不超过 1 MHz。 */
    uint32_t div = ((uint32_t)IfxScuCcu_getQspiFrequency() + 3999999u) / 4000000u;
    if (!div || div > 256u)
    {
        return 0u;
    }
    Ifx_QSPI_GLOBALCON global = { .U = 0u };
    global.B.TQ = div - 1u;
    global.B.EXPECT = IfxQspi_ExpectTimeout_2097152;
    global.B.MS = IfxQspi_Mode_master;
    global.B.RESETS = 1u;
    global.B.CLKSEL = 1u;
    BUS->GLOBALCON.U = global.U;
    BUS->GLOBALCON1.U = 0u;
    Ifx_QSPI_ECON econ = { .U = 0u };
    econ.B.A = 1u;
    econ.B.B = 2u;
    BUS->ECON[ENCODER_CS].U = econ.U;
    BUS->SSOC.U = 1u << (16u + ENCODER_CS);
    Ifx_QSPI_BACON bacon = { .U = 0u };
    bacon.B.CS = ENCODER_CS;
    bacon.B.MSB = 1u;
    bacon.B.DL = 15u;
    bacon.B.LAST = 1u;
    bacon.B.LEAD = 3u;
    bacon.B.TRAIL = 3u;
    bacon.B.IDLE = 3u;
    frame = bacon.U;

    IfxPort_PadDriver pad = IfxPort_PadDriver_cmosAutomotiveSpeed1;
    IfxQspi_initMrstInPin(&IfxQspi0_MRSTA_P20_12_IN, IfxPort_InputMode_pullDown);
    IfxQspi_initMtsrOutPin(&IfxQspi0_MTSR_P20_14_OUT, IfxPort_OutputMode_pushPull, pad);
    IfxQspi_initSclkOutPin(&IfxQspi0_SCLK_P20_11_OUT, IfxPort_OutputMode_pushPull, pad);
    IfxQspi_initSlso(&IfxQspi0_SLSO2_P20_13_OUT, IfxPort_OutputMode_pushPull, pad,
                     IfxQspi0_SLSO2_P20_13_OUT.select);
    IfxQspi_clearAllEventFlags(BUS);
    IfxQspi_run(BUS);
    return 1u;
}

uint8_t sky_z129_port_send(uint16_t command)
{
    Ifx_QSPI_STATUS status = BUS->STATUS;
    if (status.B.ERRORFLAGS || status.B.TXFIFOLEVEL || status.B.RXFIFOLEVEL)
    {
        if (status.B.RXFIFOLEVEL)
        {
            (void)BUS->RXEXIT.U;
        }
        IfxQspi_clearAllEventFlags(BUS);
        return 0u;
    }
    BUS->BACONENTRY.U = frame;
    BUS->DATAENTRY[0].U = command;
    return 1u;
}

sky_z129_result_t sky_z129_port_read(uint16_t *word)
{
    Ifx_QSPI_STATUS status = BUS->STATUS;
    if (status.B.ERRORFLAGS || status.B.RXFIFOLEVEL > 1u)
    {
        IfxQspi_clearAllEventFlags(BUS);
        return SKY_Z129_IO;
    }
    if (!status.B.RXFIFOLEVEL)
    {
        return SKY_Z129_NONE;
    }
    *word = (uint16_t)BUS->RXEXIT.U;
    return SKY_Z129_DATA;
}
#elif SKY_Z129_MODE == SKY_Z129_AB || SKY_Z129_MODE == SKY_Z129_DIR
#include "Gpt12/Std/IfxGpt12.h"

/* P8 的 P02.8 / P00.9 分别为 T4INA / T4EUDA。硬件计数，轮询不清零。 */
#define GPT (&MODULE_GPT120)
uint8_t sky_z129_port_init(void)
{
    uint16 password = IfxScuWdt_getCpuWatchdogPassword();
    IfxScuWdt_clearCpuEndinit(password);
    GPT->CLC.B.DISR = 0u;
    IfxScuWdt_setCpuEndinit(password);
    for (uint32_t i = 0u; GPT->CLC.B.DISS; ++i)
    {
        if (i >= 10000u)
        {
            return 0u;
        }
    }
    IfxPort_setPinModeInput(&MODULE_P02, 8u, IfxPort_InputMode_pullUp);
    IfxPort_setPinModeInput(&MODULE_P00, 9u, IfxPort_InputMode_pullUp);
    GPT->T4CON.U = 0u;
    IfxGpt12_T4_setInput(GPT, IfxGpt12_Input_A);
    IfxGpt12_T4_setEudInput(GPT, IfxGpt12_EudInput_A);
    IfxGpt12_T4_setDirectionSource(GPT, IfxGpt12_TimerDirectionSource_external);
    IfxGpt12_T4_setInterruptEnable(GPT, FALSE);
#if SKY_Z129_MODE == SKY_Z129_AB
    IfxGpt12_T4_setMode(GPT, IfxGpt12_Mode_incrementalInterfaceEdgeDetection);
    IfxGpt12_T4_setIncrementalInterfaceInputMode(GPT, IfxGpt12_IncrementalInterfaceInputMode_bothEdgesTxINOrTxEUD);
#else
    IfxGpt12_T4_setMode(GPT, IfxGpt12_Mode_counter);
    IfxGpt12_T4_setCounterInputMode(GPT, IfxGpt12_CounterInputMode_risingEdgeTxIN);
#endif
    IfxGpt12_T4_setTimerValue(GPT, 0u);
    IfxGpt12_T4_run(GPT, IfxGpt12_TimerRun_start);
    return 1u;
}

sky_z129_result_t sky_z129_port_read(uint16_t *word)
{
    if (GPT->CLC.B.DISS || !GPT->T4CON.B.T4R)
    {
        return SKY_Z129_IO;
    }
    *word = IfxGpt12_T4_getTimerValue(GPT);
    return SKY_Z129_DATA;
}
#endif
