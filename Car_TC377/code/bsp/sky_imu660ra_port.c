#include "code/bsp/sky_imu660ra.h"

#if SKY_IMU_ENABLED
#include "IfxPort.h"
#include "IfxScuWdt.h"
#include "Qspi/Std/IfxQspi.h"

/* P4 独占 QSPI0，Mode 0，MSB first。用 GPIO 在多字节帧之间保持片选。 */
#define BUS (&MODULE_QSPI0)
#define CS_PORT (&MODULE_P20)
#define CS_PIN 13u
static uint32_t bacon;
static uint8_t *data;
static uint8_t count;
static uint8_t index_rx;

uint8_t sky_imu_port_init(void)
{
    count = 0u;
    IfxPort_setPinHigh(CS_PORT, CS_PIN);
    IfxPort_setPinModeOutput(CS_PORT, CS_PIN, IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);
    uint16 password = IfxScuWdt_getCpuWatchdogPassword();
    IfxScuWdt_clearCpuEndinit(password);
    IfxQspi_setEnableModuleRequest(BUS);
    IfxScuWdt_setCpuEndinit(password);
    for (uint32_t n = 0u; !IfxQspi_isModuleEnabled(BUS); ++n)
    {
        if (n >= 10000u) { return 0u; }
    }
    /* 四个时间量子一位，向上取整后 SCLK 不超过 4 MHz。 */
    uint32_t div = ((uint32_t)IfxScuCcu_getQspiFrequency() + 15999999u) / 16000000u;
    if (!div || div > 256u) { return 0u; }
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
    BUS->ECON[0].U = econ.U;
    BUS->SSOC.U = 0u;
    Ifx_QSPI_BACON cfg = { .U = 0u };
    cfg.B.MSB = 1u;
    cfg.B.DL = 7u;
    cfg.B.LAST = 1u;
    bacon = cfg.U;
    IfxPort_PadDriver pad = IfxPort_PadDriver_cmosAutomotiveSpeed1;
    IfxQspi_initMrstInPin(&IfxQspi0_MRSTA_P20_12_IN, IfxPort_InputMode_pullDown);
    IfxQspi_initMtsrOutPin(&IfxQspi0_MTSR_P20_14_OUT, IfxPort_OutputMode_pushPull, pad);
    IfxQspi_initSclkOutPin(&IfxQspi0_SCLK_P20_11_OUT, IfxPort_OutputMode_pushPull, pad);
    IfxQspi_clearAllEventFlags(BUS);
    IfxQspi_run(BUS);
    return 1u;
}

static void send_byte(void)
{
    BUS->BACONENTRY.U = bacon;
    BUS->DATAENTRY[0].U = data[index_rx];
}

uint8_t sky_imu_port_start(uint8_t *frame, uint8_t length)
{
    Ifx_QSPI_STATUS status = BUS->STATUS;
    if (!length || count || status.B.ERRORFLAGS || status.B.TXFIFOLEVEL || status.B.RXFIFOLEVEL)
    {
        return 0u;
    }
    data = frame;
    count = length;
    index_rx = 0u;
    IfxPort_setPinLow(CS_PORT, CS_PIN);
    send_byte();
    return 1u;
}

void sky_imu_port_abort(void)
{
    IfxPort_setPinHigh(CS_PORT, CS_PIN);
    count = 0u;
}

sky_imu_transfer_t sky_imu_port_step(void)
{
    Ifx_QSPI_STATUS status = BUS->STATUS;
    if (!count || status.B.ERRORFLAGS || status.B.RXFIFOLEVEL > 1u)
    {
        return SKY_IMU_ERROR;
    }
    if (!status.B.RXFIFOLEVEL) { return SKY_IMU_PENDING; }
    data[index_rx++] = (uint8_t)BUS->RXEXIT.U;
    if (index_rx == count)
    {
        sky_imu_port_abort();
        return SKY_IMU_COMPLETE;
    }
    send_byte();
    return SKY_IMU_PENDING;
}
#endif
