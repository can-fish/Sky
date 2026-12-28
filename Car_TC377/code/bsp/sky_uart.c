#include "code/bsp/sky_uart.h"
#include "code/bsp/sky_asclin.h"

#define UART             (&MODULE_ASCLIN0)
#define TX_FIFO_BYTES    16u

uint8_t sky_uart_init(void)
{
    if (!sky_asclin_init_8n1(UART, SKY_UART_BAUD)) { return 0u; }
    IfxAsclin_enableTxFifoOutlet(UART, TRUE);
    IfxAsclin_flushTxFifo(UART);
    IfxAsclin_initTxPin(&IfxAsclin0_TX_P14_0_OUT, IfxPort_OutputMode_pushPull,
                        IfxPort_PadDriver_cmosAutomotiveSpeed1);
    IfxAsclin_initRxPin(&IfxAsclin0_RXA_P14_1_IN, IfxPort_InputMode_pullUp,
                        IfxPort_PadDriver_cmosAutomotiveSpeed1);
    IfxAsclin_flushRxFifo(UART);
    IfxAsclin_enableRxFifoInlet(UART, TRUE);
    return 1u;
}

int sky_uart_read(uint8_t data[16])
{
    unsigned n=IfxAsclin_getRxFifoFillLevel(UART);
    if (n>16u || IfxAsclin_getRxFifoOverflowFlagStatus(UART) || IfxAsclin_getFrameErrorFlagStatus(UART))
    {
        IfxAsclin_flushRxFifo(UART);
        IfxAsclin_clearAllFlags(UART);
        return -1;
    }
    for (unsigned i=0;i<n;i++) { data[i]=(uint8_t)IfxAsclin_readRxData(UART); }
    return (int)n;
}

uint16_t sky_uart_try_write(const char *data, uint16_t length)
{
    uint16_t fill = IfxAsclin_getTxFifoFillLevel(UART);
    uint16_t sent = 0u;
    while (sent < length && fill + sent < TX_FIFO_BYTES)
    {
        IfxAsclin_writeTxData(UART, (uint8_t)data[sent]);
        ++sent;
    }
    return sent;
}

#include "sky_vision_store.inc"
