#include "code/bsp/sky_uart.h"
#include "code/bsp/sky_asclin.h"

#define UART             (&MODULE_ASCLIN0)
#define TX_FIFO_BYTES    16u

uint8_t sky_uart_init(void)
{
    if (!sky_asclin_init_8n1(UART, 115200u)) { return 0u; }
    IfxAsclin_enableTxFifoOutlet(UART, TRUE);
    IfxAsclin_flushTxFifo(UART);
    IfxAsclin_initTxPin(&IfxAsclin0_TX_P14_0_OUT, IfxPort_OutputMode_pushPull,
                        IfxPort_PadDriver_cmosAutomotiveSpeed1);
    return 1u;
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
