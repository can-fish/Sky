#include "code/bsp/sky_tau1201.h"
#include "code/bsp/sky_asclin.h"

#if SKY_GPS_RX == SKY_GPS_P10_6
#define GPS_PIN (&IfxAsclin2_RXD_P10_6_IN)
#else
#define GPS_PIN (&IfxAsclin3_RXA_P15_7_IN)
#endif
#define GPS_UART (GPS_PIN->module)

uint8_t sky_tau1201_port_init(void)
{
    if (!sky_asclin_init_8n1(GPS_UART, SKY_GPS_BAUD)) { return 0u; }
    IfxAsclin_initRxPin(GPS_PIN, IfxPort_InputMode_pullUp, IfxPort_PadDriver_cmosAutomotiveSpeed1);
    IfxAsclin_flushRxFifo(GPS_UART);
    IfxAsclin_clearAllFlags(GPS_UART);
    IfxAsclin_enableRxFifoInlet(GPS_UART, TRUE);
    return 1u;
}

static uint8_t rx_error(void)
{
    return IfxAsclin_getFrameErrorFlagStatus(GPS_UART) ||
           IfxAsclin_getParityErrorFlagStatus(GPS_UART) ||
           IfxAsclin_getRxFifoOverflowFlagStatus(GPS_UART) ||
           IfxAsclin_getRxFifoUnderflowFlagStatus(GPS_UART);
}

int sky_tau1201_port_read(uint8_t *data)
{
    unsigned n = IfxAsclin_getRxFifoFillLevel(GPS_UART);
    if (n <= SKY_GPS_FIFO_BYTES && !rx_error())
    {
        for (unsigned i = 0u; i < n; ++i) { data[i] = (uint8_t)IfxAsclin_readRxData(GPS_UART); }
        if (!n || !rx_error()) { return (int)n; }
    }
    IfxAsclin_flushRxFifo(GPS_UART);
    IfxAsclin_clearAllFlags(GPS_UART);
    return -1;
}
