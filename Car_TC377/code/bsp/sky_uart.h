#ifndef SKY_UART_H
#define SKY_UART_H

#include <stdint.h>

/* ASCLIN0, P14.0 TX and P14.1 RX. */
#ifndef SKY_UART_BAUD
#define SKY_UART_BAUD 921600u
#endif
int sky_uart_read(uint8_t data[16]);
uint8_t sky_uart_init(void);
/* 单次仅填充当前 FIFO 空位，返回实际写入的字节数，满时立即返回 0。 */
uint16_t sky_uart_try_write(const char *data, uint16_t length);

#endif
