#ifndef SKY_UART_H
#define SKY_UART_H

#include <stdint.h>

/* 主板 V2.5 P16-4，ASCLIN0 TX，115200 8N1。不配置 RX 和中断。 */
uint8_t sky_uart_init(void);
/* 单次仅填充当前 FIFO 空位，返回实际写入的字节数，满时立即返回 0。 */
uint16_t sky_uart_try_write(const char *data, uint16_t length);

#endif
