#ifndef COMMON_PROTOCOL_COBS_H
#define COMMON_PROTOCOL_COBS_H

#include <stddef.h>
#include <stdint.h>

/*
 * COBS（Consistent Overhead Byte Stuffing），不经转义即可消除 0x00，
 * 配合 0x00 作为帧终止符即可完成流重同步。
 *
 * 输出缓冲最坏长度 = len + len/254 + 1。
 * 返回值：正数 = 编码长度；0 = 失败（缓冲不足或参数非法）。
 * 注意：本函数不写终止符，调用方自行追加 0x00。
 */
size_t cobs_encode(const uint8_t *src, size_t len, uint8_t *dst, size_t cap);

/*
 * 返回值：>=0 = 解码长度；-1 = 输入非法（内部出现 code 越界/缓冲不足）。
 */
int cobs_decode(const uint8_t *src, size_t len, uint8_t *dst, size_t cap);

#endif /* COMMON_PROTOCOL_COBS_H */
