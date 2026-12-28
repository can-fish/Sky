#ifndef SKY_VISION_STORE_H
#define SKY_VISION_STORE_H

#include <stdint.h>

/* 仅 CPU2 使用，DF0 不允许有并发访问。启动加载，待机时手动保存。
 * 成功返回 1。加载失败不改输出，参数范围由调用者校验。 */
uint8_t sky_vision_load(uint8_t data[4]);
uint8_t sky_vision_save(const uint8_t data[4]);

uint8_t sky_model_load(uint8_t data[8]);
uint8_t sky_model_save(const uint8_t data[8]);
uint8_t sky_timed_load(uint32_t *word);
uint8_t sky_timed_save(uint32_t word);
#endif
