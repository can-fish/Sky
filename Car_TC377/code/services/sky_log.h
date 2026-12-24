#ifndef CAR_CODE_SERVICES_SKY_LOG_H
#define CAR_CODE_SERVICES_SKY_LOG_H

#include "code/common/sky_contracts.h"
#include "code/common/sky_spsc.h"

#include <stdint.h>

/*
 * 每核日志环（架构 §4.6：每核 128 × 64 B，普通日志满丢新并计数，
 * 首故障单独锁存；CPU2 后台任务统一汇聚落卡/落串口）。
 *
 * 分层约束：本模块无芯片依赖；写卡/串口出口由 bring-up 时接入，
 * 任何写卡等待不得阻塞链路（架构 §4.2）。
 */

SKY_SPSC_DEFINE(sky_log_q, sky_log_event_t, 128u)   /* 每核 128×64B = 8 KiB */

typedef struct {
    sky_log_q_t ring[SKY_CORE_COUNT];          /* 下标 = SKY_CORE_* */
    volatile uint32_t dropped_total[SKY_CORE_COUNT]; /* 诊断读使用 sky_load_acquire */
    uint32_t    first_fault_code[SKY_CORE_COUNT];   /* 首故障锁存 */
    uint32_t    first_fault_t_us[SKY_CORE_COUNT];
    volatile uint32_t first_fault_valid[SKY_CORE_COUNT];
} sky_log_hub_t;

extern sky_log_hub_t g_sky_log_hub;

/* ---------- 生产侧（各核自己的环） ---------- */

/* 组装并压入一条文本日志；msg 超长截断。
 * 返回 1 = 入队成功；0 = 环满已丢新并计数（调用方不重试）。 */
int sky_log_text(uint8_t core, uint16_t code, uint32_t t_us, uint32_t arg,
                 const char *msg);

/* 故障上报：首个故障码锁存留证（此后仅入队不覆盖锁存）。 */
void sky_log_fault(uint8_t core, uint16_t code, uint32_t t_us, uint32_t arg);

/* ---------- 消费侧（仅 CPU2 汇聚任务调用） ---------- */

/* 每核一个上报任务。读锁存无需消费日志，复位前不可清除或覆盖。 */
int sky_log_first_fault(uint8_t core, uint32_t *code, uint32_t *t_us);

/* 返回 1 = 取到一条（写入 out）；0 = 该核环空。只出队、不解释。 */
int sky_log_pop(uint8_t core, sky_log_event_t *out);

#endif /* CAR_CODE_SERVICES_SKY_LOG_H */
