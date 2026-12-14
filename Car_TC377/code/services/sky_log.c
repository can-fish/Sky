#include "code/services/sky_log.h"

#include <string.h>

/*
 * 日志环与首故障锁存的唯一实现。
 * sky_log_text / sky_log_fault 由各核周期任务调用（ISR 内禁止入队，
 * 架构 §4 第 7 条）；sky_log_pop 仅 CPU2 后台汇聚调用。
 */

sky_log_hub_t g_sky_log_hub;

int sky_log_text(uint8_t core, uint16_t code, uint32_t t_us, uint32_t arg,
                 const char *msg)
{
    sky_log_event_t ev;
    size_t i;

    if ((core >= SKY_CORE_COUNT) || (msg == 0)) {
        return 0;
    }

    ev.t_us = t_us;
    ev.core = core;
    ev.code = code;
    ev.arg = arg;
    for (i = 0u; i < (sizeof(ev.msg) - 1u); i++) {
        ev.msg[i] = msg[i];
        if (msg[i] == '\0') {
            break;
        }
    }
    for (; i < sizeof(ev.msg); i++) {
        ev.msg[i] = '\0';
    }

    if (sky_log_q_push(&g_sky_log_hub.ring[core], &ev) == 0) {
        g_sky_log_hub.dropped_total[core]++;
        return 0;
    }
    return 1;
}

void sky_log_fault(uint8_t core, uint16_t code, uint32_t t_us, uint32_t arg)
{
    if (core >= SKY_CORE_COUNT) {
        return;
    }
    if (g_sky_log_hub.first_fault_valid[core] == 0u) {
        g_sky_log_hub.first_fault_code[core] = code;
        g_sky_log_hub.first_fault_t_us[core] = t_us;
        g_sky_log_hub.first_fault_valid[core] = 1u;
    }
    (void)sky_log_text(core, SKY_LOG_FAULT, t_us, arg, "fault");
}

int sky_log_pop(uint8_t core, sky_log_event_t *out)
{
    if (core >= SKY_CORE_COUNT) {
        return 0;
    }
    return sky_log_q_pop(&g_sky_log_hub.ring[core], out);
}
