#include "code/app/sky_bench_run.h"

#include "code/actuator/sky_esc_gtm.h"
#include "code/services/sky_tick.h"

#include <stdint.h>

typedef enum {
    BENCH_WAIT = 0,   /* 上电静置：油门 0 */
    BENCH_RAMP_UP,    /* 油门 0 → 目标 */
    BENCH_HOLD,       /* 目标保持 */
    BENCH_RAMP_DN,    /* 目标 → 0，结束后油门归零 */
    BENCH_DONE        /* 单次流程结束，油门保持 0（断电重启才会再来一次） */
} bench_state_t;

static bench_state_t s_state = BENCH_WAIT;
static uint32_t      s_ms;       /* 当前相位内已计时 ms */
static int           s_dir_done; /* 方向是否已翻转 */

void sky_bench_run_init(void)
{
    sky_esc_gtm_init();
    sky_esc_gtm_set_duty(0);
    sky_tick_reset();
    s_dir_done = 0;
}

void sky_bench_run_poll(void)
{
    if (sky_tick_10ms_elapsed() == 0)
    {
        return;
    }
    s_ms += 10u;

    switch (s_state)
    {
    case BENCH_WAIT:
        /* 静置 1 s 后翻一次方向电平：264 侧把 0→1 当作方向切换事件 */
        if (s_dir_done == 0 && s_ms >= SKY_BENCH_DIR_AT_MS)
        {
            s_dir_done = 1;
            sky_esc_gtm_set_dir(SKY_BENCH_DIR_LEVEL);
        }
        if (s_ms >= SKY_BENCH_WAIT_MS)
        {
            s_ms    = 0u;
            s_state = BENCH_RAMP_UP;
        }
        break;

    case BENCH_RAMP_UP:
        if (s_ms >= SKY_BENCH_RAMP_UP_MS)
        {
            sky_esc_gtm_set_duty(SKY_BENCH_TARGET_PML);
            s_ms    = 0u;
            s_state = BENCH_HOLD;
        }
        else
        {
            sky_esc_gtm_set_duty((int)((uint32_t)SKY_BENCH_TARGET_PML * s_ms
                                       / SKY_BENCH_RAMP_UP_MS));
        }
        break;

    case BENCH_HOLD:
        if (s_ms >= SKY_BENCH_HOLD_MS)
        {
            s_ms    = 0u;
            s_state = BENCH_RAMP_DN;
        }
        break;

    case BENCH_RAMP_DN:
        if (s_ms >= SKY_BENCH_RAMP_DN_MS)
        {
            sky_esc_gtm_set_duty(0);
            s_state = BENCH_DONE;
        }
        else
        {
            sky_esc_gtm_set_duty((int)((uint32_t)SKY_BENCH_TARGET_PML
                                       * (SKY_BENCH_RAMP_DN_MS - s_ms)
                                       / SKY_BENCH_RAMP_DN_MS));
        }
        break;

    default:   /* BENCH_DONE：不再自动出力 */
        break;
    }
}
