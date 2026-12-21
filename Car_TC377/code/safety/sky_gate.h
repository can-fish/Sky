#ifndef CAR_CODE_SAFETY_SKY_GATE_H
#define CAR_CODE_SAFETY_SKY_GATE_H

#include <stdint.h>

/*
 * 输出仲裁（铁律 1：只有 safety/ + actuator/ 写电调命令）。
 *
 * app / control 提交“请求”，本模块检查后给出唯一一份“放行结果”，
 * 由 actuator/ 照此写引脚。无芯片依赖，时间由调用方传入，可主机回放。
 *
 * 检查顺序（先命中者定原因码）：
 *   1 未请求出力          → 油门 0
 *   2 闭环但转速数据过期   → 油门 0
 *   3 油门限幅            → 夹到 [0, duty_max]
 *   4 油门加大时限速      → 每周期最多增加 duty_step（减小不限，便于快速停）
 *   5 换向互锁            → 请求的方向与当前不同且未停稳：油门 0，
 *                           停稳保持 settle 时长后才换向
 *
 * “停稳”的依据：转速数据可信且新鲜时看 |转速| < stop；没有转速数据时
 * 以“上一周期放行油门为 0”作为依据，同样需要保持 settle 时长。
 */

/* ---------- 原因码 ---------- */
#define SKY_GATE_OK         0u   /* 正常放行 */
#define SKY_GATE_DISABLED   1u   /* 未请求出力 */
#define SKY_GATE_STALE      2u   /* 转速数据过期 */
#define SKY_GATE_WAIT_STOP  3u   /* 等待停稳，期间油门 0 */
#define SKY_GATE_LIMITED    4u   /* 被限幅或限速削减 */

typedef struct {
    uint8_t  enable;      /* 0 = 不出力 */
    int16_t  duty_pm;     /* 请求油门千分比，0..1000 */
    uint8_t  dir_level;   /* 请求方向电平 */
    uint8_t  closed_loop; /* 1 = 闭环，转速数据必须新鲜 */
} sky_gate_req_t;

typedef struct {
    uint8_t  speed_valid; /* 1 = speed 可信 */
    int16_t  speed;       /* 实测转速，单位与 cfg.stop 一致；本模块只取绝对值 */
    uint32_t t_us;        /* speed 的采样时刻，与 now_us 同时基 */
} sky_gate_fb_t;

typedef struct {
    uint16_t duty_max_pm;   /* 油门上限，千分比 */
    uint16_t duty_step_pm;  /* 每周期油门最大增量，千分比 */
    uint16_t stop;          /* 停稳阈值：|speed| 低于此值视为停稳 */
    uint32_t settle_ms;     /* 停稳需保持的时长 */
    uint32_t stale_ms;      /* 转速数据年龄上限 */
} sky_gate_cfg_t;

typedef struct {
    uint8_t  enable;     /* 1 = 允许出力 */
    uint16_t duty_pm;    /* 放行油门千分比 */
    uint8_t  dir_level;  /* 放行方向电平 */
    uint8_t  reason;     /* SKY_GATE_* */
} sky_gate_out_t;

typedef struct {
    sky_gate_cfg_t cfg;
    uint16_t       last_duty_pm; /* 上一周期放行油门 */
    uint8_t        dir_level;    /* 当前方向电平 */
    uint8_t        stop_seen;    /* 1 = 处于“已停稳”观察中 */
    uint32_t       t_stop_us;    /* 开始观察到停稳的时刻 */
} sky_gate_t;

/* dir_level = 执行器上电后的方向电平，仲裁从该方向起步。 */
void sky_gate_init(sky_gate_t *g, const sky_gate_cfg_t *cfg,
                   uint8_t dir_level);

/* 每个控制周期调用一次；now_us 与 fb->t_us 同为单调 u32 微秒钟。 */
void sky_gate_eval(sky_gate_t *g, const sky_gate_req_t *req,
                   const sky_gate_fb_t *fb, uint32_t now_us,
                   sky_gate_out_t *out);

#endif /* CAR_CODE_SAFETY_SKY_GATE_H */
