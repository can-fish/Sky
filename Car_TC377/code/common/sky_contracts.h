#ifndef CAR_CODE_COMMON_SKY_CONTRACTS_H
#define CAR_CODE_COMMON_SKY_CONTRACTS_H

#include <stdint.h>

/*
 * TC377 芯片内跨核数据契约（架构 §4.1 初版）。
 *
 * 约定：
 *   - 本文件是三核共享的数据结构定义，同芯片同编译器，直接用结构体；
 *     跨"板"线上字节流一律走根目录 Common/protocol 显式序列化，两者不混用。
 *   - 每份数据必带 seq + 时间戳；接收端年龄检查见 sky_stamp.h。
 *   - 字段单位在行尾标注，串口/日志输出时按注释换算，不得隐式缩放。
 */

/* ---------- 核号 ---------- */
#define SKY_CORE_CPU0   0u   /* 10 ms 应用/赛程/控制/安全仲裁 */
#define SKY_CORE_CPU1   1u   /* 50 帧/s 视觉 */
#define SKY_CORE_CPU2   2u   /* 200 Hz 估计 + 链路/日志后台 */
#define SKY_CORE_COUNT  3u

/* ---------- 视觉元素（检测驱动，不硬编码顺序，D1） ---------- */
#define SKY_ELEMENT_NONE    0u
#define SKY_ELEMENT_RAMP    1u   /* 坡道 */
#define SKY_ELEMENT_BUMP     2u   /* 颠簸 */
#define SKY_ELEMENT_GRASS    3u   /* 草坪 */
#define SKY_ELEMENT_CONES    4u   /* 锥桶/绕桶 */

/* ---------- 融合状态有效位 ---------- */
#define SKY_VALID_POS       0x01u   /* x/y 可用 */
#define SKY_VALID_HEADING   0x02u   /* 航向可用 */
#define SKY_VALID_SPEED     0x04u   /* 地速可用 */
#define SKY_VALID_VISION    0x08u   /* 视觉观测在期内有效 */

/* ---------- 运动/驱动模式 ---------- */
#define SKY_MOTION_STOP        0u   /* 目标地速 0 */
#define SKY_MOTION_CRUISE      1u   /* 巡航跟踪 */
#define SKY_MOTION_ELEMENT     2u   /* 元素策略（降速/姿态优先） */
#define SKY_MOTION_DEGRADED    3u   /* 通路与停车余量可信时限速，否则停车 */

#define SKY_DRIVE_DISABLED     0u   /* 输出禁止（唯一放行口默认态） */
#define SKY_DRIVE_ENABLED      1u   /* safety/ 放行 */

/* ---------- 日志码（通用骨架，各层自行扩充 0x0100 起） ---------- */
#define SKY_LOG_BOOT        0x0001u
#define SKY_LOG_STATE       0x0002u   /* 状态机转移 */
#define SKY_LOG_DEGRADE     0x0003u   /* 降级触发（降级表） */
#define SKY_LOG_DROP        0x0004u   /* 队列丢新 */
#define SKY_LOG_FAULT       0x0005u   /* 首故障锁存 */

/* ---------- 视觉观测（CPU1 → CPU2，SPSC 队列，50 Hz） ---------- */
typedef struct {
    uint32_t seq;               /* 发布序号，每帧 +1 */
    uint32_t t_capture_us;      /* 帧完成打点时刻 */
    uint8_t  valid;             /* 0 = 本帧无有效观测 */
    uint8_t  quality;           /* 0..100 */
    uint8_t  element;           /* SKY_ELEMENT_* */
    uint8_t  reserved;          /* 固定 0 */
    int32_t  boundary_left_mm;  /* 左边界距离，mm */
    int32_t  boundary_right_mm; /* 右边界距离，mm */
} sky_vision_obs_t;

/* 前向单点测距。无效或超龄表示未知。不得用于飞行高度或边界定位。 */
typedef struct {
    uint32_t seq;
    uint32_t t_capture_us;
    uint16_t distance_mm;       /* 沿传感器光轴，未扣安装偏置 */
    uint8_t  valid;
    uint8_t  quality;           /* 0..100 */
} sky_front_range_t;

typedef enum {
    DL1B_WAIT, DL1B_OK, DL1B_BUS, DL1B_ID, DL1B_BOOT, DL1B_TIMEOUT, DL1B_RANGE
} sky_dl1b_status_t;

typedef struct {
    sky_front_range_t front;
    sky_dl1b_status_t status;
    uint16_t raw_mm; /* latest complete register sample, diagnostic only */
    uint8_t raw_status, status_byte;
    /* Timeout snapshot only. polls counts READY reads within the deadline. */
    uint8_t polls, timeout_stage, regs_ok, mux, gpio, mode, stream;
    /* Frame diagnostics: counters are cumulative since driver startup. */
    uint32_t duplicate_count, ready_count; /* READY asserted poll count, including VHV */
    uint32_t reset_count; /* XS release attempts, including failed boots */
    uint32_t frame_interval_us; /* 0 until two acknowledged frames in this run */
    uint8_t prev_frame, current_frame, frame_history; /* 0, 1 or 2 streams seen */
    uint8_t ready_level, clear_state, recovery, run_mode;
    uint8_t xs_held, xs_released; /* P13.0 samples, 2 until measured */
} sky_dl1b_sample_t;

/* ---------- 融合状态（CPU2 → CPU0 最新快照，200 Hz 传播） ---------- */
typedef struct {
    uint32_t seq;               /* 发布序号，每次传播 +1 */
    uint32_t t_us;              /* 状态时刻 */
    uint32_t t_vision_us;       /* 最近有效视觉观测时刻 */
    uint8_t  valid_mask;        /* SKY_VALID_* */
    uint8_t  reserved[3];       /* 固定 0 */
    int32_t  x_mm;              /* 场地系位置 x，mm */
    int32_t  y_mm;              /* 场地系位置 y，mm */
    int32_t  heading_mrad;      /* 航向，毫弧度 */
    int32_t  v_mm_s;            /* 地速模长，mm/s */
    sky_front_range_t front;    /* 融合更新不得刷新原始时间戳 */
} sky_fused_state_t;

/* ---------- 运动参考（mission → control，50 Hz 决策节拍） ---------- */
typedef struct {
    uint32_t seq;               /* 决策发布序号 */
    uint32_t t_deadline_us;     /* 过期时刻，超龄由 safety/ 拒收 */
    uint8_t  mode;              /* SKY_MOTION_* */
    uint8_t  wing;              /* 翼面动作，路线 A 预留，0 = 不动 */
    uint8_t  reserved[2];       /* 固定 0 */
    int32_t  v_mm_s;           /* 目标地速，mm/s */
    int32_t  curvature_milli_1pm;   /* 目标曲率，1e-3 /m（右转为正） */
} sky_motion_ref_t;

/* ---------- 执行指令（safety/ 放行后的唯一输出出口，100 Hz） ---------- */
typedef struct {
    uint32_t seq;               /* 控制周期序号，随新周期推进 */
    uint32_t t_publish_us;      /* 发布时刻 */
    uint8_t  drive_mode;        /* SKY_DRIVE_* */
    uint8_t  reserved[3];       /* 固定 0 */
    int32_t  drive_value;       /* 电调映射量，范围由 actuator/ 标定冻结 */
    uint16_t steer_us;          /* 转向舵机脉宽，us（限幅后） */
    uint16_t wing_us;           /* 翼面通道脉宽，us（预留） */
} sky_actuator_cmd_t;

/* ---------- 电调状态（CPU2 链路解析 → 快照，字段对齐协议 STATUS） ---------- */
typedef struct {
    uint16_t seq;               /* STATUS 帧自身的序号，与 ack_seq 独立 */
    uint16_t reserved;
    uint32_t session_id;
    uint32_t t_rx_us;           /* 本机接收打点（年龄判据） */
    uint16_t ack_seq;           /* 电调确认的控制序号 */
    uint8_t  state;             /* 0=DISABLED 1=READY 2=ARMED 3=FAULT（同协议） */
    uint8_t  flags;             /* 有效位，同协议 STAT_FLAG_* */
    uint16_t fault_bits;        /* 同协议 FAULT_* */
    int16_t  temp_dc;           /* 0.1 ℃ */
    uint16_t vbus_mv;           /* mV */
    int16_t  iq_10ma;           /* 10 mA */
    int32_t  rpm;               /* r/min */
} sky_drive_status_t;

/* ---------- 日志事件（架构 §4.6：定长 64 B） ----------
 * 4+2+2+4+52 = 64，禁止改字段宽度；msg 不足 52 字节补零截断。 */
typedef struct {
    uint32_t t_us;              /* 事件时刻 */
    uint16_t core;              /* SKY_CORE_* */
    uint16_t code;              /* SKY_LOG_* */
    uint32_t arg;               /* 事件参数（枚举/序号/计数值） */
    char     msg[52];            /* 简述，ASCII/UTF-8 截断 */
} sky_log_event_t;

#endif /* CAR_CODE_COMMON_SKY_CONTRACTS_H */
