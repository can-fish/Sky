#ifndef CAR_CODE_COMMON_SKY_SHARED_H
#define CAR_CODE_COMMON_SKY_SHARED_H

#include "code/common/sky_contracts.h"
#include "code/common/sky_display.h"
#include "code/common/sky_ground_observation.h"
#include "code/common/sky_snapshot.h"
#include "code/common/sky_spsc.h"

/*
 * 三核共享区总装（架构 §4.6 缓冲区表，容量为联调初值）：
 *
 *   sky_vision_q   SPSC 8   CPU1 → CPU2  视觉观测，满丢新并计数
 *   sky_ctrl_q     SPSC 4   CPU0 → CPU2  控制命令，满丢新并报链路异常
 *   sky_fused      快照     CPU2 → CPU0  最新融合状态（每周期只读最新）
 *   sky_drive      快照     CPU2 → CPU0  最新电调状态
 *   日志环不在此处：见 code/services/sky_log.h（每核一条 SPSC 环）
 *
 * TASKING 通过 sky_shared_nc 段映射至 CPU0 DLMU 非缓存窗口。
 * W3 开启三核业务前须以最终 map 和板上压力测试确认。
 *   硬件 EN 路径不经任何队列/快照（架构 §4.6 末行）。
 */

SKY_SPSC_DEFINE(sky_vision_q, sky_vision_obs_t, 8u)      /* 每路独立 8 条 */
SKY_SPSC_DEFINE(sky_front_q,  sky_front_range_t, 8u)   /* 测距采集 → CPU2 */
SKY_SPSC_DEFINE(sky_ctrl_q,   sky_actuator_cmd_t, 4u)    /* 每方向独立 4 条 */

SKY_SNAPSHOT_DEFINE(sky_fused, sky_fused_state_t)       /* CPU2 → CPU0 */
SKY_SNAPSHOT_DEFINE(sky_front_latest, sky_dl1b_sample_t) /* CPU2 测距 → CPU2 诊断与菜单 */
SKY_SNAPSHOT_DEFINE(sky_panel, sky_panel_data_t)             /* CPU2 → CPU1 */
SKY_SNAPSHOT_DEFINE(sky_panel_ack, sky_panel_stamp_t)     /* CPU1 → CPU0 */
SKY_SNAPSHOT_DEFINE(sky_drive, sky_drive_status_t)       /* CPU2 链路 → CPU0 */
SKY_SNAPSHOT_DEFINE(sky_ground_obs, sky_ground_observation_t) /* CPU1 → CPU0，无翼场地观测 */

typedef struct {
    sky_vision_q_t vision_q;
    sky_front_q_t  front_q;
    sky_ctrl_q_t   ctrl_q;
    sky_fused_t    fused;
    sky_drive_t    drive;
    sky_ground_obs_t ground_obs;
} sky_shared_t;

extern sky_shared_t g_sky_shared;

/* CPU2 owns both the sensor and its readers. Only panel data crosses to CPU1. */
void sky_front_post(const sky_dl1b_sample_t *sample);
int sky_front_get(sky_dl1b_sample_t *sample);
void sky_panel_post(const sky_panel_data_t *data);
int sky_panel_get(sky_panel_data_t *data);
void sky_panel_confirm(const sky_panel_stamp_t *stamp);
int sky_panel_confirm_pending(void);
int sky_panel_get_confirmation(sky_panel_stamp_t *stamp);

#endif /* CAR_CODE_COMMON_SKY_SHARED_H */
