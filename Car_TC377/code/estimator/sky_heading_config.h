#ifndef SKY_HEADING_CONFIG_H
#define SKY_HEADING_CONFIG_H

/* 地面前行的试调初值。原始 GPS 航向仍按 sky_tau1201_config.h 的门限输出。 */
#define SKY_HEADING_MIN_MM_S        1200u  /* 慢速漂移不用于校正 */
#define SKY_HEADING_TURN_DPS          12u
#define SKY_HEADING_LATERAL_MG       150
#define SKY_HEADING_VERTICAL_MG      250
#define SKY_HEADING_SETTLE_MS        250u  /* 转弯、反向、冲击后等待 */
#define SKY_HEADING_PAIR_MS          250u  /* 首句与同一 UTC 的 RMC 最大间隔 */
#define SKY_HEADING_ALIGN_CDEG      1000   /* 两次北向偏移需相差不超过 10° */
#define SKY_HEADING_REJECT_CDEG     3500   /* 拒绝突跳及近 180° 的反向航迹 */
#define SKY_HEADING_TAU_S              3.0f
#define SKY_HEADING_SLEW_CDEG_S      300.0f
#define SKY_HEADING_COAST_MS       15000u  /* 距最后一次采纳的 GPS 观测 */

#endif
