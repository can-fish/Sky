#ifndef SKY_GROUND_RUN_CONFIG_H
#define SKY_GROUND_RUN_CONFIG_H

/* 回放模式必须为 0。使能后仍须有合格的实帧和完成底盘标定才能发车。 */
#ifndef SKY_GROUND_RUN
#define SKY_GROUND_RUN 0
#endif

/* 按实测填写。零值故意禁止动力测试配置发车。 */
#ifndef SKY_GROUND_CRUISE_RPM
#define SKY_GROUND_CRUISE_RPM 0
#endif
#ifndef SKY_GROUND_CRAWL_RPM
#define SKY_GROUND_CRAWL_RPM 0
#endif
#ifndef SKY_GROUND_WHEELBASE_MM
#define SKY_GROUND_WHEELBASE_MM 0
#endif
#ifndef SKY_GROUND_FULL_STEER_MRAD
#define SKY_GROUND_FULL_STEER_MRAD 0
#endif
#ifndef SKY_GROUND_GAP_CLEAR_MM
#define SKY_GROUND_GAP_CLEAR_MM 0
#endif
#ifndef SKY_GROUND_BRAKE_MM
#define SKY_GROUND_BRAKE_MM 0
#endif

#endif