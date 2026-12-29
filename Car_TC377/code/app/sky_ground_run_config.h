#ifndef SKY_GROUND_RUN_CONFIG_H
#define SKY_GROUND_RUN_CONFIG_H
#include "code/common/sky_chassis.h"

/* TFT 下默认同时提供 DRIVE TEST 和 AUTO TEST。设为 1 禁用普通台架入口。
 * 无屏时 1 选择限时全程。所有自主模式均须真实观测，回放模式必须为 0。 */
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
#define SKY_GROUND_WHEELBASE_MM SKY_WHEELBASE_MM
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
