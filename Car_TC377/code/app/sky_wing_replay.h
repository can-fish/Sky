#ifndef SKY_WING_REPLAY_H
#define SKY_WING_REPLAY_H

#include "code/app/sky_race_replay.h"
#include "code/control/sky_wing.h"

typedef struct {
    sky_race_replay_t race;
    sky_wing_t wing;
    sky_wing_feedback_t feedback;
    int32_t shaft_mdeg;
    uint32_t ticks;
    uint8_t stalled, dropout; /* 仅仿真注入：轴卡滞、反馈中断 */
} sky_wing_replay_t;

void sky_wing_replay_init(sky_wing_replay_t *r, const uint8_t order[4],
                          const sky_wing_config_t *config, uint32_t now_us);
void sky_wing_replay_poll(sky_wing_replay_t *r, uint32_t now_us);

#endif
