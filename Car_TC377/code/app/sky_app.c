#include "code/app/sky_app.h"

sky_app_state_t sky_app_step(sky_app_state_t state, sky_app_events_t events)
{
    if (events.fault)
    {
        return SKY_APP_FAULT;
    }

    switch (state)
    {
        case SKY_APP_BOOT:
            return SKY_APP_SELF_TEST;
        case SKY_APP_SELF_TEST:
            return events.ready ? SKY_APP_STANDBY : SKY_APP_SELF_TEST;
        case SKY_APP_STANDBY:
            return events.ready && events.start && !events.stop ? SKY_APP_RUN : SKY_APP_STANDBY;
        case SKY_APP_RUN:
            if (!events.ready)
            {
                return SKY_APP_FAULT;
            }
            if (events.stop)
            {
                return SKY_APP_STANDBY;
            }
            return events.finished ? SKY_APP_FINISHED : SKY_APP_RUN;
        case SKY_APP_FINISHED:
        case SKY_APP_FAULT:
            /* 复位与发车不能由同一事件完成。 */
            return events.ready && events.reset ? SKY_APP_STANDBY : state;
        default:
            return SKY_APP_FAULT;
    }
}
