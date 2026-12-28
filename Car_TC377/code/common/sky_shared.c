#include "code/app/sky_workers.h"
#include "code/common/sky_shared.h"

/* 所有核放行前由启动代码清零。共享区和日志环使用同一个非缓存映射。 */
#if defined(__TASKING__)
#pragma section farbss "sky_shared_nc"
#endif
sky_shared_t g_sky_shared;
/* Independent symbols keep sensor size changes from shifting panel and ack. */
static sky_front_latest_t front_latest;
static sky_panel_t panel;
static sky_panel_ack_t panel_ack;
sky_images_t g_sky_images;
sky_links_t g_sky_links;
#if defined(__TASKING__)
#pragma section farbss restore
#endif

void sky_front_post(const sky_dl1b_sample_t *sample)
{
    sky_front_latest_publish(&front_latest, sample);
}

int sky_front_get(sky_dl1b_sample_t *sample)
{
    return sky_front_latest_read(&front_latest, sample);
}

void sky_panel_post(const sky_panel_data_t *data)
{
    sky_panel_publish(&panel, data);
}

int sky_panel_get(sky_panel_data_t *data)
{
    return sky_panel_read(&panel, data);
}

void sky_panel_confirm(const sky_panel_stamp_t *stamp)
{
    sky_panel_ack_publish(&panel_ack, stamp);
}

int sky_panel_confirm_pending(void)
{
    return (sky_load_acquire(&panel_ack.middle) & SKY_SNAPSHOT_NEW) != 0;
}

int sky_panel_get_confirmation(sky_panel_stamp_t *stamp)
{
    return sky_panel_ack_read(&panel_ack, stamp);
}

void sky_ground_observation_publish(const sky_ground_observation_t *obs)
{
    sky_ground_obs_publish(&g_sky_shared.ground_obs, obs);
}
