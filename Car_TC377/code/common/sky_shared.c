#include "code/app/sky_workers.h"
#include "code/common/sky_shared.h"

/* 所有核放行前由启动代码清零。共享区和日志环使用同一个非缓存映射。 */
#if defined(__TASKING__)
#pragma section farbss "sky_shared_nc"
#endif
sky_shared_t g_sky_shared;
sky_links_t g_sky_links;
#if defined(__TASKING__)
#pragma section farbss restore
#endif

void sky_ground_observation_publish(const sky_ground_observation_t *obs)
{
    sky_ground_obs_publish(&g_sky_shared.ground_obs, obs);
}
