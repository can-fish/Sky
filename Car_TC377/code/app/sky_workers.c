#include "code/app/sky_workers.h"
#include "code/common/sky_stamp.h"
#include "code/estimator/sky_geo.h"

#include "code/app/sky_vision_link.inc"

void sky_meter_add(sky_meter_t *m, unsigned core, uint32_t begin, uint32_t end, uint8_t work)
{
    uint32_t duration = sky_age_us(end, begin);
    if (work)
    {
        m->busy += duration;
        if (duration > m->peak) { m->peak = duration; }
    }
    uint32_t span = sky_age_us(end, m->start);
    if (span >= 1000000u)
    {
        sky_load_sample_t s = { .time_us = end, .peak_us = m->peak,
            .busy_pm = (uint16_t)(((uint64_t)m->busy * 1000u) / span) };
        sky_util_publish(&g_sky_links.load[core], &s);
        *m = (sky_meter_t){ .start = end };
    }
}

void sky_worker_init(sky_worker_t *w, uint32_t now)
{
    w->last_seq = w->last_missed = 0;
    w->survey = (sky_survey_t){ .revision = 0u };
    w->project_shadow=(sky_project_run_t){0};
    w->project_revision=UINT32_MAX;
    w->project_poll_us=now;
    w->view.report_us = now;
    w->menu = (sky_menu_t){ .page = UI_CAMERA, .generation = 1, .timed = SKY_TIMED_DEFAULT,
                            .trial = SKY_TRIAL_DEFAULT };
    w->out = (sky_aux_data_t){ .time_us = now, .page = UI_CAMERA, .generation = 1,
                               .timed = SKY_TIMED_DEFAULT, .trial = SKY_TRIAL_DEFAULT };
    sv_init(w);
    uint32_t word;
    if (sky_timed_load(&word) && sky_timed_unpack(word, &w->menu.timed))
    {
        w->menu.timed_save = TIMED_SAVED;
        w->out.timed = w->menu.timed;
    }
    sky_debug_init(&w->debug);
    sky_gps_init(&w->out.gps, now);
    sky_aux_publish(&g_sky_links.aux, &w->out);
}

void sky_worker_gps(sky_worker_t *w, uint32_t now)
{
    sky_gps_poll(&w->out.gps, now);
    if (!sky_fresh_ms(now, w->view.report_us, SKY_AGE_CONTROL_MS) &&
        !(sky_load_acquire(&g_sky_links.telemetry.middle) & SKY_SNAPSHOT_NEW))
    {
        if (!sv.session) { sky_debug_timeout(&w->debug, now); }
    }
    w->out.time_us = now;
    sky_aux_publish(&g_sky_links.aux, &w->out);
}

/* Shadow decisions have no path into sky_ground_run, its safety gate or PWM. */
#ifndef SKY_PROJECT_SHADOW_USE_MAP
#define SKY_PROJECT_SHADOW_USE_MAP 1
#endif
static void project_shadow(sky_worker_t *w,uint32_t now)
{
    if (sky_age_us(now,w->project_poll_us)<10000u) { return; }
    w->project_poll_us=now;
    const sky_bench_t *b=&w->view;
    const sky_survey_t *s=&w->survey;
    if (w->project_revision!=s->revision) {
        w->project_revision=s->revision;
        for (unsigned i=0;i<s->map.count;++i) {
            const sky_project_region_t *r=&s->project[i];
            const sky_mark_t *m=&s->map.mark[i];
            sky_project_target_t *t=&w->target[i];
            *t=(sky_project_target_t){.id=r->id,.type=r->type,.approach_mm=r->tolerance_mm,
                .entry_x=m->east,.entry_y=m->north};
            sky_geo_t from_origin,along;
            if (r->has_exit && sky_geo_to_target(s->origin.lat,s->origin.lon,r->exit.lat,
                                                 r->exit.lon,&from_origin) &&
                sky_geo_to_target(r->entry.lat,r->entry.lon,r->exit.lat,r->exit.lon,&along)) {
                t->has_exit=1u;
                t->exit_x=from_origin.east_mm;
                t->exit_y=from_origin.north_mm;
                t->heading_valid=along.distance_mm>1000u;
                t->heading_cdeg=along.bearing_cdeg;
            }
        }
    }
    const sky_ground_observation_t *v=&b->trial.obs;
    uint8_t bypass=b->menu.trial.mode==TRIAL_BYPASS || b->ground_run.phase==SKY_GROUND_TO_BYPASS ||
        b->ground_run.phase==SKY_GROUND_BYPASS || w->project_shadow.type==MARK_BYPASS;
    sky_project_observation_t visual=sky_project_observation(&w->project_shadow,v,b->trial.vision_ok,bypass);
    uint8_t single=b->menu.trial.mode>=TRIAL_ELEMENT && b->menu.trial.mode<TRIAL_FULL;
    sky_project_run_input_t in={.pose=&b->pose.out,.vision=&visual,.map=w->target,
        .revision=s->revision,.count=s->map.count,.single=single};
    in.enabled=b->trial.active && (single || b->menu.trial.mode==TRIAL_FULL);
    in.mapped=SKY_PROJECT_SHADOW_USE_MAP && !single && s->map.count!=0u;
    in.motion_conflict=b->odometry.status==SKY_ODO_UNRELIABLE_WHEEL ||
        b->motion.state==SKY_ODO_AIRBORNE || b->motion.state==SKY_ODO_SLIP;
    sky_project_run_update(&w->project_shadow,&in,now);
}

void sky_worker_services(sky_worker_t *w, uint32_t now)
{
    sky_bench_t *b = &w->view;
    if (!sky_telemetry_read(&g_sky_links.telemetry, b)) { return; }
    if (w->last_seq != b->report_seq)
    {
        uint8_t missed = b->report_seq != w->last_seq + 1u ||
                         b->missed_samples != w->last_missed;
        w->last_seq = b->report_seq;
        w->last_missed = b->missed_samples;
        if (b->menu.enabled)
        {
            sky_menu_service(w, b->report_us, missed);
            sky_aux_publish(&g_sky_links.aux, &w->out);
        }
    }
    project_shadow(w,now);
    if (sv.session) { return; }
    sky_debug_poll(&w->debug, now, b->app, &b->gate, &b->motor,
                   &b->feedback, &b->servo, &b->speed, &b->angle,
                   &b->imu, &b->attitude, &w->out.gps, &b->heading,
                   &b->heading_ctrl, &b->waypoint, b->keys, b->missed_samples);
}
