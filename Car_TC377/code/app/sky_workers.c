#include "code/app/sky_workers.h"
#include "code/common/sky_stamp.h"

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
    if (sv.session) { return; }
    sky_debug_poll(&w->debug, now, b->app, &b->gate, &b->motor,
                   &b->feedback, &b->servo, &b->speed, &b->angle,
                   &b->imu, &b->attitude, &w->out.gps, &b->heading,
                   &b->heading_ctrl, &b->waypoint, b->keys, b->missed_samples);
}
