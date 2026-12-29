#include "code/app/sky_workers.h"
#include "code/estimator/sky_geo.h"
#include "code/common/sky_stamp.h"
#include <math.h>

/* CPU2 owns a per-power-cycle map. A point is a hint, never a drive command. */
static uint8_t project(sky_point_t origin, sky_point_t p, sky_mark_t *m, uint32_t limit)
{
    sky_geo_t v;
    if (!sky_geo_to_target(origin.lat, origin.lon, p.lat, p.lon, &v) ||
        v.distance_mm > limit) { return 0; }
    m->east = v.east_mm;
    m->north = v.north_mm;
    return 1;
}

static void locate(sky_survey_t *s)
{
    sky_map_t *m = &s->map;
    m->near_id = 0;
    m->near_mm = 0;
    m->car = (sky_mark_t){0};
    if (!s->origin_valid) { return; }
    if (!project(s->origin, s->current, &m->car, 1000000u)) { m->live = 0; return; }
    float best = 0;
    for (unsigned i = 0; i < m->count; ++i) {
        float x = (float)(m->car.east - m->mark[i].east);
        float y = (float)(m->car.north - m->mark[i].north);
        float d = x*x + y*y;
        if (!i || d < best) { best = d; m->near_id = i + 1u; }
    }
    m->near_mm = (uint32_t)sqrtf(best);
}

void sky_survey_action(sky_survey_t *s, uint8_t action, uint8_t type, uint32_t now)
{
    sky_map_t *m = &s->map;
    if (action == 2u) {
        uint32_t revision = s->revision + 1u;
        *s = (sky_survey_t){ .revision = revision, .origin_epoch = s->origin_epoch + 1u };
        s->map.state = MAP_CLEARED;
        return;
    }
    if (action == 3u) {
        m->state = MAP_CONFIRM;
        m->samples = 0;
        s->confirm_us = now;
        return;
    }
    if (type >= MARK_TYPES || m->state == MAP_COLLECT) { return; }
    m->selected = type;
    m->samples = 0;
    m->state = MAP_IDLE;
    if (action != 1u) { return; }
    if (m->count >= SKY_MARKS) { m->state = MAP_FULL; return; }
    if (!m->live) { m->state = MAP_NO_FIX; return; }
    (void)sky_survey_edit(s,SKY_MAP_ADD,0,type,now);
}

/* Reproject from the original geodetic records, not rounded local metres.
 * Validate before applying any edit/upload; Flash is intentionally untouched. */
static int rebuild(sky_survey_t *s, sky_point_t origin)
{
    sky_mark_t projected[SKY_MARKS];
    for (unsigned i=0;i<s->map.count;++i) {
        const sky_project_region_t *r=&s->project[i];
        sky_mark_t ignored;
        if (!project(origin,r->entry,&projected[i],1000000u) ||
            (r->has_exit && !project(origin,r->exit,&ignored,1000000u))) { return 0; }
        projected[i].type=r->type;
    }
    for (unsigned i=0;i<s->map.count;++i) { s->map.mark[i]=projected[i]; }
    s->origin=origin;
    s->origin_valid=1u;
    return 1;
}

static uint16_t next_id(sky_survey_t *s)
{
    for (;;) {
        if (!++s->next_id) { ++s->next_id; }
        unsigned i=0;
        while (i<s->map.count && s->project[i].id!=s->next_id) { ++i; }
        if (i==s->map.count) { return s->next_id; }
    }
}

int sky_survey_load(sky_survey_t *s, sky_point_t origin, const sky_project_region_t *r, uint8_t count)
{
    if (count>SKY_MARKS || !sky_geo_lat_valid(origin.lat) ||
        !sky_geo_lon_valid(origin.lon) || s->map.state==MAP_COLLECT) { return 0; }
    sky_survey_t tmp=*s;
    tmp.map.count=count;
    for (unsigned i=0;i<count;++i) {
        if (!r[i].id || r[i].type>=MARK_TYPES || r[i].has_exit>1u ||
            r[i].spread_mm>3000u || r[i].tolerance_mm>10000u) { return 0; }
        for (unsigned j=0;j<i;++j) { if (r[i].id==r[j].id) { return 0; } }
        tmp.project[i]=r[i];
    }
    if (!rebuild(&tmp,origin)) { return 0; }
    ++tmp.revision;
    ++tmp.origin_epoch;
    tmp.map.state=MAP_SAVED;
    tmp.map.samples=0u;
    locate(&tmp);
    *s=tmp;
    return 1;
}

int sky_survey_edit(sky_survey_t *s, sky_map_action_t op, uint8_t i, uint16_t value, uint32_t now)
{
    sky_map_t *m=&s->map;
    if (m->state==MAP_COLLECT || m->state==MAP_CONFIRM) { return 0; }
    if (op==SKY_MAP_ADD || op==SKY_MAP_ENTRY || op==SKY_MAP_EXIT || op==SKY_MAP_ORIGIN) {
        if ((op==SKY_MAP_ENTRY || op==SKY_MAP_EXIT) && i>=m->count) { return 0; }
        if (op==SKY_MAP_ADD && (value>=MARK_TYPES || m->count>=SKY_MARKS)) { return 0; }
        if (!s->stationary || !sky_fresh_ms(now,s->stationary_us,30u) ||
            !m->live || !sky_fresh_ms(now,s->stamp,SKY_GPS_TIMEOUT_MS)) {
            m->state=MAP_NO_FIX;
            return 0;
        }
        s->capture_op=(uint8_t)op;
        s->capture_index=i;
        if (op==SKY_MAP_ADD) { m->selected=(uint8_t)value; }
        else if (op!=SKY_MAP_ORIGIN) { m->selected=s->project[i].type; }
        m->samples=0u;
        s->scatter_mm=0u;
        s->sum_lat=s->sum_lon=0;
        m->state=MAP_COLLECT;
        return 1;
    }
    if (i>=m->count) { return 0; }
    if (op==SKY_MAP_DELETE) {
        for (unsigned j=i;j+1u<m->count;++j) { s->project[j]=s->project[j+1u]; }
        --m->count;
    } else if (op==SKY_MAP_MOVE && value<m->count) {
        sky_project_region_t moved=s->project[i];
        for (unsigned j=i;j<value;++j) { s->project[j]=s->project[j+1u]; }
        for (unsigned j=i;j>value;--j) { s->project[j]=s->project[j-1u]; }
        s->project[value]=moved;
    } else if (op==SKY_MAP_TYPE && value<MARK_TYPES) {
        s->project[i].type=(uint8_t)value;
    } else if (op==SKY_MAP_TOLERANCE && value<=10000u) {
        s->project[i].tolerance_mm=value; /* 0: no approved tolerance yet. */
    } else { return 0; }
    (void)rebuild(s,s->origin); /* Coordinates unchanged and already range checked. */
    ++s->revision;
    m->samples=0u;
    m->state=MAP_SAVED;
    locate(s);
    return 1;
}

void sky_survey_update_ex(sky_survey_t *s, const sky_gps_t *g, uint32_t now, uint8_t idle, uint8_t stationary)
{
    sky_map_t *m = &s->map;
    /* Keep non-capture editing available in standby, but never collect without rest evidence. */
    s->stationary=idle && stationary;
    s->stationary_us=now;
    if (m->state == MAP_CONFIRM && (!idle || now - s->confirm_us >= 5000000u)) { m->state = MAP_IDLE; }
    if (!s->stationary && m->state == MAP_COLLECT) { m->state = MAP_IDLE; m->samples = 0; }
    if (g->state != SKY_GPS_OK || !g->fix.valid || !sky_fresh_ms(now,g->t_sample_us,SKY_GPS_TIMEOUT_MS) ||
        !sky_geo_lat_valid(g->fix.lat_e7) || !sky_geo_lon_valid(g->fix.lon_e7)) {
        m->near_id = m->live = 0;
        if (m->state == MAP_COLLECT) { m->state = MAP_NO_FIX; m->samples = 0; }
        return;
    }
    if (m->live && s->seq == g->seq) { return; }
    /* 等待同 UTC 分句时不能消费序号，尤其不能提前提交第十帧。
     * 仅发 RMC 的模块在等待窗口结束后仍可采点。 */
    if (m->state == MAP_COLLECT && (g->have_gga != g->have_rmc)) {
        if (sky_age_us(now,g->t_sample_us)<SKY_GPS_PAIR_US) { return; }
        if (!g->have_rmc) { m->state=MAP_NO_FIX; m->samples=0; return; }
    }
    if (m->state == MAP_COLLECT && (g->seq - s->seq >= 0x80000000u ||
        !((uint32_t)(g->t_sample_us - s->stamp)) ||
        !sky_fresh_ms(g->t_sample_us,s->stamp,SKY_GPS_TIMEOUT_MS))) {
        m->state = MAP_NO_FIX;
        m->samples = 0;
    }
    s->seq = g->seq;
    s->stamp = g->t_sample_us;
    s->current = (sky_point_t){g->fix.lat_e7,g->fix.lon_e7};
    m->live = 1;
    locate(s);
    if (m->state != MAP_COLLECT) { return; }
    if (!m->samples) { s->anchor = s->current; }
    sky_mark_t tmp;
    /* Provisional scatter gate, not a claim of GNSS accuracy. */
    if (!m->live || !project(s->anchor,s->current,&tmp,3000u)) {
        m->state = MAP_SPREAD;
        m->samples = 0;
        return;
    }
    float scatter=sqrtf((float)tmp.east*tmp.east+(float)tmp.north*tmp.north);
    if (scatter>s->scatter_mm) { s->scatter_mm=(uint16_t)ceilf(scatter); }
    s->sum_lat += s->current.lat;
    s->sum_lon += s->current.lon;
    if (++m->samples < SKY_SAMPLES) { return; }
    sky_point_t avg = {(int32_t)(s->sum_lat / SKY_SAMPLES),(int32_t)(s->sum_lon / SKY_SAMPLES)};
    if (s->capture_op==SKY_MAP_ORIGIN) {
        if (!rebuild(s,avg)) { m->state=MAP_SPREAD; return; }
        ++s->origin_epoch;
    } else {
        sky_mark_t ignored;
        if (s->origin_valid && !project(s->origin,avg,&ignored,1000000u)) {
            m->state=MAP_SPREAD;
            return;
        }
        if (!s->origin_valid) {
            s->origin=avg;
            s->origin_valid=1u;
            ++s->origin_epoch;
        }
        if (s->capture_op==SKY_MAP_ADD) {
            uint16_t id=next_id(s);
            s->project[m->count++]=(sky_project_region_t){
                .entry=avg,.id=id,.type=m->selected,.spread_mm=s->scatter_mm };
        } else if (s->capture_op==SKY_MAP_ENTRY) {
            s->project[s->capture_index].entry=avg;
            s->project[s->capture_index].spread_mm=s->scatter_mm;
        } else if (s->capture_op==SKY_MAP_EXIT) {
            sky_project_region_t *r=&s->project[s->capture_index];
            r->exit=avg;
            r->has_exit=1u;
            if (r->spread_mm<s->scatter_mm) { r->spread_mm=s->scatter_mm; }
        }
        (void)rebuild(s,s->origin);
    }
    ++s->revision;
    m->state = MAP_SAVED;
    locate(s);
}

void sky_survey_update(sky_survey_t *s,const sky_gps_t *g,uint32_t now,uint8_t stationary)
{
    sky_survey_update_ex(s,g,now,stationary,stationary);
}
