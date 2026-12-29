#include "code/mission/sky_project_run.h"
#include "code/common/sky_stamp.h"

#define PROJECT_VISION_CONFIRM 2u
#define PROJECT_HEADING_WINDOW_CDEG 9000

sky_project_observation_t sky_project_observation(const sky_project_run_t *r,
    const sky_ground_observation_t *v,uint8_t valid,uint8_t bypass_context)
{
    sky_project_observation_t out={.seq=v->seq,.t_us=v->t_capture_us,.type=v->project_kind,
        .evidence=(sky_project_evidence_t)v->project_evidence};
    out.valid = valid && v->valid && v->project_evidence > 0u &&
                v->project_evidence <= SKY_PROJECT_CLEAR;
    if (v->project_evidence!=0u || !valid || !v->valid || !bypass_context) { return out; }
    /* Only already-defined bypass camera views, never inferred from GPS. */
    out.type=MARK_BYPASS;
    sky_project_phase_t phase=r->phase==SKY_PROJECT_HOLD ? r->resume : r->phase;
    if (v->view==SKY_VIEW_BYPASS) {
        out.evidence=phase>=SKY_PROJECT_EXECUTE && r->type==MARK_BYPASS ? SKY_PROJECT_INSIDE : SKY_PROJECT_ENTRY;
    } else if (v->view==SKY_VIEW_BYPASS_EXIT && r->type==MARK_BYPASS && phase>=SKY_PROJECT_EXECUTE) {
        out.evidence=SKY_PROJECT_EXIT;
    } else if ((v->view==SKY_VIEW_PATH || v->view==SKY_VIEW_RETURN_PATH) &&
               r->type==MARK_BYPASS && phase==SKY_PROJECT_VERIFY_EXIT) {
        out.evidence=SKY_PROJECT_CLEAR;
    } else { return out; }
    out.valid=1u;
    return out;
}

static uint8_t nearby(const sky_project_target_t *t,const sky_vehicle_pose_t *p)
{
    if (!t || !t->approach_mm || !p || p->state!=SKY_POSE_FUSED ||
        !p->position_valid || p->frame!=SKY_POSE_FRAME_MAP) { return 0u; }
    float dx=p->x_mm-t->entry_x,dy=p->y_mm-t->entry_y;
    return dx*dx+dy*dy <= (float)t->approach_mm*t->approach_mm;
}

static uint8_t heading_ok(const sky_project_target_t *t,const sky_vehicle_pose_t *p)
{
    if (!t || !t->heading_valid) { return 1u; }
    if (!p || !p->heading_valid || p->frame!=SKY_POSE_FRAME_MAP) { return 0u; }
    int32_t d=(int32_t)(p->yaw_deg*100.f)-t->heading_cdeg;
    if (d>18000) { d-=36000; }
    if (d< -18000) { d+=36000; }
    return d<=PROJECT_HEADING_WINDOW_CDEG && d>=-PROJECT_HEADING_WINDOW_CDEG;
}

static void hold(sky_project_run_t *r, sky_project_reason_t why)
{
    if (r->phase!=SKY_PROJECT_HOLD) { r->resume=r->phase; }
    r->phase=SKY_PROJECT_HOLD;
    r->reason=why;
    r->entries=r->exits=0u;
}

void sky_project_run_update(sky_project_run_t *r,const sky_project_run_input_t *in,uint32_t now)
{
    if (!in->enabled) { *r=(sky_project_run_t){0}; return; }
    if (!r->started) {
        r->started=1u;
        r->phase=SKY_PROJECT_ALIGN;
        r->revision=in->revision;
        r->index=in->single ? in->selected : 0u;
        r->type=MARK_TYPES;
    }
    if (r->phase==SKY_PROJECT_DONE) { return; }
    if (in->mapped && (r->revision!=in->revision || !in->map || in->count>SKY_MARKS)) {
        hold(r,SKY_PROJECT_MAP_CHANGED);
        return;
    }
    if (in->blocked_front || in->motion_conflict) {
        hold(r,in->blocked_front ? SKY_PROJECT_OBSTACLE : SKY_PROJECT_MOTION_CONFLICT);
        return;
    }
    if (in->mapped && !in->single) {
        while (r->index<in->count && in->map[r->index].type==MARK_START) { ++r->index; }
    }
    const sky_project_target_t *t=in->mapped && r->index<in->count ? &in->map[r->index] : 0;
    if (in->mapped && !t) {
        /* Depleted map alone is not proof the physical finish was crossed. */
        hold(r,SKY_PROJECT_WAIT_VISION);
        return;
    }

    const sky_project_observation_t *v=in->vision;
    uint8_t fresh=v && v->valid && v->type<MARK_TYPES &&
        sky_fresh_ms(now,v->t_us,SKY_AGE_VISION_MS);
    uint8_t unique=fresh && (!r->seen || (v->seq!=r->vision_seq &&
        sky_age_us(v->seq,r->vision_seq)<0x80000000u &&
        v->t_us!=r->vision_us && sky_age_us(v->t_us,r->vision_us)<0x80000000u));
    if (r->phase==SKY_PROJECT_HOLD) {
        if (!unique) { return; }
        r->phase=r->resume;
    }
    if (r->phase==SKY_PROJECT_ALIGN) {
        if (in->mapped && (!in->pose || !in->pose->position_valid ||
            in->pose->frame!=SKY_POSE_FRAME_MAP)) {
            r->reason=SKY_PROJECT_WAIT_POSE;
            return;
        }
        r->phase=SKY_PROJECT_ROAD;
    }
    if (t) { r->target_id=t->id; }
    if ((r->phase==SKY_PROJECT_ROAD || r->phase==SKY_PROJECT_APPROACH) && nearby(t,in->pose)) {
        r->phase=SKY_PROJECT_APPROACH;
        if (!heading_ok(t,in->pose)) {
            hold(r,SKY_PROJECT_HEADING_MISMATCH);
            return;
        }
    }
    r->reason=in->mapped && (!in->pose ||
        in->pose->state==SKY_POSE_LOST || in->pose->gps_reason==SKY_POSE_REASON_GPS_JUMP) ?
        SKY_PROJECT_GPS_UNRELIABLE : SKY_PROJECT_REASON_NONE;
    if (!fresh) {
        if (r->phase>=SKY_PROJECT_CONFIRM && r->phase<=SKY_PROJECT_VERIFY_EXIT) {
            hold(r,SKY_PROJECT_WAIT_VISION);
        } else {
            r->entries=0u;
            if (r->reason==SKY_PROJECT_REASON_NONE) { r->reason=SKY_PROJECT_WAIT_VISION; }
        }
        return;
    }
    if (!unique) { return; }
    r->seen=1u; r->vision_seq=v->seq; r->vision_us=v->t_us;
    if (r->phase<SKY_PROJECT_EXECUTE) {
        if (v->evidence!=SKY_PROJECT_ENTRY) { r->entries=0u; return; }
        if (t && t->type!=v->type) { hold(r,SKY_PROJECT_MAP_MISMATCH); return; }
        if (r->entries && r->type!=v->type) { r->entries=0u; }
        r->type=v->type;
        r->phase=SKY_PROJECT_CONFIRM;
        if (++r->entries>=PROJECT_VISION_CONFIRM) {
            r->inside=0u;
            r->phase=SKY_PROJECT_EXECUTE;
            r->exits=0u;
        }
        return;
    }
    if (v->type!=r->type) { hold(r,SKY_PROJECT_MAP_MISMATCH); return; }
    if (v->evidence==SKY_PROJECT_INSIDE) {
        r->inside=1u;
        r->exits=0u;
        r->phase=SKY_PROJECT_EXECUTE;
    } else if (v->evidence==SKY_PROJECT_EXIT && (r->inside || r->type==MARK_FINISH)) {
        r->phase=SKY_PROJECT_VERIFY_EXIT;
        if (r->exits<PROJECT_VISION_CONFIRM) { ++r->exits; }
    } else if (v->evidence==SKY_PROJECT_CLEAR && r->phase==SKY_PROJECT_VERIFY_EXIT &&
               r->exits>=PROJECT_VISION_CONFIRM) {
        if (r->completed<255u) { ++r->completed; }
        if (in->single || r->type==MARK_FINISH) { r->phase=SKY_PROJECT_DONE; }
        else {
            ++r->index;
            r->phase=SKY_PROJECT_ROAD;
            r->type=MARK_TYPES;
            r->entries=r->exits=r->inside=0u;
        }
    } else { r->exits=0u; }
}
