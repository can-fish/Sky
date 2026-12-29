#include "code/estimator/sky_pose.h"
#include "code/estimator/sky_geo.h"
#include "code/estimator/sky_ground.h"
#include "code/common/sky_stamp.h"
#include <math.h>

/* Host-validated provisional gates; they are not real-world accuracy specs. */
#define RAD_CDEG 0.0001745329252f
#define POSE_GPS_ACCEPT_MS 350u
#define POSE_COAST_MM 3000.f
#define POSE_CORRECTION_MAX_MM 250.f
#define POSE_GPS_MIN_SAT 4u
#define POSE_GPS_SPEED_ERROR_MM_S 2500.f
#define POSE_GPS_COURSE_MIN_MM_S 1000u
#define POSE_GPS_COURSE_ERROR_CDEG 9000
#define POSE_REACQUIRE_MM 1500.f
#define POSE_REACQUIRE_MS 1800u
#define POSE_CADENCE_MARGIN_US 350000u
#define POSE_MIN_FRESH_US 350000u
#define POSE_MAX_FRESH_US 1800000u

static uint8_t forward(uint32_t a, uint32_t b)
{
    return a != b && sky_age_us(a,b) < 0x80000000u;
}

static int32_t angle_error(int32_t a, int32_t b)
{
    int32_t d = a-b;
    if (d > 18000) { d -= 36000; }
    if (d < -18000) { d += 36000; }
    return d;
}

static void set_state(sky_pose_estimator_t *p, sky_pose_state_t s, sky_pose_reason_t r)
{
    if (p->out.state != s || p->out.reason != r) {
        p->event[p->event_next]=(sky_pose_event_t){p->out.t_us,p->out.state,s,r};
        p->event_next=(p->event_next+1u)%SKY_POSE_EVENTS;
        ++p->out.transitions;
    }
    p->out.state = s;
    p->out.reason = r;
}

static void break_prediction(sky_pose_estimator_t *p, uint32_t now)
{
    /* Invalidate, but deliberately keep the coordinates/timestamps for diagnostics. */
    p->tracking = p->candidate = p->have_yaw = 0u;
    p->odom_map_valid = 0u;
    p->blocked = 1u;
    p->blocked_us = now;
}

static void reject(sky_pose_estimator_t *p, sky_pose_reason_t reason)
{
    p->out.gps_reason = reason;
    ++p->out.gps_rejected;
    if (!p->tracking) { p->candidate=0u; }
}

static uint32_t freshness_us(const sky_pose_estimator_t *p)
{
    uint32_t us=p->expected_gap_us+POSE_CADENCE_MARGIN_US;
    if (us<POSE_MIN_FRESH_US) { us=POSE_MIN_FRESH_US; }
    if (us>POSE_MAX_FRESH_US) { us=POSE_MAX_FRESH_US; }
    uint32_t driver_limit=SKY_GPS_TIMEOUT_MS*1000u;
    return us<driver_limit ? us : driver_limit;
}

static void use_fix(sky_pose_estimator_t *p, const sky_gps_t *g, const sky_heading_t *h,
                    const sky_odometry_t *o, uint32_t now)
{
    if (p->seen_gps && (!forward(g->seq,p->gps_seq) ||
                        !forward(g->t_sample_us,p->rx_us) ||
                        (g->fix.utc_ms != SKY_GPS_NO_TIME && g->fix.utc_ms==p->utc_ms))) {
        return; /* Duplicate/late UTC, sequence, or receive timestamp. */
    }
    if (g->state != SKY_GPS_OK || !g->fix.valid) {
        if (!p->tracking) { p->candidate=0u; }
        return;
    }
    if (!sky_fresh_ms(now,g->t_sample_us,POSE_GPS_ACCEPT_MS) &&
        forward(g->t_sample_us,now)) { return; } /* CPU2 can publish just ahead. */
    /* Let a matching GGA/RMC complete this epoch when they arrive separately. */
    if ((g->have_gga != g->have_rmc) && sky_age_us(now,g->t_sample_us) < 30000u) {
        return;
    }
    p->seen_gps = 1u;
    p->gps_seq = g->seq;
    p->rx_us = g->t_sample_us;
    p->utc_ms = g->fix.utc_ms;
    p->out.residual_valid = 0u;
    if (!sky_fresh_ms(now,g->t_sample_us,POSE_GPS_ACCEPT_MS) ||
        (p->blocked && !forward(g->t_sample_us,p->blocked_us))) {
        reject(p,SKY_POSE_REASON_GPS_AGE);
        return;
    }
    if (g->have_gga && (!g->fix.quality || g->fix.satellites < POSE_GPS_MIN_SAT)) {
        reject(p,SKY_POSE_REASON_GPS_QUALITY);
        return;
    }
    float speed = o->status == SKY_ODO_STOPPED ? 0.f : o->speed_mm_s;
    if (g->fix.speed_valid &&
        (g->fix.speed_mm_s > SKY_GROUND_SPEED_MM_S ||
         fabsf((float)g->fix.speed_mm_s-fabsf(speed)) > POSE_GPS_SPEED_ERROR_MM_S)) {
        reject(p,SKY_POSE_REASON_GPS_MOTION);
        return;
    }
    if (g->fix.speed_valid && g->fix.course_valid &&
        g->fix.speed_mm_s >= POSE_GPS_COURSE_MIN_MM_S &&
        fabsf(speed) >= (float)POSE_GPS_COURSE_MIN_MM_S) {
        int32_t yaw = h->heading_cdeg;
        if (speed < 0.f) { yaw = (yaw+18000)%36000; }
        int32_t error = angle_error(g->fix.course_cdeg,yaw);
        if (g->fix.course_cdeg >= 36000u ||
            error > POSE_GPS_COURSE_ERROR_CDEG || error < -POSE_GPS_COURSE_ERROR_CDEG) {
            reject(p,SKY_POSE_REASON_GPS_MOTION);
            return;
        }
    }
    sky_geo_t v;
    if (!sky_geo_to_target(p->origin.lat_e7,p->origin.lon_e7,g->fix.lat_e7,g->fix.lon_e7,&v) ||
        v.distance_mm > SKY_GROUND_FIELD_MM) {
        reject(p,SKY_POSE_REASON_GPS_JUMP);
        return;
    }
    float x = (float)v.east_mm, y = (float)v.north_mm;
    uint32_t gap=p->tracking ? sky_age_us(g->t_sample_us,p->last_fix_us) :
                              sky_age_us(g->t_sample_us,p->candidate_us);
    if (p->tracking) {
        float dx=x-p->east, dy=y-p->north;
        float r=sqrtf(dx*dx+dy*dy);
        p->out.residual_mm = r;
        p->out.residual_valid = 1u;
        if (r > (float)SKY_GROUND_RESIDUAL_MM) {
            reject(p,SKY_POSE_REASON_GPS_JUMP);
            return;
        }
        sky_ground_nudge(&p->east,&p->north,dx,dy,r,POSE_CORRECTION_MAX_MM);
    } else {
        float dx=x-p->candidate_e, dy=y-p->candidate_n;
        uint32_t dt=sky_age_us(g->t_sample_us,p->candidate_us);
        float limit=POSE_REACQUIRE_MM+fabsf(speed)*(float)dt*1.0e-6f;
        if (!p->candidate || dt > POSE_REACQUIRE_MS*1000u || dx*dx+dy*dy > limit*limit) {
            if (p->candidate) { reject(p,SKY_POSE_REASON_GPS_JUMP); }
            p->candidate=1u;
            p->candidate_e=x;
            p->candidate_n=y;
            p->candidate_us=g->t_sample_us;
            return; /* First good fix cannot alone restore position. */
        }
        p->east=x;
        p->north=y;
        if (!p->odom_map_valid) { p->odom_e=x; p->odom_n=y; }
        p->odom_map_valid=1u;
        p->candidate=0u;
    }
    /* Distinct accepted fixes determine cadence; this never relaxes the
     * incoming observation-age, quality, or prediction-budget gates. */
    if (gap>POSE_MAX_FRESH_US) { gap=POSE_MAX_FRESH_US; }
    if (!p->tracking || gap>=p->expected_gap_us) { p->expected_gap_us=gap; }
    else { p->expected_gap_us=(p->expected_gap_us*3u+gap)/4u; }
    p->tracking=1u;
    p->blocked=0u;
    p->last_fix_us=g->t_sample_us;
    p->coast_mm=0.f;
    p->out.gps_reason=SKY_POSE_REASON_NONE;
    ++p->out.gps_accepted;
}

void sky_pose_update(sky_pose_estimator_t *p, const sky_pose_origin_t *origin,
                     const sky_gps_t *g, const sky_heading_t *h,
                     const sky_attitude_t *att, const sky_odometry_t *o, uint32_t now)
{
    if (origin->valid != p->origin.valid || origin->generation != p->origin.generation ||
        origin->lat_e7 != p->origin.lat_e7 || origin->lon_e7 != p->origin.lon_e7) {
        p->origin=*origin;
        break_prediction(p,now);
        p->out.residual_valid=0u;
    }
    sky_vehicle_pose_t *v = &p->out;
    ++v->seq;
    v->t_us=now;
    v->travel_mm=o->travel_mm;
    v->speed_mm_s=o->speed_mm_s;
    v->gps_us=g->t_sample_us;
    v->gps_age_us=sky_age_us(now,g->t_sample_us);
    v->position_valid=v->heading_valid=v->odom_map_valid=0u;
    v->frame=SKY_POSE_FRAME_NONE;
    uint8_t relative=att->valid && sky_fresh_ms(now,att->t_sample_us,SKY_AGE_CONTROL_MS);
    uint8_t absolute=relative && h->valid && h->heading_cdeg<36000u &&
        h->yaw_ref==att->yaw_ref && sky_fresh_ms(now,h->t_sample_us,SKY_AGE_CONTROL_MS);
    if (relative) {
        v->frame=SKY_POSE_FRAME_RELATIVE;
        v->x_mm=o->x_mm;
        v->y_mm=o->y_mm;
        v->yaw_deg=(float)att->yaw_cdeg*0.01f;
        v->heading_valid=1u;
    }
    if (!(o->mm_per_turn>0.f)) {
        set_state(p,SKY_POSE_WAIT_CALIBRATION,SKY_POSE_REASON_SCALE);
        return;
    }
    uint8_t motion=(o->valid && sky_fresh_ms(now,o->time_us,SKY_AGE_CONTROL_MS)) ||
                   o->status==SKY_ODO_STOPPED || (o->status==SKY_ODO_BASELINE && o->continuity &&
                   o->primed && sky_fresh_ms(now,o->time_us,SKY_AGE_CONTROL_MS));
    if (!motion || !relative || (p->have_yaw && p->yaw_ref!=att->yaw_ref)) {
        break_prediction(p,now);
        sky_pose_reason_t why=(!relative || o->status==SKY_ODO_REFERENCE) ? SKY_POSE_REASON_HEADING :
            (o->status==SKY_ODO_NO_CONTACT || o->status==SKY_ODO_UNRELIABLE_WHEEL) ?
            SKY_POSE_REASON_CONTACT : SKY_POSE_REASON_ODOMETRY;
        set_state(p,SKY_POSE_DEGRADED,why);
        return;
    }
    v->position_valid=o->continuity && o->heading_frame;
    if (!origin->valid || !absolute) {
        if (p->tracking || p->candidate) { break_prediction(p,now); }
        set_state(p,origin->valid ? SKY_POSE_ALIGNING : SKY_POSE_RELATIVE,
                  origin->valid ? SKY_POSE_REASON_HEADING : SKY_POSE_REASON_ORIGIN);
        return;
    }
    if (o->status!=SKY_ODO_STOPPED &&
        (!p->seen_motion || (forward(o->seq,p->motion_seq) && forward(o->time_us,p->motion_us)))) {
        p->motion_seq=o->seq;
        p->motion_us=o->time_us;
        p->seen_motion=1u;
        if (p->have_yaw && (p->tracking || p->odom_map_valid)) {
            float angle=(p->yaw_cdeg+0.5f*(float)angle_error(h->heading_cdeg,p->yaw_cdeg))*RAD_CDEG;
            float east=o->delta_mm*sinf(angle), north=o->delta_mm*cosf(angle);
            if (p->odom_map_valid) { p->odom_e+=east; p->odom_n+=north; }
            if (p->tracking) {
                p->east+=east;
                p->north+=north;
                p->coast_mm+=fabsf(o->delta_mm);
            }
        }
        p->yaw_cdeg=h->heading_cdeg;
    }
    if (!p->have_yaw) { p->yaw_cdeg=h->heading_cdeg; }
    p->yaw_ref=att->yaw_ref;
    p->have_yaw=1u;
    /* Expire propagation before this cycle can consume a new GNSS fix. */
    if (p->tracking && (!sky_fresh_ms(now,p->last_fix_us,SKY_GROUND_COAST_MS) ||
        p->coast_mm>POSE_COAST_MM || fabsf(p->east)>SKY_GROUND_FIELD_MM ||
        fabsf(p->north)>SKY_GROUND_FIELD_MM)) {
        p->tracking=p->candidate=0u;
        p->blocked=1u;
        p->blocked_us=now;
        set_state(p,SKY_POSE_LOST,SKY_POSE_REASON_COAST);
    }
    use_fix(p,g,h,o,now);
    v->odom_map_valid=p->odom_map_valid;
    v->odom_e_mm=p->odom_e;
    v->odom_n_mm=p->odom_n;
    if (!p->tracking) {
        if (v->state!=SKY_POSE_LOST) { set_state(p,SKY_POSE_ALIGNING,SKY_POSE_REASON_GPS_WAIT); }
        return;
    }
    v->frame=SKY_POSE_FRAME_MAP;
    v->x_mm=p->east;
    v->y_mm=p->north;
    v->yaw_deg=(float)h->heading_cdeg*0.01f;
    v->position_valid=1u;
    if (g->state==SKY_GPS_OK && g->fix.valid && p->out.gps_reason==SKY_POSE_REASON_NONE &&
        sky_age_us(now,p->last_fix_us)<=freshness_us(p)) {
        set_state(p,SKY_POSE_FUSED,SKY_POSE_REASON_NONE);
    } else {
        set_state(p,SKY_POSE_PREDICT,SKY_POSE_REASON_GPS_AGE);
    }
}
