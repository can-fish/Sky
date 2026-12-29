#ifndef SKY_MOTION_H
#define SKY_MOTION_H
#include "code/estimator/sky_odometry.h"
#include "code/estimator/sky_gps.h"
#include "code/common/sky_stamp.h"

/* Stationarity observation, not a drive permission or proof of wheel contact.
 * Thresholds are provisional and must be measured on the actual car. */
#define SKY_MOTION_QUIET_MS 1000u
#define SKY_MOTION_GNSS_AGE_MS 1500u
#define SKY_MOTION_MAX_PARK_SPEED_MM_S 150u

typedef struct {
    uint32_t t_us;
    sky_odo_contact_t state;
    uint8_t verified_sources; /* independent, calibrated producer bit mask */
} sky_contact_evidence_t;

typedef struct {
    sky_odo_contact_t state;
    uint32_t t_us, quiet_since, gps_seq, gps_us;
    uint8_t quiet, gps_count, ready;
} sky_motion_t;

static inline void sky_motion_reset_park(sky_motion_t *m)
{
    m->quiet=m->gps_count=0u;
}

static inline void sky_motion_update(sky_motion_t *m,const sky_imu_t *imu,
    const sky_attitude_t *att,const sky_bldc_feedback_t *fb,const sky_gps_t *gps,
    uint8_t idle,uint8_t ground_test,const sky_contact_evidence_t *hint,uint32_t now)
{
    if (m->ready && !sky_fresh_ms(now,m->t_us,SKY_AGE_CONTROL_MS)) {
        sky_motion_reset_park(m);
    }
    m->ready=1u;
    m->t_us=now;
    uint8_t was_stationary=m->state==SKY_ODO_STATIONARY;
    m->state=SKY_ODO_CONTACT_UNKNOWN;
    uint8_t sources=hint ? hint->verified_sources : 0u;
    uint8_t contact_ok=hint && (sources & (sources-1u)) &&
        sky_fresh_ms(now,hint->t_us,SKY_AGE_CONTROL_MS);
    if (contact_ok && (hint->state==SKY_ODO_AIRBORNE || hint->state==SKY_ODO_SLIP)) {
        m->state=hint->state;
        sky_motion_reset_park(m);
        return;
    }
    if (ground_test || (contact_ok && hint->state==SKY_ODO_GROUNDED)) {
        m->state=SKY_ODO_GROUNDED;
    }

    uint8_t wheel_quiet= !fb->valid || (fb->state==SKY_FB_OK && fb->rpm==0u &&
        sky_fresh_ms(now,fb->t_sample_us,SKY_AGE_CONTROL_MS));
    uint8_t quiet=idle && wheel_quiet && imu->valid && imu->gyro_zero &&
        imu->cal!=SKY_IMU_CAL_BUSY &&
        sky_fresh_ms(now,imu->t_sample_us,SKY_AGE_CONTROL_MS) &&
        att->valid && sky_fresh_ms(now,att->t_sample_us,SKY_AGE_CONTROL_MS) &&
        gps->state==SKY_GPS_OK && gps->fix.valid &&
        sky_fresh_ms(now,gps->t_sample_us,SKY_MOTION_GNSS_AGE_MS);
    int64_t mag2=0;
    for (unsigned i=0;i<3u;++i) {
        int32_t a=imu->acc_mg[i],g=imu->gyro_mdps[i];
        if (a < -1800 || a > 1800 || g < -2000 || g > 2000) { quiet=0u; }
        else { mag2+=(int64_t)a*a; }
    }
    quiet=quiet && mag2>=810000 && mag2<=1210000 &&
        att->lateral_mg>=-80 && att->lateral_mg<=80 &&
        att->vertical_mg>=-80 && att->vertical_mg<=80;
    if (!quiet) { sky_motion_reset_park(m); return; }
    if (!gps->have_rmc) {
        /* 新 GGA 暂无地速。只延续上一完整期已确认的静止，不新增证据。
         * 连续缺失 RMC、上一期超龄或本期超时均须重新确认。 */
        if (gps->have_gga && m->quiet && gps->seq==m->gps_seq+1u &&
            gps->t_sample_us!=m->gps_us &&
            sky_fresh_ms(now,m->gps_us,SKY_MOTION_GNSS_AGE_MS) &&
            sky_age_us(now,gps->t_sample_us)<SKY_GPS_PAIR_US) {
            if (was_stationary) { m->state=SKY_ODO_STATIONARY; }
            return;
        }
        sky_motion_reset_park(m);
        return;
    }
    if (!gps->fix.speed_valid || gps->fix.speed_mm_s>SKY_MOTION_MAX_PARK_SPEED_MM_S) {
        sky_motion_reset_park(m);
        return;
    }
    if (!m->quiet) {
        m->quiet=1u;
        m->quiet_since=now;
        m->gps_count=0u;
    }
    if (!m->gps_count) {
        m->gps_seq=gps->seq;
        m->gps_us=gps->t_sample_us;
        m->gps_count=1u;
    } else if (gps->seq!=m->gps_seq) {
        uint32_t ds=sky_age_us(gps->seq,m->gps_seq),dt=sky_age_us(gps->t_sample_us,m->gps_us);
        if (ds>=0x80000000u || !dt || dt>=0x80000000u) {
            sky_motion_reset_park(m); return;
        }
        m->gps_seq=gps->seq;
        m->gps_us=gps->t_sample_us;
        if (m->gps_count<2u) { ++m->gps_count; }
    } else if (gps->t_sample_us!=m->gps_us) {
        sky_motion_reset_park(m); return;
    }
    if (m->gps_count>=2u && sky_age_us(now,m->quiet_since)>=SKY_MOTION_QUIET_MS*1000u) {
        m->state=SKY_ODO_STATIONARY;
    }
}
#endif
