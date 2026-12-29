#ifndef SKY_WORKERS_H
#define SKY_WORKERS_H
#include "code/app/sky_bench.h"
#include "code/common/sky_snapshot.h"
#include "code/services/sky_debug.h"
#include "code/mission/sky_project_run.h"

/* Noncached single-writer channels. No CPU2 command can start the motor. */
typedef struct {
    sky_gps_t gps;
    sky_pose_origin_t map_origin;
    uint32_t time_us, generation, calibration;
    sky_timed_config_t timed;
    sky_trial_config_t trial;
    uint8_t page, selected;
} sky_aux_data_t;
SKY_SNAPSHOT_DEFINE(sky_aux, sky_aux_data_t)       /* CPU2 -> CPU0 */
SKY_SNAPSHOT_DEFINE(sky_telemetry, sky_bench_t)   /* CPU0 -> CPU2, read-only copy */

typedef struct {
    uint32_t time_us, peak_us;
    uint16_t busy_pm;
} sky_load_sample_t;
SKY_SNAPSHOT_DEFINE(sky_util, sky_load_sample_t)
typedef struct {
    sky_aux_t aux;
    sky_telemetry_t telemetry;
    sky_util_t load[3]; /* one writer per core, CPU2 reads */
    volatile uint32_t clock_initialized;
} sky_links_t;
extern sky_links_t g_sky_links;

typedef struct {
    uint32_t start, busy, peak;
} sky_meter_t;
void sky_meter_add(sky_meter_t *meter, unsigned core, uint32_t begin, uint32_t end, uint8_t work);

typedef struct {
    sky_debug_t debug;
    sky_survey_t survey;
    sky_project_run_t project_shadow;
    sky_project_target_t target[SKY_MARKS];
    uint32_t project_revision, project_poll_us;
    sky_tuning_t tune;
    sky_bench_t view;
    sky_menu_t menu;
    sky_aux_data_t out;
    uint32_t last_seq, last_missed;
} sky_worker_t;
uint8_t sky_vision_poll(sky_worker_t *w, uint32_t now);
void sky_vision_key(sky_worker_t *w, uint8_t key);
void sky_worker_init(sky_worker_t *w, uint32_t now);
void sky_worker_gps(sky_worker_t *w, uint32_t now);
void sky_worker_services(sky_worker_t *w, uint32_t now);
void sky_menu_service(sky_worker_t *w, uint32_t now, uint8_t missed);
/* Legacy host helper: the supplied flag means confirmed stationary. */
void sky_survey_update(sky_survey_t *s, const sky_gps_t *g, uint32_t now, uint8_t stationary);
void sky_survey_update_ex(sky_survey_t *s, const sky_gps_t *g, uint32_t now, uint8_t idle, uint8_t stationary);
void sky_survey_action(sky_survey_t *s, uint8_t action, uint8_t type, uint32_t now);
#endif
