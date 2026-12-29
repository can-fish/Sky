#ifndef SKY_SURVEY_H
#define SKY_SURVEY_H
#include <stdint.h>
#define SKY_MARKS 12u
#define SKY_SAMPLES 10u
enum { MARK_START, MARK_CONES, MARK_RAMP, MARK_GRASS, MARK_BUMPS, MARK_BARREL,
       MARK_BYPASS, MARK_FINISH, MARK_TYPES };
enum { MAP_IDLE, MAP_COLLECT, MAP_SAVED, MAP_NO_FIX, MAP_SPREAD, MAP_FULL, MAP_CONFIRM, MAP_CLEARED };
typedef struct { int32_t lat, lon; } sky_point_t;
typedef enum {
    SKY_MAP_ADD=1, SKY_MAP_CLEAR, SKY_MAP_CONFIRM_CLEAR, SKY_MAP_ENTRY,
    SKY_MAP_EXIT, SKY_MAP_DELETE, SKY_MAP_MOVE, SKY_MAP_ORIGIN, SKY_MAP_TYPE,
    SKY_MAP_TOLERANCE
} sky_map_action_t;
typedef struct {
    sky_point_t entry, exit;
    uint16_t id, tolerance_mm, spread_mm;
    uint8_t type, has_exit;
} sky_project_region_t;
typedef struct {
    int32_t east, north;
    uint8_t type;
} sky_mark_t;
typedef struct {
    sky_mark_t mark[SKY_MARKS], car;
    uint32_t near_mm;
    uint8_t count, near_id, live, selected, samples, state;
} sky_map_t;
typedef struct {
    sky_map_t map;
    sky_point_t origin, anchor, current;
    sky_project_region_t project[SKY_MARKS];
    int64_t sum_lat, sum_lon;
    uint32_t seq, stamp, confirm_us, revision, origin_epoch;
    uint16_t next_id, scatter_mm;
    uint8_t capture_op, capture_index, origin_valid, stationary;
    uint32_t stationary_us;
} sky_survey_t;
int sky_survey_edit(sky_survey_t *s, sky_map_action_t op, uint8_t index, uint16_t value, uint32_t now);
int sky_survey_load(sky_survey_t *s, sky_point_t origin, const sky_project_region_t *project, uint8_t count);
#endif
