#include "sky_test.h"
#include "code/mission/sky_slalom.h"

#include <math.h>

static const sky_slalom_map_t field = {
    .entry = {0, 0}, .exit = {29500, 0},
    .cones = {{6000, -300}, {10000, 180}, {14600, -100}, {18500, 200}, {23300, -150}},
    .count = 5u, .shape = {350, 130, 240, 250, 50, 900, 120, 100}, .offset_mm = 1500
};

static const float east = 1.57079632679f;

/* A 3-4-5 rotation and translation preserve all surveyed positions exactly. */
static sky_xy_t rotate(sky_xy_t p)
{
    return (sky_xy_t){25000 + (3 * p.x - 4 * p.y) / 5, -13000 + (4 * p.x + 3 * p.y) / 5};
}

static void test_plan(void)
{
    sky_slalom_map_t mirrored = field;
    sky_slalom_map_t rotated = field;
    sky_slalom_plan_t base = {0}, mirror = {0}, turn = {0};
    for (uint8_t i = 0u; i < field.count; ++i)
    {
        mirrored.cones[i].y = -field.cones[i].y;
        rotated.cones[i] = rotate(field.cones[i]);
    }
    rotated.entry = rotate(field.entry);
    rotated.exit = rotate(field.exit);

    CHECK(sky_slalom_plan(&base, &field) == SKY_SLALOM_OK, "plan for uneven cone spacing");
    CHECK(sky_slalom_plan(&mirror, &mirrored) == SKY_SLALOM_OK, "plan for reflected cones");
    CHECK(sky_slalom_plan(&turn, &rotated) == SKY_SLALOM_OK, "plan for rotated and translated field");
    CHECK(base.count > field.count && base.count <= SKY_ROUTE_MAX_POINTS &&
          mirror.count == base.count && turn.count == base.count, "valid waypoint counts");
    if (base.count <= field.count || base.count > SKY_ROUTE_MAX_POINTS ||
        mirror.count != base.count || turn.count != base.count)
        return;

    CHECK(base.first_side == -1 && mirror.first_side == 1 && turn.first_side == -1,
          "first side is relative to travel direction");
    CHECK(base.points[0].x_mm == field.entry.x && base.points[0].y_mm == field.entry.y &&
          base.points[base.count - 1u].x_mm == field.exit.x &&
          base.points[base.count - 1u].y_mm == field.exit.y, "entry and exit are preserved");
    for (uint8_t i = 0u; i < base.count; ++i)
    {
        const sky_route_point_t a = base.points[i], b = mirror.points[i], c = turn.points[i];
        const float x = 25000.0f + 0.6f * a.x_mm - 0.8f * a.y_mm;
        const float y = -13000.0f + 0.8f * a.x_mm + 0.6f * a.y_mm;
        CHECKV(a.x_mm == b.x_mm && a.y_mm == -b.y_mm, "path reflects about the entry-exit line", i);
        CHECKV(fabsf(c.x_mm - x) <= 2.0f && fabsf(c.y_mm - y) <= 2.0f,
               "path rotates with the measured field", i);
    }
    for (uint8_t i = 0u, j = 1u; i < field.count; ++i)
    {
        const sky_xy_t cone = field.cones[i];
        while (j < base.count && base.points[j].x_mm < cone.x)
            ++j;
        CHECKV(j < base.count, "path reaches each measured cone station", i);
        if (j == base.count)
            break;
        const sky_route_point_t a = base.points[j - 1u], b = base.points[j];
        CHECKV(b.x_mm > a.x_mm, "cone station lies on a forward segment", i);
        if (b.x_mm <= a.x_mm)
            continue;
        const float t = (float)(cone.x - a.x_mm) / (b.x_mm - a.x_mm);
        const float north_mm = a.y_mm + t * (b.y_mm - a.y_mm) - cone.y;
        const int8_t side = (i % 2u) ? -base.first_side : base.first_side;
        CHECKV(-side * north_mm >= field.offset_mm - 2.0f, "each cone is passed on alternating sides", i);
    }

    sky_slalom_map_t six = field;
    six.cones[5] = (sky_xy_t){27800, 0};
    six.count = 6u;
    six.exit.x = 34000;
    CHECK(sky_slalom_plan(&base, &six) == SKY_SLALOM_OK && base.count <= SKY_ROUTE_MAX_POINTS,
          "six cones fit in the route buffer");
}

static void expect_bad_map(const sky_slalom_map_t *map, sky_slalom_result_t expected, const char *name)
{
    sky_slalom_plan_t plan = {.count = 1u};
    const sky_slalom_result_t actual = sky_slalom_plan(&plan, map);
    CHECKV(actual == expected, name, actual);
    CHECK(plan.count == 0u, "failed plan clears waypoint count");
}

static void test_bad_maps(void)
{
    sky_slalom_map_t map = field;
    expect_bad_map(NULL, SKY_SLALOM_BAD_MAP, "missing map");
    map.count = 2u;
    expect_bad_map(&map, SKY_SLALOM_BAD_MAP, "too few cones");
    map.count = SKY_SLALOM_MAX + 1u;
    expect_bad_map(&map, SKY_SLALOM_BAD_MAP, "too many cones");
    map = field;
    map.exit = map.entry;
    expect_bad_map(&map, SKY_SLALOM_BAD_MAP, "coincident entry and exit");
    map = field;
    map.cones[1] = map.cones[0];
    expect_bad_map(&map, SKY_SLALOM_BAD_MAP, "coincident cones");
    map.cones[1].x -= 1;
    expect_bad_map(&map, SKY_SLALOM_BAD_MAP, "cones ordered against travel");
    map = field;
    map.cones[0].x = INT32_MIN;
    expect_bad_map(&map, SKY_SLALOM_BAD_MAP, "survey coordinate out of range");
    map = field;
    map.shape.front = -1;
    expect_bad_map(&map, SKY_SLALOM_BAD_MAP, "negative body dimension");
    map = field;
    map.cones[1] = (sky_xy_t){6200, -300};
    expect_bad_map(&map, SKY_SLALOM_TOO_TIGHT, "adjacent cones are too close");
    map = field;
    map.offset_mm = 250;
    expect_bad_map(&map, SKY_SLALOM_TOO_TIGHT, "bypass offset cannot clear the wing");
}

static sky_slalom_map_t centered_field(void)
{
    sky_slalom_map_t map = field;
    for (uint8_t i = 0u; i < map.count; ++i)
        map.cones[i].y = 0;
    return map;
}

static void expect_clearance(sky_clearance_t c, float body, float wing, float left, float right)
{
    CHECK(fabsf(c.body - body) < 0.1f, "body rectangle clearance");
    CHECK(fabsf(c.wing - wing) < 0.1f, "whole wing rectangle clearance");
    CHECK(fabsf(c.left_tip - left) < 0.1f, "left wingtip edge clearance");
    CHECK(fabsf(c.right_tip - right) < 0.1f, "right wingtip edge clearance");
}

static void test_clearance(void)
{
    const sky_slalom_map_t map = centered_field();
    const float front_tip = sqrtf(50.0f * 50.0f + 900.0f * 900.0f) - 120.0f;
    const float rear_tip = sqrtf(250.0f * 250.0f + 900.0f * 900.0f) - 120.0f;

    expect_clearance(sky_slalom_clearance(&map, (sky_pose_t){5700, 0, east}),
                     -120.0f, -70.0f, front_tip, front_tip);
    expect_clearance(sky_slalom_clearance(&map, (sky_pose_t){5700, 0, -east}),
                     50.0f, 130.0f, rear_tip, rear_tip);
    expect_clearance(sky_slalom_clearance(&map, (sky_pose_t){6000, 1000, east}),
                     640.0f, -20.0f, 1780.0f, -20.0f);
    expect_clearance(sky_slalom_clearance(&map, (sky_pose_t){23300, -1000, east}),
                     640.0f, -20.0f, -20.0f, 1780.0f);
}

static sky_slalom_result_t advance(sky_slalom_check_t *check, const sky_slalom_map_t *map,
                                  const sky_slalom_plan_t *plan, float x, float y)
{
    const sky_pose_t start = check->previous;
    const int steps = (int)ceilf(hypotf(x - start.x, y - start.y) / 50.0f);
    for (int i = 1; i <= steps && check->result == SKY_SLALOM_OK; ++i)
    {
        const float t = (float)i / steps;
        sky_slalom_check(check, map, plan,
                         (sky_pose_t){start.x + t * (x - start.x), start.y + t * (y - start.y), east});
    }
    return check->result;
}

static void test_crossings(void)
{
    const sky_slalom_map_t map = centered_field();
    sky_slalom_plan_t plan = {0};
    CHECK(sky_slalom_plan(&plan, &map) == SKY_SLALOM_OK, "plan for finite-gap tests");
    if (!plan.count)
        return;
    const float start_y = -1500.0f * plan.first_side;
    const sky_pose_t start = {4300, start_y, east};
    sky_slalom_check_t check = {0};

    CHECK(sky_slalom_check(&check, &map, &plan, start) == SKY_SLALOM_OK, "start before first cone");
    CHECK(advance(&check, &map, &plan, 8000, start_y) == SKY_SLALOM_OK, "approach first gap on entry side");
    CHECK(advance(&check, &map, &plan, 8000, 0) == SKY_SLALOM_OK, "sample exactly on the gap");
    CHECK(advance(&check, &map, &plan, 8000, -start_y) == SKY_SLALOM_OK &&
          check.passed == 1u && check.last_side == -plan.first_side, "first finite gap counts once");
    CHECK(advance(&check, &map, &plan, 12300, -start_y) == SKY_SLALOM_OK, "approach second gap");
    CHECK(advance(&check, &map, &plan, 12300, start_y) == SKY_SLALOM_OK &&
          check.passed == 2u && check.last_side == plan.first_side, "second gap alternates direction");

    check = (sky_slalom_check_t){0};
    CHECK(sky_slalom_check(&check, &map, &plan, start) == SKY_SLALOM_OK, "restart before first cone");
    CHECK(advance(&check, &map, &plan, 4300, -start_y) == SKY_SLALOM_OK && !check.passed,
          "crossing the extension outside the finite gap earns no credit");
    CHECK(advance(&check, &map, &plan, 10300, -start_y) == SKY_SLALOM_MISSED && !check.passed,
          "passing the far cone without crossing the gap latches a miss");
    CHECK(sky_slalom_check(&check, &map, &plan, start) == SKY_SLALOM_MISSED,
          "later observations cannot erase a missed gap");

    check = (sky_slalom_check_t){0};
    CHECK(sky_slalom_check(&check, &map, &plan, start) == SKY_SLALOM_OK, "initialize touch test");
    CHECK(advance(&check, &map, &plan, 8000, start_y) == SKY_SLALOM_OK, "approach the first gap");
    CHECK(advance(&check, &map, &plan, 8000, 0) == SKY_SLALOM_OK && !check.passed,
          "touching the gap line alone does not establish a crossing");
    CHECK(advance(&check, &map, &plan, 8000, start_y) == SKY_SLALOM_OK && !check.passed,
          "returning to the approach side does not count as a reverse crossing");

    check = (sky_slalom_check_t){0};
    CHECK(sky_slalom_check(&check, &map, &plan, (sky_pose_t){4300, -start_y, east}) == SKY_SLALOM_OK,
          "start on the side opposite the planned approach");
    CHECK(advance(&check, &map, &plan, 8000, -start_y) == SKY_SLALOM_OK, "approach gap from opposite side");
    CHECK(advance(&check, &map, &plan, 8000, 0) == SKY_SLALOM_OK &&
          advance(&check, &map, &plan, 8000, -start_y) == SKY_SLALOM_OK && !check.passed,
          "touching from the opposite side and retreating earns no forward crossing credit");
    CHECK(advance(&check, &map, &plan, 8000, start_y) == SKY_SLALOM_WRONG_WAY && !check.passed,
          "crossing a gap in reverse does not count");

    check = (sky_slalom_check_t){0};
    CHECK(sky_slalom_check(&check, &map, &plan, start) == SKY_SLALOM_OK, "initialize reverse-motion test");
    CHECK(advance(&check, &map, &plan, 4250, start_y) == SKY_SLALOM_WRONG_WAY,
          "backtracking is rejected even with a short sample step");

    check = (sky_slalom_check_t){0};
    CHECK(sky_slalom_check(&check, &map, &plan, start) == SKY_SLALOM_OK, "initialize sample jump test");
    CHECK(sky_slalom_check(&check, &map, &plan, (sky_pose_t){4450, start_y, east}) == SKY_SLALOM_WRONG_WAY,
          "a displacement jump cannot establish a crossing");

    check = (sky_slalom_check_t){0};
    CHECK(sky_slalom_check(&check, &map, &plan, start) == SKY_SLALOM_OK, "initialize yaw jump test");
    CHECK(sky_slalom_check(&check, &map, &plan, (sky_pose_t){4300, start_y, east + 0.3f}) ==
          SKY_SLALOM_WRONG_WAY, "reject a yaw jump even when the position is unchanged");
}

static void test_swept_clearance(void)
{
    const sky_slalom_map_t map = centered_field();
    const sky_pose_t a = {5460, 352, east}, b = {5510, 410, east};
    sky_slalom_plan_t plan = {0};
    sky_slalom_check_t check = {0};
    CHECK(sky_slalom_plan(&plan, &map) == SKY_SLALOM_OK, "plan for swept-clearance test");
    if (!plan.count)
        return;

    CHECK(sky_slalom_clearance(&map, a).body > map.shape.margin &&
          sky_slalom_clearance(&map, b).body > map.shape.margin, "both sample poses clear the cone");
    CHECK(sky_slalom_check(&check, &map, &plan, a) == SKY_SLALOM_OK, "accept the first clear pose");
    CHECK(sky_slalom_check(&check, &map, &plan, b) == SKY_SLALOM_UNSAFE && !check.passed,
          "the body corner encroaches on the cone between clear samples");
    CHECK(check.current.body > map.shape.margin, "the second sample itself still clears the cone");
    CHECK(check.minimum.body < map.shape.margin, "minimum includes the clearance between samples");
}

int main(void)
{
    puts("== V0.18 slalom planning and geometry ==");
    test_plan();
    test_bad_maps();
    test_clearance();
    test_crossings();
    test_swept_clearance();
    return sky_test_result();
}
