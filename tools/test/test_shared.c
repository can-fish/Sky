/* Host-only checks. No access to drive outputs or ADC/GTM registers. */
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>

#include "sky_test.h"
#include "code/common/sky_shared.h"
#include "code/common/sky_stamp.h"
#include "code/services/sky_log.h"

static sky_fused_state_t sample(uint32_t n)
{
    sky_fused_state_t v = {0};
    v.seq = n;
    v.t_us = n * 5000u;
    v.v_mm_s = (int32_t)(n * 2u);
    v.front.seq = n;
    v.front.t_capture_us = v.t_us - 200u;
    v.front.distance_mm = (uint16_t)(n % 1400u);
    v.front.valid = 1u;
    return v;
}

static void test_snapshot(void)
{
    sky_fused_t snapshot = {0};
    sky_fused_state_t in = sample(1u), out = {0};
    uint32_t n;
    CHECK(!sky_fused_read(&snapshot, &out), "empty on boot");
    sky_fused_publish(&snapshot, &in);

    /* Simulate a producer interrupted mid-copy before handing over its slot. */
    snapshot.slots[snapshot.writer - 1u].t_us = 10000u;
    CHECK(sky_fused_read(&snapshot, &out) && out.t_us == 5000u &&
          out.v_mm_s == 2, "no mixture of new timestamp and old speed");
    for (n = 2; n <= 100; ++n) {
        in = sample(n);
        sky_fused_publish(&snapshot, &in);
        CHECK(snapshot.slots[snapshot.reader - 1u].seq == 1u, "reader retains its slot");
    }
    CHECK(sky_fused_read(&snapshot, &out) && out.seq == 100u, "skip old states");
    CHECK(sky_fused_read(&snapshot, &out) && out.t_us == 500000u, "no renewal on reread");
    CHECK(!sky_fresh_ms(520001u, out.t_us, SKY_AGE_CONTROL_MS), "stale state");
    CHECK(out.front.t_capture_us == 499800u, "front sensor keeps capture time");
    in = sample(0u);
    in.front.valid = 0u;
    sky_fused_publish(&snapshot, &in);
    CHECK(sky_fused_read(&snapshot, &out) && !out.seq && !out.front.valid,
          "wrapped sequence and invalid range must propagate");
}

static void test_queue_and_time(void)
{
    sky_front_q_t q = {0};
    sky_front_range_t v = {0}, out = {0};
    sky_log_event_t ev;
    uint32_t n, code, t_us;
    q.head = q.tail = UINT32_MAX - 3u;
    for (n = 0; n < 8; ++n) {
        v.seq = n;
        CHECK(sky_front_q_push(&q, &v), "fill queue across wrap");
    }
    CHECK(!sky_front_q_push(&q, &v) && q.dropped == 1u, "full: reject new");
    for (n = 0; n < 8; ++n) {
        CHECK(sky_front_q_pop(&q, &out) && out.seq == n, "FIFO order");
    }
    CHECK(!sky_front_q_pop(&q, &out), "empty");
    CHECK(sky_fresh_ms(10000u, UINT32_MAX - 9999u, 20u), "age at limit");
    CHECK(!sky_fresh_ms(10001u, UINT32_MAX - 9999u, 20u), "age past limit");
    CHECK(sizeof(ev) == 64u, "log event ABI");
    CHECK(!sky_log_first_fault(SKY_CORE_CPU1, &code, &t_us), "no spurious fault");
    sky_log_fault(SKY_CORE_CPU1, 17u, 1000u, 0u);
    sky_log_fault(SKY_CORE_CPU1, 18u, 2000u, 0u);
    CHECK(sky_log_first_fault(SKY_CORE_CPU1, &code, &t_us) &&
          code == 17u && t_us == 1000u, "first fault stays latched");
    for (n = 0; n < 128u; ++n) {
        CHECK(sky_log_text(SKY_CORE_CPU2, 1u, n, 0u, "load"), "fill log");
    }
    sky_log_fault(SKY_CORE_CPU2, 22u, 3000u, 0u);
    CHECK(sky_load_acquire(&g_sky_log_hub.dropped_total[SKY_CORE_CPU2]) == 1u &&
          sky_log_first_fault(SKY_CORE_CPU2, &code, &t_us) &&
          code == 22u && t_us == 3000u, "full log cannot discard first fault");
    CHECK(sky_log_pop(SKY_CORE_CPU1, &ev) && ev.t_us == 1000u, "drain log");
}

#define SAMPLE_COUNT 300000u
static sky_fused_t concurrent;
static volatile uint32_t finished;

static void *writer(void *arg)
{
    uint32_t n;
    (void)arg;
    for (n = 1; n <= SAMPLE_COUNT; ++n) {
        sky_fused_state_t v = sample(n);
        sky_fused_publish(&concurrent, &v);
    }
    sky_store_release(&finished, 1u);
    return NULL;
}

static void test_threaded(void)
{
    pthread_t thread;
    uint32_t last = 0u, reads = 0u;
    sky_fused_state_t v = {0};
    if (pthread_create(&thread, NULL, writer, NULL) != 0) {
        CHECK(0, "cannot start producer");
        return;
    }
    do {
        if (sky_fused_read(&concurrent, &v)) {
            ++reads;
            if (v.seq < last || v.t_us != v.seq * 5000u ||
                v.v_mm_s != (int32_t)(2u * v.seq) || v.front.seq != v.seq ||
                v.front.t_capture_us != v.t_us - 200u ||
                v.front.distance_mm != v.seq % 1400u) {
                CHECK(0, "incoherent or backwards snapshot");
                break;
            }
            last = v.seq;
        }
    } while (!sky_load_acquire(&finished));
    CHECK(pthread_join(thread, NULL) == 0, "join producer");
    CHECK(sky_fused_read(&concurrent, &v) && v.seq == SAMPLE_COUNT, "final publication");
    printf("snapshot stress: %u publications, %u reads\n", SAMPLE_COUNT, (unsigned)reads);
}

int main(void)
{
    test_snapshot();
    test_queue_and_time();
    test_threaded();
    return sky_test_result();
}
