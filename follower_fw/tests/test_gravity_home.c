#include "gravity_home.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const float zero[GRAVITY_HOME_AXES] = {0};

static void test_begin_and_gain_ramp(void)
{
    gravity_home_t home;
    gravity_home_reset(&home);
    const float q[GRAVITY_HOME_AXES] = {1.5f, -0.7f, 0.2f, -1.5f, 0.4f, 0.7f};
    const float moving[GRAVITY_HOME_AXES] = {0, 0, 0, 0, 0, -0.0501f};
    const float invalid[GRAVITY_HOME_AXES] = {0, 0, 0, INFINITY};
    const float stationary[GRAVITY_HOME_AXES] = {0, 0, 0, 0, 0, -0.05f};
    gravity_home_output_t out = {.gain_scale = -1.0f};
    assert(!gravity_home_begin(&home, q, moving, 70));
    assert(!gravity_home_begin(&home, invalid, zero, 71));
    assert(!gravity_home_begin(&home, q, invalid, 72));
    assert(gravity_home_step(&home, q, zero, 73, &out) == GRAVITY_HOME_IDLE);
    assert(out.gain_scale == -1.0f);
    assert(gravity_home_begin(&home, q, stationary, 100));
    assert(!gravity_home_begin(&home, zero, zero, 101));

    const uint32_t times[] = {100, 225, 350, 475, 600};
    const float expected[] = {0.0f, 0.103515625f, 0.5f, 0.896484375f, 1.0f};
    for (unsigned i = 0; i < sizeof(times) / sizeof(times[0]); ++i) {
        assert(gravity_home_step(&home, q, zero, times[i], &out) == GRAVITY_HOME_ACTIVE);
        assert(memcmp(out.target, q, sizeof(q)) == 0);
        assert(fabsf(out.gain_scale - expected[i]) < 1e-6f);
    }
}

static void test_bounded_quintic_and_wrap(void)
{
    gravity_home_t home;
    gravity_home_reset(&home);
    const float q[GRAVITY_HOME_AXES] = {0.5f, -1.5f, 0.15f, 0.5f, 0.1f, -0.7f};
    const uint32_t start = UINT32_MAX - 700;
    gravity_home_output_t out;
    assert(gravity_home_begin(&home, q, zero, start));
    assert(gravity_home_step(&home, q, zero, start, &out) == GRAVITY_HOME_ACTIVE);
    /* 1.5 rad needs 4 s at the CLI limit with the 1.875 peak slope. */
    for (uint32_t t = 10; t <= 4500; t += 10) {
        const gravity_home_output_t last = out;
        assert(gravity_home_step(&home, last.target, zero, start + t, &out) == GRAVITY_HOME_ACTIVE);
        for (unsigned i = 0; i < GRAVITY_HOME_AXES; ++i) {
            assert(fabsf(out.target[i]) <= fabsf(last.target[i]) + 1e-7f);
            assert(fabsf(out.target[i] - last.target[i]) <= 0.703125f * 0.01f + 2e-6f);
            assert(q[i] * out.target[i] >= 0.0f);
        }
        if (t == 1500) {
            assert(fabsf(out.target[1] - q[1] * 0.896484375f) < 1e-6f);
        }
        if (t == 2500) {
            assert(fabsf(out.target[1] - q[1] * 0.5f) < 1e-6f);
        }
    }
    assert(memcmp(out.target, zero, sizeof(zero)) == 0);
}

static void test_continuous_measured_arrival(void)
{
    gravity_home_t home;
    gravity_home_reset(&home);
    gravity_home_output_t out;
    const float too_fast[GRAVITY_HOME_AXES] = {0.0401f};
    const float outside[GRAVITY_HOME_AXES] = {0.0301f};
    assert(gravity_home_begin(&home, zero, zero, 0));
    assert(gravity_home_step(&home, zero, zero, 1500, &out) == GRAVITY_HOME_ACTIVE);
    /* A long gap credits at most 20 ms, not 800 ms. */
    assert(gravity_home_step(&home, zero, zero, 2300, &out) == GRAVITY_HOME_ACTIVE);
    assert(gravity_home_step(&home, zero, too_fast, 2320, &out) == GRAVITY_HOME_ACTIVE);
    for (uint32_t t = 2340; t <= 2600; t += 20) {
        assert(gravity_home_step(&home, zero, zero, t, &out) == GRAVITY_HOME_ACTIVE);
    }
    assert(gravity_home_step(&home, outside, zero, 2620, &out) == GRAVITY_HOME_ACTIVE);
    for (uint32_t t = 2640; t < 2940; t += 20) {
        assert(gravity_home_step(&home, zero, zero, t, &out) == GRAVITY_HOME_ACTIVE);
    }
    assert(gravity_home_step(&home, zero, zero, 2940, &out) == GRAVITY_HOME_SUCCEEDED);
    assert(gravity_home_step(&home, outside, too_fast, 2960, &out) == GRAVITY_HOME_SUCCEEDED);
    assert(!gravity_home_begin(&home, zero, zero, 2980));
    const float off_track[GRAVITY_HOME_AXES] = {0.2501f};
    assert(gravity_home_step(&home, off_track, zero, 2980, &out) == GRAVITY_HOME_TRACKING_ERROR);
    assert(memcmp(out.target, zero, sizeof(zero)) == 0);
    assert(out.gain_scale == 1.0f);
}

static void test_faults_do_not_change_command(void)
{
    gravity_home_t home;
    gravity_home_reset(&home);
    const float q[GRAVITY_HOME_AXES] = {0.2f};
    const float off_track[GRAVITY_HOME_AXES] = {-0.26f};
    const float invalid[GRAVITY_HOME_AXES] = {NAN};
    gravity_home_output_t out;
    assert(gravity_home_begin(&home, q, zero, 0));
    assert(gravity_home_step(&home, q, zero, 200, &out) == GRAVITY_HOME_ACTIVE);
    gravity_home_output_t last = out;
    assert(gravity_home_step(&home, off_track, zero, 210, &out) == GRAVITY_HOME_TRACKING_ERROR);
    assert(memcmp(out.target, last.target, sizeof(out.target)) == 0);
    assert(out.gain_scale == last.gain_scale);
    assert(!gravity_home_begin(&home, q, zero, 220));
    assert(gravity_home_step(&home, q, zero, 220, &out) == GRAVITY_HOME_TRACKING_ERROR);

    gravity_home_reset(&home);
    assert(gravity_home_begin(&home, q, zero, 0));
    assert(gravity_home_step(&home, q, zero, 1000, &out) == GRAVITY_HOME_ACTIVE);
    last = out;
    assert(out.target[0] > 0.0f);
    assert(gravity_home_step(&home, q, zero, 6500, &out) == GRAVITY_HOME_TIMED_OUT);
    assert(memcmp(out.target, last.target, sizeof(out.target)) == 0);
    assert(out.gain_scale == last.gain_scale);

    gravity_home_reset(&home);
    assert(gravity_home_begin(&home, q, zero, 0));
    assert(gravity_home_step(&home, invalid, zero, 1, &out) == GRAVITY_HOME_INVALID_FEEDBACK);
    assert(memcmp(out.target, q, sizeof(q)) == 0);
    assert(out.gain_scale == 0.0f);
    gravity_home_reset(&home);
    assert(gravity_home_begin(&home, q, zero, 10));
    assert(gravity_home_step(&home, q, zero, 9, &out) == GRAVITY_HOME_INVALID_FEEDBACK);
}

int main(void)
{
    test_begin_and_gain_ramp();
    test_bounded_quintic_and_wrap();
    test_continuous_measured_arrival();
    test_faults_do_not_change_command();
    puts("gravity home tests passed");
    return 0;
}
