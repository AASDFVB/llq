#include "gravity_gripper.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

/* Nonzero XOUT-to-PM bridge: an accidental raw XOUT command fails these checks. */
static const gravity_gripper_config_t cfg = {-1.7947576f, 1.23332047f, 0.6f, 200};

static gravity_gripper_feedback_t sample(uint32_t time, float pm)
{
    return (gravity_gripper_feedback_t){true, time, pm, 0.0f, 0.0f};
}

static gravity_gripper_output_t tick(gravity_gripper_t *g, uint32_t time, float pm)
{
    gravity_gripper_feedback_t fb = sample(time, pm);
    return gravity_gripper_step(g, &fb, time);
}

static uint32_t follow(gravity_gripper_t *g, uint32_t start, float initial_pm, float endpoint_pm,
                       gravity_gripper_action_t action)
{
    gravity_gripper_output_t out = tick(g, start, initial_pm);
    assert(out.status == GRAVITY_GRIPPER_MOVING);
    const float initial_target = out.target_rad;
    for (uint32_t dt = 10; dt < 14000; dt += 10) {
        const float last = out.target_rad;
        out = tick(g, start + dt, last);
        assert(out.command_valid && out.action == action && out.fault == GRAVITY_GRIPPER_NO_FAULT);
        assert(out.kp == 40.0f && out.kd == 2.1f);
        assert(fabsf(out.target_rad - last) <= 0.007032f);
        assert(endpoint_pm >= initial_target ? out.target_rad >= last : out.target_rad <= last);
        if (out.status == GRAVITY_GRIPPER_HOLDING) {
            assert(out.target_rad == endpoint_pm);
            return start + dt;
        }
    }
    assert(!"expected measured settling to complete");
    return start;
}

static void trajectories_and_persistent_hold(void)
{
    gravity_gripper_t g;
    gravity_gripper_reset(&g);
    assert(!gravity_gripper_step(&g, NULL, 0).command_valid);
    const uint32_t start = UINT32_MAX - 300;
    const float op = cfg.open_xout_rad - cfg.xout_minus_pm_rad;
    const float cl = cfg.closed_xout_rad - cfg.xout_minus_pm_rad;
    gravity_gripper_feedback_t fb = sample(start, 0.0f);
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_OPEN, NAN, &fb, start));
    assert(!gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_CLOSE, NAN, &fb, start));
    uint32_t at = follow(&g, start, 0.0f, op, GRAVITY_GRIPPER_OPEN);
    gravity_gripper_output_t out = tick(&g, at + 10, op + 0.01f);
    assert(out.status == GRAVITY_GRIPPER_HOLDING && out.action == GRAVITY_GRIPPER_OPEN);
    assert(out.target_rad == op);

    at += 10;
    fb = sample(at, op + 0.01f);
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_CLOSE, NAN, &fb, at));
    assert(gravity_gripper_step(&g, &fb, at).target_rad == op); /* No retarget to feedback. */
    at = follow(&g, at, fb.position_rad, cl, GRAVITY_GRIPPER_CLOSE);
    fb = sample(at, cl);
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_GRIP, 0.35f, &fb, at));
    const float grip = 0.35f - cfg.xout_minus_pm_rad;
    at = follow(&g, at, cl, grip, GRAVITY_GRIPPER_GRIP);
    out = tick(&g, at + 10000, grip + 0.03f);
    assert(out.status == GRAVITY_GRIPPER_HOLDING && out.action == GRAVITY_GRIPPER_GRIP);
    assert(out.target_rad == grip && out.command_valid);
}

static void matching_grip_and_rejection(void)
{
    gravity_gripper_t g = {0};
    gravity_gripper_feedback_t fb = sample(500, 0.0f);
    gravity_gripper_config_t bad = cfg;
    bad.xout_minus_pm_rad = 99.0f;
    assert(!gravity_gripper_start(&g, &bad, GRAVITY_GRIPPER_OPEN, 0, &fb, 500));
    assert(!gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_GRIP, INFINITY, &fb, 500));
    assert(!gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_GRIP, 5, &fb, 500));
    assert(!gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_CLOSE, 0, &fb, 701));
    fb.velocity_rad_s = 0.06f;
    assert(!gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_GRIP, 0.6f, &fb, 500));
    assert(gravity_gripper_step(&g, &fb, 500).status == GRAVITY_GRIPPER_IDLE);
    fb.velocity_rad_s = 0.0f;
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_GRIP, 0.60005f, &fb, 500));
    gravity_gripper_output_t out = gravity_gripper_step(&g, &fb, 500);
    assert(out.status == GRAVITY_GRIPPER_HOLDING && out.target_rad == 0.0f);

    fb = sample(510, 0.03f);
    assert(!gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_CLOSE, 0, &fb, 510));
    out = gravity_gripper_step(&g, &fb, 510);
    assert(out.status == GRAVITY_GRIPPER_HOLDING && out.action == GRAVITY_GRIPPER_GRIP);
    fb = sample(520, 0.01f);
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_GRIP, 0.61f, &fb, 520));
    out = gravity_gripper_step(&g, &fb, 520);
    assert(out.status == GRAVITY_GRIPPER_MOVING && out.target_rad == 0.0f);
}

static void settling_uses_new_samples(void)
{
    gravity_gripper_t g = {0};
    const float endpoint = cfg.closed_xout_rad - cfg.xout_minus_pm_rad;
    gravity_gripper_feedback_t fb = sample(0, endpoint);
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_CLOSE, 0, &fb, 0));
    fb = sample(1000, endpoint);
    for (uint32_t now = 1000; now <= 1200; now += 5) {
        assert(gravity_gripper_step(&g, &fb, now).status == GRAVITY_GRIPPER_SETTLING);
    }
    for (uint32_t now = 1210; now < 1490; now += 10) {
        assert(tick(&g, now, endpoint).status == GRAVITY_GRIPPER_SETTLING);
    }
    /* A newer sample outside tolerance resets the dwell. */
    assert(tick(&g, 1490, endpoint - 0.021f).status == GRAVITY_GRIPPER_SETTLING);
    for (uint32_t now = 1500; now < 1800; now += 10) {
        assert(tick(&g, now, endpoint).status == GRAVITY_GRIPPER_SETTLING);
    }
    assert(tick(&g, 1800, endpoint).status == GRAVITY_GRIPPER_HOLDING);
}

static void assert_fault(gravity_gripper_feedback_t bad, uint32_t now, gravity_gripper_fault_t fault)
{
    gravity_gripper_t g = {0};
    gravity_gripper_feedback_t fb = sample(100, 0.0f);
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_GRIP, 0.6f, &fb, 100));
    gravity_gripper_output_t out = gravity_gripper_step(&g, &bad, now);
    assert(out.status == GRAVITY_GRIPPER_FAULT && out.fault == fault && !out.command_valid);
    assert(out.target_rad == 0.0f);
    fb.sample_ms = now + 1;
    out = gravity_gripper_step(&g, &fb, now + 1);
    assert(out.status == GRAVITY_GRIPPER_FAULT && out.fault == fault && !out.command_valid);
    assert(!gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_CLOSE, 0, &fb, now + 1));
    gravity_gripper_reset(&g);
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_CLOSE, 0, &fb, now + 1));
}

static void safety_faults(void)
{
    gravity_gripper_feedback_t fb = sample(110, 0.0f);
    fb.valid = false;
    assert_fault(fb, 110, GRAVITY_GRIPPER_INVALID_FEEDBACK);
    fb = sample(110, NAN);
    assert_fault(fb, 110, GRAVITY_GRIPPER_INVALID_FEEDBACK);
    fb = sample(110, 0.0f);
    assert_fault(fb, 311, GRAVITY_GRIPPER_STALE_FEEDBACK);
    assert_fault(fb, 109, GRAVITY_GRIPPER_INVALID_TIME);
    fb.sample_ms = 90;
    assert_fault(fb, 110, GRAVITY_GRIPPER_INVALID_TIME);
    fb = sample(110, cfg.closed_xout_rad - cfg.xout_minus_pm_rad + 0.03f);
    assert_fault(fb, 110, GRAVITY_GRIPPER_POSITION_LIMIT);
    fb = sample(110, 0.0f);
    fb.velocity_rad_s = -5.01f;
    assert_fault(fb, 110, GRAVITY_GRIPPER_VELOCITY_LIMIT);
    fb.velocity_rad_s = 0.0f;
    fb.torque_nm = -8.01f;
    assert_fault(fb, 110, GRAVITY_GRIPPER_TORQUE_LIMIT);
    assert_fault(sample(110, -0.16f), 110, GRAVITY_GRIPPER_TRACKING_ERROR);
}

static void feedback_speed_margin(void)
{
    gravity_gripper_t g = {0};
    gravity_gripper_feedback_t fb = sample(100, 0.0f);
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_CLOSE, 0, &fb, 100));
    fb.sample_ms = 110;
    fb.velocity_rad_s = 0.95f;
    assert(gravity_gripper_step(&g, &fb, 110).command_valid);
    fb.sample_ms = 120;
    /* Keep the independent PD estimate within bounds when testing 5.00. */
    fb.position_rad = -0.10f;
    fb.velocity_rad_s = 5.00f;
    assert(gravity_gripper_step(&g, &fb, 120).command_valid);
    fb.sample_ms = 130;
    fb.velocity_rad_s = 5.01f;
    assert(gravity_gripper_step(&g, &fb, 130).fault == GRAVITY_GRIPPER_VELOCITY_LIMIT);
    assert(g.fault_snapshot_valid && g.fault_feedback.velocity_rad_s==5.01f && g.fault_time_ms==130);
    fb.velocity_rad_s=0.f;
    gravity_gripper_step(&g,&fb,140);
    assert(g.fault_feedback.velocity_rad_s==5.01f);
}

static void obstruction_does_not_imply_grasp(void)
{
    gravity_gripper_t g = {0};
    const float pm = 0.0f;
    gravity_gripper_feedback_t fb = sample(0, pm);
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_GRIP, cfg.xout_minus_pm_rad + 0.05f,
                                 &fb, 0));
    for (uint32_t now = 10; now < 4000; now += 10) {
        gravity_gripper_output_t out = tick(&g, now, pm);
        assert(out.command_valid && out.status != GRAVITY_GRIPPER_HOLDING);
    }
    const gravity_gripper_output_t out = tick(&g, 4000, pm);
    assert(out.fault == GRAVITY_GRIPPER_SETTLE_TIMEOUT && !out.command_valid);
    assert(out.target_rad > 0.049f);
}

static void active_motion_fault_retains_target(void)
{
    gravity_gripper_t g = {0};
    gravity_gripper_feedback_t fb = sample(0, 0.0f);
    assert(gravity_gripper_start(&g, &cfg, GRAVITY_GRIPPER_CLOSE, 0, &fb, 0));
    const gravity_gripper_output_t prev = tick(&g, 200, 0.0f);
    assert(prev.command_valid && prev.target_rad > 0.0f);
    const gravity_gripper_output_t out = tick(&g, 1000, 0.0f);
    assert(out.status == GRAVITY_GRIPPER_FAULT && out.fault == GRAVITY_GRIPPER_TRACKING_ERROR);
    assert(out.target_rad == prev.target_rad && !out.command_valid);
}

int main(void)
{
    trajectories_and_persistent_hold();
    matching_grip_and_rejection();
    settling_uses_new_samples();
    safety_faults();
    feedback_speed_margin();
    obstruction_does_not_imply_grasp();
    active_motion_fault_retains_target();
    puts("gravity gripper tests OK");
    return 0;
}
