#include "gravity_preflight.h"
#include "gravity_ros_config.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static gravity_preflight_motor_t motors[GRAVITY_PREFLIGHT_MOTORS];

static uint32_t float_bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static float xout(unsigned motor)
{
    if (motor == 6u)
        return (ros_gripper_open_xout + ros_gripper_closed_xout) * 0.5f;
    return ((ros_qmin[motor] + ros_qmax[motor]) * 0.5f - ros_xout_offset[motor]) *
           ros_direction[motor] * ros_ratio[motor];
}

static uint32_t expected_value(unsigned motor, uint8_t reg, bool second)
{
    switch (reg) {
    case GRAVITY_PREFLIGHT_MST:  return motors[motor].master_id;
    case GRAVITY_PREFLIGHT_PMAX: return float_bits(motors[motor].p_max);
    case GRAVITY_PREFLIGHT_VMAX: return float_bits(motors[motor].v_max);
    case GRAVITY_PREFLIGHT_TMAX: return float_bits(motors[motor].t_max);
    case GRAVITY_PREFLIGHT_XOUT: return float_bits(xout(motor) + (second ? 0.003f : 0.0f));
    case GRAVITY_PREFLIGHT_PM:   return float_bits(xout(motor) - (second ? 0.019f : 0.020f));
    default: assert(0); return 0;
    }
}

static bool reply(gravity_preflight_t *s, uint32_t now, unsigned motor, uint8_t reg, uint32_t value)
{
    return gravity_preflight_feed(s, now, motors[motor].bus, motors[motor].master_id,
                                  motors[motor].motor_id, reg, value);
}

static void assert_no_results(const gravity_preflight_t *s)
{
    assert(!s->ready);
    for (unsigned i = 0; i < GRAVITY_PREFLIGHT_MOTORS; ++i) {
        assert(s->shifts[i] == 0.0f);
        assert(s->pm[i] == 0.0f);
    }
}

static void assert_failed(const gravity_preflight_t *s)
{
    assert(!s->active && s->failed);
    assert_no_results(s);
}

static void run_sweeps(uint32_t now, bool inject, bool second_bad, unsigned bad_motor,
                       uint8_t bad_register, uint32_t bad_value)
{
    static const uint8_t regs[] = {0x07u, 0x15u, 0x16u, 0x17u, 0x51u, 0x50u};
    gravity_preflight_t s;
    gravity_preflight_request_t req;
    assert(gravity_preflight_begin(&s, motors, now));
    for (unsigned pass = 0; pass < 2; ++pass) {
        assert(!gravity_preflight_step(&s, now + GRAVITY_PREFLIGHT_QUIET_MS - 1u, &req));
        assert_no_results(&s);
        now += GRAVITY_PREFLIGHT_QUIET_MS;
        for (unsigned m = 0; m < GRAVITY_PREFLIGHT_MOTORS; ++m) {
            for (unsigned r = pass ? 4u : 0u; r < sizeof(regs); ++r) {
                const uint8_t reg = regs[r];
                uint32_t value = expected_value(m, reg, pass != 0);
                assert(!reply(&s, now, m, reg, value)); /* no query */
                assert(gravity_preflight_step(&s, now, &req));
                assert(req.motor == m && req.reg == reg);
                assert(!gravity_preflight_step(&s, now, &req)); /* no resend */
                assert(!reply(&s, now - 1u, m, reg, value)); /* stale receive time */
                assert(!gravity_preflight_feed(&s, now, 3u - motors[m].bus,
                        motors[m].master_id, motors[m].motor_id, reg, value));
                assert(!gravity_preflight_feed(&s, now, motors[m].bus,
                        motors[m].master_id + 1u, motors[m].motor_id, reg, value));
                assert(!gravity_preflight_feed(&s, now, motors[m].bus,
                        motors[m].master_id, motors[m].motor_id + 1u, reg, value));
                assert(!reply(&s, now, m, reg + 1u, value));
                assert_no_results(&s);
                assert(s.active && !s.failed);
                ++now;
                if (inject && second_bad == (pass != 0) && m == bad_motor && reg == bad_register) {
                    if (second_bad && reg == GRAVITY_PREFLIGHT_XOUT) {
                        /* XOUT itself is in range; its drift is checked on the pair. */
                        assert(reply(&s, now, m, reg, bad_value));
                        assert(gravity_preflight_step(&s, now, &req));
                        assert(req.reg == GRAVITY_PREFLIGHT_PM);
                        assert(!reply(&s, now, m, req.reg, float_bits(xout(m) - 0.015f)));
                    } else {
                        assert(!reply(&s, now, m, reg, bad_value));
                    }
                    assert_failed(&s);
                    assert(!gravity_preflight_step(&s, now, &req));
                    return;
                }
                assert(reply(&s, now, m, reg, value));
                assert(!reply(&s, now, m, reg, value)); /* duplicate */
            }
        }
    }
    assert(!inject);
    assert(!s.active && s.ready && !s.failed);
    for (unsigned m = 0; m < GRAVITY_PREFLIGHT_MOTORS; ++m) {
        assert(fabsf(s.shifts[m] - 0.021f) < 0.000001f);
        assert(fabsf(s.pm[m] - (xout(m) - 0.019f)) < 0.000001f);
    }
    assert(!gravity_preflight_step(&s, now + GRAVITY_PREFLIGHT_TOTAL_MS, &req));
    assert(s.ready); /* integration manages result lifetime */
    assert(gravity_preflight_begin(&s, motors, now));
    assert(s.active && !s.failed);
    assert_no_results(&s);
    gravity_preflight_abort(&s);
    assert_failed(&s);
}

static void test_timeout(void)
{
    gravity_preflight_t s;
    gravity_preflight_request_t req;
    uint32_t now = UINT32_MAX - 15u;
    assert(gravity_preflight_begin(&s, motors, now));
    assert(!gravity_preflight_step(&s, now + GRAVITY_PREFLIGHT_QUIET_MS - 1u, &req));
    now += GRAVITY_PREFLIGHT_QUIET_MS;
    assert(gravity_preflight_step(&s, now, &req));
    assert(!gravity_preflight_step(&s, now + GRAVITY_PREFLIGHT_QUERY_MS - 1u, &req));
    assert(s.active);
    assert(!reply(&s, now + GRAVITY_PREFLIGHT_QUERY_MS, 0, req.reg, motors[0].master_id));
    assert_failed(&s);

    assert(gravity_preflight_begin(&s, motors, now));
    assert(!gravity_preflight_step(&s, now + GRAVITY_PREFLIGHT_TOTAL_MS, &req));
    assert_failed(&s);

    assert(gravity_preflight_begin(&s, motors, now));
    now += GRAVITY_PREFLIGHT_QUIET_MS;
    for (unsigned i = 0; i < 5u; ++i) {
        assert(gravity_preflight_step(&s, now, &req));
        assert(reply(&s, now, 0, req.reg, expected_value(0, req.reg, false)));
    }
    assert(req.reg == GRAVITY_PREFLIGHT_XOUT);
    assert(gravity_preflight_step(&s, now + GRAVITY_PREFLIGHT_QUERY_MS - 1u, &req));
    assert(req.reg == GRAVITY_PREFLIGHT_PM);
    assert(!reply(&s, now + GRAVITY_PREFLIGHT_QUERY_MS, 0, req.reg,
                  expected_value(0, req.reg, false)));
    assert_failed(&s);
}

static void test_invalid_config(void)
{
    gravity_preflight_t s;
    gravity_preflight_motor_t invalid[GRAVITY_PREFLIGHT_MOTORS];
    memcpy(invalid, motors, sizeof(invalid));
    invalid[1].bus = invalid[0].bus;
    invalid[1].master_id = invalid[0].master_id;
    assert(!gravity_preflight_begin(&s, invalid, 0));
    assert_failed(&s);
    invalid[1] = motors[1];
    invalid[1].t_max = NAN;
    assert(!gravity_preflight_begin(&s, invalid, 0));
    assert_failed(&s);
    invalid[1].t_max = motors[1].t_max + 0.001f;
    assert(!gravity_preflight_begin(&s, invalid, 0));
    assert_failed(&s);
}

int main(void)
{
    for (unsigned m = 0; m < GRAVITY_PREFLIGHT_MOTORS; ++m) {
        motors[m] = (gravity_preflight_motor_t){
            .bus = m < 3u ? 1u : 2u,
            .motor_id = m + 1u, .master_id = 0x11u + m,
            .p_max = ros_pmax[m], .v_max = ros_vmax[m], .t_max = ros_tmax[m]
        };
    }
    run_sweeps(UINT32_MAX - 50u, false, false, 0, 0, 0);
    run_sweeps(0, true, false, 0, GRAVITY_PREFLIGHT_MST, 0x00010011u);
    run_sweeps(0, true, false, 2, GRAVITY_PREFLIGHT_PMAX, float_bits(12.5f));
    run_sweeps(0, true, false, 3, GRAVITY_PREFLIGHT_VMAX, float_bits(NAN));
    run_sweeps(0, true, false, 4, GRAVITY_PREFLIGHT_TMAX, float_bits(INFINITY));
    run_sweeps(0, true, false, 0, GRAVITY_PREFLIGHT_XOUT, float_bits(20.0f));
    run_sweeps(0, true, false, 6, GRAVITY_PREFLIGHT_XOUT, float_bits(-2.0f));
    run_sweeps(0, true, false, 0, GRAVITY_PREFLIGHT_PM, float_bits(xout(0) - 0.051f));
    run_sweeps(0, true, true, 6, GRAVITY_PREFLIGHT_XOUT, float_bits(xout(6) + 0.011f));
    run_sweeps(0, true, true, 6, GRAVITY_PREFLIGHT_PM, float_bits(xout(6) - 0.031f));
    run_sweeps(0, true, true, 6, GRAVITY_PREFLIGHT_PM, float_bits(xout(6) - 0.028f));
    test_timeout();
    test_invalid_config();
    puts("gravity_preflight: OK");
}
