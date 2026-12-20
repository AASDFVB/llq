#include "gravity_preflight.h"
#include "gravity_ros_config.h"

#include <math.h>
#include <string.h>

/* The adapter provides IEEE binary32 register payloads. */
_Static_assert(sizeof(float) == sizeof(uint32_t), "CAN register float size");

static const uint8_t registers[] = {
    GRAVITY_PREFLIGHT_MST, GRAVITY_PREFLIGHT_PMAX, GRAVITY_PREFLIGHT_VMAX,
    GRAVITY_PREFLIGHT_TMAX, GRAVITY_PREFLIGHT_XOUT, GRAVITY_PREFLIGHT_PM
};
#define XOUT_INDEX 4u
#define MAX_SHIFT_RAD 0.05f
#define MAX_DRIFT_RAD 0.01f
#define RANGE_TOLERANCE 0.0001f

void gravity_preflight_abort(gravity_preflight_t *s)
{
    *s = (gravity_preflight_t){.failed = true};
}

bool gravity_preflight_begin(gravity_preflight_t *s,
                             const gravity_preflight_motor_t motors[GRAVITY_PREFLIGHT_MOTORS],
                             uint32_t now_ms)
{
    for (unsigned i = 0; i < GRAVITY_PREFLIGHT_MOTORS; ++i) {
        const gravity_preflight_motor_t *m = &motors[i];
        if (m->bus < 1 || m->bus > 2 || m->motor_id == 0 || m->motor_id > 15 ||
            m->master_id == 0 || m->master_id >= 0x7ffu ||
            m->p_max != ros_pmax[i] || m->v_max != ros_vmax[i] || m->t_max != ros_tmax[i]) {
            gravity_preflight_abort(s);
            return false;
        }
        for (unsigned j = 0; j < i; ++j) {
            if (m->bus == motors[j].bus &&
                (m->motor_id == motors[j].motor_id || m->master_id == motors[j].master_id)) {
                gravity_preflight_abort(s);
                return false;
            }
        }
    }
    gravity_preflight_t next = {
        .active = true, .quiet = true, .started_ms = now_ms, .quiet_started_ms = now_ms
    };
    memcpy(next.motors, motors, sizeof(next.motors));
    *s = next;
    return true;
}

static bool expired(gravity_preflight_t *s, uint32_t now_ms)
{
    if (now_ms - s->started_ms >= GRAVITY_PREFLIGHT_TOTAL_MS ||
        (s->waiting && now_ms - s->sent_ms >= GRAVITY_PREFLIGHT_QUERY_MS)) {
        gravity_preflight_abort(s);
        return true;
    }
    return false;
}

bool gravity_preflight_step(gravity_preflight_t *s, uint32_t now_ms,
                            gravity_preflight_request_t *request)
{
    if (!s->active || expired(s, now_ms) || s->waiting)
        return false;
    /* Bound the elapsed time of each two-register position sample, not just
     * the two queries independently. */
    if (registers[s->index] == GRAVITY_PREFLIGHT_PM &&
        now_ms - s->xout_ms >= GRAVITY_PREFLIGHT_QUERY_MS) {
        gravity_preflight_abort(s);
        return false;
    }
    if (s->quiet) {
        if (now_ms - s->quiet_started_ms < GRAVITY_PREFLIGHT_QUIET_MS)
            return false;
        s->quiet = false;
    }
    *request = (gravity_preflight_request_t){.motor = s->motor, .reg = registers[s->index]};
    s->sent_ms = now_ms;
    s->waiting = true;
    return true;
}

static bool xout_in_ros_bounds(unsigned i, float xout)
{
    if (i < 6u) {
        const float q = xout / (ros_direction[i] * ros_ratio[i]) + ros_xout_offset[i];
        return q >= ros_qmin[i] && q <= ros_qmax[i];
    }
    /* Same endpoints as ROS; no modulo or wrap repair. */
    return xout >= fminf(ros_gripper_open_xout, ros_gripper_closed_xout) &&
           xout <= fmaxf(ros_gripper_open_xout, ros_gripper_closed_xout);
}

static bool position_sample(gravity_preflight_t *s, float pm, uint32_t now_ms)
{
    const unsigned i = s->motor;
    const float shift = s->xout - pm;
    if (now_ms - s->xout_ms >= GRAVITY_PREFLIGHT_QUERY_MS ||
        fabsf(pm) > s->motors[i].p_max || fabsf(shift) > MAX_SHIFT_RAD)
        return false;
    if (!s->second_pass) {
        s->first_pm[i] = pm;
        s->first_xout[i] = s->xout;
        return true;
    }
    const float first_shift = s->first_xout[i] - s->first_pm[i];
    const float candidate = (first_shift + shift) * 0.5f;
    if (fabsf(pm - s->first_pm[i]) > MAX_DRIFT_RAD ||
        fabsf(s->xout - s->first_xout[i]) > MAX_DRIFT_RAD ||
        fabsf(shift - first_shift) > MAX_DRIFT_RAD ||
        !xout_in_ros_bounds(i, s->first_pm[i] + candidate) ||
        !xout_in_ros_bounds(i, pm + candidate))
        return false;
    s->candidate[i] = candidate;
    s->first_pm[i] = pm; /* Both readings checked; retain the newer sample. */
    return true;
}

static bool register_value(gravity_preflight_t *s, uint8_t reg, uint32_t raw, uint32_t now_ms)
{
    const gravity_preflight_motor_t *m = &s->motors[s->motor];
    if (reg == GRAVITY_PREFLIGHT_MST)
        return raw == m->master_id;

    float value;
    memcpy(&value, &raw, sizeof(value));
    if (!isfinite(value))
        return false;
    switch (reg) {
    case GRAVITY_PREFLIGHT_PMAX:
        return fabsf(value - m->p_max) <= RANGE_TOLERANCE;
    case GRAVITY_PREFLIGHT_VMAX:
        return fabsf(value - m->v_max) <= RANGE_TOLERANCE;
    case GRAVITY_PREFLIGHT_TMAX:
        return fabsf(value - m->t_max) <= RANGE_TOLERANCE;
    case GRAVITY_PREFLIGHT_XOUT:
        if (!xout_in_ros_bounds(s->motor, value))
            return false;
        s->xout = value;
        s->xout_ms = now_ms;
        return true;
    case GRAVITY_PREFLIGHT_PM:
        return position_sample(s, value, now_ms);
    default:
        return false;
    }
}

bool gravity_preflight_feed(gravity_preflight_t *s, uint32_t now_ms,
                            uint8_t bus, uint16_t master_id, uint16_t motor_id,
                            uint8_t reg, uint32_t raw)
{
    if (!s->active || !s->waiting || now_ms - s->sent_ms >= UINT32_C(0x80000000) ||
        expired(s, now_ms))
        return false;
    const gravity_preflight_motor_t *m = &s->motors[s->motor];
    if (bus != m->bus || master_id != m->master_id || motor_id != m->motor_id ||
        reg != registers[s->index])
        return false;
    if (!register_value(s, reg, raw, now_ms)) {
        gravity_preflight_abort(s);
        return false;
    }
    s->waiting = false;
    if (reg != GRAVITY_PREFLIGHT_PM) {
        ++s->index;
        return true;
    }
    s->index = s->second_pass ? XOUT_INDEX : 0;
    if (++s->motor == GRAVITY_PREFLIGHT_MOTORS) {
        if (s->second_pass) {
            memcpy(s->shifts, s->candidate, sizeof(s->shifts));
            memcpy(s->pm, s->first_pm, sizeof(s->pm));
            s->active = false;
            s->ready = true;
        } else {
            s->second_pass = true;
            s->motor = 0;
            s->index = XOUT_INDEX;
            s->quiet = true;
            s->quiet_started_ms = now_ms;
        }
    }
    return true;
}
