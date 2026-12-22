#include "gravity_home.h"

#include <math.h>

/* ROS CLI home: follower_ws/src/follower_gravity/config/follower.gravity.yaml. */
const float gravity_home_kp[GRAVITY_HOME_AXES] = {80.0f, 150.0f, 130.0f, 150.0f, 120.0f, 30.0f};
const float gravity_home_kd[GRAVITY_HOME_AXES] = {1.5f, 3.5f, 2.5f, 1.5f, 1.5f, 1.5f};
static const float max_velocity = 0.703125f;
static const float position_tolerance = 0.03f;
static const float velocity_tolerance = 0.04f;
static const float max_tracking_error = 0.25f;

enum {
    GAIN_RAMP_MS = 500,
    MIN_MOVE_MS = 1000,
    SETTLE_MS = 300,
    SETTLE_TIMEOUT_MS = 5000,
    MAX_SETTLE_CREDIT_MS = 20,
};

static bool finite_feedback(const float q[GRAVITY_HOME_AXES],
                            const float dq[GRAVITY_HOME_AXES])
{
    for (unsigned i = 0; i < GRAVITY_HOME_AXES; ++i) {
        if (!isfinite(q[i]) || !isfinite(dq[i])) {
            return false;
        }
    }
    return true;
}

static float quintic(float s)
{
    return s * s * s * (10.0f + s * (-15.0f + 6.0f * s));
}

void gravity_home_reset(gravity_home_t *home)
{
    *home = (gravity_home_t){0};
}

bool gravity_home_begin(gravity_home_t *home, const float q[GRAVITY_HOME_AXES],
                        const float dq[GRAVITY_HOME_AXES], uint32_t now_ms)
{
    if (home->status != GRAVITY_HOME_IDLE || !finite_feedback(q, dq)) {
        return false;
    }

    float distance = 0.0f;
    for (unsigned i = 0; i < GRAVITY_HOME_AXES; ++i) {
        if (fabsf(dq[i]) > 0.05f) {
            return false;
        }
        distance = fmaxf(distance, fabsf(q[i]));
    }

    /* The maximum slope of the quintic blend is 1.875. Round duration up. */
    const float move_ms = ceilf(fmaxf(MIN_MOVE_MS, (1875.0f / max_velocity) * distance));
    if (move_ms >= (float)(INT32_MAX - GAIN_RAMP_MS - SETTLE_TIMEOUT_MS)) {
        return false;
    }

    *home = (gravity_home_t){
        .status = GRAVITY_HOME_ACTIVE,
        .started_ms = now_ms,
        .last_ms = now_ms,
        .move_ms = (uint32_t)move_ms,
    };
    for (unsigned i = 0; i < GRAVITY_HOME_AXES; ++i) {
        home->start[i] = home->command.target[i] = q[i];
    }
    return true;
}

static gravity_home_status_t advance(gravity_home_t *home, const float q[GRAVITY_HOME_AXES],
                                     const float dq[GRAVITY_HOME_AXES], uint32_t now_ms)
{
    const uint32_t dt = now_ms - home->last_ms;
    if (dt > INT32_MAX || !finite_feedback(q, dq)) {
        return GRAVITY_HOME_INVALID_FEEDBACK;
    }

    const uint32_t elapsed = now_ms - home->started_ms;
    const uint32_t move_end = GAIN_RAMP_MS + home->move_ms;
    const bool settling = elapsed >= move_end;
    gravity_home_output_t next = {.gain_scale = 1.0f};
    float remaining = 1.0f;
    if (elapsed < GAIN_RAMP_MS) {
        const float s = (float)elapsed / GAIN_RAMP_MS;
        next.gain_scale = s < 0.5f ? quintic(s) : 1.0f - quintic(1.0f - s);
    } else if (!settling) {
        const float s = (float)(elapsed - GAIN_RAMP_MS) / (float)home->move_ms;
        /* quintic(1 - s) == 1 - quintic(s), without cancellation near zero. */
        remaining = s < 0.5f ? 1.0f - quintic(s) : quintic(1.0f - s);
    }

    bool arrived = settling;
    for (unsigned i = 0; i < GRAVITY_HOME_AXES; ++i) {
        if (!settling) {
            next.target[i] = home->start[i] * remaining;
        }
        if (fabsf(q[i] - next.target[i]) > max_tracking_error) {
            return GRAVITY_HOME_TRACKING_ERROR;
        }
        if (fabsf(q[i]) > position_tolerance || fabsf(dq[i]) > velocity_tolerance) {
            arrived = false;
        }
    }

    /* Credit only consecutive in-tolerance samples. As in ROS, a late tick
     * contributes at most 20 ms and an out-of-tolerance sample resets dwell. */
    if (arrived && home->was_arrived) {
        home->settled_ms += dt < MAX_SETTLE_CREDIT_MS ? dt : MAX_SETTLE_CREDIT_MS;
    } else {
        home->settled_ms = 0;
    }
    const bool succeeded = home->settled_ms >= SETTLE_MS;
    if (!succeeded && elapsed >= move_end + SETTLE_TIMEOUT_MS) {
        return GRAVITY_HOME_TIMED_OUT;
    }

    home->was_arrived = arrived;
    home->last_ms = now_ms;
    home->command = next;
    return succeeded ? GRAVITY_HOME_SUCCEEDED : GRAVITY_HOME_ACTIVE;
}

gravity_home_status_t gravity_home_step(gravity_home_t *home,
                                        const float q[GRAVITY_HOME_AXES],
                                        const float dq[GRAVITY_HOME_AXES],
                                        uint32_t now_ms, gravity_home_output_t *out)
{
    if (home->status == GRAVITY_HOME_ACTIVE) {
        home->status = advance(home, q, dq, now_ms);
    } else if (home->status == GRAVITY_HOME_SUCCEEDED) {
        if (now_ms - home->last_ms > INT32_MAX || !finite_feedback(q, dq)) {
            home->status = GRAVITY_HOME_INVALID_FEEDBACK;
        } else {
            home->last_ms = now_ms;
            for (unsigned i = 0; i < GRAVITY_HOME_AXES; ++i) {
                if (fabsf(q[i]) > max_tracking_error) {
                    home->status = GRAVITY_HOME_TRACKING_ERROR;
                    break;
                }
            }
        }
    }
    if (home->status != GRAVITY_HOME_IDLE) {
        *out = home->command;
    }
    return home->status;
}
