#include "gravity_gripper.h"

#include <math.h>

/* ROS CLI follower.gravity.yaml: gripper_hold (MIT limits), gripper_home
 * (trajectory/arrival), jog.gripper_* (CLI gains/effort). The measured speed
 * and effort are also independently guarded, not used to infer a grasp. */
static const float position_limit = 12.5664f;
/* Planned peak and independent measured overspeed threshold (motor rad/s).
 * The latter is a provisional commissioning margin, not a validated limit. */
static const float trajectory_speed_limit = 0.703125f;
static const float feedback_speed_limit = 5.00f;
static const float effort_limit = 8.0f;
/* Motion gains match the ROS GripperHome path; the settled hold gains match
 * the ROS CLI gripper_hold gains. The 8 N*m limit is unchanged. */
static const float motion_kp = 20.0f;
static const float motion_kd = 1.5f;
static const float hold_kp = 40.0f;
static const float hold_kd = 2.1f;
static const float stationary_speed = 0.05f;
/* Operator-requested arrival tolerance. This accepts a shorter open/close or
 * grip as "arrived"; it does not change the commanded endpoint or the 0.15 rad
 * tracking-error limit. New actions start from measured feedback, so there is
 * no separate hold-target start check. */
static const float open_close_position_tolerance = 0.2f;
static const float grip_position_tolerance = 0.2f;
static const float velocity_tolerance = 0.04f;
static const float xout_margin = 0.02f;
static const float tracking_limit = 0.15f;
static const float same_grip_target = 1e-4f;

enum {
    MAX_FEEDBACK_AGE_MS = 200,
    MIN_MOVE_MS = 1000,
    SETTLE_MS = 300,
    SETTLE_TIMEOUT_MS = 3000,
    MAX_SETTLE_CREDIT_MS = 20,
};

static bool valid_config(const gravity_gripper_config_t *cfg)
{
    if (!cfg || !cfg->max_feedback_age_ms || cfg->max_feedback_age_ms > MAX_FEEDBACK_AGE_MS ||
        !isfinite(cfg->open_xout_rad) || !isfinite(cfg->closed_xout_rad) ||
        !isfinite(cfg->xout_minus_pm_rad)) {
        return false;
    }
    const float open_pm = cfg->open_xout_rad - cfg->xout_minus_pm_rad;
    const float closed_pm = cfg->closed_xout_rad - cfg->xout_minus_pm_rad;
    return open_pm != closed_pm && fabsf(open_pm) <= position_limit &&
           fabsf(closed_pm) <= position_limit;
}

static bool same_config(const gravity_gripper_config_t *a, const gravity_gripper_config_t *b)
{
    return a->open_xout_rad == b->open_xout_rad && a->closed_xout_rad == b->closed_xout_rad &&
           a->xout_minus_pm_rad == b->xout_minus_pm_rad &&
           a->max_feedback_age_ms == b->max_feedback_age_ms;
}

static gravity_gripper_fault_t feedback_fault(const gravity_gripper_config_t *cfg,
                                              const gravity_gripper_feedback_t *fb,
                                              uint32_t now_ms)
{
    if (!fb || !fb->valid || !isfinite(fb->position_rad) || !isfinite(fb->velocity_rad_s) ||
        !isfinite(fb->torque_nm)) {
        return GRAVITY_GRIPPER_INVALID_FEEDBACK;
    }
    const uint32_t age = now_ms - fb->sample_ms;
    if (age > INT32_MAX) {
        return GRAVITY_GRIPPER_INVALID_TIME;
    }
    if (age > cfg->max_feedback_age_ms) {
        return GRAVITY_GRIPPER_STALE_FEEDBACK;
    }
    const float low = fminf(cfg->open_xout_rad, cfg->closed_xout_rad) - cfg->xout_minus_pm_rad;
    const float high = fmaxf(cfg->open_xout_rad, cfg->closed_xout_rad) - cfg->xout_minus_pm_rad;
    if (fabsf(fb->position_rad) > position_limit || fb->position_rad < low - xout_margin ||
        fb->position_rad > high + xout_margin) {
        return GRAVITY_GRIPPER_POSITION_LIMIT;
    }
    if (fabsf(fb->velocity_rad_s) > feedback_speed_limit) {
        return GRAVITY_GRIPPER_VELOCITY_LIMIT;
    }
    if (fabsf(fb->torque_nm) > effort_limit) {
        return GRAVITY_GRIPPER_TORQUE_LIMIT;
    }
    return GRAVITY_GRIPPER_NO_FAULT;
}

static gravity_gripper_fault_t tracking_fault(const gravity_gripper_feedback_t *fb, float target,
                                              float kp, float kd)
{
    const float error = target - fb->position_rad;
    if (fabsf(error) > tracking_limit) {
        return GRAVITY_GRIPPER_TRACKING_ERROR;
    }
    if (fabsf(kp * error - kd * fb->velocity_rad_s) > effort_limit) {
        return GRAVITY_GRIPPER_PD_LIMIT;
    }
    return GRAVITY_GRIPPER_NO_FAULT;
}

static gravity_gripper_fault_t observation_fault(const gravity_gripper_t *g,
                                                 const gravity_gripper_feedback_t *fb,
                                                 uint32_t now_ms)
{
    if (now_ms - g->last_ms > INT32_MAX) {
        return GRAVITY_GRIPPER_INVALID_TIME;
    }
    const gravity_gripper_fault_t fault = feedback_fault(&g->config, fb, now_ms);
    if (fault != GRAVITY_GRIPPER_NO_FAULT) {
        return fault;
    }
    if (fb->sample_ms - g->last_sample_ms > INT32_MAX) {
        return GRAVITY_GRIPPER_INVALID_TIME;
    }
    return GRAVITY_GRIPPER_NO_FAULT;
}

static gravity_gripper_output_t latch_fault(gravity_gripper_t *g, gravity_gripper_fault_t fault,
    const gravity_gripper_feedback_t *fb, uint32_t now_ms, float target)
{
    if (fb) { g->fault_feedback=*fb; g->fault_snapshot_valid=true; }
    g->fault_time_ms=now_ms;
    g->fault_target_rad=target;
    g->command.command_valid = false;
    g->command.status = GRAVITY_GRIPPER_FAULT;
    g->command.fault = fault;
    return g->command;
}

void gravity_gripper_reset(gravity_gripper_t *g)
{
    *g = (gravity_gripper_t){0};
}

bool gravity_gripper_start(gravity_gripper_t *g, const gravity_gripper_config_t *cfg,
                           gravity_gripper_action_t action, float grip_target_xout_rad,
                           const gravity_gripper_feedback_t *fb, uint32_t now_ms)
{
    const bool holding = g->command.status == GRAVITY_GRIPPER_HOLDING;
    if ((!holding && g->command.status != GRAVITY_GRIPPER_IDLE) || !valid_config(cfg) ||
        (holding && !same_config(cfg, &g->config))) {
        return false;
    }
    float goal_xout;
    switch (action) {
    case GRAVITY_GRIPPER_OPEN:  goal_xout = cfg->open_xout_rad; break;
    case GRAVITY_GRIPPER_CLOSE: goal_xout = cfg->closed_xout_rad; break;
    case GRAVITY_GRIPPER_GRIP:  goal_xout = grip_target_xout_rad; break;
    default: return false;
    }
    if (!isfinite(goal_xout) || goal_xout < fminf(cfg->open_xout_rad, cfg->closed_xout_rad) ||
        goal_xout > fmaxf(cfg->open_xout_rad, cfg->closed_xout_rad)) {
        return false;
    }

    gravity_gripper_fault_t fault = holding ? observation_fault(g, fb, now_ms) :
                                              feedback_fault(cfg, fb, now_ms);
    if (fault != GRAVITY_GRIPPER_NO_FAULT) {
        if (holding) {
            latch_fault(g, fault, fb, now_ms, g->command.target_rad);
        }
        return false;
    }
    /* A new action starts from measured feedback, never from the old hold
     * target, so a loose arrival tolerance cannot create a start jump or a
     * false start rejection. */
    const float start = fb->position_rad;
    if (fabsf(fb->velocity_rad_s) > stationary_speed) {
        return false;
    }

    float goal = goal_xout - cfg->xout_minus_pm_rad;
    const bool grip_at_requested_position = action == GRAVITY_GRIPPER_GRIP &&
                                           fabsf(goal - fb->position_rad) <= same_grip_target;
    if (grip_at_requested_position) {
        /* ROS holds measured PM at an explicit grip target already reached.
         * If previously holding another PM, move there without a target jump. */
        goal = fb->position_rad;
    }
    const bool hold_now = grip_at_requested_position && start == goal;
    /* Quintic smoothstep maximum slope is 1.875; round up, never down. */
    const float move_ms = ceilf(fmaxf(MIN_MOVE_MS, 1875.0f * fabsf(goal - start) / trajectory_speed_limit));
    *g = (gravity_gripper_t){
        .config = *cfg,
        .command = {
            .command_valid = true,
            .target_rad = start,
            .kp = hold_now ? hold_kp : motion_kp,
            .kd = hold_now ? hold_kd : motion_kd,
            .status = hold_now ? GRAVITY_GRIPPER_HOLDING : GRAVITY_GRIPPER_MOVING,
            .action = action,
        },
        .start_rad = start,
        .goal_rad = goal,
        .started_ms = now_ms,
        .last_ms = now_ms,
        .last_sample_ms = fb->sample_ms,
        .move_ms = (uint32_t)move_ms,
    };
    return true;
}

static float quintic(float s)
{
    return s * s * s * (10.0f + s * (-15.0f + 6.0f * s));
}

static float trajectory_target(const gravity_gripper_t *g, uint32_t elapsed_ms)
{
    const float s = (float)elapsed_ms / (float)g->move_ms;
    const float delta = g->goal_rad - g->start_rad;
    return s < 0.5f ? g->start_rad + delta * quintic(s) :
                      g->goal_rad - delta * quintic(1.0f - s);
}

static float arrival_tolerance(const gravity_gripper_t *g)
{
    return g->command.action == GRAVITY_GRIPPER_GRIP ?
        grip_position_tolerance : open_close_position_tolerance;
}

static void update_settling(gravity_gripper_t *g, const gravity_gripper_feedback_t *fb,
                            uint32_t elapsed_ms)
{
    /* Do not credit pre-trajectory or repeated samples towards settling. */
    const bool arrived = fb->sample_ms - g->started_ms <= elapsed_ms &&
                         fb->sample_ms - g->started_ms >= g->move_ms &&
                         fabsf(fb->position_rad - g->goal_rad) <= arrival_tolerance(g) &&
                         fabsf(fb->velocity_rad_s) <= velocity_tolerance;
    if (!arrived) {
        g->was_arrived = false;
        g->settled_ms = 0;
    } else if (g->was_arrived) {
        const uint32_t dt = fb->sample_ms - g->last_arrived_sample_ms;
        g->settled_ms += dt < MAX_SETTLE_CREDIT_MS ? dt : MAX_SETTLE_CREDIT_MS;
    }
    if (arrived) {
        g->was_arrived = true;
        g->last_arrived_sample_ms = fb->sample_ms;
    }
}

gravity_gripper_output_t gravity_gripper_step(gravity_gripper_t *g,
                                             const gravity_gripper_feedback_t *fb,
                                             uint32_t now_ms)
{
    if (g->command.status == GRAVITY_GRIPPER_IDLE || g->command.status == GRAVITY_GRIPPER_FAULT) {
        return g->command;
    }
    gravity_gripper_fault_t fault = observation_fault(g, fb, now_ms);
    if (fault != GRAVITY_GRIPPER_NO_FAULT) {
        return latch_fault(g, fault, fb, now_ms, g->command.target_rad);
    }

    gravity_gripper_output_t next = g->command;
    const uint32_t elapsed_ms = now_ms - g->started_ms;
    if (next.status != GRAVITY_GRIPPER_HOLDING) {
        next.status = elapsed_ms < g->move_ms ? GRAVITY_GRIPPER_MOVING : GRAVITY_GRIPPER_SETTLING;
        next.target_rad = next.status == GRAVITY_GRIPPER_MOVING ? trajectory_target(g, elapsed_ms) :
                                                                g->goal_rad;
    }
    if (next.status == GRAVITY_GRIPPER_SETTLING) {
        update_settling(g, fb, elapsed_ms);
        if (g->settled_ms >= SETTLE_MS) {
            next.status = GRAVITY_GRIPPER_HOLDING;
        } else if (elapsed_ms >= g->move_ms + SETTLE_TIMEOUT_MS) {
            return latch_fault(g, GRAVITY_GRIPPER_SETTLE_TIMEOUT, fb, now_ms, next.target_rad);
        }
    }
    const bool holding = next.status == GRAVITY_GRIPPER_HOLDING;
    next.kp = holding ? hold_kp : motion_kp;
    next.kd = holding ? hold_kd : motion_kd;
    fault = tracking_fault(fb, next.target_rad, next.kp, next.kd);
    if (fault != GRAVITY_GRIPPER_NO_FAULT) {
        return latch_fault(g, fault, fb, now_ms, next.target_rad);
    }
    g->command = next;
    g->last_ms = now_ms;
    g->last_sample_ms = fb->sample_ms;
    return g->command;
}
