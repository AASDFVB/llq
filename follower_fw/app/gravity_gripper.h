#ifndef FOLLOWER_GRAVITY_GRIPPER_H
#define FOLLOWER_GRAVITY_GRIPPER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    GRAVITY_GRIPPER_NONE = 0,
    GRAVITY_GRIPPER_OPEN,
    GRAVITY_GRIPPER_CLOSE,
    GRAVITY_GRIPPER_GRIP,
} gravity_gripper_action_t;

typedef enum {
    GRAVITY_GRIPPER_IDLE = 0,
    GRAVITY_GRIPPER_MOVING,
    GRAVITY_GRIPPER_SETTLING,
    GRAVITY_GRIPPER_HOLDING,
    GRAVITY_GRIPPER_FAULT,
} gravity_gripper_status_t;

typedef enum {
    GRAVITY_GRIPPER_NO_FAULT = 0,
    GRAVITY_GRIPPER_INVALID_FEEDBACK,
    GRAVITY_GRIPPER_STALE_FEEDBACK,
    GRAVITY_GRIPPER_INVALID_TIME,
    GRAVITY_GRIPPER_POSITION_LIMIT,
    GRAVITY_GRIPPER_VELOCITY_LIMIT,
    GRAVITY_GRIPPER_TORQUE_LIMIT,
    GRAVITY_GRIPPER_TRACKING_ERROR,
    GRAVITY_GRIPPER_PD_LIMIT,
    GRAVITY_GRIPPER_SETTLE_TIMEOUT,
} gravity_gripper_fault_t;

typedef struct {
    /* Verified XOUT calibration from the caller, in motor-side radians.
     * At enable establish the fixed bridge XOUT = PM + xout_minus_pm_rad. */
    float open_xout_rad;
    float closed_xout_rad;
    float xout_minus_pm_rad;
    uint32_t max_feedback_age_ms; /* Positive, at most ROS CLI's 200 ms. */
} gravity_gripper_config_t;

typedef struct {
    bool valid;          /* Caller checks motor ID, device health and packet validity. */
    uint32_t sample_ms;  /* Monotonic packet receive timestamp, same clock as now_ms. */
    float position_rad;  /* Raw motor PM, not XOUT, joint angle or finger travel. */
    float velocity_rad_s;
    float torque_nm;
} gravity_gripper_feedback_t;

typedef struct {
    bool command_valid;  /* False on IDLE or FAULT; do not send this command. */
    float target_rad;    /* Motor PM. MIT velocity and feedforward torque are zero. */
    float kp;
    float kd;
    gravity_gripper_status_t status;
    gravity_gripper_action_t action; /* HOLDING alone does not imply GRIP. */
    gravity_gripper_fault_t fault;
} gravity_gripper_output_t;

typedef struct {
    /* Internal caller-owned storage. Initialize with reset or zero. */
    gravity_gripper_config_t config;
    gravity_gripper_output_t command;
    float start_rad;
    float goal_rad;
    uint32_t started_ms;
    uint32_t last_ms;
    uint32_t last_sample_ms;
    uint32_t last_arrived_sample_ms;
    uint32_t move_ms;
    uint32_t settled_ms;
    bool was_arrived;
    gravity_gripper_feedback_t fault_feedback;
    uint32_t fault_time_ms;
    float fault_target_rad;
    bool fault_snapshot_valid;
} gravity_gripper_t;

/* Reset releases logical ownership. Call only after a supported safe stop. */
void gravity_gripper_reset(gravity_gripper_t *g);

/* Start from IDLE at measured PM or from HOLDING at the previous PM target.
 * In IDLE, caller must ensure the prior actuator command is safe to hand over
 * at measured PM. Stationary, fresh feedback is required in both states.
 * GRIP requires explicit in-range grip_target_xout_rad; OPEN/CLOSE ignore it.
 * A rejected request does not change ownership/target. An unsafe feedback or
 * clock observation during HOLDING instead latches FAULT. Call step at the
 * start timestamp and at each control tick. Caller blocks action changes with
 * payload attached and controls recovery; this module never infers grasp. */
bool gravity_gripper_start(gravity_gripper_t *g, const gravity_gripper_config_t *cfg,
                           gravity_gripper_action_t action, float grip_target_xout_rad,
                           const gravity_gripper_feedback_t *fb, uint32_t now_ms);

/* HOLDING persists for all three actions; guards remain active. On FAULT the
 * last target is retained for diagnosis only. Caller must lock-stop safely.
 * Unsigned clocks may wrap; observations must be under half the clock range. */
gravity_gripper_output_t gravity_gripper_step(gravity_gripper_t *g,
                                             const gravity_gripper_feedback_t *fb,
                                             uint32_t now_ms);

#endif
