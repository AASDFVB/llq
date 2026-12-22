#ifndef FOLLOWER_GRAVITY_CONTROL_H
#define FOLLOWER_GRAVITY_CONTROL_H
#include <stdbool.h>

typedef struct {
    float startup_scale, payload_scale;
    bool attached;
} gravity_control_t;

/* Independently verified XOUT - P_M bridge for all seven motors. The ROS
 * offsets and finger endpoints remain in XOUT coordinates. */
typedef struct {
    bool verified;
    float xout_minus_pm[7];
} gravity_calibration_t;
extern const gravity_calibration_t gravity_calibration;
void gravity_bridge_clear(void);
bool gravity_bridge_install(const float shifts[7]);
bool gravity_bridge_install_configured(void);
bool gravity_bridge_ready(void);
bool gravity_gripper_shift(float *shift);
bool gravity_left_position(float pm, float *left_m);
bool gravity_reference_left_position(float pm, float *left_m);
/* Diagnostic conversion only. Does not certify calibration or admit motion.
 * J0..J5 are radians; J6 is signed single-finger travel in metres. */
bool gravity_preview_position(int i, float pm, float *position);
bool gravity_joint_feedback(int i, float pm, float motor_dq, float *q, float *dq);
bool gravity_reference_joint_feedback(int i, float pm, float motor_dq,
                                      float *q, float *dq);
bool gravity_reference_gravity_command(int i, float pm, float motor_dq,
                                       float hold_pm, float joint_ff,
                                       float *target_pm, float *kp, float *kd,
                                       float *tau);
bool gravity_reference_follow_command(int i, float pm, float motor_dq,
                                      float joint_target, float joint_ff,
                                      float gain_scale, float *target_pm,
                                      float *kp, float *kd, float *tau);
bool gravity_motor_command(int i, float pm, float motor_dq, float hold_pm,
                           float joint_ff, float scale, float *target_pm,
                           float *kp, float *kd, float *tau);
bool gravity_ranges_match(int i, float pmax, float vmax, float tmax);
bool gravity_home_motor_command(int i, float pm, float motor_dq, float joint_target,
                                float joint_ff, float gain_scale, float *target_pm,
                                float *kp, float *kd, float *tau);

/* Start/reset in the unloaded state, with zero initial feedforward. */
void gravity_control_reset(gravity_control_t *state);
/* Call only after frame, explicit enable and feedback admission. */
bool gravity_control_step(gravity_control_t *state, const float q[6],
                          float left_m, float dt_s, float joint_ff[6]);
#endif
