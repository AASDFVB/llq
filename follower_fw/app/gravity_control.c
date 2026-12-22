#include "gravity_control.h"
#include "gravity_model.h"
#include "gravity_ros_config.h"
#include "reference_follow_sign.h"
#include "gravity_home.h"
#include <math.h>

static gravity_calibration_t session_bridge;
void gravity_bridge_clear(void) { session_bridge=(gravity_calibration_t){0}; }
bool gravity_bridge_ready(void) { return session_bridge.verified; }
bool gravity_gripper_shift(float *shift) {
    if (!session_bridge.verified) return false;
    *shift=session_bridge.xout_minus_pm[6]; return true;
}
bool gravity_bridge_install(const float shifts[7])
{
    gravity_bridge_clear();
    for (int i=0;i<7;++i) {
        if (!isfinite(shifts[i]) || fabsf(shifts[i])>.05f) return false;
        session_bridge.xout_minus_pm[i]=shifts[i];
    }
    session_bridge.verified=true;
    return true;
}

bool gravity_bridge_install_configured(void)
{
    for (int i=0;i<7;++i)
        if (!isfinite(gravity_calibration.xout_minus_pm[i]) ||
            fabsf(gravity_calibration.xout_minus_pm[i])>.05f)
            return false;
    gravity_bridge_clear();
    for (int i=0;i<7;++i)
        session_bridge.xout_minus_pm[i]=gravity_calibration.xout_minus_pm[i];
    session_bridge.verified=true;
    return true;
}

bool gravity_preview_position(int i, float pm, float *position)
{
    if (i < 0 || i >= 7 || !isfinite(pm) ||
        !isfinite(gravity_calibration.xout_minus_pm[i])) return false;
    const float xo = pm + (session_bridge.verified?session_bridge.xout_minus_pm[i]:gravity_calibration.xout_minus_pm[i]);
    if (i < 6)
        *position = xo/(ros_direction[i]*ros_ratio[i]) + ros_xout_offset[i];
    else
        *position = -ros_finger_travel * (xo-ros_gripper_closed_xout) /
            (ros_gripper_open_xout-ros_gripper_closed_xout);
    return isfinite(*position);
}

bool gravity_left_position(float pm, float *left_m)
{
    const gravity_calibration_t *c = &session_bridge;
    if (!c->verified || !isfinite(pm) || !isfinite(c->xout_minus_pm[6]))
        return false;
    const float fraction = (pm + c->xout_minus_pm[6] - ros_gripper_closed_xout) /
        (ros_gripper_open_xout - ros_gripper_closed_xout);
    if (!isfinite(fraction) || fraction < -.02f || fraction > 1.02f)
        return false;
    *left_m = -ros_finger_travel * fminf(1.f, fmaxf(0.f, fraction));
    return true;
}

bool gravity_reference_left_position(float pm, float *left_m)
{
    const gravity_calibration_t *c = &session_bridge;
    if (!c->verified || !isfinite(pm) || !isfinite(c->xout_minus_pm[6]))
        return false;
    const float fraction = (pm + c->xout_minus_pm[6] - ros_gripper_closed_xout) /
        (ros_gripper_open_xout - ros_gripper_closed_xout);
    if (!isfinite(fraction)) return false;
    *left_m = -ros_finger_travel * fminf(1.f, fmaxf(0.f, fraction));
    return true;
}

bool gravity_ranges_match(int i, float pmax, float vmax, float tmax)
{
    return i >= 0 && i < 7 && pmax == ros_pmax[i] &&
           vmax == ros_vmax[i] && tmax == ros_tmax[i];
}

bool gravity_joint_feedback(int i, float pm, float motor_dq, float *q, float *dq)
{
    if (i < 0 || i >= 6 || !session_bridge.verified ||
        !isfinite(pm) || !isfinite(motor_dq) ||
        !isfinite(session_bridge.xout_minus_pm[i])) return false;
    const float scale = ros_direction[i] * ros_ratio[i];
    *q = (pm + session_bridge.xout_minus_pm[i])/scale + ros_xout_offset[i];
    *dq = motor_dq / scale;
    return isfinite(*q) && isfinite(*dq) && *q >= ros_qmin[i] && *q <= ros_qmax[i];
}

bool gravity_reference_joint_feedback(int i, float pm, float motor_dq,
                                      float *q, float *dq)
{
    if (i < 0 || i >= 6 || !session_bridge.verified ||
        !isfinite(pm) || !isfinite(motor_dq) ||
        !isfinite(session_bridge.xout_minus_pm[i])) return false;
    const float scale = ros_direction[i] * ros_ratio[i];
    *q = (pm + session_bridge.xout_minus_pm[i])/scale + ros_xout_offset[i];
    *dq = motor_dq / scale;
    return isfinite(*q) && isfinite(*dq);
}

/* Original firmware motor-side limits, applied as saturation in the
 * reference-style path: J0 10, J1 54, J2 28, J3 28, J4 28, J5 10 N.m. */
static float reference_feedforward_limit(int i)
{
    return fminf(ros_effort[i]/ros_ratio[i], ros_tmax[i]);
}

/* Reference-board local gravity: position hold is not active; only a
 * clamped local gravity feedforward is sent. */
bool gravity_reference_gravity_command(int i, float pm, float motor_dq,
                                       float hold_pm, float joint_ff,
                                       float *target_pm, float *kp, float *kd,
                                       float *tau)
{
    float q, dq;
    if (i < 0 || i >= 6 || !gravity_reference_joint_feedback(i,pm,motor_dq,&q,&dq) ||
        !isfinite(hold_pm) || !isfinite(joint_ff)) return false;
    const float r=ros_ratio[i];
    *target_pm=hold_pm;
    *kp=0.f;
    *kd=0.f;
    const float limit=reference_feedforward_limit(i);
    *tau=fmaxf(-limit,fminf(limit,ros_direction[i]*joint_ff/r));
    return isfinite(*target_pm) && isfinite(*tau);
}

bool gravity_reference_follow_command(int i, float pm, float motor_dq,
                                      float joint_target, float joint_ff,
                                      float gain_scale, float *target_pm,
                                      float *kp, float *kd, float *tau)
{
    float q, dq;
    if (i < 0 || i >= 6 || !gravity_reference_joint_feedback(i,pm,motor_dq,&q,&dq) ||
        !isfinite(joint_target) || !isfinite(joint_ff) ||
        !isfinite(gain_scale) || gain_scale < 0.f || gain_scale > 1.f) return false;
    const float r=ros_ratio[i];
    const float follow_target=reference_follow_sign[i]*joint_target;
    *target_pm=ros_direction[i]*r*(follow_target-ros_xout_offset[i])-session_bridge.xout_minus_pm[i];
    *kp=(ros_kp[i]+gain_scale*(gravity_home_kp[i]-ros_kp[i]))/(r*r);
    *kd=(ros_kd[i]+gain_scale*(gravity_home_kd[i]-ros_kd[i]))/(r*r);
    const float limit=reference_feedforward_limit(i);
    *tau=fmaxf(-limit,fminf(limit,ros_direction[i]*joint_ff/r));
    return isfinite(*target_pm) && isfinite(*kp) && isfinite(*kd) && isfinite(*tau);
}

/* Use ROS CLI normal arm gains, not the temporary home gains, and respect
 * both the joint-side effort and motor protocol bounds. No silent clipping. */
bool gravity_motor_command(int i, float pm, float motor_dq, float hold_pm,
                           float joint_ff, float scale, float *target_pm,
                           float *kp, float *kd, float *tau)
{
    if (i < 0 || i >= 7 || !isfinite(scale) || scale < 0.f || scale > 1.f ||
        !isfinite(pm) || !isfinite(motor_dq) || !isfinite(hold_pm) ||
        !isfinite(joint_ff)) return false;
    float limit;
    if (i < 6) {
        float q, dq;
        if (!gravity_joint_feedback(i, pm, motor_dq, &q, &dq)) return false;
        const float r = ros_ratio[i];
        *kp = scale * ros_kp[i]/(r*r);
        *kd = scale * ros_kd[i]/(r*r);
        *tau = ros_direction[i]*joint_ff/r;
        limit = ros_effort[i]/r;
    } else {
        float left;
        if (!gravity_left_position(pm, &left)) return false;
        *kp = scale * ros_gripper_kp;
        *kd = scale * ros_gripper_kd;
        *tau = 0.f;
        limit = ros_gripper_effort;
    }
    *target_pm = *kp > 0.f ? hold_pm : pm;
    const float total = *tau + *kp*(*target_pm-pm) - *kd*motor_dq;
    return isfinite(total) && fabsf(total) <= limit && fabsf(*tau) <= limit &&
           fabsf(*target_pm) <= ros_pmax[i] && fabsf(*tau) <= ros_tmax[i] &&
           *kp >= 0.f && *kp <= 500.f && *kd >= 0.f && *kd <= 5.f;
}

void gravity_control_reset(gravity_control_t *state)
{
    *state = (gravity_control_t){0};
}

bool gravity_home_motor_command(int i, float pm, float motor_dq, float joint_target,
                                float joint_ff, float gain_scale, float *target_pm,
                                float *kp, float *kd, float *tau)
{
    float q,dq;
    if (!gravity_joint_feedback(i,pm,motor_dq,&q,&dq) ||
        !isfinite(joint_target) || joint_target<ros_qmin[i] || joint_target>ros_qmax[i] ||
        !isfinite(joint_ff) || !isfinite(gain_scale) || gain_scale<0.f || gain_scale>1.f)
        return false;
    float r=ros_ratio[i];
    *target_pm=ros_direction[i]*r*(joint_target-ros_xout_offset[i])-session_bridge.xout_minus_pm[i];
    *kp=(ros_kp[i]+gain_scale*(gravity_home_kp[i]-ros_kp[i]))/(r*r);
    *kd=(ros_kd[i]+gain_scale*(gravity_home_kd[i]-ros_kd[i]))/(r*r);
    *tau=ros_direction[i]*joint_ff/r;
    float total=*tau+*kp*(*target_pm-pm)-*kd*motor_dq;
    return isfinite(total) && fabsf(total)<=ros_effort[i]/r &&
        fabsf(*tau)<=ros_effort[i]/r && fabsf(*tau)<=ros_tmax[i] &&
        fabsf(*target_pm)<=ros_pmax[i] && *kp>=0.f && *kp<=500.f && *kd>=0.f && *kd<=5.f;
}

bool gravity_control_step(gravity_control_t *state, const float q[6],
                          float left_m, float dt_s, float joint_ff[6])
{
    if (!isfinite(dt_s) || dt_s < 0.f || dt_s > .020f)
        return false;
    gravity_control_t next = *state;
    next.startup_scale = fminf(1.f, next.startup_scale + dt_s / ros_ramp_seconds);
    const float delta = dt_s / ros_transition_seconds;
    next.payload_scale = next.attached ? fminf(1.f, next.payload_scale + delta)
                                      : fmaxf(0.f, next.payload_scale - delta);
    if (!gravity_compute(q, left_m, next.payload_scale, joint_ff))
        return false;
    for (int i = 0; i < 6; ++i)
        joint_ff[i] *= next.startup_scale;
    *state = next;
    return true;
}
