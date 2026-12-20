#include "follower.h"
/* MIT mode + SOFTWARE ZERO (re-captured 2026-12-17 21:42 +08:00, operator-confirmed URDF pose).
 * Evidence: reports/zero_recal_20261217_214200.json (serial STATUS median; both arms at zero pose).
 * offset = old_offset - q_measured (q_joint = raw_motor/(direction*ratio) + offset).
 * j3 was -4.3313 rad off after the CAN1-to-CAN2 rewire; re-zeroed here (bus 2).
 * User confirmed 2026-12-16: j0/j2 external motor:joint ratio 2:1;
 * j0 direction -1. Other directions/ratios and +/-3 rad limits remain unverified.
 * q_motor = direction * ratio * (q_joint - offset).
 * MIT frame: p/v/kp/kd/tau packed 16/12/12/12/12 bits; kp in [0,500] Nm/rad, kd in [0,5] Nm/(rad/s).
 * kp/kd are TEST values (operator per-axis 2026-12-17 22:00: j0=30/1.5, j1=40/2.0, j2..j5=50/1.5, j6=30/1.5); tau (gravity/payload FF) is 0 for now.
 * All seven offsets re-zeroed against the same operator-confirmed URDF zero pose.
 * No motor internal-zero command was sent. CAN1 IDs1..3; CAN2 IDs4..7. */
#define GEARED_ROW(bus, id, model, v, t, ratio, direction, zero, kp, kd) \
    {bus, id, 0x10 + id, model, 12.5664f, v, t, ratio, direction, zero, -3.0f, 3.0f, 0.25f, kp, kd}
#define ROW(bus, id, model, v, t, zero, kp, kd) GEARED_ROW(bus, id, model, v, t, 1.0f, 1.0f, zero, kp, kd)
const axis_config_t axis_config[AXES] = {
    GEARED_ROW(1, 1, "DM4310", 30.0f, 10.0f, 2.0f, -1.0f, 0.001054f, 30.0f, 1.5f),
    ROW(1, 2, "DM8009", 45.0f, 54.0f, 0.013997f, 40.0f, 2.0f),
    GEARED_ROW(1, 3, "DM4340", 10.0f, 28.0f, 2.0f, 1.0f, -0.736037f, 50.0f, 1.5f),
    ROW(2, 4, "DM4340", 10.0f, 28.0f, 2.143200f, 50.0f, 1.5f),
    ROW(2, 5, "DM4340", 10.0f, 28.0f, -0.032022f, 50.0f, 1.5f),
    ROW(2, 6, "DM4310", 30.0f, 10.0f, 3.019119f, 50.0f, 1.5f),
    ROW(2, 7, "DM4310", 30.0f, 10.0f, -3.585057f, 30.0f, 1.5f)
};

/* Old C-board PM offsets have not been reconciled with the latest ROS XOUT
 * calibration. Do not fill the PM endpoints from ROS XOUT values. */
/* Candidate bridge from the seven wireless read-only register pairs.
 * Static snapshot only: not verified over travel or power cycles. */
const gravity_calibration_t gravity_calibration = {
    .verified = false,
    .xout_minus_pm = {0.00204896927f, 0.000357627869f, -0.00821399689f,
                      0.00388073921f, 0.00101184845f, -0.00422692299f,
                      -0.0104936361f}
};
