#include "follower.h"
/* MIT mode + SOFTWARE ZERO (re-captured 2026-12-17 17:48 +08:00, operator-confirmed URDF pose).
 * Evidence: reports/follower_recal_20261217_174800.json (serial STATUS median, 128 frames).
 * offset = old_offset - q_measured (q_joint = raw_motor/(direction*ratio) + offset).
 * j3 was -4.3313 rad off after the CAN1-to-CAN2 rewire; re-zeroed here (bus 2).
 * User confirmed 2026-12-16: j0/j2 external motor:joint ratio 2:1;
 * j0 direction -1. Other directions/ratios and +/-3 rad limits remain unverified.
 * q_motor = direction * ratio * (q_joint - offset).
 * MIT frame: p/v/kp/kd/tau packed 16/12/12/12/12 bits; kp in [0,500] Nm/rad, kd in [0,5] Nm/(rad/s).
 * kp/kd are TEST values (operator: kp=40, kd=1.5); tau (gravity/payload FF) is 0 for now.
 * No motor internal-zero command was sent. CAN1 IDs1..3; CAN2 IDs4..7. */
#define GEARED_ROW(bus, id, model, v, t, ratio, direction, zero, kp, kd) \
    {bus, id, 0x10 + id, model, 12.5664f, v, t, ratio, direction, zero, -3.0f, 3.0f, 0.25f, kp, kd}
#define ROW(bus, id, model, v, t, zero, kp, kd) GEARED_ROW(bus, id, model, v, t, 1.0f, 1.0f, zero, kp, kd)
const axis_config_t axis_config[AXES] = {
    GEARED_ROW(1, 1, "DM4310", 30.0f, 10.0f, 2.0f, -1.0f, -0.000671f, 40.0f, 1.5f),
    ROW(1, 2, "DM8009", 45.0f, 54.0f, 0.008246f, 40.0f, 1.5f),
    GEARED_ROW(1, 3, "DM4340", 10.0f, 28.0f, 2.0f, 1.0f, -0.808901f, 40.0f, 1.5f),
    ROW(2, 4, "DM4340", 10.0f, 28.0f, 2.051543f, 40.0f, 1.5f),
    ROW(2, 5, "DM4340", 10.0f, 28.0f, -0.048128f, 40.0f, 1.5f),
    ROW(2, 6, "DM4310", 30.0f, 10.0f, 2.955841f, 40.0f, 1.5f),
    ROW(2, 7, "DM4310", 30.0f, 10.0f, 2.8987f, 40.0f, 1.5f)
};
