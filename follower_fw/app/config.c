#include "follower.h"
/* SOFTWARE ZERO captured 2026-12-16 03:24 +08:00, user-confirmed URDF pose.
 * Evidence: reports/follower_readonly_20261216_032433.json, 40 fresh disabled samples.
 * offset = -median(raw motor q)/(direction*ratio); previous offsets were zero.
 * User confirmed 2026-12-16: j0/j2 external motor:joint ratio 2:1;
 * j0 direction -1. Other directions/ratios and +/-3 rad limits remain unverified.
 * Preserve the same raw motor zero: new_offset=old_offset/(direction*ratio).
 * q_motor = direction * ratio * (q_joint - offset).
 * No motor internal-zero command was sent. CAN1 IDs1..4; CAN2 IDs5..7. */
#define GEARED_ROW(bus, id, model, v, t, ratio, direction, zero) \
    {bus, id, 0x10 + id, model, 12.5664f, v, t, ratio, direction, zero, -3.0f, 3.0f, 0.25f}
#define ROW(bus, id, model, v, t, zero) GEARED_ROW(bus, id, model, v, t, 1.0f, 1.0f, zero)
const axis_config_t axis_config[AXES] = {
    GEARED_ROW(1, 1, "DM4310", 30.0f, 10.0f, 2.0f, -1.0f, 0.1394985f),
    ROW(1, 2, "DM8009", 45.0f, 54.0f,  0.009395f),
    GEARED_ROW(1, 3, "DM4340", 10.0f, 28.0f, 2.0f, 1.0f, 0.066250f),
    ROW(1, 4, "DM4340", 10.0f, 28.0f, -0.736516f),
    ROW(2, 5, "DM4340", 10.0f, 28.0f, -0.000575f),
    ROW(2, 6, "DM4310", 30.0f, 10.0f, -0.070373f),
    ROW(2, 7, "DM4310", 30.0f, 10.0f,  0.551283f)
};
