#ifndef FOLLOWER_GRAVITY_MODEL_H
#define FOLLOWER_GRAVITY_MODEL_H

#include <stdbool.h>

/* q is J0..J5 in URDF radians. left_m is signed J6L travel [-0.058, 0] in
 * metres; J6R is -left_m. payload_scale is a fraction in [0, 1]. Returns
 * six unclamped joint-side Nm values with the CLI base and payload gains
 * applied independently. On invalid input or a nonfinite result, returns
 * false and leaves out unchanged. */
bool gravity_compute(const float q[6], float left_m, float payload_scale, float out[6]);

#endif
