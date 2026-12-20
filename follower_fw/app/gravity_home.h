#ifndef FOLLOWER_GRAVITY_HOME_H
#define FOLLOWER_GRAVITY_HOME_H

#include <stdbool.h>
#include <stdint.h>

#define GRAVITY_HOME_AXES 6

typedef enum {
    GRAVITY_HOME_IDLE = 0,
    GRAVITY_HOME_ACTIVE,
    GRAVITY_HOME_SUCCEEDED,
    GRAVITY_HOME_TRACKING_ERROR,
    GRAVITY_HOME_TIMED_OUT,
    GRAVITY_HOME_INVALID_FEEDBACK,
} gravity_home_status_t;

typedef struct {
    float target[GRAVITY_HOME_AXES]; /* Joint radians, J0..J5. */
    float gain_scale;                /* Scale for joint-side home KP, [0, 1]. */
} gravity_home_output_t;

typedef struct {
    /* Internal, caller-owned storage; initialize via gravity_home_reset(). */
    gravity_home_status_t status;
    float start[GRAVITY_HOME_AXES];
    gravity_home_output_t command;
    uint32_t started_ms;
    uint32_t last_ms;
    uint32_t move_ms;
    uint32_t settled_ms;
    bool was_arrived;
} gravity_home_t;

extern const float gravity_home_kp[GRAVITY_HOME_AXES];
extern const float gravity_home_kd[GRAVITY_HOME_AXES];

void gravity_home_reset(gravity_home_t *home);

/* Start from IDLE at measured q (rad) if dq (rad/s) is stationary. On
 * rejection the state is unchanged. Reset only after a supported disable. */
bool gravity_home_begin(gravity_home_t *home, const float q[GRAVITY_HOME_AXES],
                        const float dq[GRAVITY_HOME_AXES], uint32_t now_ms);

/* Supply fresh feedback and monotonic milliseconds (uint32_t wrap allowed).
 * Step at begin's timestamp to get the initial zero-KP command, then on each
 * control tick. IDLE does not write out; SUCCEEDED holds zero at full KP and
 * continues monitoring tracking. Faults return the last command unchanged;
 * caller must lock-stop and arrange safe recovery. No gripper command. */
gravity_home_status_t gravity_home_step(gravity_home_t *home,
                                        const float q[GRAVITY_HOME_AXES],
                                        const float dq[GRAVITY_HOME_AXES],
                                        uint32_t now_ms, gravity_home_output_t *out);

#endif
