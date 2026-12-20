#ifndef FOLLOWER_GRAVITY_PREFLIGHT_H
#define FOLLOWER_GRAVITY_PREFLIGHT_H

#include <stdbool.h>
#include <stdint.h>

#define GRAVITY_PREFLIGHT_MOTORS 7
#define GRAVITY_PREFLIGHT_QUERY_MS 40u
#define GRAVITY_PREFLIGHT_QUIET_MS 40u
#define GRAVITY_PREFLIGHT_TOTAL_MS 1500u

#define GRAVITY_PREFLIGHT_MST  0x07u
#define GRAVITY_PREFLIGHT_PMAX 0x15u
#define GRAVITY_PREFLIGHT_VMAX 0x16u
#define GRAVITY_PREFLIGHT_TMAX 0x17u
#define GRAVITY_PREFLIGHT_PM   0x50u
#define GRAVITY_PREFLIGHT_XOUT 0x51u

typedef struct {
    uint8_t bus;                 /* physical bus 1 or 2 */
    uint16_t motor_id, master_id; /* reply low nibble and standard CAN ID */
    float p_max, v_max, t_max;
} gravity_preflight_motor_t;

typedef struct {
    uint8_t motor; /* zero-based index in the configured motor array */
    uint8_t reg;
} gravity_preflight_request_t;

typedef struct {
    bool active, ready, failed;
    float shifts[GRAVITY_PREFLIGHT_MOTORS]; /* XOUT - P_M; valid only when ready */
    float pm[GRAVITY_PREFLIGHT_MOTORS];     /* second sweep; valid only when ready */

    /* Internal state; use the functions below rather than modifying it. */
    bool waiting, second_pass, quiet;
    uint8_t motor, index;
    uint32_t started_ms, sent_ms, quiet_started_ms, xout_ms;
    float xout;
    float first_pm[GRAVITY_PREFLIGHT_MOTORS];
    float first_xout[GRAVITY_PREFLIGHT_MOTORS];
    float candidate[GRAVITY_PREFLIGHT_MOTORS];
    gravity_preflight_motor_t motors[GRAVITY_PREFLIGHT_MOTORS];
} gravity_preflight_t;

/* Run only with motors disabled, supported and still. Start invalidates all
 * previous results; the motor configuration is copied. No motor I/O or
 * commissioning occurs here. Call all functions from a serialized context. */
bool gravity_preflight_begin(gravity_preflight_t *state,
                             const gravity_preflight_motor_t motors[GRAVITY_PREFLIGHT_MOTORS],
                             uint32_t now_ms);

/* Call periodically with a monotonic, wrapping millisecond clock. A true
 * result means drain old RX traffic before issuing the single returned read
 * immediately. On transmission failure, abort; never retry an in-flight read.
 * The adapter must prevent concurrent register traffic. */
bool gravity_preflight_step(gravity_preflight_t *state, uint32_t now_ms,
                            gravity_preflight_request_t *request);

/* Accepts only standard 8-byte 0x33 register replies decoded by the adapter.
 * Use the receive timestamp (same clock) and raw little-endian register bits.
 * True means this frame matched and passed validation. Unmatched/duplicate
 * frames are ignored; matching invalid values and expired queries fail the
 * run. The wire protocol has no transaction ID: quiet intervals and RX drain
 * are required, and a late identical response within an open query's window
 * cannot be distinguished from a new one. */
bool gravity_preflight_feed(gravity_preflight_t *state, uint32_t now_ms,
                            uint8_t bus, uint16_t master_id, uint16_t motor_id,
                            uint8_t reg, uint32_t raw);

/* Invalidate all results and latch failure. Begin to start another run. */
void gravity_preflight_abort(gravity_preflight_t *state);

#endif
