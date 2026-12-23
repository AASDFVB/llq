#ifndef FOLLOWER_H
#define FOLLOWER_H
#include <stdbool.h>
#include <stdint.h>
#include "serial_protocol.h"
#include "gravity_control.h"
#include "local_key.h"
#include "gravity_preflight.h"
#include "gravity_home.h"
#include "gravity_gripper.h"
#define AXES 7
#define CONTROL_MS 2u
#define FEEDBACK_MS 80u
#define TARGET_MS 1000u
#define COMM_MS 1000u
#define ENABLE_MS 240u

typedef struct {
    uint8_t bus, id, master;
    const char *model;
    float pmax, vmax, tmax, ratio, direction, offset, qmin, qmax, speed;
    float kp, kd; /* MIT motor-side gains (kp: N.m/rad, kd: N.m/(rad/s)) */
} axis_config_t;
extern const axis_config_t axis_config[AXES];
typedef struct {
    float q, dq, tau, command, goal, raw_pm, raw_dq, gravity_hold_pm;
    uint32_t feedback_ms;
    uint8_t error;
    int8_t temperature;
    bool seen;
} axis_t;
typedef struct {
    bool (*can_send)(uint8_t bus, uint16_t id, const uint8_t data[8]);
    void (*can_clear)(void); /* cancel queued/active motion before disable */
    bool (*serial_send)(const uint8_t *data, uint16_t size);
    uint32_t (*can_drops)(void); /* optional: CAN frames dropped by the board queue; NULL = 0 */
} follower_io_t;
typedef struct {
    axis_t axis[AXES];
    follower_io_t io;
    sp_parser_t parser;
    uint32_t now, last_frame, last_target, last_control, last_status, enable_start, phase_start;
    uint8_t state, reason, flags, enabled, pending_mask, pending_seq, phase, last_seq;
    bool stopped, tx_fault;
    uint8_t reg_motor, reg_id, reg_seq; /* pending register read */
    uint32_t reg_deadline, reg_value;
    bool reg_ready;
    bool gravity_mode;
    bool local_enable, status_seen;
    local_key_t key;
    gravity_control_t gravity;
    gravity_home_t home;
    gravity_gripper_t gripper;
    uint8_t follow;
    uint32_t follow_start, follow_last;
    uint32_t align_settle_ms;
    float follow_target[6], follow_goal[6];
    gravity_preflight_t preflight;
    bool checking;
    bool boot_pending, boot_local;
    uint32_t boot_started;
    bool follow_releasing;
    uint32_t follow_release_ms;
    float follow_release_gain;
    bool reference_mode;
    bool reference_active;
    uint8_t reference_retry;
    bool reference_clear_sent;
    uint32_t reference_can_drops;
    /* Opt-in unsolicited status stream (reference-project style): the host
     * stops polling and reads pushed frames instead. Disabled by default. */
    bool stream_enabled;
    uint8_t stream_period_ms; /* 10..100 */
    float follow_slew;        /* rad/s, default 2.5 (reference); lower smooths sparse targets */
    uint32_t stream_last_ms;
} follower_t;
void follower_init(follower_t *f, follower_io_t io, uint32_t now);
/* Call once, directly after initialization, only in the opt-in firmware. */
void follower_request_boot_gravity(follower_t *f);
void follower_receive(follower_t *f, uint8_t byte, uint32_t now);
void follower_feedback(follower_t *f,
                       uint8_t bus,
                       uint16_t id,
                       const uint8_t *d,
                       uint8_t len,
                       uint32_t now);
void follower_tick(follower_t *f, uint32_t now);
void follower_key_sample(follower_t *f, bool pressed, uint32_t now);
void follower_transport_fault(follower_t *f);
void follower_status(const follower_t *f, uint8_t out[66]);
#endif
