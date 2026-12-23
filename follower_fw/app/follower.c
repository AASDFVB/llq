#include "follower.h"
#include "gravity_ros_config.h"
#include <math.h>
#include <string.h>
static bool fresh(const follower_t *f, int i)
{
    return f->axis[i].seen && f->now - f->axis[i].feedback_ms <= FEEDBACK_MS;
}
static bool valid_config(int i)
{
    const axis_config_t*c = &axis_config[i];
    return isfinite(c->pmax)&&c->pmax > 0&&isfinite(c->vmax)&&c->vmax > 0&&isfinite(c->tmax)&&
           c->tmax > 0&&isfinite(c->qmin)&&isfinite(c->qmax)&&isfinite(c->speed)&&
           isfinite(c->ratio)&&c->ratio > 0 && fabsf(c->direction) == 1 && isfinite(c->offset)&&
           isfinite(c->kp)&&c->kp >= 0&&c->kp <= 500&&isfinite(c->kd)&&c->kd >= 0&&c->kd <= 5&&
           c->speed > 0 && c->speed * c->ratio <= c->vmax && c->qmin < c->qmax;
}
static bool position_valid(const follower_t *f, int i)
{
    const axis_t *a=&f->axis[i];
    if (f->gravity_mode) {
        float q,dq;
        return i == 6 ? gravity_left_position(a->raw_pm,&q) :
               gravity_joint_feedback(i,a->raw_pm,a->raw_dq,&q,&dq);
    }
    return isfinite(a->q) && a->q>=axis_config[i].qmin && a->q<=axis_config[i].qmax;
}
static uint32_t mit_q(float x, float lo, float hi, unsigned bits)
{
    if (!isfinite(x))
    {
        x = 0;
    }
    if (x < lo)
    {
        x = lo;
    }
    if (x > hi)
    {
        x = hi;
    }
    return (uint32_t)((x - lo) / (hi - lo) * (float)((1u << bits) - 1));
}
static void mit_pack(uint8_t*d, float p, float v, float kp, float kd, float tau, const axis_config_t*c)
{
    uint32_t a = mit_q(p, -c->pmax, c->pmax, 16);
    uint32_t b = mit_q(v, -c->vmax, c->vmax, 12);
    uint32_t k = mit_q(kp, 0.0f, 500.0f, 12);
    uint32_t dd = mit_q(kd, 0.0f, 5.0f, 12);
    uint32_t e = mit_q(tau, -c->tmax, c->tmax, 12);
    d[0] = (uint8_t)(a >> 8); d[1] = (uint8_t)a;
    d[2] = (uint8_t)(b >> 4); d[3] = (uint8_t)((b << 4) | (k >> 8));
    d[4] = (uint8_t)k;
    d[5] = (uint8_t)(dd >> 4); d[6] = (uint8_t)((dd << 4) | (e >> 8));
    d[7] = (uint8_t)e;
}
static bool send_can(follower_t*f, int i, const uint8_t*d)
{
    const axis_config_t*c = &axis_config[i];
    bool ok = f->io.can_send(c->bus, c->id, d);
    if (!ok)
    {
        if (f->reference_mode) {
            ++f->reference_can_drops;
            return true;
        }
        f->tx_fault = true;
    }
    return ok;
}
static void special(follower_t*f, uint8_t mask, uint8_t code)
{
    uint8_t d[8];
    memset(d, 255, 8);
    d[7] = code;
    for (int i = 0; i < AXES; i++)
    {
        if (mask & (1u << i))
        {
            send_can(f, i, d);
        }
    }
}
static void reply(follower_t*f, uint8_t cmd, uint8_t seq, uint8_t err)
{
    uint8_t b[8], p[2] = {
        cmd, err
    };
    sp_build(b, err?RSP_NACK:RSP_ACK, seq, p, 2);
    if (!f->io.serial_send(b, 8))
    {
        f->tx_fault = true;
    }
}
static void register_reply(follower_t*f, uint8_t motor, uint8_t reg, uint32_t value)
{
    uint8_t b[12], p[6];
    p[0] = motor; p[1] = reg;
    p[2] = (uint8_t)value; p[3] = (uint8_t)(value >> 8);
    p[4] = (uint8_t)(value >> 16); p[5] = (uint8_t)(value >> 24);
    sp_build(b, RSP_REGISTER, f->reg_seq, p, 6);
    if (!f->io.serial_send(b, 12))
    {
        f->tx_fault = true;
    }
}
static void disable(follower_t*f, uint8_t mask)
{
    f->reference_mode=false;
    f->boot_pending=false;
    f->boot_local=false;
    f->follow=0;
    f->follow_releasing=false;
    if (f->gripper.command.status!=GRAVITY_GRIPPER_FAULT) gravity_gripper_reset(&f->gripper);
    if (f->home.status==GRAVITY_HOME_ACTIVE || f->home.status==GRAVITY_HOME_SUCCEEDED)
        gravity_home_reset(&f->home);
    if (f->checking) {
        gravity_preflight_abort(&f->preflight);
        f->checking=false;
    }
    gravity_bridge_clear();
    if (f->gravity_mode)
    {
        mask = 0x7f; /* Gravity mode requires the complete chain. */
        f->gravity_mode = false;
        gravity_control_reset(&f->gravity);
    }
    f->io.can_clear();
    special(f, mask, 0xfd);
    f->enabled &= (uint8_t) ~mask;
}
static void cancel_enable(follower_t*f)
{
    if (f->phase)
    {
        if (!f->local_enable)
            reply(f, f->gravity_mode ? CMD_ENABLE_GRAVITY : CMD_ENABLE, f->pending_seq, SP_ERR_STATE);
        f->local_enable = false;
        f->phase = 0;
        f->pending_mask = 0;
    }
}
static void stop(follower_t*f, uint8_t reason)
{
    const bool gravity = f->gravity_mode;
    cancel_enable(f);
    if (!f->stopped)
    {
        f->io.can_clear();
        f->stopped = true;
        f->state = 3;
        f->reason = reason;
        for (int i = 0; i < AXES; i++)
        {
            f->axis[i].command = f->axis[i].q;
            f->axis[i].goal = f->axis[i].q;
        }
    }
    bool hold = f->enabled != 0;
    for (int i = 0; i < AXES; i++)
    {
        if (f->enabled & (1u << i))
        {
            hold = hold&&fresh(f, i)&&f->axis[i].error == 1;
        }
    }
    if (!hold || gravity)
    {
        disable(f, 0x7f);
    }
}
void follower_transport_fault(follower_t*f)
{
    if (f->reference_mode) {
        ++f->reference_can_drops;
        return;
    }
    if (f->tx_fault && f->stopped && !f->enabled && !f->phase)
    {
        return;
    }
    f->tx_fault = true;
    stop(f, 4);
    if (f->enabled) disable(f, 0x7f);
}
void follower_init(follower_t*f, follower_io_t io, uint32_t now)
{
    gravity_bridge_clear();
    memset(f, 0, sizeof(*f));
    f->io = io;
    f->now = f->last_control = f->last_frame = f->last_target = now;
    f->stream_period_ms = 20u; /* 50 Hz when enabled; stream itself stays off */
    f->follow_slew = 2.5f;     /* reference firmware default; override via 0x1A */
    sp_reset(&f->parser); /* Explicit disable; never enable on boot. */ special(f, 0x7f, 0xfd);
}

void follower_request_boot_gravity(follower_t *f)
{
    f->reference_mode=true;
    f->gravity_mode=true;
    f->boot_local=true;
    gravity_bridge_install_configured();
    f->boot_pending=true;
    f->boot_started=f->now;
}

static void begin_enable(follower_t *f, bool gravity, uint8_t seq, bool local)
{
    gravity_gripper_reset(&f->gripper);
    gravity_home_reset(&f->home);
    gravity_control_reset(&f->gravity);
    f->gravity_mode = gravity;
    f->local_enable = local;
    f->pending_mask = 0x7f;
    f->pending_seq = seq;
    f->phase = 1;
    f->enable_start = f->phase_start = f->now;
    if (!gravity) f->last_frame = f->now;
    for (int i = 0; i < AXES; ++i) f->axis[i].seen = false;
    special(f, 0x7f, 0xfd);
}

static bool start_preflight(follower_t *f, uint32_t now)
{
    gravity_preflight_motor_t motors[AXES];
    for (int i = 0; i < AXES; ++i)
    {
        const axis_config_t *c=&axis_config[i];
        if (!valid_config(i) || !fresh(f,i) || f->axis[i].error != 0 ||
            !isfinite(f->axis[i].raw_dq) || fabsf(f->axis[i].raw_dq) > .05f) return false;
        motors[i]=(gravity_preflight_motor_t){c->bus,c->id,c->master,c->pmax,c->vmax,c->tmax};
    }
    gravity_bridge_clear();
    f->checking=gravity_preflight_begin(&f->preflight,motors,now);
    if (!f->checking) stop(f,4);
    return f->checking;
}

void follower_key_sample(follower_t *f, bool pressed, uint32_t now)
{
    if (f->reference_mode) return;
    if (!local_key_update(&f->key, pressed, now)) return;
    f->now = now;
    if (f->boot_pending || f->checking || (f->gravity_mode && (f->enabled || f->phase))) {
        stop(f, 1);
        return;
    }
    if (f->stopped || f->phase || f->enabled || f->reg_id || f->tx_fault ||
        !f->status_seen || now-f->last_frame >= COMM_MS) return;
    start_preflight(f,now);
}

static bool host_required(const follower_t *f)
{
    return !f->boot_local || f->follow || f->gravity.attached || f->gravity.payload_scale>0.f ||
        f->home.status!=GRAVITY_HOME_IDLE || f->gripper.command.status!=GRAVITY_GRIPPER_IDLE;
}

/* Only an empty, locally authorized session can fall back. Keep the last
 * validated setpoint while fading out position gains, never an old goal. */
static bool release_follow(follower_t *f, uint32_t now)
{
    if (!f->boot_local || !f->gravity_mode || !f->follow || f->enabled!=0x7f ||
        f->tx_fault || f->gravity.attached || f->gravity.payload_scale!=0.f ||
        f->home.status!=GRAVITY_HOME_IDLE || f->gripper.command.status!=GRAVITY_GRIPPER_IDLE)
        return false;
    const float s=fminf(1.f,(now-f->follow_start)/500.f);
    f->follow_release_gain=f->follow==1 ? 0.f : s*s*(3.f-2.f*s);
    f->follow_release_ms=now;
    f->follow_releasing=f->follow_release_gain>0.f;
    f->follow=0;
    return true;
}
static void status_send(follower_t*f, uint8_t seq)
{
    uint8_t p[66], b[72];
    follower_status(f, p);
    sp_build(b, RSP_STATUS, seq, p, 66);
    if (!f->io.serial_send(b, 72))
    {
        f->tx_fault = true;
    }
}
static float wrap_pi(float a)
{
    const float two_pi=6.28318530718f;
    while (a>3.14159265359f) a-=two_pi;
    while (a<=-3.14159265359f) a+=two_pi;
    return a;
}

static void handle(follower_t*f)
{
    uint8_t cmd = sp_frame_cmd(&f->parser), seq = sp_frame_seq(&f->parser),
            n = sp_frame_len(&f->parser);
    const uint8_t*p = sp_frame_payload(&f->parser);
    uint8_t err = 0;
    f->last_seq = seq;
    if (cmd == CMD_GET_STATUS)
    {
        if (n)
        {
            err = 1;
        }
        else
        {
            f->last_frame = f->now;
            f->status_seen = true;
            status_send(f, seq);
        }
        reply(f, cmd, seq, err);
        return;
    }
    if (cmd == CMD_GET_GRAVITY)
    {
        if (n) { reply(f, cmd, seq, SP_ERR_BAD_LEN); return; }
        uint8_t data[11], frame[17];
        data[0] = gravity_bridge_ready();
        const uint8_t arm = f->reference_mode ? 0x3f : 0x7f;
        data[1] = f->gravity_mode && (f->enabled & arm) == arm && !f->stopped;
        data[2] = f->gravity.attached;
        sp_put_f32(data + 3, f->gravity.startup_scale);
        sp_put_f32(data + 7, f->gravity.payload_scale);
        if (!f->io.serial_send(frame, (uint16_t)sp_build(frame, RSP_GRAVITY, seq, data, sizeof(data))))
            f->tx_fault = true;
        f->last_frame = f->now;
        f->status_seen = true;
        reply(f, cmd, seq, SP_OK);
        return;
    }
    if (cmd == CMD_GET_FOLLOW) {
        if (n) { reply(f,cmd,seq,SP_ERR_BAD_LEN); return; }
        uint8_t frame[7];
        if (!f->io.serial_send(frame,(uint16_t)sp_build(frame,RSP_FOLLOW,seq,&f->follow,1))) f->tx_fault=true;
        reply(f,cmd,seq,SP_OK); return;
    }
    if (cmd == CMD_FOLLOW_STOP) {
        if (n) { reply(f,cmd,seq,SP_ERR_BAD_LEN); return; }
        if (f->reference_mode) {
            f->follow=0;
            f->follow_releasing=false;
            reply(f,cmd,seq,SP_OK);
            return;
        }
        if (!f->follow && !f->follow_releasing) { reply(f,cmd,seq,SP_ERR_STATE); return; }
        stop(f,1);
        reply(f,cmd,seq,SP_OK); return;
    }
    if (cmd == CMD_GET_GRIPPER) {
        if (n) { reply(f,cmd,seq,SP_ERR_BAD_LEN); return; }
        uint8_t data[3]={f->gripper.command.status,f->gripper.command.action,f->gripper.command.fault}, frame[9];
        if (!f->io.serial_send(frame,(uint16_t)sp_build(frame,RSP_GRIPPER,seq,data,3))) f->tx_fault=true;
        reply(f,cmd,seq,SP_OK); return;
    }
    if (cmd == CMD_SET_FOLLOW_SLEW) {
        float slew;
        if (n != 4) { reply(f, cmd, seq, SP_ERR_BAD_LEN); return; }
        memcpy(&slew, p, 4);
        if (!isfinite(slew) || slew < 0.1f || slew > 2.5f) {
            reply(f, cmd, seq, SP_ERR_BAD_PAYLOAD);
            return;
        }
        f->follow_slew = slew;
        reply(f, cmd, seq, SP_OK);
        return;
    }
    if (cmd == CMD_SET_STREAM) {
        if (n != 2 || p[0] > 1 || (p[0] && (p[1] < 10 || p[1] > 100))) {
            reply(f, cmd, seq, n == 2 ? SP_ERR_BAD_PAYLOAD : SP_ERR_BAD_LEN);
            return;
        }
        f->stream_enabled = p[0] != 0;
        if (p[0]) { f->stream_period_ms = p[1]; f->stream_last_ms = f->now; }
        reply(f, cmd, seq, SP_OK);
        return;
    }
    if (cmd == CMD_GET_DIAG) {
        if (n) { reply(f,cmd,seq,SP_ERR_BAD_LEN); return; }
        /* Read-only counters: board queue drops + reference-path send drops. */
        const uint32_t queued = f->io.can_drops ? f->io.can_drops() : 0u;
        const uint32_t sent = f->reference_can_drops;
        uint8_t data[8] = {
            (uint8_t)queued, (uint8_t)(queued >> 8), (uint8_t)(queued >> 16), (uint8_t)(queued >> 24),
            (uint8_t)sent, (uint8_t)(sent >> 8), (uint8_t)(sent >> 16), (uint8_t)(sent >> 24)
        }, frame[14];
        if (!f->io.serial_send(frame,(uint16_t)sp_build(frame,RSP_INFO,seq,data,8))) f->tx_fault=true;
        reply(f,cmd,seq,SP_OK);
        return;
    }
    if (cmd == CMD_GET_HOME) {
        if (n) { reply(f,cmd,seq,SP_ERR_BAD_LEN); return; }
        uint8_t data[3]={(uint8_t)f->home.status,f->enabled==0x7f,f->reason}, frame[9];
        if (!f->io.serial_send(frame,(uint16_t)sp_build(frame,RSP_HOME,seq,data,3))) f->tx_fault=true;
        reply(f,cmd,seq,SP_OK);
        return;
    }
    if (cmd == CMD_GET_ROS_POSITION)
    {
        if (n) { reply(f, cmd, seq, SP_ERR_BAD_LEN); return; }
        /* Explicit diagnostic reply: never interpret candidate coordinates
         * as commissioned feedback or use this query to authorize motion. */
        uint8_t data[30] = {0}, frame[36];
        data[0] = gravity_bridge_ready();
        for (int i=0; i<AXES; ++i) {
            float q=0.f;
            if (fresh(f,i) && gravity_preview_position(i,f->axis[i].raw_pm,&q)) {
                data[1] |= 1u<<i;
                sp_put_f32(data+2+4*i,q);
            }
        }
        if (!f->io.serial_send(frame, (uint16_t)sp_build(frame,RSP_ROS_POSITION,seq,data,sizeof(data))))
            f->tx_fault=true;
        reply(f,cmd,seq,SP_OK);
        return;
    }
    if (cmd == CMD_READ_REGISTER)
    {
        if (f->checking || f->reg_id || (f->gravity_mode && f->phase)) {
            reply(f,cmd,seq,SP_ERR_STATE); return;
        }
        uint8_t motor = n?p[0]:0, reg = n > 1?p[1]:0;
        int bus = 0;
        if (n != 2)
        {
            err = 1;
        }
        else if (motor < 1||motor > AXES)
        {
            err = 2;
        }
        else
        {
            for (int i = 0; i < AXES; i++)
            {
                if (axis_config[i].id == motor)
                {
                    bus = axis_config[i].bus;
                }
            }
            if (!bus)
            {
                err = 2;
            }
            else
            {
                uint8_t d[8] = {
                    motor, 0, 0x33, reg, 0, 0, 0, 0
                };
                if (!f->io.can_send((uint8_t)bus, 0x7ff, d))
                {
                    err = 4;
                }
                else
                {
                    f->reg_motor = motor; f->reg_id = reg; f->reg_seq = seq;
                    f->reg_deadline = f->now + 60u; f->reg_ready = false;
                    f->last_frame = f->now;
                    return; /* async: RSP_REGISTER sent from follower_tick when reply arrives */
                }
            }
        }
        reply(f, cmd, seq, err);
        return;
    }
    if (cmd == CMD_ESTOP)
    {
        if (f->reference_mode) {
            reply(f, cmd, seq, 3);
            return;
        }
        if (n)
        {
            err = 1;
        }
        else
        {
            f->last_frame = f->now;
            stop(f, 1);
        }
        reply(f, cmd, seq, err);
        return;
    }
    if (cmd == CMD_DISABLE)
    {
        if (n > 1 || (n && (!p[0] || (p[0] & 0x80))))
        {
            err = n > 1?1:2;
        }
        else
        {
            cancel_enable(f);
            disable(f, n?p[0]:0x7f);
            if (!f->stopped)
            {
                f->state = f->enabled?1:0;
            }
            f->last_frame = f->now;
        }
        reply(f, cmd, seq, err);
        return;
    }
    if (cmd == CMD_RESET_STOP)
    {
        if (n)
        {
            err = 1;
        }
        else
        {
            cancel_enable(f);
            f->tx_fault = false;
            disable(f, 0x7f);
            if (f->tx_fault)
            {
                reply(f, cmd, seq, 4);
                return;
            }
            f->stopped = false;
            f->state = f->reason = f->flags = 0;
            f->tx_fault = false;
            f->last_frame = f->last_target = f->now;
            for (int i = 0; i < AXES; i++)
            {
                f->axis[i].goal = f->axis[i].command = f->axis[i].q;
            }
        }
        reply(f, cmd, seq, err);
        return;
    }
    if (f->stopped || f->phase || f->checking || f->boot_pending)
    {
        reply(f, cmd, seq, 4);
        return;
    }
    if (f->follow_releasing && (cmd==CMD_FOLLOW_START || cmd==CMD_FOLLOW_ALIGN ||
        cmd==CMD_GRIPPER || cmd==CMD_GRAVITY_HOME || cmd==CMD_SET_PAYLOAD)) {
        reply(f,cmd,seq,SP_ERR_STATE);
        return;
    }
    if (f->boot_local && (cmd==CMD_FOLLOW_START || cmd==CMD_FOLLOW_ALIGN ||
        cmd==CMD_GRIPPER || cmd==CMD_GRAVITY_HOME || cmd==CMD_SET_PAYLOAD) &&
        (!f->status_seen || f->now-f->last_frame>=COMM_MS)) {
        reply(f,cmd,seq,SP_ERR_STATE);
        return;
    }
    if (cmd == CMD_ENABLE || cmd == CMD_ENABLE_GRAVITY)
    {
        if (f->reference_mode) {
            reply(f,cmd,seq,3);
            return;
        }
        uint8_t mask = n?p[0]:0x7f;
        if (n > 1)
        {
            err = 1;
        }
        else if (mask != 0x7f)
        {
            err = 2;
        }
        else if (f->enabled || f->reg_id || f->tx_fault ||
                  cmd == CMD_ENABLE_GRAVITY)
        {
            err = 4;
        }
        else
        {
            for (int i = 0; i < AXES; i++)
            {
                if ((mask & (1u << i))&&!valid_config(i))
                {
                    err = 2;
                }
            }
            if (!err)
            {                                                                                                                                                                               /* FC in MIT address space, no unanchored MIT target. */
                begin_enable(f, cmd == CMD_ENABLE_GRAVITY, seq, false);
                return;
            }
        }
    }
    else if (f->reference_mode && cmd == CMD_FOLLOW_TARGET) {
        float q[6], goals[6];
        if (n!=24) err=SP_ERR_BAD_LEN;
        else if (!f->gravity_mode || (f->enabled & 0x3f)!=0x3f || !gravity_bridge_ready() ||
                 f->home.status!=GRAVITY_HOME_IDLE ||
                 (f->follow!=0 && f->follow!=2)) err=SP_ERR_STATE;
        else {
            const bool gap=f->follow==0 ||
                (uint32_t)(f->now-f->follow_last)>300u;
            for (int i=0;i<6 && !err;++i) {
                float dq; axis_t *a=&f->axis[i];
                if (!fresh(f,i) || a->error!=1 ||
                    !gravity_reference_joint_feedback(i,a->raw_pm,a->raw_dq,&q[i],&dq)) {
                    err=SP_ERR_STATE;
                    break;
                }
                const float target=sp_get_f32(p+4*i);
                /* Follow targets are accepted within +-2*pi. The per-axis ROS
                 * range (ros_qmin/ros_qmax) is no longer enforced here; the
                 * reference board has no soft limit, so the envelope must be
                 * kept clear by the operator. */
                if (!isfinite(target) || fabsf(target)>6.2831853f) {
                    err=SP_ERR_BAD_PAYLOAD;
                    break;
                }
                if (gap) f->follow_target[i]=q[i];
                goals[i]=f->follow_target[i]+wrap_pi(target-f->follow_target[i]);
            }
            if (!err) {
                if (gap) { f->follow_start=f->now; f->align_settle_ms=0; }
                memcpy(f->follow_goal,goals,sizeof(goals));
                f->follow=2;
                f->follow_releasing=false;
                f->follow_last=f->now;
            }
        }
    }
    else if (cmd == CMD_FOLLOW_START || cmd == CMD_FOLLOW_TARGET || cmd == CMD_FOLLOW_ALIGN) {
        const bool start=cmd==CMD_FOLLOW_START;
        const bool align=cmd==CMD_FOLLOW_ALIGN;
        if (f->reference_mode) {
            reply(f,cmd,seq,3);
            return;
        }
        float q[6], goals[6];
        if (n!=(start?0:24)) err=SP_ERR_BAD_LEN;
        else if (!f->gravity_mode || f->enabled!=0x7f || f->tx_fault || !gravity_bridge_ready() ||
                 f->gravity.startup_scale<1.f || f->gravity.attached || f->gravity.payload_scale>0.f ||
                 f->home.status!=GRAVITY_HOME_IDLE || ((start || align) ? f->follow!=0 : f->follow==0) ||
                 (f->gripper.command.status!=GRAVITY_GRIPPER_IDLE &&
                  f->gripper.command.status!=GRAVITY_GRIPPER_HOLDING)) err=SP_ERR_STATE;
        else {
            for (int i=0;i<6 && !err;++i) {
                float dq, pm, kp, kd, tau;
                const axis_t *a=&f->axis[i];
                const bool ref=f->reference_mode;
                const bool feedback_ok=ref ? gravity_reference_joint_feedback(i,a->raw_pm,a->raw_dq,&q[i],&dq) :
                    gravity_joint_feedback(i,a->raw_pm,a->raw_dq,&q[i],&dq);
                if (!fresh(f,i) || a->error!=1 || !feedback_ok ||
                    ((start || align || f->follow==1) && fabsf(dq)>.05f)) { err=SP_ERR_STATE; break; }
                goals[i]=start?q[i]:sp_get_f32(p+4*i);
                if (!isfinite(goals[i]) ||
                    (ref ? false : !gravity_home_motor_command(i,a->raw_pm,a->raw_dq,goals[i],0.f,0.f,&pm,&kp,&kd,&tau)) ||
                    (ref ? ((start || align || f->follow==1 || f->follow==3) &&
                            fabsf(goals[i]-q[i])>(align || f->follow==3 ?.25f:.03f)) :
                           fabsf(goals[i]-q[i])>(align || f->follow==3 ?.25f:(start || f->follow==1)?.03f:.12f)) ||
                    (f->follow==3 && goals[i]!=f->follow_goal[i]) ||
                    (!start && f->follow==2 && fabsf(goals[i]-f->follow_goal[i])>.05f)) err=SP_ERR_BAD_PAYLOAD;
            }
            if (!fresh(f,6) || f->axis[6].error!=1 || !position_valid(f,6)) err=SP_ERR_STATE;
            if (!err) {
                if (start || align || f->follow==1) memcpy(f->follow_target,q,sizeof(q));
                if (align || (!start && f->follow==1)) {
                    f->follow_start=f->now;
                    f->align_settle_ms=0;
                }
                memcpy(f->follow_goal,goals,sizeof(goals));
                f->follow=start?1:align || f->follow==3?3:2;
                f->follow_last=f->now;
            }
        }
    }
    else if (cmd == CMD_GRIPPER) {
        if (!n || (p[0]==GRAVITY_GRIPPER_GRIP?n!=5:n!=1)) err=SP_ERR_BAD_LEN;
        else if (p[0]<GRAVITY_GRIPPER_OPEN || p[0]>GRAVITY_GRIPPER_GRIP) err=SP_ERR_BAD_PAYLOAD;
        else if (!f->gravity_mode || f->enabled!=0x7f || f->tx_fault || f->gravity.startup_scale<1.f ||
                 f->gravity.attached || f->gravity.payload_scale>0.f ||
                 (!f->reference_mode && f->follow) || f->home.status==GRAVITY_HOME_ACTIVE) err=SP_ERR_STATE;
        else {
            float shift;
            bool ok=gravity_gripper_shift(&shift);
            for(int i=0;i<AXES;++i) {
                bool axis_ok=fresh(f,i) && f->axis[i].error==1;
                if (!f->reference_mode)
                    axis_ok=axis_ok && position_valid(f,i) && fabsf(f->axis[i].raw_dq)<=.05f;
                ok=ok && axis_ok;
            }
            if (ok) {
                gravity_gripper_config_t cfg={ros_gripper_open_xout,ros_gripper_closed_xout,shift,FEEDBACK_MS};
                axis_t *a=&f->axis[6];
                gravity_gripper_feedback_t fb={true,a->feedback_ms,a->raw_pm,a->raw_dq,a->tau};
                ok=gravity_gripper_start(&f->gripper,&cfg,p[0],p[0]==GRAVITY_GRIPPER_GRIP?sp_get_f32(p+1):0.f,&fb,f->now);
            }
            if(!ok) err=SP_ERR_STATE; else f->last_frame=f->now;
        }
    }
    else if (cmd == CMD_GRAVITY_HOME)
    {
        if (f->reference_mode) {
            reply(f,cmd,seq,3);
            return;
        }
        float q[6], dq[6];
        if (n) err=SP_ERR_BAD_LEN;
        else if (!f->gravity_mode || f->enabled!=0x7f || f->tx_fault ||
                 f->home.status!=GRAVITY_HOME_IDLE || f->follow ||
                 f->gripper.command.status==GRAVITY_GRIPPER_MOVING || f->gripper.command.status==GRAVITY_GRIPPER_SETTLING ||
                 f->gravity.startup_scale<1.f || f->gravity.attached ||
                 f->gravity.payload_scale>0.f) err=SP_ERR_STATE;
        else {
            for (int i=0;i<AXES;++i) {
                if (!fresh(f,i) || f->axis[i].error!=1 || !position_valid(f,i)) err=SP_ERR_STATE;
                if (i<6 && !gravity_joint_feedback(i,f->axis[i].raw_pm,f->axis[i].raw_dq,&q[i],&dq[i])) err=SP_ERR_STATE;
            }
            if (!err && !gravity_home_begin(&f->home,q,dq,f->now)) err=SP_ERR_STATE;
            if (!err) f->last_frame=f->now;
        }
    }
    else if (cmd == CMD_SET_PAYLOAD)
    {
        if (n != 1) err = SP_ERR_BAD_LEN;
        else if (p[0] > 1) err = SP_ERR_BAD_PAYLOAD;
        else if (!f->gravity_mode || f->enabled != 0x7f || f->tx_fault ||
                 f->home.status==GRAVITY_HOME_ACTIVE || (!f->reference_mode && f->follow) ||
                 (p[0] && (f->gripper.command.status!=GRAVITY_GRIPPER_HOLDING || f->gripper.command.action!=GRAVITY_GRIPPER_GRIP ||
                            fabsf(f->axis[6].raw_pm-f->gripper.command.target_rad)>.2f)) ||
                 f->gravity.startup_scale < 1.f) err = SP_ERR_STATE;
        else
        {
            for (int i = 0; i < AXES; ++i) {
                bool axis_ok=fresh(f, i) && f->axis[i].error == 1;
                if (!f->reference_mode)
                    axis_ok=axis_ok && isfinite(f->axis[i].dq) && fabsf(f->axis[i].dq) <= .05f &&
                        position_valid(f,i);
                if (!axis_ok) err = SP_ERR_STATE;
            }
            if (!err)
            {
                f->gravity.attached = p[0] != 0;
                f->last_frame = f->now;
            }
        }
    }
    else if (cmd == CMD_SET_TARGET)
    {
        float q[AXES];
        if (n != 29)
        {
            err = 1;
        }
        else if (p[0] != 0)
        {
            err = 2;
        }
        else if (f->gravity_mode || !f->enabled || (f->state != 1&&f->state != 2))
        {
            err = 4;
        }
        else
        {
            for (int i = 0; i < AXES; i++)
            {
                q[i] = sp_get_f32(p + 1 + i * 4);
                const axis_config_t*c = &axis_config[i];
                float motor = c->direction * c->ratio * (q[i] - c->offset);
                if (!isfinite(q[i])||q[i] < c->qmin||q[i] > c->qmax||fabsf(motor) > c->pmax)
                {
                    err = 2;
                }
            }
            if (!err)
            {
                for (int i = 0; i < AXES; i++)
                {
                    if (f->enabled & (1u << i))
                    {
                        f->axis[i].goal = q[i];
                    }
                }
                f->state = 2;
                f->last_target = f->last_frame = f->now;
            }
        }
    }
    else
    {
        err = 3;
    }
    reply(f, cmd, seq, err);
}
void follower_receive(follower_t*f, uint8_t b, uint32_t now)
{
    f->now = now;
    if (sp_feed(&f->parser, b))
    {
        handle(f);
    }
}
void follower_feedback(follower_t*f,
                       uint8_t bus,
                       uint16_t id,
                       const uint8_t*d,
                       uint8_t n,
                       uint32_t now)
{
    if (n != 8)
    {
        return;
    }
    if (f->checking && d[2]==0x33 && d[1]==0 && (d[0]>>4)==0 &&
        (d[3]==0x07 || d[3]==0x15 || d[3]==0x16 || d[3]==0x17 ||
         d[3]==0x50 || d[3]==0x51)) {
        const uint32_t value=(uint32_t)d[4]|((uint32_t)d[5]<<8)|
            ((uint32_t)d[6]<<16)|((uint32_t)d[7]<<24);
        gravity_preflight_feed(&f->preflight,now,bus,id,d[0]&15,d[3],value);
        return;
    }
    if (f->reg_id != 0&&id == 0x10u + f->reg_motor&&d[2] == 0x33&&d[3] == f->reg_id&&(d[0] & 15) == f->reg_motor&&!f->reg_ready)
    {
        f->reg_value = (uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
        f->reg_ready = true;
        return;
    }
    for (int i = 0; i < AXES; i++)
    {
        const axis_config_t*c = &axis_config[i];
        if (c->bus != bus||c->master != id||(d[0] & 15) != c->id)
        {
            continue;
        }
        axis_t*a = &f->axis[i];
        float mp = ((float)((d[1] << 8) | d[2]) / 65535.0f * 2 - 1) * c->pmax;
        float mv = ((float)((d[3] << 4) | (d[4] >> 4)) / 4095.0f * 2 - 1) * c->vmax;
        float mt = ((float)(((d[4] & 15) << 8) | d[5]) / 4095.0f * 2 - 1) * c->tmax;
        a->raw_pm = mp;
        a->raw_dq = mv;
        a->q = mp / (c->direction * c->ratio) + c->offset;
        a->dq = mv / (c->direction * c->ratio);
        a->tau = mt * c->direction * c->ratio;
        a->error = d[0] >> 4;
        a->temperature = (int8_t)fminf(127, fmaxf(d[6], d[7]));
        a->feedback_ms = now;
        a->seen = true;
    }
}

static bool reference_fresh(const follower_t *f, int i)
{
    const axis_t *a=&f->axis[i];
    return a->seen && a->error==1 && f->now-a->feedback_ms<=100u &&
           isfinite(a->raw_pm) && isfinite(a->raw_dq);
}

/* igh6_jxb-style local gravity path:
 * - clear errors at 100 ms, start polling at 200 ms and retry enable forever;
 * - feedback loss or a missing enabled axis removes FF/PD but never disables;
 * - recovered feedback restarts the 4 s gravity ramp;
 * - teleop target loss drops position control after 300 ms, not gravity. */
static void reference_tick(follower_t *f, uint32_t now, uint32_t elapsed)
{
    if (f->boot_pending) {
        const uint32_t age=now-f->boot_started;
        if (!f->reference_clear_sent && age>=100u) {
            special(f,0x7f,0xfb);
            f->reference_clear_sent=true;
        }
        if (age<200u) return;
        f->boot_pending=false;
        f->phase=0;
        f->reference_active=false;
        f->gravity.attached=false;
        gravity_control_reset(&f->gravity);
    }
    f->tx_fault=false;
    f->stopped=false;
    f->reason=0;
    if (f->follow && now-f->follow_last>=300u) {
        f->follow=0;
        f->follow_releasing=false;
    }

    bool ready=true;
    float q[6], dq[6];
    for (int i=0;i<6;++i) {
        if (!reference_fresh(f,i) ||
            !gravity_reference_joint_feedback(i,f->axis[i].raw_pm,
                f->axis[i].raw_dq,&q[i],&dq[i])) {
            ready=false;
            break;
        }
    }
    if (!ready) {
        f->reference_active=false;
        f->follow_releasing=false;
        f->gravity.attached=false;
        gravity_control_reset(&f->gravity);
    } else if (!f->reference_active) {
        gravity_control_reset(&f->gravity);
        f->gravity.attached=false;
        f->reference_active=true;
        for (int i=0;i<AXES;++i) f->axis[i].gravity_hold_pm=f->axis[i].raw_pm;
    }

    float joint_ff[6]={0};
    float targets[AXES], kp[AXES]={0}, kd[AXES]={0}, tau[AXES]={0};
    for (int i=0;i<AXES;++i)
        targets[i]=isfinite(f->axis[i].raw_pm) ? f->axis[i].raw_pm : 0.f;
    if (ready && f->reference_active && f->gravity_mode) {
        float left=0.f;
        if (reference_fresh(f,6))
            (void)gravity_reference_left_position(f->axis[6].raw_pm,&left);
        bool ok=gravity_control_step(&f->gravity,q,left,elapsed*.001f,joint_ff);
        if (!ok) {
            ready=false;
            f->reference_active=false;
            gravity_control_reset(&f->gravity);
        } else {
            const bool following=(f->follow==2);
            const float s=fminf(1.f,(now-f->follow_start)/500.f);
            for (int i=0;i<6 && ok;++i) {
                axis_t *a=&f->axis[i];
                if (following) {
                    const float step=f->follow_slew*elapsed*.001f;
                    f->follow_target[i]+=fmaxf(-step,fminf(step,
                        f->follow_goal[i]-f->follow_target[i]));
                    ok=gravity_reference_follow_command(i,a->raw_pm,a->raw_dq,
                        f->follow_target[i],joint_ff[i],s*s*(3.f-2.f*s),
                        &targets[i],&kp[i],&kd[i],&tau[i]);
                } else {
                    ok=gravity_reference_gravity_command(i,a->raw_pm,a->raw_dq,
                        a->gravity_hold_pm,joint_ff[i],&targets[i],&kp[i],&kd[i],&tau[i]);
                }
            }
        }
    }
    if (!ready) {
        for (int i=0;i<AXES;++i) {
            kp[i]=kd[i]=tau[i]=0.f;
            targets[i]=isfinite(f->axis[i].raw_pm) ? f->axis[i].raw_pm : 0.f;
        }
    }

    /* Optional gripper motion remains independent of the six-axis teleop. */
    if (f->gripper.command.status!=GRAVITY_GRIPPER_IDLE) {
        axis_t *a=&f->axis[6];
        gravity_gripper_feedback_t fb={true,a->feedback_ms,a->raw_pm,a->raw_dq,a->tau};
        gravity_gripper_output_t out=gravity_gripper_step(&f->gripper,&fb,now);
        if (out.command_valid) {
            targets[6]=out.target_rad; kp[6]=out.kp; kd[6]=out.kd; tau[6]=0.f;
        }
    }

    /* Enabled bits must reflect fresh feedback: a silent axis counts as not
     * enabled, so the reference retry loop re-sends enable and no MIT command
     * is issued from stale state. */
    f->enabled=0;
    for (int i=0;i<AXES;++i)
        if (reference_fresh(f,i)) f->enabled |= (uint8_t)(1u<<i);
    f->state = ready ? 1 : 0;

    f->reference_retry=(uint8_t)((f->reference_retry+1u)%AXES);
    const uint8_t retry=f->reference_retry;
    for (int i=0;i<AXES;++i) {
        if (i==retry && !(f->enabled & (1u<<i))) {
            special(f,(uint8_t)(1u<<i),0xfc);
            continue;
        }
        uint8_t d[8];
        mit_pack(d,targets[i],0.f,kp[i],kd[i],tau[i],&axis_config[i]);
        (void)send_can(f,i,d);
    }
}

/* Unsolicited 20-byte status frame, seq 0, no ACK expected:
 * calibrated, fresh mask, follow state, state, t_ms, then six int16 mrad
 * ROS joint angles. Mirrors the reference project's 50 Hz "J" stream so the
 * host never has to poll. */
static void stream_service(follower_t *f, uint32_t now)
{
    if (!f->stream_enabled || (uint32_t)(now - f->stream_last_ms) < f->stream_period_ms) return;
    f->stream_last_ms = now;
    uint8_t data[20] = {0}, frame[26];
    data[0] = gravity_bridge_ready();
    for (int i = 0; i < 6; ++i) {
        float q = 0.f, dq;
        if (fresh(f, i)) {
            bool ok = f->reference_mode ?
                gravity_reference_joint_feedback(i, f->axis[i].raw_pm, f->axis[i].raw_dq, &q, &dq) :
                (isfinite(f->axis[i].q) && (q = f->axis[i].q, true));
            if (ok) {
                data[1] |= (uint8_t)(1u << i);
                float mrad = q * 1000.f;
                if (mrad > 32767.f) mrad = 32767.f;
                if (mrad < -32768.f) mrad = -32768.f;
                const int16_t v = (int16_t)mrad;
                data[8 + 2 * i] = (uint8_t)v;
                data[9 + 2 * i] = (uint8_t)(v >> 8);
            }
        }
    }
    data[2] = f->follow;
    data[3] = f->state;
    data[4] = (uint8_t)now; data[5] = (uint8_t)(now >> 8);
    data[6] = (uint8_t)(now >> 16); data[7] = (uint8_t)(now >> 24);
    (void)f->io.serial_send(frame, (uint16_t)sp_build(frame, RSP_STREAM, 0, data, 20));
}

void follower_tick(follower_t*f, uint32_t now)
{
    f->now = now;
    stream_service(f, now);
    uint32_t elapsed = now - f->last_control;
    if (elapsed < CONTROL_MS)
    {
        return;
    }
    f->last_control = now;
    if (f->reference_mode) {
        reference_tick(f,now,elapsed);
        return;
    }
    if (f->boot_pending) {
        const uint32_t age=now-f->boot_started;
        if (f->tx_fault || f->stopped || elapsed>20u) { stop(f,4); return; }
        if (age>=3000u) { stop(f,5); return; } /* No seven-axis readiness at boot. */
        if (age>=500u && !f->reg_id && start_preflight(f,now)) {
            f->boot_pending=false;
            f->boot_local=true;
        }
    }
    if (f->checking) {
        bool healthy=!f->tx_fault && !f->stopped && !f->enabled &&
            (f->boot_local || now-f->last_frame<COMM_MS) && elapsed<=20u;
        for (int i=0;i<AXES;++i)
            healthy=healthy && fresh(f,i) && f->axis[i].error==0 && fabsf(f->axis[i].raw_dq)<=.05f;
        if (!healthy || f->preflight.failed) { stop(f,4); return; }
        gravity_preflight_request_t req;
        if (gravity_preflight_step(&f->preflight,now,&req)) {
            const axis_config_t *c=&axis_config[req.motor];
            uint8_t frame[8]={c->id,0,0x33,req.reg,0,0,0,0};
            if (!f->io.can_send(c->bus,0x7ff,frame)) { follower_transport_fault(f); return; }
        }
        if (f->preflight.failed) { stop(f,4); return; }
        if (f->preflight.ready) {
            for (int i=0;i<AXES;++i)
                if (fabsf(f->axis[i].raw_pm-f->preflight.pm[i])>.02f) { stop(f,4); return; }
            if (!gravity_bridge_install(f->preflight.shifts)) { stop(f,4); return; }
            f->checking=false;
            begin_enable(f,true,0,true);
            return;
        }
    }
    if (f->reg_id != 0)
    {
        if (f->reg_ready || (int32_t)(now - f->reg_deadline) >= 0)
        {
            register_reply(f, f->reg_motor, f->reg_id, f->reg_ready ? f->reg_value : 0u);
            f->reg_id = 0;
            f->reg_ready = false;
        }
    }
    if (f->phase)
    {
        const bool gravity = f->gravity_mode;
        if (gravity && (f->tx_fault || elapsed > 20u || (!f->boot_local && now-f->last_frame>=COMM_MS)))
        {
            stop(f, 4);
            return;
        }
        bool ready = true, bad = false;
        for (int i = 0; i < AXES; i++)
        {
            if (f->pending_mask & (1u << i))
            {
                axis_t*a = &f->axis[i];
                ready = ready&&fresh(f, i)&&a->error == (f->phase == 1?0:1);
                bad = bad||
                      (a->seen&&
                        (a->error >= 8||!position_valid(f,i)));
            }
        }
        if (gravity && ready)
        {
            float left;
            bad = bad || !gravity_left_position(f->axis[6].raw_pm, &left);
            for (int i = 0; i < AXES; ++i)
            {
                const axis_config_t *c = &axis_config[i];
                const axis_t *a = &f->axis[i];
                float target, kp, kd, tau;
                bad = bad || !gravity_ranges_match(i, c->pmax, c->vmax, c->tmax) ||
                      fabsf(a->raw_pm-f->preflight.pm[i])>.02f || fabsf(a->raw_dq)>.05f ||
                      !gravity_motor_command(i, a->raw_pm, a->raw_dq, a->raw_pm,
                          0.f, 0.f, &target, &kp, &kd, &tau);
            }
        }
        if (bad||now - f->enable_start >= ENABLE_MS)
        {
            if (gravity) { stop(f,4); return; }
            uint8_t seq = f->pending_seq;
            f->phase = 0;
            disable(f, 0x7f);
            f->pending_mask = 0;
            if (!f->local_enable) reply(f, gravity ? CMD_ENABLE_GRAVITY : CMD_ENABLE, seq, 2);
            f->local_enable=false;
        }
        else if (ready&&f->phase == 1)
        {
            for (int i = 0; i < AXES; i++)
            {
                if (f->pending_mask & (1u << i))
                {
                    const axis_config_t*c = &axis_config[i];
                    uint8_t d[8];
                    f->axis[i].goal = f->axis[i].command = f->axis[i].q;
                    f->axis[i].gravity_hold_pm = f->axis[i].raw_pm;
                    mit_pack(d, gravity ? f->axis[i].raw_pm : c->direction * c->ratio * (f->axis[i].q - c->offset),
                             0.0f, 0.0f, 0.0f, 0.0f, c);
                    if (!send_can(f, i, d) && gravity)
                    {
                        stop(f, 4);
                        return;
                    }
                    f->axis[i].seen = false;
                }
            }
            special(f, f->pending_mask, 0xfc);
            f->phase = 2;
            f->phase_start = now;
        }
        else if (ready)
        {
            for (int i = 0; i < AXES; i++)
            {
                if (f->pending_mask & (1u << i))
                {
                    f->axis[i].goal = f->axis[i].command = f->axis[i].q;
                }
            }
            f->enabled |= f->pending_mask;
            f->pending_mask = f->phase = 0;
            f->state = 1;
            f->last_target = now;
            if (!gravity) f->last_frame=now;
            if (!f->local_enable) reply(f, gravity ? CMD_ENABLE_GRAVITY : CMD_ENABLE, f->pending_seq, 0);
            f->local_enable=false;
        }
        else if (now - f->phase_start >= 10)
        {
            if (f->phase == 2)
            {
                special(f, f->pending_mask, 0xfc);
            }
            f->phase_start = now;
        }
    }
    if (now - f->last_status >= 20)
    {
        f->last_status = now;
        for (int i = 0; i < AXES; i++)
        {
            if (!(f->enabled & (1u << i)) && !f->tx_fault)
            {
                uint8_t d[8] = {
                    axis_config[i].id, 0, 0xcc, 0, 0, 0, 0, 0
                };
                if (!f->io.can_send(axis_config[i].bus, 0x7ff, d))
                {
                    f->tx_fault = true;
                }
            }
        }
    }
    if (f->tx_fault)
    {
        if (!f->stopped || f->enabled || f->phase)
        {
            stop(f, 4);
            if (f->enabled) disable(f, 0x7f);
        }
        return;
    }
    if (f->enabled)
    {
        bool bad = false;
        for (int i = 0; i < AXES; i++)
        {
            if (f->enabled & (1u << i))
            {
                bad = bad||!fresh(f,
                                  i)||f->axis[i].error != 1||!position_valid(f,i);
            }
        }
        if (bad)
        {
            stop(f, 4);
            if (f->enabled) disable(f, 0x7f);
            return;
        }
        if (elapsed > 20)
        {
            stop(f, 4);
            if (f->enabled) disable(f, 0x7f);
            return;
        }
        if (host_required(f) && now - f->last_frame > COMM_MS && !release_follow(f,now))
        {
            const bool gravity = f->gravity_mode;
            stop(f, 3);
            if (gravity) return;
        }
        else if (f->state == 2&&now - f->last_target > TARGET_MS)
        {
            stop(f, 2);
        }
    }
    if (f->follow==3 && now-f->follow_start>=12000u) { stop(f,4); return; }
    if (f->follow && now-f->follow_last>=650u && !release_follow(f,now)) { stop(f,2); return; }
    if (f->follow_releasing && now-f->follow_release_ms>=500u) f->follow_releasing=false;
    float joint_ff[6] = {0}, targets[AXES], kp[AXES], kd[AXES], tau[AXES];
    if (f->gravity_mode && f->enabled == 0x7f)
    {
        float q[6], left, dq[6];
        bool ok = gravity_left_position(f->axis[6].raw_pm, &left);
        for (int i=0; ok && i<6; ++i)
            ok=gravity_joint_feedback(i,f->axis[i].raw_pm,f->axis[i].raw_dq,&q[i],&dq[i]);
        ok=ok && gravity_control_step(&f->gravity,q,left,elapsed*.001f,joint_ff);
        gravity_home_output_t home_output;
        gravity_home_status_t home_status=GRAVITY_HOME_IDLE;
        if (ok) {
            home_status=gravity_home_step(&f->home,q,dq,now,&home_output);
            ok=home_status==GRAVITY_HOME_IDLE || home_status==GRAVITY_HOME_ACTIVE || home_status==GRAVITY_HOME_SUCCEEDED;
        }
        bool settled=f->follow==3;
        for (int i=0;ok && i<AXES;++i) {
            axis_t *a=&f->axis[i];
            if (i<6 && f->follow_releasing) {
                const float s=(now-f->follow_release_ms)/500.f;
                const float gain=f->follow_release_gain*(1.f-s*s*(3.f-2.f*s));
                ok=fabsf(f->follow_target[i]-q[i])<=.12f &&
                    gravity_home_motor_command(i,a->raw_pm,a->raw_dq,f->follow_target[i],joint_ff[i],gain,
                        &targets[i],&kp[i],&kd[i],&tau[i]);
            } else if (i<6 && (f->follow==2 || f->follow==3)) {
                const float s=fminf(1.f,(now-f->follow_start)/500.f);
                const float step=.25f*elapsed*.001f;
                if (s>=1.f) f->follow_target[i]+=fmaxf(-step,fminf(step,f->follow_goal[i]-f->follow_target[i]));
                settled=settled && fabsf(f->follow_goal[i]-f->follow_target[i])<1e-5f &&
                    fabsf(f->follow_goal[i]-q[i])<=.02f && fabsf(dq[i])<=.04f;
                ok=fabsf(f->follow_target[i]-q[i])<=.12f &&
                    gravity_home_motor_command(i,a->raw_pm,a->raw_dq,f->follow_target[i],joint_ff[i],s*s*(3.f-2.f*s),
                        &targets[i],&kp[i],&kd[i],&tau[i]);
            } else if (i<6 && home_status!=GRAVITY_HOME_IDLE)
                ok=gravity_home_motor_command(i,a->raw_pm,a->raw_dq,home_output.target[i],joint_ff[i],home_output.gain_scale,
                    &targets[i],&kp[i],&kd[i],&tau[i]);
            else ok=gravity_motor_command(i,a->raw_pm,a->raw_dq,a->gravity_hold_pm,
                i<6?joint_ff[i]:0.f,f->gravity.startup_scale,&targets[i],&kp[i],&kd[i],&tau[i]);
        }
        if (ok && f->gripper.command.status!=GRAVITY_GRIPPER_IDLE) {
            axis_t *a=&f->axis[6];
            gravity_gripper_feedback_t fb={true,a->feedback_ms,a->raw_pm,a->raw_dq,a->tau};
            gravity_gripper_output_t out=gravity_gripper_step(&f->gripper,&fb,now);
            ok=out.command_valid;
            if(ok) {targets[6]=out.target_rad;kp[6]=out.kp;kd[6]=out.kd;tau[6]=0.f;}
        }
        if (!ok)
        {
            if (f->home.status==GRAVITY_HOME_ACTIVE || f->home.status==GRAVITY_HOME_SUCCEEDED)
                f->home.status=GRAVITY_HOME_INVALID_FEEDBACK;
            stop(f, 4);
            return;
        }
        if (f->follow==3) {
            f->align_settle_ms=settled?f->align_settle_ms+elapsed:0;
            if (f->align_settle_ms>=300u) f->follow=2;
        }
    }
    for (int i = 0; i < AXES; i++)
    {
        if (f->enabled & (1u << i))
        {
            axis_t*a = &f->axis[i];
            const axis_config_t*c = &axis_config[i];
            if (!f->stopped)
            {
                float step = c->speed * (float)CONTROL_MS * .001f;
                float delta = a->goal - a->command;
                a->command += fmaxf(-step, fminf(step, delta));
            }
            float motor = c->direction * c->ratio * (a->command - c->offset);
            uint8_t d[8];
            /* No commanded J6 movement or gravity torque in gravity mode. */
            if (f->gravity_mode)
                mit_pack(d, targets[i], 0.0f, kp[i], kd[i], tau[i], c);
            else
                mit_pack(d, motor, 0.0f, c->kp, c->kd, 0.0f, c);
            if (!send_can(f, i, d))
            {
                stop(f, 4);
                if (f->enabled) disable(f, 0x7f);
                break;
            }
        }
    }
}
void follower_status(const follower_t*f, uint8_t out[66])
{
    out[0] = f->state;
    out[1] = f->reason;
    out[2] = (uint8_t)(f->flags | 0x08);
    for (int i = 0; i < AXES; i++)
    {
        if (!fresh(f,
                   i)||(f->axis[i].error != 0&&f->axis[i].error != 1)||
            !position_valid(f,i))
        {
            out[2] |= 1;
        }
    }                                                                                                                                                                                                                                                                                     /* bit3: configuration uncalibrated */
    for (int i = 0; i < AXES; i++)
    {
        const axis_t*a = &f->axis[i];
        uint8_t*p = out + 3 + 9 * i;
        sp_put_i32(p, (int32_t)(a->q * 1e6f));
        sp_put_i16(p + 4, (int16_t)fmaxf(-32768, fminf(32767, a->dq * 100)));
        sp_put_i16(p + 6, (int16_t)fmaxf(-32768, fminf(32767, a->tau * 100)));
        p[8] = (uint8_t)a->temperature;
    }
}
