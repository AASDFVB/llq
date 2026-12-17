#include "follower.h"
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
    f->io.can_clear();
    special(f, mask, 0xfd);
    f->enabled &= (uint8_t) ~mask;
}
static void cancel_enable(follower_t*f)
{
    if (f->phase)
    {
        reply(f, CMD_ENABLE, f->pending_seq, SP_ERR_STATE);
        f->phase = 0;
        f->pending_mask = 0;
    }
}
static void stop(follower_t*f, uint8_t reason)
{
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
    if (!hold)
    {
        disable(f, 0x7f);
    }
}
void follower_transport_fault(follower_t*f)
{
    if (f->tx_fault && f->stopped && !f->enabled && !f->phase)
    {
        return;
    }
    f->tx_fault = true;
    stop(f, 4);
    disable(f, 0x7f);
}
void follower_init(follower_t*f, follower_io_t io, uint32_t now)
{
    memset(f, 0, sizeof(*f));
    f->io = io;
    f->now = f->last_control = f->last_frame = f->last_target = now;
    sp_reset(&f->parser); /* Explicit disable; never enable on boot. */ special(f, 0x7f, 0xfd);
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
            status_send(f, seq);
        }
        reply(f, cmd, seq, err);
        return;
    }
    if (cmd == CMD_READ_REGISTER)
    {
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
    if (f->stopped || f->phase)
    {
        reply(f, cmd, seq, 4);
        return;
    }
    if (cmd == CMD_ENABLE)
    {
        uint8_t mask = n?p[0]:0x7f;
        if (n > 1)
        {
            err = 1;
        }
        else if (mask != 0x7f)
        {
            err = 2;
        }
        else if (f->enabled)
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
                f->pending_mask = mask;
                f->pending_seq = seq;
                f->phase = 1;
                f->enable_start = f->phase_start = f->now;
                f->last_frame = f->now;
                for (int i = 0; i < AXES; i++)
                {
                    if (mask & (1u << i))
                    {
                        f->axis[i].seen = false;
                    }
                }
                special(f, mask, 0xfd);
                return;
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
        else if (!f->enabled || (f->state != 1&&f->state != 2))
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
    if (f->reg_id != 0&&id == 0x10u + f->reg_motor&&d[2] == 0x33&&d[3] == f->reg_id&&(d[0] & 15) == f->reg_motor&&!f->reg_ready)
    {
        f->reg_value = (uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
        f->reg_ready = true;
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
        a->q = mp / (c->direction * c->ratio) + c->offset;
        a->dq = mv / (c->direction * c->ratio);
        a->tau = mt * c->direction * c->ratio;
        a->error = d[0] >> 4;
        a->temperature = (int8_t)fminf(127, fmaxf(d[6], d[7]));
        a->feedback_ms = now;
        a->seen = true;
    }
}
void follower_tick(follower_t*f, uint32_t now)
{
    f->now = now;
    uint32_t elapsed = now - f->last_control;
    if (elapsed < CONTROL_MS)
    {
        return;
    }
    f->last_control = now;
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
        bool ready = true, bad = false;
        for (int i = 0; i < AXES; i++)
        {
            if (f->pending_mask & (1u << i))
            {
                axis_t*a = &f->axis[i];
                ready = ready&&fresh(f, i)&&a->error == (f->phase == 1?0:1);
                bad = bad||
                      (a->seen&&
                       (a->error >= 8||a->q < axis_config[i].qmin||a->q > axis_config[i].qmax));
            }
        }
        if (bad||now - f->enable_start >= ENABLE_MS)
        {
            uint8_t seq = f->pending_seq;
            f->phase = 0;
            disable(f, 0x7f);
            f->pending_mask = 0;
            reply(f, CMD_ENABLE, seq, 2);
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
                    mit_pack(d, c->direction * c->ratio * (f->axis[i].q - c->offset),
                             0.0f, 0.0f, 0.0f, 0.0f, c);
                    send_can(f, i, d);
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
            f->last_target = f->last_frame = now;
            reply(f, CMD_ENABLE, f->pending_seq, 0);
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
            disable(f, 0x7f);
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
                                  i)||f->axis[i].error != 1||f->axis[i].q < axis_config[i].qmin||
                      f->axis[i].q > axis_config[i].qmax;
            }
        }
        if (bad)
        {
            stop(f, 4);
            disable(f, 0x7f);
            return;
        }
        if (now - f->last_frame > COMM_MS)
        {
            stop(f, 3);
        }
        else if (f->state == 2&&now - f->last_target > TARGET_MS)
        {
            stop(f, 2);
        }
        if (elapsed > 20)
        {
            stop(f, 4);
            disable(f, 0x7f);
            return;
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
            mit_pack(d, motor, 0.0f, c->kp, c->kd, 0.0f, c);
            if (!send_can(f, i, d))
            {
                stop(f, 4);
                disable(f, 0x7f);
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
            f->axis[i].q < axis_config[i].qmin||f->axis[i].q > axis_config[i].qmax)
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
