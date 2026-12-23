#include "follower.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "gravity_ros_config.h"

/* Reuse the real axis mappings, but simulate an independently verified board.
 * This calibration is linked only into this host test, never the firmware. */
#define gravity_calibration production_calibration
#include "../app/config.c"
#undef gravity_calibration
const gravity_calibration_t gravity_calibration = {
    .verified=true, .xout_minus_pm={0.f}
};

static unsigned fc, motions, gripper_nonzero;
static unsigned clear_errors, enable_frames, disable_frames;
static bool can_fail;
static uint8_t last_frame[AXES][8];
static bool last_frame_valid[AXES];
static uint8_t response;
static uint8_t read_motor, read_reg;
static bool send_can(uint8_t bus, uint16_t id, const uint8_t d[8])
{
    if (can_fail) return false;
    if (id == 0x7ff) { if(d[2]==0x33){read_motor=d[0];read_reg=d[3];} return true; }
    assert(id >= 1 && id <= 7);
    assert(bus == (id <= 3 ? 1 : 2));
    bool special = true;
    for (int i = 0; i < 7; ++i) special &= d[i] == 255;
    if (special) {
        if (d[7] == 0xfc) { ++fc; ++enable_frames; }
        else if (d[7] == 0xfb) ++clear_errors;
        else if (d[7] == 0xfd) ++disable_frames;
    }
    else {
        ++motions;
        if (id == 7 && ((d[6] & 15) * 256 + d[7]) != 2047) ++gripper_nonzero;
        last_frame[id-1][0]=d[0]; last_frame[id-1][1]=d[1];
        last_frame[id-1][2]=d[2]; last_frame[id-1][3]=d[3];
        last_frame[id-1][4]=d[4]; last_frame[id-1][5]=d[5];
        last_frame[id-1][6]=d[6]; last_frame[id-1][7]=d[7];
        last_frame_valid[id-1]=true;
    }
    return true;
}
static void clear(void) {}
static uint8_t info_payload[16];
static uint16_t info_len;
static uint8_t stream_frame[32];
static uint16_t stream_frame_len;
static unsigned stream_frames;

static bool serial(const uint8_t *data, uint16_t size)
{
    assert(size >= 6);
    if (data[1] == RSP_STREAM) {
        stream_frame_len = (uint16_t)(size - 6);
        if (stream_frame_len > sizeof stream_frame) stream_frame_len = (uint16_t)sizeof stream_frame;
        memcpy(stream_frame, data + 4, stream_frame_len);
        ++stream_frames;
        return true; /* unsolicited: never touches `response` */
    }
    if (data[1] == RSP_INFO) {
        info_len = (uint16_t)(size - 6);
        if (info_len > sizeof info_payload) info_len = (uint16_t)sizeof info_payload;
        memcpy(info_payload, data + 4, info_len);
    }
    response = data[1];
    return true;
}
static void cmd(follower_t *f, uint8_t c, const uint8_t *p, uint8_t n, uint32_t t)
{
    uint8_t frame[SP_MAX_PAYLOAD + SP_FRAME_OVERHEAD];
    size_t size = sp_build(frame, c, 7, p, n);
    for (size_t i = 0; i < size; ++i) follower_receive(f, frame[i], t);
}
static void feedback(follower_t *f, uint32_t t, uint8_t error)
{
    for (int i = 0; i < AXES; ++i) {
        f->axis[i].seen = true;
        f->axis[i].error = error;
        f->axis[i].feedback_ms = t;
        f->axis[i].q = f->axis[i].dq = 0.f;
        f->axis[i].raw_dq = 0.f;
        f->axis[i].raw_pm = i == 6 ? (ros_gripper_closed_xout+ros_gripper_open_xout)*.5f :
            -ros_xout_offset[i]*ros_direction[i]*ros_ratio[i];
    }
}

static unsigned frame_kp(int i)
{
    const uint8_t *d=last_frame[i];
    return ((unsigned)(d[3]&15u)<<8)|d[4];
}

static unsigned frame_kd(int i)
{
    const uint8_t *d=last_frame[i];
    return ((unsigned)d[5]<<4)|(d[6]>>4);
}

static unsigned frame_tau_code(int i)
{
    const uint8_t *d=last_frame[i];
    return ((unsigned)(d[6]&15u)<<8)|d[7];
}

static void deliver_register_reply(follower_t *f, uint32_t now)
{
    if (!read_motor) return;
    unsigned i=read_motor-1; uint32_t raw=0; float v=0;
    switch(read_reg){case 7:raw=axis_config[i].master;break;
    case 0x15:v=ros_pmax[i];break;case 0x16:v=ros_vmax[i];break;
    case 0x17:v=ros_tmax[i];break;default:v=f->axis[i].raw_pm;break;}
    if(read_reg!=7) memcpy(&raw,&v,4);
    uint8_t d[8]={read_motor,0,0x33,read_reg,raw,raw>>8,raw>>16,raw>>24};
    read_motor=0; follower_feedback(f,axis_config[i].bus,axis_config[i].master,d,8,now);
}

static bool follow_fallback_local(follower_t *f);

static void reference_boot_gravity(void)
{
    follower_t f;
    unsigned initial_clear=clear_errors, initial_fc=fc;
    can_fail=false;
    memset(last_frame_valid,0,sizeof(last_frame_valid));
    follower_init(&f,(follower_io_t){send_can,clear,serial,0},0);
    follower_request_boot_gravity(&f);
    assert(f.reference_mode && f.boot_local && f.boot_pending);
    assert(gravity_bridge_ready());

    /* Reference timing: clear-error at 100 ms, poll/retry from 200 ms. */
    for(uint32_t t=2;t<100;t+=2) {
        feedback(&f,t,0); follower_tick(&f,t);
        assert(f.boot_pending && clear_errors==initial_clear);
    }
    feedback(&f,100,0); follower_tick(&f,100);
    assert(clear_errors==initial_clear+AXES);
    for(uint32_t t=102;t<200;t+=2) {
        feedback(&f,t,0); follower_tick(&f,t);
        assert(f.boot_pending);
    }
    feedback(&f,200,0); follower_tick(&f,200);
    assert(!f.boot_pending);

    /* Motors report disabled until 1000 ms; enable frames must keep retrying. */
    for(uint32_t t=202;t<1000;t+=2) {
        feedback(&f,t,0); follower_tick(&f,t);
        assert(!f.stopped);
    }
    assert(enable_frames>initial_fc);
    assert(f.enabled==0);
    for(uint32_t t=1000;t<=2000;t+=2) {
        feedback(&f,t,1); follower_tick(&f,t);
        assert(!f.stopped && !f.boot_pending);
    }
    assert(f.enabled==127 && f.reference_active);
    assert(f.gravity.startup_scale>0.f && f.gravity.startup_scale<1.f);

    /* Reference local gravity: feedback loss removes FF/PD and marks the axes
     * as not enabled, so the retry loop re-sends enable; motors stay enabled. */
    for(int i=0;i<AXES;++i) last_frame_valid[i]=false;
    const unsigned enable_before=enable_frames;
    for(uint32_t t=2002;t<2200;t+=2) follower_tick(&f,t);
    assert(!f.stopped && f.reference_active==false && f.enabled==0);
    assert(f.gravity.startup_scale==0.f);
    assert(enable_frames>enable_before); /* silent axes get enable retries */
    for(int i=0;i<AXES;++i) {
        if (!last_frame_valid[i]) continue; /* this axis got an enable retry */
        assert(frame_kp(i)==0);
        assert(frame_kd(i)==0);
        assert(frame_tau_code(i)==2047);
    }
    /* Fresh local feedback restarts the 4 s ramp. */
    for(uint32_t t=2202;t<=6300;t+=2) {
        feedback(&f,t,1); follower_tick(&f,t);
        assert(!f.stopped);
    }
    assert(f.reference_active && f.enabled==127);
    assert(f.gravity.startup_scale==1.f);
    assert(follow_fallback_local(&f));

    /* Reference teleop: a changed target starts immediately, uses 2.5 rad/s
     * and restores the user's tuned home gains after the original 500 ms ramp. */
    float target_raw[6]={.3f,.2f,.1f,0.f,0.f,0.f}; /* J1 = 0.2 is accepted within +-2*pi */
    uint8_t target[24];
    /* Targets beyond +-2*pi are rejected (whole frame, no per-axis clamping). */
    {
        float bad_raw[6]={.3f,6.5f,.1f,0.f,0.f,0.f};
        uint8_t bad[24];
        memcpy(bad,bad_raw,sizeof(bad));
        cmd(&f,CMD_FOLLOW_TARGET,bad,sizeof(bad),6300);
        assert(response==RSP_NACK && !f.follow);
    }
    memcpy(target,target_raw,sizeof(target));
    cmd(&f,CMD_FOLLOW_TARGET,target,sizeof(target),6300);
    assert(response==RSP_ACK && f.follow==2);
    f.follow_start=5800u; /* force the already-completed gain ramp for this check */
    feedback(&f,6302,1); follower_tick(&f,6302);
    assert(fabsf(f.follow_target[0]-.005f)<1e-6f);
    float follow_pm, follow_kp, follow_kd, follow_tau;
    assert(gravity_reference_follow_command(0,f.axis[0].raw_pm,0.f,.3f,0.f,0.f,
                                            &follow_pm,&follow_kp,&follow_kd,&follow_tau));
    /* J0 follow target sign is reversed vs the main arm; expected target is
     * computed from the current calibrated offset, not a fixed sign. */
    const float j0_expected = ros_direction[0] * ros_ratio[0] *
        (-.3f - ros_xout_offset[0]);
    assert(fabsf(follow_pm - j0_expected) < 1e-4f);
    assert(frame_kp(0)==163 && frame_kd(0)==307);
    /* 300 ms target loss drops only position hold; local gravity/ramp stays. */
    for(uint32_t t=6304;t<=6600;t+=2) {
        feedback(&f,t,1); follower_tick(&f,t);
    }
    assert(!f.stopped && f.enabled==127 && f.follow==0 && f.reference_active);
    /* A new target relatches and starts following again automatically. */
    target_raw[0]=-.3f; memcpy(target,target_raw,sizeof(target));
    cmd(&f,CMD_FOLLOW_TARGET,target,sizeof(target),6602);
    assert(response==RSP_ACK && f.follow==2);
    feedback(&f,6604,1); follower_tick(&f,6604);
    assert(f.follow_target[0] > -.0101f && f.follow_target[0] < -.0099f);

    /* CAN submission failures are counted and do not stop/disable. */
    can_fail=true;
    for(uint32_t t=6606;t<=6800;t+=2) {
        feedback(&f,t,1); follower_tick(&f,t);
    }
    assert(!f.stopped && f.enabled==127 && f.reference_can_drops>0);
    can_fail=false;
    /* 0x18 read-only diagnostics: board queue drops + reference send drops. */
    cmd(&f,CMD_GET_DIAG,NULL,0,6802);
    assert(response==RSP_ACK && info_len==8);
    {
        const uint32_t queued = (uint32_t)info_payload[0] | ((uint32_t)info_payload[1] << 8) |
                                ((uint32_t)info_payload[2] << 16) | ((uint32_t)info_payload[3] << 24);
        const uint32_t sent = (uint32_t)info_payload[4] | ((uint32_t)info_payload[5] << 8) |
                              ((uint32_t)info_payload[6] << 16) | ((uint32_t)info_payload[7] << 24);
        assert(queued==0u);              /* io.can_drops is NULL in this fixture */
        assert(sent==f.reference_can_drops);
    }
    /* J6 gripper and payload can be commanded while six-axis follow is active. */
    cmd(&f,CMD_GET_STATUS,NULL,0,6800);
    assert(response==RSP_ACK);
    float grip_target=f.axis[6].raw_pm;
    uint8_t grip_payload[5]={GRAVITY_GRIPPER_GRIP};
    memcpy(grip_payload+1,&grip_target,4);
    cmd(&f,CMD_GRIPPER,grip_payload,sizeof(grip_payload),6800);
    assert(response==RSP_ACK);
    uint8_t payload_on=1, payload_off=0;
    cmd(&f,CMD_SET_PAYLOAD,&payload_on,1,6800);
    assert(response==RSP_ACK && f.gravity.attached);
    cmd(&f,CMD_FOLLOW_TARGET,target,sizeof(target),6800);
    assert(response==RSP_ACK);
    cmd(&f,CMD_SET_PAYLOAD,&payload_off,1,6800);
    assert(response==RSP_ACK && !f.gravity.attached);
    cmd(&f,CMD_FOLLOW_TARGET,target,sizeof(target),6800);
    assert(response==RSP_ACK);
    uint8_t open_cmd=1;
    cmd(&f,CMD_GRIPPER,&open_cmd,1,6800);
    assert(response==RSP_ACK);
    cmd(&f,CMD_FOLLOW_TARGET,target,sizeof(target),6800);
    assert(response==RSP_ACK);

    /* Software ESTOP/key are not part of the reference path. */
    cmd(&f,CMD_ESTOP,NULL,0,6802);
    assert(response==0x83 && !f.stopped);
    follower_key_sample(&f,false,6802);
    follower_key_sample(&f,false,6842);
    follower_key_sample(&f,true,6852);
    follower_key_sample(&f,true,7852);
    assert(!f.stopped && f.enabled==127);
    puts("Reference boot auto-enable, feedback-fault fallback and CAN drops PASS");
}

/* Helper kept local to the reference test: proof that the fallback path still
 * sends local gravity after a teleop timeout without disabling motors. */
static bool follow_fallback_local(follower_t *f)
{
    return f->gravity_mode && f->reference_mode && f->enabled==127 &&
           f->gravity.startup_scale==1.f && !f->stopped;
}

static void reference_per_axis_feedforward_limits(void)
{
    const float expected[6]={10.f,54.f,28.f,28.f,28.f,10.f};
    gravity_bridge_install_configured();
    for(int i=0;i<6;++i) {
        float target,kp,kd,tau;
        assert(gravity_reference_gravity_command(i,0.f,0.f,0.f,1e6f,
            &target,&kp,&kd,&tau));
        assert(fabsf(fabsf(tau)-expected[i])<.01f);
        assert(gravity_reference_follow_command(i,0.f,0.f,0.f,1e6f,1.f,
            &target,&kp,&kd,&tau));
        assert(fabsf(fabsf(tau)-expected[i])<.01f);
    }
    puts("Original per-axis feedforward saturation limits PASS");
}

static void follow_slew_test(void)
{
    follower_t f;
    follower_init(&f, (follower_io_t){send_can, clear, serial, 0}, 0);
    assert(f.follow_slew == 2.5f);
    float slew = 0.7f;
    cmd(&f, CMD_SET_FOLLOW_SLEW, (const uint8_t *)&slew, 4, 10);
    assert(response == RSP_ACK && f.follow_slew == 0.7f);
    slew = 5.f;
    cmd(&f, CMD_SET_FOLLOW_SLEW, (const uint8_t *)&slew, 4, 10);
    assert(response == RSP_NACK && f.follow_slew == 0.7f);
    slew = 0.f;
    cmd(&f, CMD_SET_FOLLOW_SLEW, (const uint8_t *)&slew, 4, 10);
    assert(response == RSP_NACK && f.follow_slew == 0.7f);
    cmd(&f, CMD_SET_FOLLOW_SLEW, (const uint8_t *)&slew, 3, 10);
    assert(response == RSP_NACK && f.follow_slew == 0.7f);
    puts("Follow slew config (0x1A) PASS");
}

static void stream_test(void)
{
    follower_t f;
    follower_init(&f, (follower_io_t){send_can, clear, serial, 0}, 0);
    stream_frames = 0;
    follower_tick(&f, 100);
    assert(stream_frames == 0); /* disabled by default */
    uint8_t bad[2] = {1, 5};    /* period < 10 ms rejected */
    cmd(&f, CMD_SET_STREAM, bad, 2, 100);
    assert(response == RSP_NACK && !f.stream_enabled);
    uint8_t on[2] = {1, 20};    /* 50 Hz push */
    cmd(&f, CMD_SET_STREAM, on, 2, 100);
    assert(response == RSP_ACK && f.stream_enabled && f.stream_period_ms == 20);
    follower_tick(&f, 100);
    assert(stream_frames == 0); /* no frame in the same millisecond */
    feedback(&f, 100, 1);
    f.axis[0].q = 1.5f;
    follower_tick(&f, 120);
    assert(stream_frames == 1 && stream_frame_len == 20);
    assert(stream_frame[1] == 0x3f);            /* fresh J0..J5 mask */
    assert(stream_frame[2] == f.follow && stream_frame[3] == f.state);
    assert(stream_frame[4] == 120 && stream_frame[5] == 0);
    assert(stream_frame[6] == 0 && stream_frame[7] == 0);
    const int16_t mrad = (int16_t)((uint16_t)stream_frame[8] | ((uint16_t)stream_frame[9] << 8));
    assert(mrad == 1500);
    follower_tick(&f, 130);
    assert(stream_frames == 1); /* 20 ms period respected */
    follower_tick(&f, 140);
    assert(stream_frames == 2);
    uint8_t off[2] = {0, 0};
    cmd(&f, CMD_SET_STREAM, off, 2, 140);
    assert(response == RSP_ACK && !f.stream_enabled);
    follower_tick(&f, 200);
    assert(stream_frames == 2); /* disabled: no further frames */
    puts("Status stream (50 Hz push, opt-in) PASS");
}

int main(void)
{
    follower_t f;
    uint8_t attach = 1, detach = 0, invalid = 2;
    follower_init(&f, (follower_io_t){send_can, clear, serial, 0}, 0);
    assert(!f.enabled && !f.gravity_mode && fc == 0 && motions == 0);
    cmd(&f, CMD_SET_PAYLOAD, &attach, 1, 0);
    assert(response == RSP_NACK && fc == 0 && !f.gravity.attached);
    cmd(&f, CMD_ENABLE_GRAVITY, NULL, 0, 2);
    assert(response==RSP_NACK && !f.phase && fc==0);
    follower_key_sample(&f,false,0); follower_key_sample(&f,false,40);
    follower_key_sample(&f,true,50); feedback(&f,1050,0);
    cmd(&f,CMD_GET_STATUS,NULL,0,1050); follower_key_sample(&f,true,1050);
    assert(f.checking && !f.phase && !fc);
    f.last_control=1050;
    uint32_t now=1052;
    for (;f.checking && now<2500;now+=2) {
        feedback(&f,now,0); if(now%100==0) cmd(&f,CMD_GET_STATUS,NULL,0,now);
        follower_tick(&f,now);
        deliver_register_reply(&f,now);
        assert(!fc);
    }
    assert(f.phase==1 && gravity_bridge_ready());
    feedback(&f, now, 0); follower_tick(&f, now);
    assert(f.phase == 2 && fc == 7 && !f.enabled);
    now+=2; feedback(&f, now, 1); follower_tick(&f, now);
    assert(response == RSP_ACK && f.enabled == 127 && !f.gravity.attached);
    cmd(&f, CMD_SET_PAYLOAD, &attach, 1, now);
    assert(response == RSP_NACK);
    for (uint32_t end=now+4100; now < end; now += 2) {
        if (now % 100 == 0) cmd(&f, CMD_GET_STATUS, NULL, 0, now);
        feedback(&f, now, 1); follower_tick(&f, now);
    }
    assert(f.enabled == 127 && f.gravity.startup_scale == 1.f);
    feedback(&f,now,1);
    uint8_t follow_goal[24]={0};
    cmd(&f,CMD_FOLLOW_TARGET,follow_goal,sizeof(follow_goal),now);
    assert(response==RSP_NACK && !f.follow);
    cmd(&f,CMD_FOLLOW_START,NULL,0,now);
    assert(response==RSP_ACK && f.follow==1);
    sp_put_f32(follow_goal,.031f);
    cmd(&f,CMD_FOLLOW_TARGET,follow_goal,sizeof(follow_goal),now);
    assert(response==RSP_NACK && f.follow==1);
    sp_put_f32(follow_goal,.02f);
    cmd(&f,CMD_FOLLOW_TARGET,follow_goal,sizeof(follow_goal),now);
    assert(response==RSP_ACK && f.follow==2 && fabsf(f.follow_target[0])<1e-6f);
    uint32_t started=now;
    for (;now<started+650;now+=2) {
        feedback(&f,now,1);
        if(now%100==0) cmd(&f,CMD_GET_STATUS,NULL,0,now);
        follower_tick(&f,now);
        assert(f.enabled==127);
    }
    assert(fabsf(f.follow_target[0]-.02f)<1e-5f);
    feedback(&f,now,1); follower_tick(&f,now);
    assert(f.stopped && f.reason==2 && !f.enabled && !f.follow);
    puts("Follow alignment, slew and independent target watchdog PASS");
    /* Restore the preceding simulated enabled state for independent legacy cases. */
    f.stopped=false; f.reason=0; f.state=1; f.enabled=127; f.gravity_mode=true;
    f.gravity.startup_scale=1.f; f.last_frame=now;
    assert(gravity_bridge_install((float[7]){0}));
    feedback(&f,now,1);
    sp_put_f32(follow_goal,.251f);
    cmd(&f,CMD_FOLLOW_ALIGN,follow_goal,sizeof(follow_goal),now);
    assert(response==RSP_NACK && !f.follow);
    sp_put_f32(follow_goal,.15f);
    cmd(&f,CMD_FOLLOW_ALIGN,follow_goal,sizeof(follow_goal),now);
    assert(response==RSP_ACK && f.follow==3 && fabsf(f.follow_target[0])<1e-6f);
    sp_put_f32(follow_goal,.16f);
    cmd(&f,CMD_FOLLOW_TARGET,follow_goal,sizeof(follow_goal),now);
    assert(response==RSP_NACK && f.follow==3);
    sp_put_f32(follow_goal,.15f);
    const uint32_t align_start=now;
    for (now+=2; f.follow==3 && now<align_start+6000; now+=2) {
        feedback(&f,now,1);
        const float previous=f.follow_target[0];
        f.axis[0].raw_pm+=previous*ros_direction[0]*ros_ratio[0];
        if ((now-align_start)%200==0) {
            cmd(&f,CMD_GET_STATUS,NULL,0,now);
            cmd(&f,CMD_FOLLOW_TARGET,follow_goal,sizeof(follow_goal),now);
            assert(response==RSP_ACK);
        }
        follower_tick(&f,now);
        assert(f.enabled==127 && f.follow_target[0]-previous<=.000501f);
    }
    assert(f.follow==2 && fabsf(f.follow_target[0]-.15f)<1e-5f);
    cmd(&f,CMD_FOLLOW_STOP,NULL,0,now);
    assert(response==RSP_ACK && f.stopped && !f.enabled && !f.follow);
    puts("Automatic alignment, fixed target, measured arrival and continuous handoff PASS");
    f.stopped=false; f.reason=0; f.state=1; f.enabled=127; f.gravity_mode=true;
    f.gravity.startup_scale=1.f; f.last_frame=now;
    assert(gravity_bridge_install((float[7]){0}));
    cmd(&f, CMD_SET_PAYLOAD, &invalid, 1, now);
    assert(response == RSP_NACK && !f.gravity.attached);
    cmd(&f,CMD_SET_PAYLOAD,&attach,1,now);
    assert(response==RSP_NACK && !f.gravity.attached);
    feedback(&f,now,1);
    uint8_t grip[5]={GRAVITY_GRIPPER_GRIP};
    sp_put_f32(grip+1,f.axis[6].raw_pm);
    cmd(&f,CMD_GRIPPER,grip,5,now);
    assert(response==RSP_ACK && f.gripper.command.status==GRAVITY_GRIPPER_HOLDING);
    cmd(&f, CMD_SET_PAYLOAD, &attach, 1, now);
    assert(response == RSP_ACK && f.gravity.attached && f.gravity.payload_scale == 0.f);
    for (uint32_t end = now + 600; now < end; now += 2) {
        feedback(&f, now, 1); follower_tick(&f, now);
    }
    assert(f.gravity.payload_scale == 1.f);
    uint8_t open=GRAVITY_GRIPPER_OPEN;
    cmd(&f,CMD_GRIPPER,&open,1,now);
    assert(response==RSP_NACK && f.gripper.command.action==GRAVITY_GRIPPER_GRIP);
    cmd(&f,CMD_GRAVITY_HOME,NULL,0,now);
    assert(response==RSP_NACK && f.home.status==GRAVITY_HOME_IDLE);
    cmd(&f, CMD_SET_PAYLOAD, &detach, 1, now);
    feedback(&f, now, 1); follower_tick(&f, now);
    assert(response == RSP_ACK && f.gravity.payload_scale < 1.f && f.gravity.payload_scale > 0.f);
    for (uint32_t end=now+600;now<end;now+=2) {
        feedback(&f,now,1); follower_tick(&f,now);
    }
    assert(f.gravity.payload_scale==0.f);
    cmd(&f,CMD_GRAVITY_HOME,NULL,0,now);
    assert(response==RSP_ACK && f.home.status==GRAVITY_HOME_ACTIVE);
    cmd(&f,CMD_SET_PAYLOAD,&attach,1,now);
    assert(response==RSP_NACK && !f.gravity.attached);
    for (uint32_t end=now+1900;now<end;now+=2) {
        if(now%100==0) cmd(&f,CMD_GET_STATUS,NULL,0,now);
        feedback(&f,now,1); follower_tick(&f,now);
    }
    assert(f.enabled==127 && f.home.status==GRAVITY_HOME_SUCCEEDED);
    cmd(&f,CMD_GRAVITY_HOME,NULL,0,now);
    assert(response==RSP_NACK && f.home.status==GRAVITY_HOME_SUCCEEDED);
    puts("Serial home, payload interlock, persistent hold PASS");
    for (uint32_t end = now + COMM_MS + 20; now < end; now += 2) {
        feedback(&f, now, 1); follower_tick(&f, now);
    }
    assert(!f.enabled && f.stopped && f.reason == 3 && !f.gravity_mode);
    assert(!f.gravity.attached && f.gravity.payload_scale == 0.f && gripper_nonzero == 0);
    puts("Gravity explicit enable, ramp, payload and communication watchdog PASS");
    assert(!gravity_bridge_ready());
    puts("Local key gravity authorization PASS");
    follow_slew_test();
    stream_test();
    reference_boot_gravity();
    reference_per_axis_feedforward_limits();
}
