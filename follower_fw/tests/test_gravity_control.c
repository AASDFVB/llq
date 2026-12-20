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
static uint8_t response;
static uint8_t read_motor, read_reg;
static bool send_can(uint8_t bus, uint16_t id, const uint8_t d[8])
{
    if (id == 0x7ff) { if(d[2]==0x33){read_motor=d[0];read_reg=d[3];} return true; }
    assert(id >= 1 && id <= 7);
    assert(bus == (id <= 3 ? 1 : 2));
    bool special = true;
    for (int i = 0; i < 7; ++i) special &= d[i] == 255;
    if (special) { if (d[7] == 0xfc) ++fc; }
    else {
        ++motions;
        if (id == 7 && ((d[6] & 15) * 256 + d[7]) != 2047) ++gripper_nonzero;
    }
    return true;
}
static void clear(void) {}
static bool serial(const uint8_t *data, uint16_t size)
{
    assert(size >= 6);
    response = data[1];
    return true;
}
static void cmd(follower_t *f, uint8_t c, const uint8_t *p, uint8_t n, uint32_t t)
{
    uint8_t frame[16];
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
        f->axis[i].raw_pm = i == 6 ? (ros_gripper_closed_xout+ros_gripper_open_xout)*.5f :
            -ros_xout_offset[i]*ros_direction[i]*ros_ratio[i];
    }
}

int main(void)
{
    follower_t f;
    uint8_t attach = 1, detach = 0, invalid = 2;
    follower_init(&f, (follower_io_t){send_can, clear, serial}, 0);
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
        if(read_motor) {
            unsigned i=read_motor-1; uint32_t raw=0; float v=0;
            switch(read_reg){case 7:raw=axis_config[i].master;break;
            case 0x15:v=ros_pmax[i];break;case 0x16:v=ros_vmax[i];break;
            case 0x17:v=ros_tmax[i];break;default:v=f.axis[i].raw_pm;break;}
            if(read_reg!=7) memcpy(&raw,&v,4);
            uint8_t d[8]={read_motor,0,0x33,read_reg,raw,raw>>8,raw>>16,raw>>24};
            read_motor=0; follower_feedback(&f,axis_config[i].bus,axis_config[i].master,d,8,now);
        }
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
}
