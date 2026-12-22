#include "follower.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static uint8_t last[128];
static uint16_t last_n;
static int sent, clears;
static bool fail;
static bool can(uint8_t b, uint16_t id, const uint8_t*d)
{
    assert(b == 1||b == 2);
    assert(id == 0x7ff||(id >= 1&&id <= 7));
    if (id == 0x7ff)
    {
        assert(d[2] == 0xcc);
        assert(d[0] >= 1&&d[0] <= 7);
    }
    sent++;
    return !fail;
}
static void clear(void)
{
    clears++;
}
static bool serial(const uint8_t*d, uint16_t n)
{
    memcpy(last, d, n);
    last_n = n;
    return true;
}
static follower_io_t io = {
    can, clear, serial, 0
};
static void cmd(follower_t*f, uint8_t c, const uint8_t*p, uint8_t n, uint32_t t)
{
    uint8_t b[126];
    size_t z = sp_build(b, c, 42, p, n);
    for (size_t i = 0; i < z; i++)
    {
        follower_receive(f, b[i], t);
    }
}
static void feedback(follower_t*f, uint32_t t, uint8_t err)
{
    for (int i = 0; i < 7; i++)
    {
        /* Encode the configured zero as the raw position this synthetic feedback
         * reports, so a zero-offset change cannot push the test itself out of
         * range (the status/limit assertions then only test firmware logic). */
        const axis_config_t*c = &axis_config[i];
        const float motor = c->direction * c->ratio * (0.0f - c->offset);
        const uint32_t code = (uint32_t)lrintf((motor / c->pmax + 1.0f) * 0.5f * 65535.0f);
        uint8_t d[8] = {
            (uint8_t)((err << 4) | (i + 1)),
            (uint8_t)(code >> 8), (uint8_t)code,
            0x80,
            0,
            0, 25, 30
        };
        follower_feedback(f, axis_config[i].bus, 0x11 + i, d, 8, t);
    }
}
static void enabled(follower_t*f)
{
    fail = false;
    follower_init(f, io, 0);
    feedback(f, 1, 0);
    cmd(f, 2, NULL, 0, 2);
    assert(f->phase == 1);
    feedback(f, 3, 0);
    follower_tick(f, 4);
    assert(f->phase == 2&&f->enabled == 0);
    feedback(f, 5, 1);
    follower_tick(f, 6);
    assert(f->enabled == 127&&f->state == 1&&last[1] == 0x82);
}
int main(void)
{
    assert(sp_crc16((const uint8_t*)"123456789", 9) == 0x29b1);
    follower_t f;
    follower_init(&f, io, 0);
    assert(f.state == 0&&f.enabled == 0);
    const int boot_sent = sent;
    cmd(&f, CMD_ENABLE_GRAVITY, NULL, 0, 0);
    assert(last[1] == RSP_NACK && !f.phase && !f.enabled && sent == boot_sent);
    /* The diagnostic query must not enable or clear the calibration gate. */
    cmd(&f, CMD_GET_ROS_POSITION, NULL, 0, 0);
    assert(last[1] == RSP_ACK && last[4] == CMD_GET_ROS_POSITION);
    assert(!f.phase && !f.enabled && sent == boot_sent);
    /* Even a valid local gesture and fresh serial/axis feedback cannot
     * bypass the production commissioning gate. */
    follower_key_sample(&f,false,0);
    follower_key_sample(&f,false,40);
    follower_key_sample(&f,true,50);
    cmd(&f,CMD_GET_STATUS,NULL,0,1050);
    feedback(&f,1050,0);
    follower_key_sample(&f,true,1050);
    assert(!f.phase && !f.enabled && sent == boot_sent);
    follower_init(&f, io, 0);
    uint8_t status[66];
    follower_status(&f, status);
    assert(status[2] & 1);
    feedback(&f, 0, 0);
    follower_status(&f, status);
    assert(!(status[2] & 1));
    cmd(&f, 8, NULL, 0, 0);
    assert(last_n == 8&&last[4] == 8);
    cmd(&f, 2, NULL, 0, 2);
    follower_tick(&f, 242);
    assert(f.enabled == 0&&!f.phase&&last[1] == 0x83);
    enabled(&f);
    uint8_t p[29] = {
        0
    };
    for (int i = 0; i < 7; i++)
    {
        sp_put_f32(p + 1 + i * 4, .5f);
    }
    float anchor = f.axis[0].command;
    cmd(&f, 1, p, 29, 7);
    follower_tick(&f, 8);
    assert(f.state == 2&&fabsf(f.axis[0].command - anchor - .0005f) < 1e-6);
    p[0] = 1;
    cmd(&f, 1, p, 29, 9);
    assert(last[1] == 0x83);
    p[0] = 0;
    sp_put_f32(p + 1, NAN);
    cmd(&f, 1, p, 29, 9);
    assert(last[1] == 0x83);
    sp_put_f32(p + 1, 100);
    cmd(&f, 1, p, 29, 9);
    assert(last[1] == 0x83);
    cmd(&f, 6, NULL, 0, 10);
    assert(f.state == 3&&f.enabled == 127&&clears > 0);
    float frozen = f.axis[0].command;
    feedback(&f, 11, 1);
    follower_tick(&f, 12);
    assert(f.axis[0].command == frozen);
    cmd(&f, 2, NULL, 0, 13);
    assert(last[1] == 0x83);
    cmd(&f, 7, NULL, 0, 14);
    assert(f.state == 0&&!f.enabled);
    cmd(&f, 1, p, 29, 15);
    assert(last[1] == 0x83);
    enabled(&f);
    follower_tick(&f, 90);
    assert(f.state == 3&&f.reason == 4&&f.enabled == 0);
    enabled(&f);
    for (uint32_t t = 8; t <= 1008; t += 2)
    {
        feedback(&f, t, 1);
        follower_tick(&f, t);
    }
    assert(f.state == 3&&f.reason == 3&&f.enabled == 127);
    enabled(&f);
    for (int i = 0; i < 7; i++)
    {
        sp_put_f32(p + 1 + i * 4, .1f);
    }
    cmd(&f, 1, p, 29, 7);
    for (uint32_t t = 8; t <= 1020; t += 2)
    {
        feedback(&f, t, 1);
        if (t % 50 == 0)
        {
            cmd(&f, 8, NULL, 0, t);
        }
        follower_tick(&f, t);
    }
    assert(f.state == 3&&f.reason == 2);
    enabled(&f);
    fail = true;
    follower_tick(&f, 8);
    assert(f.state == 3&&!f.enabled);
    fail = false;
    follower_init(&f, io, 0);
    cmd(&f, 2, NULL, 0, 2);
    cmd(&f, 6, NULL, 0, 3);
    feedback(&f, 4, 0);
    follower_tick(&f, 4);
    assert(f.state == 3&&!f.phase&&!f.enabled);
    follower_init(&f, io, 0xfffffff0u);
    feedback(&f, 0xfffffff1u, 0);
    follower_tick(&f, 2);
    assert(!f.enabled);
    follower_init(&f, io, 0);
    feedback(&f, 0, 0);
    uint8_t bad_fb[8] = {0x85,0x80,0,0x80,0x0f,0xff,140,150};
    follower_feedback(&f, 2, 0x15, bad_fb, 8, 0);
    assert(fabsf(f.axis[4].tau - 28.0f) < 0.001f);
    assert(f.axis[4].temperature == 127);
    follower_status(&f, status);
    assert(status[2] & 1);
    enabled(&f);
    follower_transport_fault(&f);
    int previous_clears = clears;
    follower_transport_fault(&f);
    follower_tick(&f, 8);
    assert(clears == previous_clears);
    fail = true;
    cmd(&f, 7, NULL, 0, 9);
    assert(f.stopped && last[1] == 0x83);
    fail = false;
    puts(
        "PASS: CRC, configuration, disabled polling, two-phase enable, timeout, rate limit, nonfinite/range/flag rejection, ESTOP hold/fallback, reset, comm/target/feedback watchdogs, TX fault, enable cancellation, timer wrap");
    return 0;
}
