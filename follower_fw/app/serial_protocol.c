#include "serial_protocol.h"

#include <string.h>

/* ---------- CRC16-CCITT-FALSE ---------- */

uint16_t sp_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000u)
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else
                crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* ---------- 解析器 ---------- */

void sp_reset(sp_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

bool sp_feed(sp_parser_t *p, uint8_t byte)
{
    switch (p->state) {
    case 0: /* 找 SOF */
        if (byte == SP_SOF) {
            p->buf[0] = byte;
            p->len = 1;
            p->state = 1;
        }
        return false;

    case 1: /* 收 CMD/SEQ/LEN 头 */
        p->buf[p->len++] = byte;
        if (p->len == 4) {
            uint8_t plen = p->buf[3];
            if (plen > SP_MAX_PAYLOAD) {
                p->overflow++;
                p->state = 0;
                return false;
            }
            p->expect = (uint8_t)(SP_FRAME_OVERHEAD + plen);
            p->state = 2;
        }
        return false;

    case 2: /* 收载荷 + CRC */
        p->buf[p->len++] = byte;
        if (p->len == p->expect) {
            p->state = 0;
            uint16_t crc_rx =
                (uint16_t)(p->buf[p->expect - 2] | (p->buf[p->expect - 1] << 8));
            uint16_t crc_calc = sp_crc16(&p->buf[1], p->expect - 3);
            if (crc_rx == crc_calc) {
                p->crc_ok++;
                return true;
            }
            p->crc_bad++;
            return false;
        }
        return false;

    default:
        p->state = 0;
        return false;
    }
}

uint8_t sp_frame_cmd(const sp_parser_t *p) { return p->buf[1]; }
uint8_t sp_frame_seq(const sp_parser_t *p) { return p->buf[2]; }
uint8_t sp_frame_len(const sp_parser_t *p) { return p->buf[3]; }
const uint8_t *sp_frame_payload(const sp_parser_t *p) { return &p->buf[4]; }

/* ---------- 组帧 ---------- */

size_t sp_build(uint8_t *buf, uint8_t cmd, uint8_t seq, const uint8_t *payload,
                uint8_t len)
{
    buf[0] = SP_SOF;
    buf[1] = cmd;
    buf[2] = seq;
    buf[3] = len;
    if (len > 0) memcpy(&buf[4], payload, len);
    uint16_t crc = sp_crc16(&buf[1], (size_t)len + 3);
    buf[4 + len] = (uint8_t)(crc & 0xFF);
    buf[5 + len] = (uint8_t)(crc >> 8);
    return (size_t)len + SP_FRAME_OVERHEAD;
}

/* ---------- 载荷工具 ---------- */

void sp_put_f32(uint8_t *dst, float v) { memcpy(dst, &v, 4); }
float sp_get_f32(const uint8_t *src)
{
    float v;
    memcpy(&v, src, 4);
    return v;
}
void sp_put_i32(uint8_t *dst, int32_t v) { memcpy(dst, &v, 4); }
int32_t sp_get_i32(const uint8_t *src)
{
    int32_t v;
    memcpy(&v, src, 4);
    return v;
}
void sp_put_i16(uint8_t *dst, int16_t v) { memcpy(dst, &v, 2); }
int16_t sp_get_i16(const uint8_t *src)
{
    int16_t v;
    memcpy(&v, src, 2);
    return v;
}
