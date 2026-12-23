/*
 * UART 二进制协议：帧编解码 + CRC16 + 字节流解析状态机。
 * 协议细节见 docs/02_UART通信协议.md。纯逻辑，无平台依赖。
 */
#ifndef SERIAL_PROTOCOL_H
#define SERIAL_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SP_SOF 0xAA
#define SP_MAX_PAYLOAD 120
#define SP_FRAME_OVERHEAD 6 /* SOF(1)+CMD(1)+SEQ(1)+LEN(1)+CRC16(2) */

/* PC → C 板 */
enum {
    CMD_SET_TARGET = 0x01,
    CMD_ENABLE = 0x02,
    CMD_DISABLE = 0x03,
    CMD_SET_GAINS = 0x04,
    CMD_SET_ZERO = 0x05,
    CMD_ESTOP = 0x06,
    CMD_RESET_STOP = 0x07,
    CMD_GET_STATUS = 0x08,
    CMD_SET_OFFSETS = 0x09,
    CMD_READ_REGISTER = 0x0A,
    CMD_ENABLE_GRAVITY = 0x0B,
    CMD_SET_PAYLOAD = 0x0C,
    CMD_GET_GRAVITY = 0x0D,
    CMD_GET_ROS_POSITION = 0x0E,
    CMD_GRAVITY_HOME = 0x0F,
    CMD_GET_HOME = 0x10,
    CMD_GRIPPER = 0x11,
    CMD_GET_GRIPPER = 0x12,
    CMD_FOLLOW_START = 0x13,
    CMD_FOLLOW_TARGET = 0x14,
    CMD_FOLLOW_STOP = 0x15,
    CMD_GET_FOLLOW = 0x16,
    CMD_FOLLOW_ALIGN = 0x17,
    CMD_GET_DIAG = 0x18,
    CMD_SET_STREAM = 0x19,
    CMD_SET_FOLLOW_SLEW = 0x1A,
};

/* C 板 → PC */
enum {
    RSP_STATUS = 0x81,
    RSP_ACK = 0x82,
    RSP_NACK = 0x83,
    RSP_INFO = 0x84,
    RSP_REGISTER = 0x85,
    RSP_GRAVITY = 0x86,
    RSP_ROS_POSITION = 0x87,
    RSP_HOME = 0x88,
    RSP_GRIPPER = 0x89,
    RSP_FOLLOW = 0x8a,
    RSP_STREAM = 0x8b,
};

/* 错误码 */
enum {
    SP_OK = 0,
    SP_ERR_BAD_LEN = 1,
    SP_ERR_BAD_PAYLOAD = 2,
    SP_ERR_UNKNOWN_CMD = 3,
    SP_ERR_STATE = 4,
};

/* 字节流解析器：喂入任意字节流，自动帧同步/校验 */
typedef struct {
    uint8_t buf[SP_MAX_PAYLOAD + SP_FRAME_OVERHEAD];
    uint8_t len;       /* 已收字节数 */
    uint8_t expect;    /* 期望总长 */
    uint8_t state;     /* 0=找SOF 1=收头 2=收载荷+CRC */
    uint32_t crc_ok;   /* 统计：通过校验帧数 */
    uint32_t crc_bad;  /* 统计：校验失败帧数 */
    uint32_t overflow; /* 统计：长度溢出丢弃帧数 */
} sp_parser_t;

/* CRC16-CCITT-FALSE：poly=0x1021 init=0xFFFF，无反射/无输出异或 */
uint16_t sp_crc16(const uint8_t *data, size_t len);

/* 初始化/复位解析器 */
void sp_reset(sp_parser_t *p);

/* 喂入一个字节；返回 true 表示刚解析出一条完整且校验通过的帧。
 * 完整帧内容与长度通过 sp_frame_cmd/sp_frame_payload 读取。 */
bool sp_feed(sp_parser_t *p, uint8_t byte);

/* 取最近一条完整帧的字段 */
uint8_t sp_frame_cmd(const sp_parser_t *p);
uint8_t sp_frame_seq(const sp_parser_t *p);
uint8_t sp_frame_len(const sp_parser_t *p);
const uint8_t *sp_frame_payload(const sp_parser_t *p);

/* 组帧到 buf（容量 ≥ len + SP_FRAME_OVERHEAD），返回总长 */
size_t sp_build(uint8_t *buf, uint8_t cmd, uint8_t seq,
                const uint8_t *payload, uint8_t len);

/* 载荷工具：小端读写 float32（ARM/x86 均为 LE，直接 memcpy） */
void sp_put_f32(uint8_t *dst, float v);
float sp_get_f32(const uint8_t *src);
void sp_put_i32(uint8_t *dst, int32_t v);
int32_t sp_get_i32(const uint8_t *src);
void sp_put_i16(uint8_t *dst, int16_t v);
int16_t sp_get_i16(const uint8_t *src);

#endif /* SERIAL_PROTOCOL_H */
