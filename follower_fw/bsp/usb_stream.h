#ifndef USB_STREAM_H
#define USB_STREAM_H
#include "follower.h"
/* All calls serialized by the board IRQ critical section, or USB ISR itself.
 * No parser, CAN, wait, allocation or USB transmit in a callback. */
typedef enum { USB_SEND_OK, USB_SEND_BUSY, USB_SEND_FAIL } usb_send_result_t;
typedef usb_send_result_t (*usb_start_fn)(uint8_t *, uint16_t);
void usb_stream_init(void);
void usb_stream_online(void);
void usb_stream_offline(void);
void usb_stream_suspend(void);
void usb_stream_rx(const uint8_t *data, uint32_t n);
void usb_stream_complete(void);
bool usb_stream_send(const uint8_t *data, uint16_t n);
void usb_stream_service(follower_t *app, uint32_t now, usb_start_fn start);
#endif
