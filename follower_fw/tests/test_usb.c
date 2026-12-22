#include "usb_stack_stub.h"
#include "usb_cdc.h"
#include "usb_stream.h"
#include <assert.h>
#include <stdio.h>
int FS_Desc, USBD_CDC;
PCD_HandleTypeDef hpcd_USB_OTG_FS;
static USBD_HandleTypeDef *dev;
static USBD_CDC_HandleTypeDef cls;
static USBD_CDC_ItfTypeDef *cb;
static uint8_t *out, saved[64];
static uint16_t out_n;
static unsigned submitted, rearmed, can_frames;
static uint8_t submit_result;
extern usb_send_result_t follower_usb_start(uint8_t *, uint16_t);
void HAL_PCD_IRQHandler(PCD_HandleTypeDef *p) { (void)p; }
uint8_t USBD_Init(USBD_HandleTypeDef *p,void *d,uint8_t id) { (void)d;(void)id;dev=p;return 0; }
uint8_t USBD_RegisterClass(USBD_HandleTypeDef *p,void *c) { (void)p;(void)c;return 0; }
uint8_t USBD_CDC_RegisterInterface(USBD_HandleTypeDef *p,USBD_CDC_ItfTypeDef *c) { (void)p;cb=c;return 0; }
uint8_t USBD_Start(USBD_HandleTypeDef *p) { (void)p;return 0; }
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *p,uint8_t *b,uint16_t n) { (void)p;out=b;out_n=n;return 0; }
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *p,uint8_t *b) { (void)p;(void)b;return 0; }
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *p) {
 (void)p; ++submitted; memcpy(saved,out,out_n); if (!submit_result) cls.TxState=1; return submit_result;
}
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *p) { (void)p;++rearmed;return 0; }
static bool can_send(uint8_t bus,uint16_t id,const uint8_t *d) { (void)bus;(void)id;(void)d;++can_frames;return true; }
static void clear(void) {}
static follower_t f;
static void boot(void) {
 usb_stream_init(); cls.TxState=0;submitted=rearmed=can_frames=0;submit_result=0;
 assert(follower_usb_init());dev->dev_state=0;dev->pClassData=NULL;
 follower_init(&f,(follower_io_t){can_send,clear,usb_stream_send,0},0);
 assert(can_frames==7 && !f.enabled && !f.phase);
}
static void connect(void) { dev->dev_state=3;dev->pClassData=&cls;assert(cb->Init()==0); }
static void packet(uint8_t *p,uint32_t n) { assert(cb->Receive(p,&n)==0); }
static void complete(void) { uint32_t n=out_n;cls.TxState=0;assert(cb->TransmitCplt(out,&n,1)==0); }
static void service(uint32_t now) { usb_stream_service(&f,now,follower_usb_start); }
int main(void) {
 uint8_t frame[126],p[64]={0};
 boot(); cb->DeInit(); service(1); assert(!f.stopped); /* startup absent */
 connect(); unsigned n=sp_build(frame,CMD_GET_STATUS,7,NULL,0);
 packet(frame,3);service(2);assert(!submitted);
 packet(frame+3,n-3);assert(!submitted && f.last_frame==0); /* callback never parses */
 service(3); assert(f.last_frame==3 && submitted==1 && out_n==64);
 assert(saved[0]==0xaa && saved[1]==RSP_STATUS && saved[2]==7);
 uint8_t stable[64];memcpy(stable,out,64);service(4);assert(submitted==1 && !memcmp(stable,out,64));
 complete();service(5);assert(submitted==2 && out_n==16);complete();
 /* Stack busy is not a drop/fault, and stable ownership lasts until completion. */
 cls.TxState=1; assert(usb_stream_send(p,8));service(6);assert(submitted==2 && !f.stopped);
 cls.TxState=0;submit_result=USBD_BUSY;service(7);assert(submitted==3 && !f.stopped);
 submit_result=0;service(8);assert(submitted==4);complete();
 /* Disconnect invalidates a partial control, and reconnect never auto-enables. */
 n=sp_build(frame,CMD_ENABLE,8,NULL,0);packet(frame,3);service(9);
 cb->DeInit();connect();packet(frame+3,n-3);service(10);
 assert(f.stopped && f.reason==4 && !f.enabled && !f.phase);
 n=sp_build(frame,CMD_RESET_STOP,9,NULL,0);packet(frame,n);service(11);
 assert(!f.stopped && !f.enabled && !f.phase);
 /* Suspend must not release the buffer while the stack still owns it. */
 boot();connect();assert(usb_stream_send(p,64));service(1);
 memcpy(stable,out,64);usb_stream_suspend();service(2);usb_stream_online();
 assert(f.stopped && !memcmp(stable,out,64));
 complete();n=sp_build(frame,CMD_RESET_STOP,9,NULL,0);packet(frame,n);service(3);
 assert(!f.stopped && !f.enabled);
 /* RX overflow is all-or-nothing and fault precedes queued enable parsing. */
 boot();connect();n=sp_build(frame,CMD_ENABLE,8,NULL,0);packet(frame,n);
 for(unsigned i=0;i<8;++i)packet(p,64);
 service(2);assert(f.stopped && !f.phase && rearmed==9);
 /* No IN completion or permanent BUSY cannot hang or bypass watchdogs. */
 boot();connect();assert(usb_stream_send(p,64));service(1);service(102);
 assert(f.stopped && f.reason==4);
 boot();connect();cls.TxState=1;assert(usb_stream_send(p,8));service(1);service(102);assert(f.stopped);
 boot();connect();for(unsigned i=0;i<31;++i)assert(usb_stream_send(p,64));
 assert(!usb_stream_send(p,64));service(2);assert(f.stopped);
 boot();connect();n=sp_build(frame,CMD_GET_STATUS,1,NULL,0);packet(frame,n);
 submit_result=USBD_FAIL;service(2);assert(f.stopped);
 puts("USB callback/queue/single-parser/backpressure tests PASS");
}
