#include "status_beacon.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
static unsigned sends;
static uint8_t wire[72];
static bool fail;
static bool send(const uint8_t *d,uint16_t n) { assert(n==72);memcpy(wire,d,n);++sends;return !fail; }
static bool can(uint8_t b,uint16_t id,const uint8_t *d) {(void)b;(void)id;(void)d;return true;}
static void clear(void) {}
int main(void) {
 follower_t f; follower_io_t io={can,clear,send,0};follower_init(&f,io,0);
 status_beacon_t b={0,0};uint32_t frame=f.last_frame,target=f.last_target;
 status_beacon_tick(&b,&f,499);assert(!sends);
 status_beacon_tick(&b,&f,500);assert(sends==1 && wire[0]==0xaa && wire[1]==RSP_STATUS && wire[2]==0 && wire[3]==66);
 assert(sp_crc16(wire+1,69)==((uint16_t)wire[70]|((uint16_t)wire[71]<<8)));
 assert(!f.enabled && !f.state && f.last_frame==frame && f.last_target==target);
 status_beacon_tick(&b,&f,5000);assert(sends==2 && wire[2]==1);
 status_beacon_tick(&b,&f,5000);assert(sends==2);
 fail=true;status_beacon_tick(&b,&f,5500);assert(f.tx_fault && f.stopped && !f.enabled);
 fail=false;status_beacon_tick(&b,&f,6000);assert(sends==4); /* fault status still emitted */
 b.last=UINT32_MAX-249u;status_beacon_tick(&b,&f,250);assert(sends==5);
 puts("2Hz unsolicited CRC STATUS/no catchup/watchdog unchanged/no enable/fault reporting/wrap PASS");
}
