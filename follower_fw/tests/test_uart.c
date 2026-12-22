#include "uart_stream.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint32_t tick, mask;
static bool txirq;
static unsigned can_frames;
uint32_t uart_irq_lock(void) { uint32_t old=mask; mask=1; return old; }
void uart_irq_unlock(uint32_t old) { mask=old; }
void uart_tx_irq_enable(bool on) { txirq=on; }
uint32_t uart_now(void) { return tick; }
static bool can_send(uint8_t b,uint16_t id,const uint8_t *p) { (void)b;(void)id;(void)p;++can_frames;return true; }
static void clear(void) {}
static follower_t f;
static void boot(uint32_t now) {
 tick=now; mask=0;txirq=false;can_frames=0;uart_stream_init();
 follower_init(&f,(follower_io_t){can_send,clear,uart_stream_send,0},now);
 assert(can_frames==7 && !f.enabled && !f.phase);
}
static void service(uint32_t now) { tick=now;uart_stream_service(&f,now);assert(!mask); }
static void rx(const uint8_t *p,unsigned n) { for(unsigned i=0;i<n;++i) uart_stream_rx_irq(p[i], 0x20u); }
static unsigned drain(uint8_t *p,uint32_t now) {
 unsigned n=0;while(txirq) { uint8_t byte;if(uart_stream_tx_irq(&byte,now))p[n++]=byte; }return n;
}
static void diagnostics(void) {
 uint8_t data[2048]={0}, frame[126], byte;
 const uint32_t bits[]={UART_SR_PE,UART_SR_FE,UART_SR_NE,UART_SR_ORE};
 for(unsigned i=0;i<4;++i) {
  boot(10);assert(sizeof uart_diagnostics==164 && uart_diagnostics.version==1);
  assert(uart_diagnostics.size_bytes==164 && !uart_diagnostics.first.magic);
  /* Main parser counters deliberately differ from IRQ capture time. */
  assert(uart_stream_send(data,3));assert(uart_stream_tx_irq(&byte,11));
  unsigned n=sp_build(frame,CMD_ENABLE,1,NULL,0);rx(frame,n);
  tick=12;uart_stream_error_irq(bits[i]|0xe0u);
  assert(!uart_diagnostics.first.magic && uart_diagnostics.first.reason==i+1);
  assert(uart_diagnostics.first.source==UART_SOURCE_ERROR_IRQ);
  assert(uart_diagnostics.first.time_ms==12 && uart_diagnostics.first.sr==(bits[i]|0xe0u));
  assert(uart_diagnostics.first.sr_valid==1 && uart_diagnostics.first.rx_occupancy==n);
  assert(uart_diagnostics.first.tx_occupancy==2 && uart_diagnostics.first.progress_ms==11);
  assert(uart_diagnostics.first.counts.rx_total==n+1 && uart_diagnostics.first.counts.tx_total==1);
  uart_diag_first_t pending=uart_diagnostics.first;
  tick=13;uart_stream_error_irq(15u); /* Counts all bits; cannot replace first. */
  assert(uart_diagnostics.first.reason==pending.reason && uart_diagnostics.first.time_ms==12);
  f.parser.crc_ok=7;f.parser.crc_bad=8;f.parser.overflow=9;
  service(20);assert(f.stopped && !f.enabled && !f.phase && !txirq && !f.parser.state);
  assert(uart_diagnostics.first.magic==UART_DIAG_MAGIC && uart_diagnostics.first.version==1);
  assert(uart_diagnostics.first.crc_good==7 && uart_diagnostics.first.crc_bad==8);
  assert(uart_diagnostics.first.parser_overflow==9 && uart_diagnostics.first.parser_service_ms==20);
  assert(uart_diagnostics.counts.fault_count==2 && uart_diagnostics.counts.pe==(i==0?2u:1u));
  assert(uart_diagnostics.counts.fe==(i==1?2u:1u));
  assert(uart_diagnostics.counts.ne==(i==2?2u:1u));
  assert(uart_diagnostics.counts.ore==(i==3?2u:1u));
  uart_diag_first_t frozen=uart_diagnostics.first;
  n=sp_build(frame,CMD_RESET_STOP,2,NULL,0);rx(frame,n);service(21);
  assert(!f.stopped && !f.enabled); /* Explicit reset is unchanged, not auto recovery. */
  tick=22;uart_stream_error_irq(UART_SR_ORE);service(23);
  uart_diag_first_t after=uart_diagnostics.first;assert(memcmp(&frozen,&after,sizeof after)==0);
 }
 boot(0);for(unsigned i=0;i<512;++i)uart_stream_rx_irq(0,0x60);
 assert(uart_diagnostics.first.reason==UART_FAULT_RX_FULL);
 assert(uart_diagnostics.first.rx_occupancy==511 && uart_diagnostics.first.sr==0x60);
 assert(uart_diagnostics.first.counts.rx_total==512 && uart_diagnostics.counts.rx_full==1);
 uart_stream_rx_irq(0,0x20);assert(uart_diagnostics.counts.rx_total==513 && uart_diagnostics.counts.rx_full==1);
 service(1);assert(f.stopped && uart_diagnostics.first.magic==UART_DIAG_MAGIC);
 boot(30);assert(uart_stream_send(data,2047));assert(!uart_stream_send(data,1));
 assert(uart_diagnostics.first.reason==UART_FAULT_TX_FULL && uart_diagnostics.first.source==UART_SOURCE_SEND);
 assert(uart_diagnostics.first.tx_occupancy==2047 && uart_diagnostics.first.progress_ms==30);
 assert(!uart_diagnostics.first.sr_valid && uart_diagnostics.counts.tx_full==1);
 assert(!uart_stream_send(data,1));assert(uart_diagnostics.counts.fault_count==1);
 service(31);assert(f.stopped);
 boot(UINT32_MAX-50);assert(uart_stream_send(data,2));service(48);assert(!uart_diagnostics.first.magic);
 service(49);assert(f.stopped && uart_diagnostics.first.reason==UART_FAULT_TX_STALL);
 assert(uart_diagnostics.first.source==UART_SOURCE_SERVICE && uart_diagnostics.first.time_ms==49);
 assert(uart_diagnostics.first.progress_ms==UINT32_MAX-50 && uart_diagnostics.first.tx_occupancy==2);
 assert(uart_diagnostics.counts.tx_stall==1);service(50);assert(uart_diagnostics.counts.tx_stall==1);
 /* Unsigned diagnostic counter wrap through actual seam, no test-only implementation. */
 boot(0);uart_diagnostics.counts.rx_total=UINT32_MAX;uart_stream_rx_irq(0,0x20);
 assert(uart_diagnostics.counts.rx_total==0);
 uart_diagnostics.counts.tx_total=UINT32_MAX;assert(uart_stream_send(data,1));
 assert(uart_stream_tx_irq(&byte,1));assert(!uart_diagnostics.counts.tx_total);
 uart_diagnostics.counts.pe=UINT32_MAX;uart_diagnostics.counts.fault_count=UINT32_MAX;
 uart_stream_error_irq(UART_SR_PE);assert(!uart_diagnostics.counts.pe && !uart_diagnostics.counts.fault_count);
 assert(!uart_diagnostics.first.counts.fault_count);service(2);
 /* Real parser updates good/bad/overflow; live snapshot is main-service time. */
 boot(0);unsigned n=sp_build(frame,CMD_GET_STATUS,1,NULL,0);rx(frame,n);service(1);
 assert(uart_diagnostics.crc_good==1);frame[n-1]^=1;rx(frame,n);service(2);
 assert(uart_diagnostics.crc_bad==1);uint8_t invalid[]={0xaa,8,1,121};rx(invalid,sizeof invalid);service(3);
 assert(uart_diagnostics.parser_overflow==1 && uart_diagnostics.parser_service_ms==3);
}
int main(void) {
 diagnostics();
 uint8_t frame[126], out[2048], data[2048]; memset(data,0x5a,sizeof data);
 boot(0);service(1000);assert(!f.stopped && !txirq); /* no host = no pending TX timeout */
 unsigned n=sp_build(frame,CMD_GET_STATUS,7,NULL,0);
 rx(frame,3);service(1001);assert(!txirq);
 rx(frame+3,n-3);assert(f.last_frame==0 && !txirq); /* IRQ never parses */
 service(1002);assert(f.last_frame==1002 && txirq);
 assert(drain(out,1003)==80);assert(out[1]==RSP_STATUS && out[2]==7 && out[73]==RSP_ACK);
 /* Stable, complete, ordered queue copy (including wrap) and PRIMASK restore. */
 boot(0);mask=1;assert(uart_stream_send(data,2000));assert(mask==1);mask=0;
 memset(data,0x66,2000);assert(drain(out,1)==2000);
 for(unsigned i=0;i<2000;++i)assert(out[i]==0x5a);
 assert(uart_stream_send(data,2047));assert(drain(out,2)==2047);
 for(unsigned i=0;i<2047;++i)assert(out[i]==(i<2000?0x66:0x5a));
 boot(0);assert(uart_stream_send(data,2047));assert(!uart_stream_send(data,1));service(1);assert(f.stopped && !txirq);
 /* RX overflow/errors drop queued enable before parser, clear old partial frame. */
 boot(0);n=sp_build(frame,CMD_ENABLE,8,NULL,0);rx(frame,n);
 for(unsigned i=0;i<512;++i)uart_stream_rx_irq(0, 0x20u);
 service(1);assert(f.stopped && !f.phase && !f.enabled);
 boot(0);rx(frame,3);service(1);uart_stream_error_irq(UART_SR_ORE | 0x20u);rx(frame+3,n-3);service(2);
 assert(f.stopped && !f.phase && !f.enabled);
 n=sp_build(frame,CMD_RESET_STOP,9,NULL,0);rx(frame,n);service(3);assert(!f.stopped && !f.enabled);
 /* Main-loop service bounded to 128 bytes; final request waits next service. */
 boot(0);for(unsigned i=0;i<128;++i)uart_stream_rx_irq(0, 0x20u);n=sp_build(frame,CMD_GET_STATUS,1,NULL,0);rx(frame,n);
 service(1);assert(!txirq);service(2);assert(txirq);drain(out,3);
 /* Stall faults at 100ms (including wrap); progress renews, idle never faults. */
 boot(0);assert(uart_stream_send(data,2));service(99);assert(!f.stopped);service(100);assert(f.stopped);
 boot(UINT32_MAX-50);assert(uart_stream_send(data,2));service(48);assert(!f.stopped);service(49);assert(f.stopped);
 boot(0);assert(uart_stream_send(data,2));uint8_t byte;assert(uart_stream_tx_irq(&byte,99));service(100);assert(!f.stopped);
 assert(uart_stream_tx_irq(&byte,198));service(400);assert(!f.stopped);
 /* Field repro: main captured 13069, then TX IRQ progressed at 13070.
  * Actual clock read under PRIMASK must replace the stale caller timestamp. */
 boot(13068);assert(uart_stream_send(data,2));
 assert(uart_stream_tx_irq(&byte,13070));tick=13070;
 uart_stream_service(&f,13069);
 assert(!f.stopped && !uart_diagnostics.first.magic && !uart_diagnostics.counts.tx_stall);
 service(13169);assert(!f.stopped);
 service(13170);assert(f.stopped && uart_diagnostics.first.reason==UART_FAULT_TX_STALL);
 /* Same race across uint32 HAL tick wrap. */
 boot(UINT32_MAX-1);assert(uart_stream_send(data,2));
 assert(uart_stream_tx_irq(&byte,0));tick=0;
 uart_stream_service(&f,UINT32_MAX);assert(!f.stopped);
 service(99);assert(!f.stopped);service(100);assert(f.stopped);
 puts("UART bounded IRQ seam/queue/parser/overflow/error/100ms/stale-clock tests PASS");
}
