#include "can_tx.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static can_tx_status_t regs[2];
static unsigned occupied[2], submissions;
static uint16_t sent_id[32];
static can_tx_status_t status(unsigned b) { can_tx_status_t r=regs[b]; r.tsr |= (7u & ~occupied[b])<<26; return r; }
static bool submit(unsigned b, uint16_t id, const uint8_t d[8], unsigned *m)
{
    (void)d;
    for (*m=0; *m<3; ++*m) if (!(occupied[b] & (1u<<*m))) {
        occupied[b] |= 1u<<*m; sent_id[submissions++]=id; return true;
    }
    return false;
}
static void ack(unsigned b, uint32_t mask)
{
    for (unsigned m=0;m<3;++m) if (mask & (1u<<(8*m))) regs[b].tsr &= ~(15u<<(8*m));
}
static void abort_bus(unsigned b) { (void)b; /* intentionally delayed completion */ }
static void complete(unsigned b, unsigned m, unsigned flags)
{ occupied[b] &= ~(1u<<m); regs[b].tsr |= (1u|flags)<<(8*m); }
static can_tx_t s;
static uint8_t data[8]={0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfd};
static void reset(void)
{
    memset(regs,0,sizeof regs); memset(occupied,0,sizeof occupied); submissions=0;
    can_tx_adapter_t a={status,submit,ack,abort_bus}; can_tx_init(&s,a);
}
int main(void)
{
    reset();
    assert(can_tx_enqueue(&s,1,0x101,data,0)); assert(can_tx_service(&s,0));
    complete(0,0,4); /* pure ALST is not a transport failure */
    assert(can_tx_service(&s,1)); assert(submissions==2); assert(sent_id[1]==0x101);
    complete(0,0,2); assert(can_tx_service(&s,2));
    assert(can_diagnostics.bus[0].txok==1 && can_diagnostics.bus[0].retries==1);
    puts("CAN ALST -> same frame -> TXOK passed");
    reset(); assert(can_tx_enqueue(&s,1,0x101,data,100)); assert(can_tx_service(&s,100));
    complete(0,0,4); assert(can_tx_service(&s,105));
    complete(0,0,4); assert(!can_tx_service(&s,111));
    assert(can_diagnostics.first.reason==CAN_FAULT_AGE && can_diagnostics.first.age_ms==11);
    assert(can_diagnostics.first.tsr & 4u); /* before completion clear */
    uint32_t first_time=can_diagnostics.first.time_ms;
    can_tx_record_fault(&s,1,2,2,CAN_FAULT_RX_READ,0,999);
    assert(can_diagnostics.first.time_ms==first_time && can_diagnostics.first.bus==1);
    reset(); assert(can_tx_enqueue(&s,1,1,data,0)); assert(can_tx_service(&s,0));
    for (unsigned i=1;i<=3;++i) { complete(0,0,4); assert(can_tx_service(&s,i)); }
    complete(0,0,4); assert(!can_tx_service(&s,4));
    assert(can_diagnostics.first.reason==CAN_FAULT_RETRY_LIMIT && submissions==4);
    reset(); assert(can_tx_enqueue(&s,1,1,data,0)); assert(can_tx_service(&s,0));
    complete(0,0,12); assert(!can_tx_service(&s,1));
    assert(can_diagnostics.first.reason==CAN_FAULT_TERR && submissions==1);
    reset(); assert(can_tx_enqueue(&s,1,1,data,0)); assert(can_tx_service(&s,0));
    complete(0,0,0); assert(!can_tx_service(&s,1));
    assert(can_diagnostics.first.reason==CAN_FAULT_UNKNOWN);
    reset(); assert(can_tx_enqueue(&s,1,0x101,data,0)); assert(can_tx_service(&s,0));
    can_tx_cancel(&s); assert(can_tx_enqueue(&s,1,0x102,data,1));
    assert(can_tx_service(&s,1)); assert(submissions==1); /* wait old abort */
    complete(0,0,0); assert(can_tx_service(&s,2)); assert(submissions==2);
    complete(0,0,2); assert(can_tx_service(&s,3));
    assert(can_diagnostics.bus[0].txok==1 && !can_diagnostics.first.magic);
    reset(); assert(can_tx_enqueue(&s,1,1,data,0)); assert(can_tx_service(&s,0));
    can_tx_cancel(&s); assert(!can_tx_service(&s,11));
    assert(can_diagnostics.first.reason==CAN_FAULT_AGE); /* no queued frame needed */
    reset();
    for (unsigned i=0;i<4;++i) assert(can_tx_enqueue(&s,1,0x101+i,data,50));
    assert(can_tx_service(&s,50)); assert(submissions==1);
    complete(0,0,4); assert(can_tx_service(&s,51)); assert(sent_id[1]==0x101);
    for (unsigned i=2;i<=5;++i) { complete(0,0,2); assert(can_tx_service(&s,50+i)); }
    assert(submissions==5 && sent_id[4]==0x104);
    reset(); /* USB init completed at real HAL tick 250, before initial FD */
    assert(can_tx_enqueue(&s,1,0x101,data,250)); assert(can_tx_service(&s,250));
    complete(0,0,2); assert(can_tx_service(&s,251)); assert(!can_diagnostics.first.magic);
    reset(); /* old startup order reproduces >10ms queue-age lock-stop */
    assert(can_tx_enqueue(&s,1,0x101,data,0)); assert(!can_tx_service(&s,250));
    assert(can_diagnostics.first.reason==CAN_FAULT_AGE);
    reset(); assert(can_tx_enqueue(&s,1,1,data,UINT32_MAX-5));
    assert(can_tx_service(&s,2)); complete(0,0,2); assert(can_tx_service(&s,3));
    puts("CAN age, retry bound, TERR, unknown, cancel, 4 axes, startup USB, wrap passed");
}
