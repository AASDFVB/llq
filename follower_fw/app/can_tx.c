#include "can_tx.h"
#include <string.h>
volatile can_diagnostics_t can_diagnostics;
static uint32_t completion(unsigned m) { return 1u << (8u*m); }
void can_tx_init(can_tx_t *s, can_tx_adapter_t hw)
{
    memset(s,0,sizeof *s); s->hw=hw;
    memset((void *)&can_diagnostics,0,sizeof can_diagnostics);
}
void can_tx_record_fault(can_tx_t *s, unsigned b, unsigned mailbox, unsigned source,
                         unsigned reason, uint32_t age, uint32_t now)
{
    can_tx_status_t r=s->hw.status(b);
    volatile can_bus_diag_t *d=&can_diagnostics.bus[b];
    d->tsr=r.tsr; d->esr=r.esr; d->rf0r=r.rf0r; d->reason=reason; ++d->faults;
    volatile can_first_fault_t *f=&can_diagnostics.first;
    if (f->magic==CAN_DIAG_MAGIC) return;
    f->version=CAN_DIAG_VERSION; f->source=source; f->reason=reason;
    f->bus=b+1; f->mailbox=mailbox; f->tsr=r.tsr; f->esr=r.esr;
    f->age_ms=age; f->time_ms=now;
    for (unsigned n=0;n<2;++n) {
        f->active_mask |= (uint32_t)s->bus[n].active << (n*3);
        if (s->bus[n].head!=s->bus[n].tail) f->queued_mask |= 1u<<n;
    }
    /* Board fills follower masks immediately before service/fault call. */
    f->magic=CAN_DIAG_MAGIC;
}
static bool fault(can_tx_t *s, unsigned b, unsigned m, unsigned reason, uint32_t age, uint32_t now)
{ can_tx_record_fault(s,b,m,1,reason,age,now); return false; }
bool can_tx_enqueue(can_tx_t *s, unsigned bus, uint16_t id, const uint8_t data[8], uint32_t now)
{
    if (bus<1 || bus>2) return false;
    can_tx_bus_t *b=&s->bus[bus-1]; unsigned next=(b->head+1)%64;
    if (next==b->tail) return fault(s,bus-1,UINT32_MAX,CAN_FAULT_QUEUE,0,now);
    can_tx_frame_t *f=&b->queue[b->head];
    f->id=id; memcpy(f->data,data,8); f->queued=now; f->retries=0; b->head=next;
    return true;
}
void can_tx_cancel(can_tx_t *s)
{
    for (unsigned n=0;n<2;++n) {
        can_tx_bus_t *b=&s->bus[n]; b->head=b->tail=0;
        b->cancelling |= b->active; b->active=0;
        /* Retain original age solely until abort acknowledgement; it is not
         * active frame metadata and can never classify that completion. */
        s->hw.abort(n); ++can_diagnostics.bus[n].cancelled;
        /* Do NOT drop cancelling until RQCP: abort is asynchronous. A later
         * service drains the old completion before this slot may be reused. */
    }
}
bool can_tx_service(can_tx_t *s, uint32_t now)
{
    for (unsigned n=0;n<2;++n) {
        can_tx_bus_t *b=&s->bus[n]; can_tx_status_t r=s->hw.status(n);
        volatile can_bus_diag_t *d=&can_diagnostics.bus[n];
        d->tsr=r.tsr; d->esr=r.esr; d->rf0r=r.rf0r;
        for (unsigned m=0;m<3;++m) {
            unsigned bit=1u<<m; uint32_t flags=(r.tsr>>(8*m))&15u;
            if (b->cancelling & bit) {
                if (flags&1u) {
                    s->hw.ack(n,completion(m)); b->cancelling &= ~bit;
                    memset(&b->flight[m],0,sizeof b->flight[m]);
                } else if (now-b->flight[m].queued>CAN_TX_MAX_AGE_MS)
                    return fault(s,n,m,CAN_FAULT_AGE,now-b->flight[m].queued,now);
                continue;
            }
            if (!(b->active&bit)) {
                if (flags&1u) s->hw.ack(n,completion(m));
                continue;
            }
            can_tx_frame_t *f=&b->flight[m]; uint32_t age=now-f->queued;
            if (age>CAN_TX_MAX_AGE_MS) return fault(s,n,m,CAN_FAULT_AGE,age,now);
            if (!(flags&1u)) continue;
            /* TERR dominates ALST/TXOK; only unambiguous success or pure
             * arbitration loss is recoverable. Snapshot precedes W1C. */
            if (flags&8u) return fault(s,n,m,CAN_FAULT_TERR,age,now);
            if (flags==3u) { ++d->txok; }
            else if (flags==5u) {
                ++d->alst;
                if (f->retries>=CAN_TX_MAX_ALST_RETRIES)
                    return fault(s,n,m,CAN_FAULT_RETRY_LIMIT,age,now);
                unsigned previous=(b->tail+63)%64;
                if (previous==b->head) return fault(s,n,m,CAN_FAULT_QUEUE,age,now);
                ++f->retries; ++d->retries;
                b->queue[previous]=*f; b->tail=previous;
            } else return fault(s,n,m,CAN_FAULT_UNKNOWN,age,now);
            s->hw.ack(n,completion(m)); b->active &= ~bit;
            memset(f,0,sizeof *f);
        }
        while (b->head!=b->tail) {
            can_tx_frame_t *f=&b->queue[b->tail]; uint32_t age=now-f->queued;
            if (age>CAN_TX_MAX_AGE_MS) return fault(s,n,UINT32_MAX,CAN_FAULT_AGE,age,now);
            /* One in-flight frame per bus preserves command order across ALST.
             * Other mailboxes are hardware capacity, not extra FIFO ordering. */
            if (b->active || b->cancelling) break;
            r=s->hw.status(n);
            unsigned free=((r.tsr>>26)&7u) & ~(b->active|b->cancelling);
            if (!free) break;
            /* All stale completion has been acknowledged above before submit. */
            unsigned m=3;
            if (!s->hw.submit(n,f->id,f->data,&m) || m>=3 || !(free&(1u<<m)))
                return fault(s,n,UINT32_MAX,CAN_FAULT_SUBMIT,age,now);
            b->flight[m]=*f; b->active |= 1u<<m; b->tail=(b->tail+1)%64;
        }
    }
    return true;
}
