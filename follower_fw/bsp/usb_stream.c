#include "usb_stream.h"
#include <string.h>
/* Platform seam: preserve PRIMASK; host tests provide deterministic no-op locks. */
extern uint32_t usb_irq_lock(void);
extern void usb_irq_unlock(uint32_t key);
static struct {
    uint8_t rx[512], tx[2048], flight[64];
    unsigned rh, rt, th, tt;
    uint16_t active;
    bool online, fault, waiting;
    uint32_t since;
} s;
void usb_stream_init(void) { memset(&s, 0, sizeof s); }
void usb_stream_online(void) { s.online = true; }
void usb_stream_offline(void)
{
    /* Never fault for an unconfigured startup/reset. Once configured, every
     * reset/deinit/suspend/disconnect must stop, even with rapid reconnect. */
    if (s.online) s.fault = true;
    s.online = false;
    s.rh = s.rt = s.th = s.tt = s.active = 0;
    s.waiting = false;
}
void usb_stream_suspend(void)
{
    /* Unlike reset/deinit, suspend does not cancel the stack's IN transfer.
     * Retain ownership of flight until its eventual completion callback. */
    if (s.online) s.fault = true;
    s.online = false;
    s.rt = s.rh;
    s.th = (s.tt + s.active) % 2048;
}
void usb_stream_rx(const uint8_t *p, uint32_t n)
{
    if (!s.online || s.fault) return;
    if (n > 64 || n > 511u - ((s.rh + 512u - s.rt) % 512u)) {
        s.fault = true;
        return; /* Drop entire packet; never parse a truncated stream. */
    }
    for (uint32_t i = 0; i < n; ++i) {
        s.rx[s.rh] = p[i];
        s.rh = (s.rh + 1) % 512;
    }
}
void usb_stream_complete(void)
{
    if (s.active) {
        s.tt = (s.tt + s.active) % 2048;
        s.active = 0;
        s.waiting = false;
    }
}
bool usb_stream_send(const uint8_t *p, uint16_t n)
{
    uint32_t key = usb_irq_lock();
    bool ok = s.online && !s.fault && n <= 2047u - ((s.th + 2048u - s.tt) % 2048u);
    if (ok) for (unsigned i = 0; i < n; ++i) {
        s.tx[s.th] = p[i]; s.th = (s.th + 1) % 2048;
    }
    else s.fault = true;
    usb_irq_unlock(key);
    return ok;
}
static bool take_fault(void)
{
    bool bad = s.fault;
    if (bad) {
        s.fault = false;
        s.rt = s.rh;
        /* Do not overwrite the in-flight buffer before completion. */
        s.th = (s.tt + s.active) % 2048;
    }
    return bad;
}
void usb_stream_service(follower_t *f, uint32_t now, usb_start_fn start)
{
    /* Only this main-context function feeds the one existing parser. Critical
     * sections are bounded: at most one parser byte/frame or 64 TX bytes. */
    for (unsigned budget = 0; budget < 128; ++budget) {
        uint32_t key = usb_irq_lock();
        bool bad = take_fault();
        bool have = !bad && s.online && s.rt != s.rh;
        if (have) {
            uint8_t b = s.rx[s.rt]; s.rt = (s.rt + 1) % 512;
            follower_receive(f, b, now);
        }
        usb_irq_unlock(key);
        if (bad) {
            sp_reset(&f->parser);
            follower_transport_fault(f);
            break;
        }
        if (!have) break;
    }
    uint32_t key = usb_irq_lock();
    if (s.online && s.tt != s.th) {
        if (!s.waiting) { s.waiting = true; s.since = now; }
        if (now - s.since > 100) s.fault = true;
        else if (!s.active) {
            unsigned n = (s.th + 2048 - s.tt) % 2048;
            if (n > 64) n = 64;
            for (unsigned i = 0; i < n; ++i) s.flight[i] = s.tx[(s.tt + i) % 2048];
            /* Set active first: completion callback cannot race submission. */
            s.active = n;
            usb_send_result_t result = start(s.flight, n);
            if (result != USB_SEND_OK) s.active = 0;
            if (result == USB_SEND_FAIL) s.fault = true;
        }
    } else s.waiting = false;
    bool bad = take_fault();
    usb_irq_unlock(key);
    if (bad) { sp_reset(&f->parser); follower_transport_fault(f); }
}
