#include "uart_stream.h"
#include <string.h>
_Static_assert(sizeof(uart_diag_counts_t) == 40, "UART counter ABI");
_Static_assert(sizeof(uart_diag_first_t) == 96, "UART first ABI");
_Static_assert(sizeof(uart_diagnostics_t) == 164, "UART v1 ABI");
volatile uart_diagnostics_t uart_diagnostics;
static struct {
    uint8_t rx[512], tx[2048];
    unsigned rh, rt, th, tt;
    bool fault, waiting, first_claimed;
    uint32_t progress;
} s;
static unsigned rx_used(void) { return (s.rh + 512u - s.rt) % 512u; }
static unsigned tx_used(void) { return (s.th + 2048u - s.tt) % 2048u; }
/* Called only in IRQ or with PRIMASK held. Capture BEFORE queues are cleared.
 * Never dereference app/parser here: IRQ may precede follower_init. */
static void fault(unsigned source, unsigned reason, uint32_t sr, bool valid, uint32_t now)
{
    ++uart_diagnostics.counts.fault_count;
    if (!s.first_claimed) {
        s.first_claimed = true;
        uart_diagnostics.first.version = UART_DIAG_VERSION;
        uart_diagnostics.first.source = source;
        uart_diagnostics.first.reason = reason;
        uart_diagnostics.first.time_ms = now;
        uart_diagnostics.first.sr = sr;
        uart_diagnostics.first.sr_valid = valid;
        uart_diagnostics.first.rx_occupancy = rx_used();
        uart_diagnostics.first.tx_occupancy = tx_used();
        uart_diagnostics.first.progress_ms = s.progress;
        uart_diagnostics.first.counts = uart_diagnostics.counts;
    }
    s.fault = true;
}
void uart_stream_init(void)
{
    memset(&s, 0, sizeof s);
    uart_diagnostics = (uart_diagnostics_t){0};
    uart_diagnostics.version = UART_DIAG_VERSION;
    uart_diagnostics.size_bytes = sizeof uart_diagnostics;
}
void uart_stream_rx_irq(uint8_t byte, uint32_t sr)
{
    ++uart_diagnostics.counts.rx_total;
    unsigned next = (s.rh + 1u) % 512u;
    if (s.fault) return;
    if (next == s.rt) {
        ++uart_diagnostics.counts.rx_full;
        fault(UART_SOURCE_RX_IRQ, UART_FAULT_RX_FULL, sr, true, uart_now());
        return;
    }
    s.rx[s.rh] = byte; s.rh = next;
}
void uart_stream_error_irq(uint32_t sr)
{
    unsigned reason;
    ++uart_diagnostics.counts.rx_total;
    uart_diagnostics.latest_error_sr = sr;
    if (sr & UART_SR_PE) ++uart_diagnostics.counts.pe;
    if (sr & UART_SR_FE) ++uart_diagnostics.counts.fe;
    if (sr & UART_SR_NE) ++uart_diagnostics.counts.ne;
    if (sr & UART_SR_ORE) ++uart_diagnostics.counts.ore;
    if (sr & UART_SR_PE) reason = UART_FAULT_PE;
    else if (sr & UART_SR_FE) reason = UART_FAULT_FE;
    else if (sr & UART_SR_NE) reason = UART_FAULT_NE;
    else if (sr & UART_SR_ORE) reason = UART_FAULT_ORE;
    else return; /* Adapter contract: only real error SR causes a fault. */
    fault(UART_SOURCE_ERROR_IRQ, reason, sr, true, uart_now());
}
bool uart_stream_tx_irq(uint8_t *byte, uint32_t now)
{
    if (s.fault || s.tt == s.th) { uart_tx_irq_enable(false); return false; }
    *byte = s.tx[s.tt]; s.tt = (s.tt + 1u) % 2048u;
    ++uart_diagnostics.counts.tx_total;
    s.progress = now;
    if (s.tt == s.th) { s.waiting = false; uart_tx_irq_enable(false); }
    return true;
}
bool uart_stream_send(const uint8_t *data, uint16_t n)
{
    uint32_t key = uart_irq_lock();
    bool ok = !s.fault && n <= 2047u - tx_used();
    if (ok) {
        /* Whole frame copied before exposing TXEIE: stack-backed caller data
         * may be changed immediately on return. Never poll TXE or wait. */
        for (unsigned i = 0; i < n; ++i) {
            s.tx[s.th] = data[i]; s.th = (s.th + 1u) % 2048u;
        }
        if (n) {
            if (!s.waiting) { s.waiting = true; s.progress = uart_now(); }
            uart_tx_irq_enable(true);
        }
    } else if (!s.fault) {
        ++uart_diagnostics.counts.tx_full;
        fault(UART_SOURCE_SEND, UART_FAULT_TX_FULL, 0, false, uart_now());
    }
    uart_irq_unlock(key);
    return ok;
}
static void parser_snapshot(const follower_t *app, uint32_t now)
{
    uart_diagnostics.crc_good = app->parser.crc_ok;
    uart_diagnostics.crc_bad = app->parser.crc_bad;
    uart_diagnostics.parser_overflow = app->parser.overflow;
    uart_diagnostics.parser_service_ms = now;
    if (s.first_claimed && uart_diagnostics.first.magic != UART_DIAG_MAGIC) {
        uart_diagnostics.first.crc_good = app->parser.crc_ok;
        uart_diagnostics.first.crc_bad = app->parser.crc_bad;
        uart_diagnostics.first.parser_overflow = app->parser.overflow;
        uart_diagnostics.first.parser_service_ms = now;
        /* All fields are volatile uint32_t stores. Publish magic LAST. */
        uart_diagnostics.first.magic = UART_DIAG_MAGIC;
    }
}
static bool take_fault(follower_t *app, uint32_t now)
{
    if (!s.fault && s.waiting && now - s.progress >= 100u) {
        ++uart_diagnostics.counts.tx_stall;
        fault(UART_SOURCE_SERVICE, UART_FAULT_TX_STALL, 0, false, now);
    }
    if (!s.fault) return false;
    parser_snapshot(app, now);
    s.fault = false; s.rt = s.rh; s.tt = s.th; s.waiting = false;
    uart_tx_irq_enable(false);
    return true;
}
void uart_stream_service(follower_t *app, uint32_t now)
{
    for (unsigned budget = 0; budget < 128; ++budget) {
        uint32_t key = uart_irq_lock();
        /* TX IRQ may have advanced progress after caller captured now.
         * Sample the SAME monotonic clock only after excluding that IRQ;
         * otherwise unsigned now-progress underflows and falsely stalls TX. */
        now = uart_now();
        bool bad = take_fault(app, now);
        bool have = !bad && s.rt != s.rh;
        if (have) {
            uint8_t byte = s.rx[s.rt]; s.rt = (s.rt + 1u) % 512u;
            /* Serialize one parser byte against RX overflow/error so queued
             * enable/reset can never cross a pending transport fault. */
            follower_receive(app, byte, now);
        }
        /* Also commits a SEND fault raised by this parser byte, before any
         * next parser byte. The normal fault clear/stop remains take_fault. */
        parser_snapshot(app, now);
        uart_irq_unlock(key);
        if (bad) { sp_reset(&app->parser); follower_transport_fault(app); break; }
        if (!have) break;
    }
}
