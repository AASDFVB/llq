/* Offline regression: completed-before-cancel must not await a phantom abort ACK.
 * Public can_tx API + bxCAN W1C model. Default uses production can_abort.h
 * operation; --legacy reproduces the previous HAL TSR read/modify/write bug.
 * --delayed still requires real abort completion before reusing a busy mailbox.
 * Register behavior is modeled; no device access or claim of physical timing.
 */
#include "can_tx.h"
#include "can_abort.h"
#include <stdio.h>
#include <string.h>

#define TME_ALL (7u << 26)
#define RQCP_ALL 0x00010101u
#define ABRQ(m) (1u << (7u + 8u * (m)))
static can_tx_status_t regs[2];
static unsigned submissions;
static bool direct_abort;
static const uint8_t data[8] = {255,255,255,255,255,255,255,253};

static can_tx_status_t status(unsigned b) { return regs[b]; }
static void ack(unsigned b, uint32_t written)
{
    for (unsigned m = 0; m < 3; ++m)
        if (written & (1u << (8u*m))) regs[b].tsr &= ~(15u << (8u*m));
}
static bool submit(unsigned b, uint16_t id, const uint8_t bytes[8], unsigned *m)
{
    (void)id; (void)bytes;
    for (*m = 0; *m < 3; ++*m) {
        if (regs[b].tsr & (1u << (26u + *m))) {
            regs[b].tsr &= ~(1u << (26u + *m));
            ++submissions;
            return true;
        }
    }
    return false;
}
static void abort_bus(unsigned b)
{
    if (direct_abort) {
        /* Proposed board adapter: TSR = ABRQ0|ABRQ1|ABRQ2, not SET_BIT.
         * No written RQCP bits, so existing completions remain observable. */
        uint32_t written;
        LLQ_CAN_ABORT_ALL(written); /* exact operation used by production board */
        ack(b, written);
        return;
    }
    for (unsigned m = 0; m < 3; ++m) {
        /* HAL SET_BIT(TSR, ABRQm) writes back any existing RQCP bits.
         * For an empty mailbox there is no pending request to complete.
         * For a pending mailbox this model deliberately delays completion. */
        uint32_t written = regs[b].tsr | ABRQ(m);
        ack(b, written & RQCP_ALL);
    }
}
static void complete(unsigned b, unsigned m, unsigned flags)
{
    regs[b].tsr |= (1u << (26u + m)) | ((1u | flags) << (8u*m));
}
static int require(bool ok, const char *message)
{
    if (!ok) fprintf(stderr, "FAIL: %s\n", message);
    return ok ? 0 : 1;
}
int main(int argc, char **argv)
{
    direct_abort = !(argc == 2 && strcmp(argv[1], "--legacy") == 0);
    can_tx_t s;
    can_tx_adapter_t adapter = {status, submit, ack, abort_bus};
    regs[0].tsr = regs[1].tsr = TME_ALL;
    can_tx_init(&s, adapter);
    if (!can_tx_enqueue(&s, 1, 0x101, data, 0) || !can_tx_service(&s, 0)) return 2;
    bool delayed = argc == 2 && strcmp(argv[1], "--delayed") == 0;
    if (!delayed) complete(0, 0, 2); /* TXOK before main-context service. */
    can_tx_cancel(&s);
    if (!can_tx_enqueue(&s, 1, 0x102, data, 1)) return 2;
    if (delayed) {
        if (require(can_tx_service(&s, 1) && submissions == 1,
                    "pending abort must not reuse its mailbox")) return 1;
        complete(0, 0, 0);
        if (require(can_tx_service(&s, 2) && submissions == 2,
                    "real abort completion must release queued frame")) return 1;
        complete(0, 0, 2);
        if (require(can_tx_service(&s, 3) && !can_diagnostics.first.magic,
                    "delayed abort control must not fault")) return 1;
        puts("PASS: pending abort waits for real completion and resumes");
        return 0;
    }
    bool early = can_tx_service(&s, 1);
    /* If released correctly, complete the replacement frame before deadline. */
    if (submissions == 2) complete(0, 0, 2);
    bool healthy = can_tx_service(&s, 11);
    const volatile can_first_fault_t *f = &can_diagnostics.first;
    printf("early=%u healthy_at_11=%u submissions=%u first: source=%u reason=%u "
           "bus=%u mailbox=%u age=%u active=%u queued=%u tsr=%08x esr=%u\n",
           early, healthy, submissions, f->source, f->reason, f->bus, f->mailbox,
           f->age_ms, f->active_mask, f->queued_mask, f->tsr, f->esr);
    if (!healthy) {
        for (unsigned i = 0; i < 1000; ++i) (void)can_tx_service(&s, 12 + i);
        printf("unchanged empty hardware: faults=%u after 1001 failing polls\n",
               can_diagnostics.bus[0].faults);
    }
    return require(early && healthy && submissions == 2 && !f->magic,
                   "empty mailbox must not wait forever for an impossible abort ACK");
}
