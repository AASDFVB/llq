#ifndef CAN_TX_H
#define CAN_TX_H
#include <stdbool.h>
#include <stdint.h>
#define CAN_TX_BUSES 2u
#define CAN_TX_MAILBOXES 3u
#define CAN_TX_CAPACITY 64u
#define CAN_TX_MAX_AGE_MS 10u
#define CAN_TX_MAX_ALST_RETRIES 3u
#define CAN_DIAG_MAGIC 0x43414e46u
#define CAN_DIAG_VERSION 1u
/* TSR layout is the bxCAN hardware layout; adapters must not clear it on read. */
typedef struct { uint32_t tsr, esr, rf0r; } can_tx_status_t;
typedef struct {
    can_tx_status_t (*status)(unsigned bus);
    bool (*submit)(unsigned bus, uint16_t id, const uint8_t data[8], unsigned *mailbox);
    void (*ack)(unsigned bus, uint32_t rqcp_mask);
    void (*abort)(unsigned bus);
} can_tx_adapter_t;
enum { CAN_FAULT_NONE, CAN_FAULT_TERR, CAN_FAULT_UNKNOWN, CAN_FAULT_AGE,
       CAN_FAULT_RETRY_LIMIT, CAN_FAULT_SUBMIT, CAN_FAULT_QUEUE,
       CAN_FAULT_BUS_OFF, CAN_FAULT_RX_OVERRUN, CAN_FAULT_RX_READ };
/* Fixed uint32_t-only debug ABI. magic is committed LAST; first record is
 * immutable until reset. source: 1=TX, 2=bus/RX. bus is 1-based, mailbox
 * 0..2, or UINT32_MAX for a non-mailbox fault. masks are captured by board. */
typedef struct {
    uint32_t magic, version, source, reason, bus, mailbox, tsr, esr;
    uint32_t age_ms, time_ms, seen_mask, enabled_mask, active_mask, queued_mask;
} can_first_fault_t;
typedef struct {
    uint32_t tsr, esr, rf0r, alst, retries, txok, faults, cancelled, reason;
} can_bus_diag_t;
typedef struct { can_first_fault_t first; can_bus_diag_t bus[2]; } can_diagnostics_t;
extern volatile can_diagnostics_t can_diagnostics;
typedef struct { uint16_t id; uint8_t data[8]; uint32_t queued; unsigned retries; } can_tx_frame_t;
typedef struct {
    can_tx_frame_t queue[64], flight[3];
    unsigned head, tail;
    uint8_t active, cancelling;
} can_tx_bus_t;
typedef struct { can_tx_adapter_t hw; can_tx_bus_t bus[2]; } can_tx_t;
void can_tx_init(can_tx_t *s, can_tx_adapter_t hw);
bool can_tx_enqueue(can_tx_t *s, unsigned bus, uint16_t id, const uint8_t data[8], uint32_t now);
void can_tx_cancel(can_tx_t *s);
/* Main-context only. No CAN TX interrupt handler may consume TSR completion. */
bool can_tx_service(can_tx_t *s, uint32_t now);
void can_tx_record_fault(can_tx_t *s, unsigned bus, unsigned mailbox, unsigned source,
                         unsigned reason, uint32_t age, uint32_t now);
#endif
