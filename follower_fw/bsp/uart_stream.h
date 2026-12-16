#ifndef UART_STREAM_H
#define UART_STREAM_H
#include "follower.h"
#define UART_DIAG_MAGIC 0x55415246u
#define UART_DIAG_VERSION 1u
/* STM32F4 SR bits, independent of HAL for actual host seam tests. */
#define UART_SR_PE (1u << 0)
#define UART_SR_FE (1u << 1)
#define UART_SR_NE (1u << 2)
#define UART_SR_ORE (1u << 3)
enum { UART_SOURCE_RX_IRQ = 1, UART_SOURCE_ERROR_IRQ, UART_SOURCE_SEND, UART_SOURCE_SERVICE };
enum { UART_FAULT_PE = 1, UART_FAULT_FE, UART_FAULT_NE, UART_FAULT_ORE,
       UART_FAULT_RX_FULL, UART_FAULT_TX_FULL, UART_FAULT_TX_STALL };
/* Stable v1 RAM ABI: ONLY uint32_t members, little-endian on target.
 * Counters wrap modulo 2^32; RX total includes dropped/error receive events;
 * TX total counts bytes returned to the hardware adapter, not peer receipt. */
typedef struct {
    uint32_t rx_total, tx_total;
    uint32_t pe, fe, ne, ore, rx_full, tx_full, tx_stall, fault_count;
} uart_diag_counts_t;
typedef struct {
    uint32_t magic, version, source, reason, time_ms, sr, sr_valid;
    uint32_t rx_occupancy, tx_occupancy, progress_ms;
    uart_diag_counts_t counts;
    /* MAIN SERVICE values, NOT atomic parser values at IRQ fault time. */
    uint32_t crc_good, crc_bad, parser_overflow, parser_service_ms;
} uart_diag_first_t;
typedef struct {
    uint32_t version, size_bytes;
    uart_diag_first_t first;
    uart_diag_counts_t counts;
    uint32_t crc_good, crc_bad, parser_overflow, parser_service_ms, latest_error_sr;
} uart_diagnostics_t;
extern volatile uart_diagnostics_t uart_diagnostics;
/* IRQ-only bounded byte seam: no parser/CAN/loops in interrupt context.
 * Pass the real SR snapshot taken before the adapter reads DR to clear errors. */
void uart_stream_init(void);
void uart_stream_rx_irq(uint8_t byte, uint32_t sr);
void uart_stream_error_irq(uint32_t sr);
bool uart_stream_tx_irq(uint8_t *byte, uint32_t now);
bool uart_stream_send(const uint8_t *data, uint16_t n);
void uart_stream_service(follower_t *app, uint32_t now);
uint32_t uart_irq_lock(void);
void uart_irq_unlock(uint32_t key);
void uart_tx_irq_enable(bool enable);
uint32_t uart_now(void);
#endif
