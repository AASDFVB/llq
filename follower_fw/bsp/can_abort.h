#ifndef LLQ_CAN_ABORT_H
#define LLQ_CAN_ABORT_H
/* bxCAN TSR completion bits are W1C. Never read/modify/write TSR to abort:
 * copying a pending RQCP back would erase the completion before software drains
 * it. A single write requests all aborts without acknowledging any completion.
 * Register lvalue is supplied by board or a W1C model test. */
#define LLQ_CAN_ABORT_ALL(tsr) ((tsr) = ((1u << 7) | (1u << 15) | (1u << 23)))
#endif
