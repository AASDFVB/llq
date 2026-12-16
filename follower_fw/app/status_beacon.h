#ifndef STATUS_BEACON_H
#define STATUS_BEACON_H
#include "follower.h"
/* Diagnostic unsolicited STATUS: 2Hz, no watchdog refresh or command handling. */
typedef struct { uint32_t last; uint8_t seq; } status_beacon_t;
void status_beacon_tick(status_beacon_t *b, follower_t *f, uint32_t now);
#endif
