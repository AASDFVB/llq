#include "status_beacon.h"
void status_beacon_tick(status_beacon_t *b, follower_t *f, uint32_t now)
{
    if (now - b->last < 500u) return;
    b->last = now; /* Never catch up with a burst after a scheduling delay. */
    uint8_t payload[66], frame[72];
    follower_status(f, payload);
    sp_build(frame, RSP_STATUS, b->seq++, payload, sizeof payload);
    if (!f->io.serial_send(frame, sizeof frame)) follower_transport_fault(f);
}
