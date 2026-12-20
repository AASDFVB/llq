#ifndef LOCAL_KEY_H
#define LOCAL_KEY_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t raw_since_ms;
    bool sampled;
    bool raw_pressed;
    bool armed;
} local_key_t;

/* Zero-initialize before use. Pass the raw logical level (true = pressed)
 * and a monotonic millisecond tick modulo 2^32. A 40 ms stable release
 * arms the key. A subsequently observed continuous 1000 ms press emits
 * one event and disarms it until the next stable release. */
bool local_key_update(local_key_t *key, bool pressed, uint32_t now_ms);

#endif
