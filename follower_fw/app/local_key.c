#include "local_key.h"

enum {
    DEBOUNCE_MS = 40,
    LONG_PRESS_MS = 1000,
};

bool local_key_update(local_key_t *key, bool pressed, uint32_t now_ms)
{
    if (!key->sampled || pressed != key->raw_pressed) {
        key->sampled = true;
        key->raw_pressed = pressed;
        key->raw_since_ms = now_ms;
    }

    const uint32_t elapsed_ms = now_ms - key->raw_since_ms;
    if (elapsed_ms < DEBOUNCE_MS) {
        return false;
    }

    if (!pressed) {
        key->armed = true;
    } else if (key->armed && elapsed_ms >= LONG_PRESS_MS) {
        key->armed = false;
        return true;
    }

    return false;
}
