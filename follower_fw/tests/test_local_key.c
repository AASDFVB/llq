#include "local_key.h"

#include <assert.h>
#include <stdio.h>

static void test_boot_held(void)
{
    local_key_t key = {0};
    assert(!local_key_update(&key, true, 0));
    assert(!local_key_update(&key, true, 1000));
    assert(!local_key_update(&key, true, 5000));
    assert(!local_key_update(&key, false, 6000));
    assert(!local_key_update(&key, false, 6039));
    assert(!local_key_update(&key, true, 6040));
    assert(!local_key_update(&key, true, 7040));

    assert(!local_key_update(&key, false, 8000));
    assert(!local_key_update(&key, false, 8040));
    assert(!local_key_update(&key, true, 8050));
    assert(local_key_update(&key, true, 9050));
}

static void test_bounce_and_long_press(void)
{
    local_key_t key = {0};
    assert(!local_key_update(&key, false, 10000));
    assert(!local_key_update(&key, false, 10040));
    assert(!local_key_update(&key, true, 10100));
    assert(!local_key_update(&key, true, 10139));
    assert(!local_key_update(&key, false, 10140));
    assert(!local_key_update(&key, true, 10141));
    assert(!local_key_update(&key, true, 11100));
    assert(!local_key_update(&key, true, 11140));
    assert(local_key_update(&key, true, 11141));
}

static void test_release_before_threshold_and_repeat(void)
{
    local_key_t key = {0};
    assert(!local_key_update(&key, false, 0));
    assert(!local_key_update(&key, false, 40));
    assert(!local_key_update(&key, true, 50));
    assert(!local_key_update(&key, false, 1050));
    assert(!local_key_update(&key, true, 1051));
    assert(!local_key_update(&key, true, 2050));
    assert(local_key_update(&key, true, 2051));
    assert(!local_key_update(&key, true, 2051));
    assert(!local_key_update(&key, true, 6000));

    assert(!local_key_update(&key, false, 6010));
    assert(!local_key_update(&key, false, 6049));
    assert(!local_key_update(&key, true, 6050));
    assert(!local_key_update(&key, true, 7050));

    assert(!local_key_update(&key, false, 7060));
    assert(!local_key_update(&key, false, 7100));
    assert(!local_key_update(&key, true, 7110));
    assert(local_key_update(&key, true, 8110));
}

static void test_wrap(void)
{
    local_key_t key = {0};
    assert(!local_key_update(&key, false, UINT32_MAX - 19));
    assert(!local_key_update(&key, false, 19));
    assert(!local_key_update(&key, false, 20));
    assert(!local_key_update(&key, true, 21));
    assert(local_key_update(&key, true, 1021));

    key = (local_key_t){0};
    assert(!local_key_update(&key, false, UINT32_MAX - 100));
    assert(!local_key_update(&key, false, UINT32_MAX - 60));
    assert(!local_key_update(&key, true, UINT32_MAX - 20));
    assert(!local_key_update(&key, true, 978));
    assert(local_key_update(&key, true, 979));
    assert(!local_key_update(&key, true, 980));
}

int main(void)
{
    test_boot_held();
    test_bounce_and_long_press();
    test_release_before_threshold_and_repeat();
    test_wrap();
    puts("local key boot release, debounce, long press, repeat and wrap PASS");
    return 0;
}
