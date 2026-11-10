/* Test hook for CONFIG_SN_ESP_COEX_TEST: see sn_coex_test.c. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Every advertising report the scanner gets: wearable = a SafeNet wearable. */
void sn_coex_test_heard(bool wearable, int8_t rssi);
