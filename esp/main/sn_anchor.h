#pragma once
/* The anchor's ESP image (anchor.c). The mesh core it runs on is
 * common/esp/sn_esp_core (sn_esp.h). */
#include <stddef.h>

void anchor_start(void); /* UART from the nRF <-> mesh <-> root */
void anchor_nrf_send(const void *body, size_t n); /* frames and queues one body to the nRF */
