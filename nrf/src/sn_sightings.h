#pragma once
/* Heard advertisements -> one sn_sighting_t per wearable per window.
 *
 * sn_sightings_add() accumulates into the open window; every
 * SN_SIGHT_WINDOW_MS the caller takes the window's results (which also opens
 * the next one) and sends each as SN_T_SIGHTING. */
#include <stddef.h>

#include "safenet_proto.h"
#include "sn_scan.h"

/* Distinct wearables tracked per window; extra ones are dropped and counted. */
#define SN_SIGHT_MAX_WEARABLES 16

/* Safe from the BT RX thread (spinlock, no blocking). */
void sn_sightings_add(const struct sn_heard *h);

/* Closes the window: copies up to max sightings into out (multi-byte fields
 * little-endian, ready to send) and resets. Returns how many; 0 if nothing
 * was heard. */
size_t sn_sightings_take(sn_sighting_t *out, size_t max);

/* Wearables dropped because the table was full, since boot. */
uint32_t sn_sightings_overflow(void);
