#pragma once
/* Anchor ESP: voice between the mesh and the nRF. Sits on sn_nrf_link.h and
 * sn_mesh.h and never looks inside a frame.
 *
 *   down  VOICE_OPEN / DATA / CLOSE go to the nRF unchanged.
 *   up    the nRF sends one frame per VOICE_UP. This module collects
 *         sn_voice_open_t.up_batch of them and sends one best-effort packet,
 *         because the mesh is limited by packets per second, not bytes (Test 2).
 *         A frame number gap flushes the batch. VOICE_STATE is not handled here,
 *         so it takes anchor.c's reliable queue. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "safenet_proto.h"

/* From the anchor's sn_nrf_link callback. Returns true if the body was handled. */
bool sn_voice_relay_from_nrf(const sn_hdr_t *h, const uint8_t *body, size_t n);

/* From the anchor's sn_mesh callback. Returns true if the body was handled. */
bool sn_voice_relay_from_root(const sn_hdr_t *h, const uint8_t *body, size_t n);

/* One console line of counters, if there has been any voice traffic. */
void sn_voice_relay_print(void);
