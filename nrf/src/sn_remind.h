#pragma once
/* Root -> wearable reminders, the anchor's part (safenet_proto.h, "Reminders").
 *
 * The root sends SN_T_CMD {wearable_id, id, seq} to every anchor. While any is
 * pending this anchor runs a non-connectable advertisement (sn_remind_adv_t,
 * every ~20 ms) holding all of them, one per wearable: a newer one for the same
 * wearable replaces the older. An entry ends when the scan hears that wearable
 * advertise remind_ack == seq, or after SN_REMIND_TIMEOUT_MS. The root learns
 * the ack from our sightings (sn_sighting_t.remind_ack), not from us.
 *
 * Coexistence: legacy advertising set 0 alongside the passive scan and the
 * voice link. The controller interleaves an advertising event (~1.5 ms, three
 * channels) into the scan; the CIS has priority in the SoftDevice Controller's
 * scheduler, so a reminder during a call only loses advertising events. */
#include <stdint.h>

#include "safenet_proto.h"

/* Call after bt_enable(). */
void sn_remind_init(void);

/* SN_T_CMD from the root (link rx thread). */
void sn_remind_cmd(const sn_cmd_remind_t *c);

/* Every accepted wearable advertisement (BT RX thread, must not block). */
void sn_remind_heard(uint8_t wearable_id, uint8_t remind_ack);

/* Pending reminders, for the status key. */
int sn_remind_pending(void);
