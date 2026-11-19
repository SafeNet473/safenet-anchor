/* PC test for the voice batching and UART framing. No hardware.
 *   tests/run.sh */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "safenet_proto.h"
#include "sn_link.h"
#include "sn_voice_batch.h"

#define LEN SN_VOICE_FRAME_OCTETS

static size_t one(uint8_t *p, uint8_t stream, uint16_t frame, uint8_t fill)
{
	sn_voice_data_t d = {stream, 1, LEN, frame};

	memcpy(p, &d, sizeof(d));
	memset(p + sizeof(d), fill, LEN);
	return sizeof(d) + LEN;
}

static void check_out(const uint8_t *out, size_t len, uint8_t n, uint16_t first, uint8_t fill)
{
	sn_voice_data_t d;

	assert(len == sizeof(d) + (size_t)n * LEN);
	memcpy(&d, out, sizeof(d));
	assert(d.n_frames == n && d.first_frame == first && d.frame_len == LEN);
	assert(out[sizeof(d)] == fill && out[len - 1] == (uint8_t)(fill + n - 1));
}

int main(void)
{
	static struct sn_voice_batch b;
	uint8_t p[300], out[255];
	size_t n;

	/* Not open: ignored. */
	n = one(p, 1, 0, 0);
	assert(sn_voice_batch_add(&b, p, n, out) == 0 && !sn_voice_batch_full(&b));
	assert(sn_voice_batch_take(&b, out) == 0);

	/* Two frames per packet. */
	sn_voice_batch_open(&b, 2);
	n = one(p, 1, 10, 0xA0);
	assert(sn_voice_batch_add(&b, p, n, out) == 0 && !sn_voice_batch_full(&b));
	n = one(p, 1, 11, 0xA1);
	assert(sn_voice_batch_add(&b, p, n, out) == 0 && sn_voice_batch_full(&b));
	check_out(out, sn_voice_batch_take(&b, out), 2, 10, 0xA0);

	/* A gap sends the partial batch and starts a new one. */
	n = one(p, 1, 20, 0xB0);
	assert(sn_voice_batch_add(&b, p, n, out) == 0);
	n = one(p, 1, 25, 0xC0);
	check_out(out, sn_voice_batch_add(&b, p, n, out), 1, 20, 0xB0);
	assert(b.n == 1 && b.first == 25);
	sn_voice_batch_take(&b, out);

	/* Frame numbers wrap. */
	n = one(p, 1, 0xFFFF, 0xD0);
	sn_voice_batch_add(&b, p, n, out);
	n = one(p, 1, 0, 0xD1);
	assert(sn_voice_batch_add(&b, p, n, out) == 0 && sn_voice_batch_full(&b));
	check_out(out, sn_voice_batch_take(&b, out), 2, 0xFFFF, 0xD0);

	/* A new stream ends the batch. */
	n = one(p, 1, 30, 0xE0);
	sn_voice_batch_add(&b, p, n, out);
	n = one(p, 2, 31, 0xF0);
	check_out(out, sn_voice_batch_add(&b, p, n, out), 1, 30, 0xE0);
	sn_voice_batch_take(&b, out);

	/* A target too big for one packet still stops at what fits, and the result
	 * still fits sn_hdr_t.len. */
	sn_voice_batch_open(&b, 200);
	for (uint16_t i = 0; !sn_voice_batch_full(&b); i++) {
		n = one(p, 1, i, 0x11);
		assert(sn_voice_batch_add(&b, p, n, out) == 0);
	}
	n = sn_voice_batch_take(&b, out);
	assert(n <= 255 && n == sizeof(sn_voice_data_t) + 5 * LEN);

	/* Malformed: wrong length, more than one frame. */
	sn_voice_batch_open(&b, 2);
	n = one(p, 1, 0, 0);
	assert(sn_voice_batch_add(&b, p, n - 1, out) == 0 && b.n == 0);
	p[1] = 2;
	assert(sn_voice_batch_add(&b, p, n, out) == 0 && b.n == 0);

	/* The largest body survives the UART framing, zeros included, and a damaged
	 * byte is caught. */
	static uint8_t body[SN_LINK_MAX_BODY], frame[SN_LINK_FRAME_MAX(SN_LINK_MAX_BODY)];
	static uint8_t back[SN_LINK_MAX_BODY + 2];

	for (size_t i = 0; i < sizeof(body); i++) {
		body[i] = i % 3 ? (uint8_t)i : 0;
	}
	n = sn_link_pack(body, sizeof(body), frame);
	assert(n > 0 && n <= sizeof(frame) && frame[n - 1] == 0);
	assert(memchr(frame, 0, n - 1) == NULL);
	assert(sn_link_unpack(frame, n - 1, back) == sizeof(body));
	assert(memcmp(back, body, sizeof(body)) == 0);
	frame[10] ^= 0x01;
	assert(sn_link_unpack(frame, n - 1, back) == 0);

	/* The longest frame sn_link_unpack accepts (267 bytes) can be all 0x01:
	 * each one decodes to a zero, 266 bytes in total. Callers pass a buffer of
	 * SN_LINK_MAX_BODY + 2 (264), so the decoder must refuse it and write
	 * nothing past that size. */
	{
		static uint8_t run[SN_LINK_FRAME_MAX(SN_LINK_MAX_BODY)];
		static uint8_t guarded[SN_LINK_MAX_BODY + 2 + 8];

		memset(run, 0x01, sizeof(run));
		memset(guarded, 0xA5, sizeof(guarded));
		assert(sn_link_unpack(run, sizeof(run), guarded) == 0);
		for (size_t i = SN_LINK_MAX_BODY + 2; i < sizeof(guarded); i++) {
			assert(guarded[i] == 0xA5);
		}
	}

	puts("ok");
	return 0;
}
