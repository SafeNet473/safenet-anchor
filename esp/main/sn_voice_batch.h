#pragma once
/* Collects one-frame VOICE_UP payloads into one multi-frame payload. Plain C, so
 * tools/test_voice_batch.c can run it on the PC. Frames are consecutive within a
 * batch: a new stream, frame size or gap ends the batch early. */
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "safenet_proto.h"

struct sn_voice_batch {
	uint8_t target;    /* frames per packet; 0 = not open, every add is ignored */
	uint8_t n;
	uint8_t stream_id;
	uint8_t frame_len;
	uint16_t first;    /* host order */
	uint8_t frames[255 - sizeof(sn_voice_data_t)];
};

static inline void sn_voice_batch_open(struct sn_voice_batch *b, uint8_t target)
{
	b->target = target ? target : 1;
	b->n = 0;
}

/* Copies the batch into out (sn_voice_data_t + frames) and empties it. Returns
 * the bytes written, 0 if empty. out needs 255 bytes. */
static inline size_t sn_voice_batch_take(struct sn_voice_batch *b, uint8_t *out)
{
	sn_voice_data_t d;
	size_t len = (size_t)b->n * b->frame_len;

	if (b->n == 0) {
		return 0;
	}
	d.stream_id = b->stream_id;
	d.n_frames = b->n;
	d.frame_len = b->frame_len;
	d.first_frame = b->first; /* little-endian targets only, as in safenet_proto.h */
	memcpy(out, &d, sizeof(d));
	memcpy(out + sizeof(d), b->frames, len);
	b->n = 0;
	return sizeof(d) + len;
}

/* Adds one one-frame payload. If that ends the current batch, the finished batch
 * goes to out and its size is returned, and the new frame starts the next one.
 * Returns 0 otherwise, or for a malformed payload. Then call _full(). */
static inline size_t sn_voice_batch_add(struct sn_voice_batch *b, const uint8_t *payload,
					size_t n, uint8_t *out)
{
	sn_voice_data_t d;
	size_t emit = 0;

	if (b->target == 0 || n < sizeof(d)) {
		return 0;
	}
	memcpy(&d, payload, sizeof(d));
	if (d.n_frames != 1 || d.frame_len == 0 || n != sizeof(d) + d.frame_len ||
	    d.frame_len > sizeof(b->frames)) {
		return 0;
	}
	if (b->n && (d.stream_id != b->stream_id || d.frame_len != b->frame_len ||
		     d.first_frame != (uint16_t)(b->first + b->n))) {
		emit = sn_voice_batch_take(b, out);
	}
	if (b->n == 0) {
		b->stream_id = d.stream_id;
		b->frame_len = d.frame_len;
		b->first = d.first_frame;
	}
	memcpy(b->frames + (size_t)b->n * d.frame_len, payload + sizeof(d), d.frame_len);
	b->n++;
	return emit;
}

/* True when the batch should be sent now, with _take(). */
static inline int sn_voice_batch_full(const struct sn_voice_batch *b)
{
	return b->n && (b->n >= b->target ||
			(size_t)(b->n + 1) * b->frame_len > sizeof(b->frames));
}
