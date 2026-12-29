// The swap's compression: LZ4's block format, written for pages of at most 64 KB, so places fit in 16 bits. A sequence
// is a token (literals' count in its high 4 bits, the match's length less 4 in its low 4, 15 in either going on in
// bytes of 255 and a last one below), the literals, the match's distance back in 2 bytes, little-endian; the last
// sequence is literals alone. Matches are found by hashing 4 bytes at each place; each place keeps the one before
// with the same hash, and depth of those are tried for the longest match.

#include "swap_lz.h"

#include <string.h>

enum {
	MIN_MATCH = 4,
	// The last bytes are always literals, and no match starts this near the end, as LZ4 has it.
	LAST_LITERALS = 5,
	MATCH_ROOM = 12,
	HASH_BITS = SWAP_LZ_HASH_BITS,
	MAX_DISTANCE = 65535,
	MAX_INPUT = 65536,
};

static uint32_t read32(const uint8_t *at)
{
	uint32_t v;
	memcpy(&v, at, 4);
	return v;
}

static uint32_t hash(const uint8_t *at)
{
	return (read32(at) * 2654435761u) >> (32 - HASH_BITS);
}

static void insert(SwapLzTables *t, const uint8_t *in, uint32_t place)
{
	const uint32_t h = hash(in + place);
	const uint32_t last = t->head[h];
	t->chain[place] = last && last - 1 < place && place - (last - 1) <= MAX_DISTANCE ? (uint16_t)(place - (last - 1)) : 0;
	t->head[h] = place + 1;
}

// A length's bytes after the token's 15: 255s, then the rest. Returns the new end, or NULL past limit.
static uint8_t *put_length(uint8_t *op, const uint8_t *limit, uint32_t length)
{
	while (length >= 255) {
		if (op >= limit)
			return NULL;
		*op++ = 255;
		length -= 255;
	}
	if (op >= limit)
		return NULL;
	*op++ = (uint8_t)length;
	return op;
}

// Literals from anchor to end, then the match (length >= 4, 0 for none) at distance.
static uint8_t *put_sequence(uint8_t *op, const uint8_t *limit, const uint8_t *anchor, uint32_t literals,
	uint32_t length, uint32_t distance)
{
	if (op >= limit)
		return NULL;
	uint8_t *token = op++;
	*token = (uint8_t)((literals >= 15 ? 15 : literals) << 4);
	if (literals >= 15 && !(op = put_length(op, limit, literals - 15)))
		return NULL;
	if ((uint32_t)(limit - op) < literals)
		return NULL;
	memcpy(op, anchor, literals);
	op += literals;
	if (!length)
		return op;
	if (limit - op < 2)
		return NULL;
	*op++ = (uint8_t)distance;
	*op++ = (uint8_t)(distance >> 8);
	const uint32_t rest = length - MIN_MATCH;
	*token |= (uint8_t)(rest >= 15 ? 15 : rest);
	if (rest >= 15 && !(op = put_length(op, limit, rest - 15)))
		return NULL;
	return op;
}

uint32_t swap_lz_pack(SwapLzTables *t, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t room, uint32_t depth)
{
	if (n > MAX_INPUT)
		return 0;
	memset(t->head, 0, sizeof t->head);
	uint8_t *op = out;
	const uint8_t *limit = out + room;
	uint32_t anchor = 0, place = 0;
	const uint32_t match_limit = n > MATCH_ROOM ? n - MATCH_ROOM : 0;
	const uint32_t end_of_matches = n > LAST_LITERALS ? n - LAST_LITERALS : 0;
	while (place < match_limit) {
		// The longest match among depth earlier places with the same hash.
		uint32_t best = 0, best_distance = 0;
		const uint32_t h = hash(in + place);
		uint32_t candidate = t->head[h];
		const uint32_t here = read32(in + place);
		const uint32_t most = end_of_matches - place;
		for (uint32_t tries = 0; candidate && tries < depth; tries++) {
			const uint32_t at = candidate - 1;
			// Only places before this one, whatever the tables hold: a distance of 0 can't be unpacked.
			if (at >= place || place - at > MAX_DISTANCE)
				break;
			const uint32_t distance = place - at;
			if (read32(in + at) == here) {
				uint32_t length = MIN_MATCH;
				while (length < most && in[at + length] == in[place + length])
					length++;
				if (length > best) {
					best = length, best_distance = distance;
					if (length == most)
						break;
				}
			}
			const uint16_t back = t->chain[at];
			candidate = back ? at - back + 1 : 0;
		}
		insert(t, in, place);
		if (best < MIN_MATCH) {
			place++;
			continue;
		}
		if (!(op = put_sequence(op, limit, in + anchor, place - anchor, best, best_distance)))
			return 0;
		// Every place in the match goes in the chains too, as long as a match could start there.
		const uint32_t next = place + best;
		for (place++; place < next && place < match_limit; place++)
			insert(t, in, place);
		place = next;
		anchor = place;
	}
	if (!(op = put_sequence(op, limit, in + anchor, n - anchor, 0, 0)))
		return 0;
	return (uint32_t)(op - out);
}

bool swap_lz_unpack(const uint8_t *in, uint32_t size, uint8_t *out, uint32_t n)
{
	const uint8_t *ip = in, *const in_end = in + size;
	uint8_t *op = out, *const out_end = out + n;
	while (ip < in_end) {
		const uint8_t token = *ip++;
		uint32_t literals = token >> 4;
		if (literals == 15) {
			uint8_t more;
			do {
				if (ip >= in_end)
					return false;
				more = *ip++;
				literals += more;
			} while (more == 255);
		}
		if ((uint32_t)(in_end - ip) < literals || (uint32_t)(out_end - op) < literals)
			return false;
		memcpy(op, ip, literals);
		ip += literals, op += literals;
		if (ip == in_end)
			break;
		if (in_end - ip < 2)
			return false;
		const uint32_t distance = ip[0] | (uint32_t)ip[1] << 8;
		ip += 2;
		uint32_t length = (token & 15) + MIN_MATCH;
		if ((token & 15) == 15) {
			uint8_t more;
			do {
				if (ip >= in_end)
					return false;
				more = *ip++;
				length += more;
			} while (more == 255);
		}
		if (!distance || distance > (uint32_t)(op - out) || (uint32_t)(out_end - op) < length)
			return false;
		const uint8_t *from = op - distance;
		if (distance >= length) {
			memcpy(op, from, length);
			op += length;
		} else if (distance >= 8) {
			// Overlapping, 8 at a time: each copy reads only what's already written.
			uint32_t left = length;
			while (left >= 8) {
				memcpy(op, from, 8);
				op += 8, from += 8, left -= 8;
			}
			while (left--)
				*op++ = *from++;
		} else {
			while (length--)
				*op++ = *from++;
		}
	}
	return op == out_end;
}
