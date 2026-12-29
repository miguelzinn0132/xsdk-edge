// The swap's compression (src/swap_lz.c): LZ4's block format, a page at a time.
#ifndef XSDK_SWAP_LZ_H
#define XSDK_SWAP_LZ_H

#include <stdbool.h>
#include <stdint.h>

// What packing works in: per hash, the last place with it, plus 1; per place, the one before with the same hash, as a
// distance back. One for each thread that may pack at the same time.
enum { SWAP_LZ_HASH_BITS = 14 };
typedef struct {
	uint32_t head[1 << SWAP_LZ_HASH_BITS];
	uint16_t chain[65536];
} SwapLzTables;

// Packs n bytes (at most 64 KB) from in into out, which has room bytes; the packed size, or 0 if it doesn't fit.
// depth is how many earlier places with the same 4 bytes each step looks at for the longest match: 1 is LZ4's own
// speed, more packs smaller and takes longer.
uint32_t swap_lz_pack(SwapLzTables *tables, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t room, uint32_t depth);

// Unpacks size bytes from in into out, which takes n; false unless they make exactly n bytes, and never writes past
// out + n or reads past in + size whatever in holds.
bool swap_lz_unpack(const uint8_t *in, uint32_t size, uint8_t *out, uint32_t n);

#endif
