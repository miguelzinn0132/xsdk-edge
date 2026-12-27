#pragma once

// Swap: pages of one block of memory moved to a file when the console runs short, and brought back when the title
// touches them, without the title knowing. The block is one the title reserved itself with 64 KB pages
// (MEM_LARGE_PAGES), as a WebAssembly memory or a large heap is. The kernel calls a fault handler when the title touches
// a page that's in the file; the handler reads it back and the title goes on from the same instruction
// (docs/HARDWARE.md, "How the kernel hands a title its faults, milestone 40's probe").
//
// What the kernel itself reads or writes isn't caught: a buffer in the block handed to NtReadFile, a socket or the GPU
// has to be brought back first with xsdk_swap_in.

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { XSDK_SWAP_PAGE_BYTES = 64 * 1024 };

typedef struct {
	// Pages, of XSDK_SWAP_PAGE_BYTES each: in memory, in the file, and being watched for use.
	uint32_t resident;
	uint32_t out;
	uint32_t watched;
	// Pages written to the file and read back, all told.
	uint32_t written;
	uint32_t read;
	// Faults on watched pages, which only lift the watch.
	uint32_t soft_faults;
	// Times a read or write of the file failed; a page that can't come back ends the title.
	uint32_t errors;
} XsdkSwapStats;

// Opens path as the swap file, emptied, for the block at base of so many bytes, both multiples of
// XSDK_SWAP_PAGE_BYTES, and sets the fault handler. The block's committed pages are named with xsdk_swap_committed.
bool xsdk_swap_open(const char *path, void *base, uint32_t bytes);
// Brings every page back, takes the handler off and closes the file.
void xsdk_swap_close(void);

// The title committed these pages (NtAllocateVirtualMemory with MEM_COMMIT), or decommitted them: the swap leaves
// alone what isn't committed. Whole pages only.
void xsdk_swap_committed(void *at, uint32_t bytes);
void xsdk_swap_decommitted(void *at, uint32_t bytes);

// Writes pages out until so many bytes are given back to the console, the least used first; returns the bytes given
// back. Pages not touched since xsdk_swap_watch go first, then any.
uint32_t xsdk_swap_out(uint32_t bytes);
// Watches up to so many resident pages for use, cheaply: the next touch of each lifts the watch. Called now and then,
// as a frame starts, it tells xsdk_swap_out which pages the title doesn't use.
void xsdk_swap_watch(uint32_t pages);

// Brings back the pages under at to at + bytes, for the kernel to read or write there. Addresses outside the block are
// left alone.
void xsdk_swap_in(const void *at, uint32_t bytes);

void xsdk_swap_stats(XsdkSwapStats *stats);

#ifdef __cplusplus
}
#endif
