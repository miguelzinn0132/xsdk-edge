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
	// Where the time goes, in microseconds all told, for choosing how to make it faster: faults on out pages and the
	// time they took, waiting for the lock included, and that wait alone; the file's writes and reads; commits,
	// decommits and protection changes.
	uint32_t hard_faults;
	uint64_t fault_us, lock_wait_us;
	uint64_t write_us, read_us, commit_us, decommit_us, protect_us;
	// Pages sent out that were all zeros (they'd need no write), that were the same as when they last came back (their
	// copy in the file was still good), and faults on a page sent out within 16 of the last faulted one (a batch read
	// back would have brought it).
	uint32_t zero_out, unchanged_out, near_faults;
	// Writes made (each of up to 16 pages packed, at most 128 KB), pages the writer thread sent out ahead of need
	// (xsdk_swap_keep_free), and pages a fault brought back with its own, from the same write.
	uint32_t batches, kept_ahead, read_ahead;
	// Packing: bytes of pages packed and what they packed to, the bytes reads took from the file, the time packing
	// and unpacking took, and pages touched while the writer thread was sending them, so kept in.
	uint64_t packed_in, packed_out, read_bytes;
	uint64_t pack_us, unpack_us;
	uint32_t given_back;
} XsdkSwapStats;

// Opens path as the swap file, emptied, for the block at base of so many bytes, both multiples of
// XSDK_SWAP_PAGE_BYTES, and sets the fault handler. The block's committed pages are named with xsdk_swap_committed.
bool xsdk_swap_open(const char *path, void *base, uint32_t bytes);
// Brings every page back, takes the handler off and closes the file.
void xsdk_swap_close(void);

// The title committed these pages (NtAllocateVirtualMemory with MEM_COMMIT), or decommitted them: the swap leaves
// alone what isn't committed. Whole pages only. Committing a page that's out makes a new page of zeros, and what was
// in the file is lost: hold the span (xsdk_swap_hold) before committing over pages that may be in use.
void xsdk_swap_committed(void *at, uint32_t bytes);
void xsdk_swap_decommitted(void *at, uint32_t bytes);

// Writes pages out until so many bytes are given back to the console, the least used first; returns the bytes given
// back. Pages go as a clock's hand finds them: one watched as the hand last passed and not touched since, with resident
// ones it passes watched for next time (and pages not touched since xsdk_swap_watch go as well).
uint32_t xsdk_swap_out(uint32_t bytes);
// Watches up to so many resident pages for use, cheaply: the next touch of each lifts the watch. Called now and then,
// as a frame starts, it tells xsdk_swap_out which pages the title doesn't use.
void xsdk_swap_watch(uint32_t pages);

// Brings back the pages under at to at + bytes, for the kernel to read or write there. Addresses outside the block are
// left alone.
void xsdk_swap_in(const void *at, uint32_t bytes);

// Brings back the pages under at to at + bytes and keeps them in, for the kernel to read or write there, until
// xsdk_swap_let_go with the same span: brought back only, another thread could send one out again while the kernel
// still moves data to or from it, and the kernel's DMA doesn't fault. Holds nest.
void xsdk_swap_hold(const void *at, uint32_t bytes);
void xsdk_swap_let_go(const void *at, uint32_t bytes);

// Brings back up to so many bytes of pages from the file, as long as there's room for each beside the reserve, so that
// none is sent out for it; the bytes still out. For a title that's about to read all its memory (a collector), so that
// it doesn't bring each page back by a fault while sending another out.
uint32_t xsdk_swap_bring_back(uint32_t bytes);

// Each line the swap logs also goes to hook, from whatever thread says it, a fault handler's too: for a title's own
// record of what happened, such as a crash report. NULL for none.
void xsdk_swap_on_line(void (*hook)(const char *line));

// Keeps at least so many bytes of the console's memory free as pages come back, sending others out first: at none the
// console's file system crawled, a page taking 150 ms to come back where it took 20. 0, the default, keeps none.
void xsdk_swap_reserve(uint32_t bytes);
// Starts a thread that keeps so many bytes of the console's memory free by sending pages out ahead of need, so that
// faults only read and the title's threads don't wait on the drive's writes. 0 stops it sending.
void xsdk_swap_keep_free(uint32_t bytes);

void xsdk_swap_stats(XsdkSwapStats *stats);
// The stats' out, and written plus read, without the lock a fault holds while it reads the file: for showing that the
// swap is busy while it is (any thread; the numbers may be a moment old).
void xsdk_swap_progress(uint32_t *out, uint32_t *moved);
// Whether address is in the swap's block, whose faults its handler takes: for another fault handler to leave them be.
bool xsdk_swap_covers(const void *address);
// The swap's fault handler, for another set after it to call with the kernel's r3 (the record and context's
// pointers): -1 where it restored the page and the instruction runs again, 0 where the fault isn't its or the page
// couldn't come back. The console keeps the last handler set, not each: once xsdk's mouse set its own, the swap's never
// ran, and a watched page touched ended Super Smash Flash 2 without a word (flashpoint-xenon, 2026-12-29).
int32_t xsdk_swap_fault(const void *pointers);

// The easy way: a block of memory that grows as the title uses it, its least used pages going to a swap file when the
// console runs short, and back when they're touched. For a title's own heap over it, a WebAssembly memory, or any
// arena it fills from the start (flashpoint-xenon's game memory is one).
//
//	uint8_t *memory = xsdk_swap_area_open("game:\\swap.bin", 512u << 20);
//	...
//	if (!xsdk_swap_area_grow(used + more))  // committed from the start up to used + more bytes
//		out_of_memory();
//
// Reserves so many bytes (a multiple of 1 MB) of 64 KB pages, opens path as the swap file and keeps the console's
// memory as the swap was measured to need: 24 MB left as pages come back, and 40 MB free ahead of need by its writer
// thread. Returns the block's start, or NULL with nothing reserved (the file couldn't be made, or no room).
void *xsdk_swap_area_open(const char *path, uint32_t bytes);
// Commits the block up to so many bytes from its start, in 1 MB steps, sending pages out first when the console would
// be left with less than 24 MB: whether it could.
bool xsdk_swap_area_grow(uint32_t bytes);
// The bytes committed from the start.
uint32_t xsdk_swap_area_committed(void);
// The swap closed, every page back first, and the block freed.
void xsdk_swap_area_close(void);

#ifdef __cplusplus
}
#endif
