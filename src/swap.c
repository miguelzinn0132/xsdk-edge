// Swap for one block of 64 KB pages (include/xsdk/swap.h). Each page is in one of four states:
// - none: not committed, the title's to commit;
// - resident: committed and the title's;
// - watched: committed but no access, so the next touch faults and the handler lifts the watch: a page still watched
//   later wasn't used in between;
// - out: in the file, decommitted; the next touch faults and the handler commits the page and reads it back.
// A page going out is made read-only first, so a thread writing to it meanwhile faults and waits on the lock until it's
// out, then reads it back: nothing written is lost.

#include "xsdk/swap.h"

#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "file_private.h"
#include <stdio.h>
#include "terminate_private.h"
#include "xsdk/kernel.h"
#include "xsdk/log.h"

enum {
	PAGE = XSDK_SWAP_PAGE_BYTES,
	NONE = 0,
	RESIDENT,
	WATCHED,
	OUT,
	// RtlSetVectoredExceptionHandler and RtlClearVectoredExceptionHandler (docs/HARDWARE.md, milestone 40's probe).
	ORDINAL_SET_HANDLER = 0x36D,
	ORDINAL_CLEAR_HANDLER = 0x36E,
	CODE_ACCESS_VIOLATION = 0xC0000005,
	CONTINUE_EXECUTION = -1,
	CONTINUE_SEARCH = 0,
	// The exception record's words: the code, then the parameters from word 5, the second the address touched.
	RECORD_CODE = 0,
	RECORD_PARAMETERS = 4,
	RECORD_ADDRESS = 6,
	NO_SLOT = UINT32_MAX,
	// How many pages a commit that failed for want of memory makes room for, by sending others out, before it gives up.
	MAKE_ROOM_TRIES = 8,
	// The file grows this much at a time, its new bytes left as they were: growing it a page at a time wrote 48 MB at
	// 1 MB/s on a USB drive (results of tests/probe_page_swap.c), reading it back went at 17.
	GROW_BYTES = 16 << 20,
};

typedef uint32_t (*SetHandler)(uint32_t first, uint32_t handler);
typedef uint32_t (*ClearHandler)(uint32_t handle);

static struct {
	bool open;
	uint8_t *base;
	uint32_t pages;
	HANDLE file;
	int fd;
	uint64_t file_end;
	uint32_t handler;
	ClearHandler clear;
	RTL_CRITICAL_SECTION lock;
	// Per page: its state, and its slot in the file while out.
	uint8_t *state;
	uint32_t *slot;
	// Per page: how many of the kernel's reads and writes have it now (xsdk_swap_hold); a held page doesn't go out or
	// get watched, for the kernel may move data to and from it by DMA, past what the page's protection catches.
	uint8_t *held;
	// The free slots, a stack.
	uint32_t *free_slots;
	uint32_t free_count;
	// Where xsdk_swap_out and xsdk_swap_watch go on from.
	uint32_t out_hand;
	uint32_t watch_hand;
	XsdkSwapStats stats;
	// What bring_in keeps free (xsdk_swap_reserve).
	uint32_t reserve;
	// Why the last page that couldn't be restored wasn't: the step and its status.
	const char *failed_step;
	NTSTATUS failed_status;
} swap;

// Pages go to and from the file through this, copied by the CPU: written or read in place, by the drive's DMA, a few
// atomic adds of 300,000 were lost with pages going out under four threads adding (tests/probe_page_swap.c, atomics).
// Only used with the lock held.
static uint8_t bounce[PAGE] __attribute__((aligned(128)));

static uint8_t *page_at(uint32_t page)
{
	return swap.base + (size_t)page * PAGE;
}

static bool protect(uint32_t page, uint32_t protection)
{
	void *at = page_at(page);
	uint32_t bytes = PAGE;
	uint32_t old = 0;
	return NT_SUCCESS(NtProtectVirtualMemory(&at, &bytes, protection, &old, 0));
}

static void count(uint8_t state, int32_t by)
{
	if (state == RESIDENT)
		swap.stats.resident += by;
	else if (state == WATCHED)
		swap.stats.watched += by;
	else if (state == OUT)
		swap.stats.out += by;
}

static void set_state(uint32_t page, uint8_t state)
{
	count(swap.state[page], -1);
	swap.state[page] = state;
	count(state, 1);
}

// Writes one resident or watched page to the file and decommits it. The lock is held.
static bool send_out(uint32_t page)
{
	if (!swap.free_count || !protect(page, PAGE_READONLY))
		return false;
	const uint32_t slot = swap.free_slots[--swap.free_count];
	const uint64_t offset = (uint64_t)slot * PAGE;
	IO_STATUS_BLOCK io_status;
	// Read-only, other threads' writes fault and wait on the lock; what they wrote before is all in the copy.
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	memcpy(bounce, page_at(page), PAGE);
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	if (offset + PAGE > swap.file_end) {
		const uint64_t limit = (uint64_t)swap.pages * PAGE;
		uint64_t end = (offset + PAGE + GROW_BYTES - 1) / GROW_BYTES * GROW_BYTES;
		if (end > limit)
			end = limit;
		const FILE_END_OF_FILE_INFORMATION information = {.end_of_file = end};
		if (NT_SUCCESS(NtSetInformationFile(
				swap.file, &io_status, &information, sizeof information, FILE_END_OF_FILE_INFORMATION_CLASS)))
			swap.file_end = end;
	}
	NTSTATUS status = NtWriteFile(swap.file, 0, NULL, NULL, &io_status, bounce, PAGE, &offset);
	if (!NT_SUCCESS(status) || io_status.information != PAGE) {
		swap.stats.errors++;
		swap.free_slots[swap.free_count++] = slot;
		protect(page, PAGE_READWRITE);
		set_state(page, RESIDENT);
		return false;
	}
	void *at = page_at(page);
	uint32_t bytes = PAGE;
	status = NtFreeVirtualMemory(&at, &bytes, MEM_DECOMMIT, 0);
	if (!NT_SUCCESS(status)) {
		swap.stats.errors++;
		swap.free_slots[swap.free_count++] = slot;
		protect(page, PAGE_READWRITE);
		set_state(page, RESIDENT);
		return false;
	}
	swap.slot[page] = slot;
	set_state(page, OUT);
	swap.stats.written++;
	return true;
}

// The next page to send out, from the hand on: one not touched since it was watched, or failing that any resident one;
// skip is a page not to pick. NO_SLOT when there's none. The lock is held.
static uint32_t pick(uint32_t skip)
{
	for (int pass = 0; pass < 2; pass++) {
		const uint8_t wanted = pass == 0 ? WATCHED : RESIDENT;
		for (uint32_t n = 0; n < swap.pages; n++) {
			const uint32_t page = (swap.out_hand + n) % swap.pages;
			if (page != skip && swap.state[page] == wanted && !swap.held[page]) {
				swap.out_hand = (page + 1) % swap.pages;
				return page;
			}
		}
	}
	return NO_SLOT;
}

static uint32_t free_bytes(void)
{
	MM_QUERY_STATISTICS_RESULT s = {.size = sizeof s};
	return NT_SUCCESS(MmQueryStatistics(&s)) ? s.title.available_pages * 4096 : UINT32_MAX;
}

// Commits an out page again and reads it back; if there's no memory to commit it, sends others out to make room. The
// lock is held.
static bool bring_in(uint32_t page)
{
	NTSTATUS status = 0;
	// The reserve first, a page more than it, a few pages at a time at most so one fault doesn't wait long.
	for (int n = 0; swap.reserve && n < 4 && free_bytes() < swap.reserve + PAGE; n++) {
		const uint32_t other = pick(page);
		if (other == NO_SLOT || !send_out(other))
			break;
	}
	for (int tries = 0; tries <= MAKE_ROOM_TRIES; tries++) {
		void *at = page_at(page);
		uint32_t bytes = PAGE;
		status = NtAllocateVirtualMemory(&at, &bytes, MEM_COMMIT | MEM_LARGE_PAGES, PAGE_READWRITE, 0);
		if (NT_SUCCESS(status))
			break;
		const uint32_t other = pick(page);
		if (other == NO_SLOT || !send_out(other))
			break;
	}
	if (!NT_SUCCESS(status)) {
		swap.stats.errors++;
		swap.failed_step = "commit", swap.failed_status = status;
		return false;
	}
	const uint32_t slot = swap.slot[page];
	const uint64_t offset = (uint64_t)slot * PAGE;
	IO_STATUS_BLOCK io_status;
	status = NtReadFile(swap.file, 0, NULL, NULL, &io_status, bounce, PAGE, &offset);
	if (NT_SUCCESS(status) && io_status.information == PAGE) {
		memcpy(page_at(page), bounce, PAGE);
		__atomic_thread_fence(__ATOMIC_SEQ_CST);
	}
	if (!NT_SUCCESS(status) || io_status.information != PAGE) {
		swap.stats.errors++;
		swap.failed_step = "read", swap.failed_status = status;
		return false;
	}
	swap.free_slots[swap.free_count++] = slot;
	swap.slot[page] = NO_SLOT;
	set_state(page, RESIDENT);
	swap.stats.read++;
	return true;
}

// Makes a page the title's again, whatever it was. The lock is held.
static bool restore(uint32_t page)
{
	switch (swap.state[page]) {
	case WATCHED:
		if (!protect(page, PAGE_READWRITE))
			return false;
		set_state(page, RESIDENT);
		swap.stats.soft_faults++;
		return true;
	case OUT:
		return bring_in(page);
	case RESIDENT:
		// Another thread brought it back, or a write out failed and left it read-only: read-write again, or the fault
		// would come back forever.
		return protect(page, PAGE_READWRITE);
	default:
		return false;
	}
}

// A fault that isn't the swap's ends the title with nothing said, the kernel's to handle: it says where first, once,
// with the return addresses up the faulting thread's stack, for the title's map to name.
static void say_passed_on(const uint32_t *record, uint32_t context)
{
	static volatile uint32_t said;
	if (__atomic_exchange_n(&said, 1, __ATOMIC_ACQ_REL))
		return;
	// The context: flags, msr, iar, lr, ctr, then the 64-bit gprs from 0x18 (xenia's X_CONTEXT).
	const uint32_t *c = (const uint32_t *)context;
	const uint32_t lr = c ? c[3] : 0, sp = c ? (uint32_t)((const uint64_t *)(context + 0x18))[1] : 0;
	char line[256];
	int n = snprintf(line, sizeof line, "fault passed on: code %08X at %08X, %s %08X, lr %08X, r13 %08X; back:",
		(unsigned)record[RECORD_CODE], (unsigned)record[3],
		record[RECORD_PARAMETERS] >= 2 ? (record[RECORD_PARAMETERS + 1] ? "writing" : "reading") : "address",
		(unsigned)(record[RECORD_PARAMETERS] >= 2 ? record[RECORD_ADDRESS] : 0), (unsigned)lr,
		(unsigned)(c ? (uint32_t)((const uint64_t *)(context + 0x18))[13] : 0));
	uint32_t frame = sp;
	for (int i = 0; i < 12 && n > 0 && n < (int)sizeof line - 10; i++) {
		if (!frame || (frame & 3) || !MmIsAddressValid((void *)frame))
			break;
		const uint32_t caller = *(const uint32_t *)frame;
		if (!caller || caller <= frame || !MmIsAddressValid((void *)(caller - 8)))
			break;
		n += snprintf(line + n, sizeof line - n, " %08X", (unsigned)*(const uint32_t *)(caller - 8));
		frame = caller;
	}
	xsdk_log_write("%s", line);
	// The block's start, so an address in it reads as an offset, and the registers r0 to r12 (their low words).
	n = snprintf(line, sizeof line, "fault passed on: block at %08X; r0-r12:", (unsigned)(uintptr_t)swap.base);
	for (int r = 0; c && r <= 12 && n > 0 && n < (int)sizeof line - 10; r++)
		n += snprintf(line + n, sizeof line - n, " %08X", (unsigned)((const uint64_t *)(context + 0x18))[r]);
	xsdk_log_write("%s", line);
}

// Runs on the faulting thread, with the exception record and the register context it resumes from (milestone 40's
// probe). Only faults on the block's pages are the swap's.
static int32_t handler(uint32_t pointers, uint32_t second, uint32_t third, uint32_t fourth)
{
	(void)second;
	(void)third;
	(void)fourth;
	if (!swap.open || !pointers)
		return CONTINUE_SEARCH;
	const uint32_t *record = (const uint32_t *)((const uint32_t *)pointers)[0];
	const uint32_t context = ((const uint32_t *)pointers)[1];
	if (!record)
		return CONTINUE_SEARCH;
	if (record[RECORD_CODE] != CODE_ACCESS_VIOLATION || record[RECORD_PARAMETERS] < 2) {
		say_passed_on(record, context);
		return CONTINUE_SEARCH;
	}
	const uint8_t *address = (const uint8_t *)record[RECORD_ADDRESS];
	if (address < swap.base || address >= swap.base + (size_t)swap.pages * PAGE) {
		say_passed_on(record, context);
		return CONTINUE_SEARCH;
	}
	const uint32_t page = (uint32_t)(address - swap.base) / PAGE;
	RtlEnterCriticalSection(&swap.lock);
	const uint8_t state = swap.state[page];
	swap.failed_step = "state", swap.failed_status = 0;
	const bool restored = restore(page);
	const char *step = swap.failed_step;
	const NTSTATUS status = swap.failed_status;
	RtlLeaveCriticalSection(&swap.lock);
	// The title ends after this, with nothing else to say why.
	if (!restored)
		xsdk_log_write("swap: a %s at %08X, page %u, %s, wasn't restored: %s %08X, at %08X",
			record[RECORD_PARAMETERS + 1] ? "write" : "read", (unsigned)(uintptr_t)address, (unsigned)page,
			state == NONE ? "not committed" : state == RESIDENT ? "resident" : state == WATCHED ? "watched" : "out", step,
			(unsigned)status, (unsigned)record[3]);
	// The context still names the instruction that faulted, which runs again.
	return restored ? CONTINUE_EXECUTION : CONTINUE_SEARCH;
}

static void *kernel_export(uint32_t ordinal)
{
	HANDLE kernel = 0;
	void *address = NULL;
	if (XexGetModuleHandle("xboxkrnl.exe", &kernel) != 0 || XexGetProcedureAddress(kernel, ordinal, &address) < 0)
		return NULL;
	return address;
}

// When the title ends, by itself or from outside: the handler comes out of the kernel, as one left pointing into a
// title that's gone froze the console as Xbox Home ended it. A raw kernel call only, as xsdk_on_terminate's routine.
static void swap_ending(void)
{
	if (!__atomic_exchange_n(&swap.open, false, __ATOMIC_ACQ_REL))
		return;
	if (swap.clear)
		swap.clear(swap.handler);
}

bool xsdk_swap_open(const char *path, void *base, uint32_t bytes)
{
	if (swap.open || !base || !bytes || (uintptr_t)base % PAGE || bytes % PAGE)
		return false;
	const uint32_t pages = bytes / PAGE;
	uint8_t *state = calloc(pages, 1);
	uint32_t *slot = malloc(pages * sizeof *slot);
	uint32_t *free_slots = malloc(pages * sizeof *free_slots);
	uint8_t *held = calloc(pages, 1);
	SetHandler set = (SetHandler)kernel_export(ORDINAL_SET_HANDLER);
	const int fd = open(path, O_RDWR | O_CREAT | O_TRUNC, 0644);
	if (!state || !slot || !free_slots || !held || !set || fd < 0) {
		xsdk_log_write("swap: can't open %s for %u MB", path, (unsigned)(bytes >> 20));
		free(held);
		free(state);
		free(slot);
		free(free_slots);
		if (fd >= 0)
			close(fd);
		return false;
	}
	for (uint32_t n = 0; n < pages; n++) {
		slot[n] = NO_SLOT;
		// The lowest slots are taken first, so the file grows only as far as it's used.
		free_slots[n] = pages - 1 - n;
	}
	swap = (typeof(swap)){
		.base = base,
		.pages = pages,
		.file = xsdk_file_handle(fd),
		.fd = fd,
		.state = state,
		.slot = slot,
		.held = held,
		.free_slots = free_slots,
		.free_count = pages,
	};
	RtlInitializeCriticalSection(&swap.lock);
	// Passed as both arguments, as milestone 40's probe did, so that either form takes it.
	swap.clear = (ClearHandler)kernel_export(ORDINAL_CLEAR_HANDLER);
	swap.handler = set((uint32_t)handler, (uint32_t)handler);
	__atomic_store_n(&swap.open, true, __ATOMIC_RELEASE);
	static bool ending_set;
	if (!ending_set) {
		ending_set = true;
		xsdk_terminate_also(swap_ending);
	}
	xsdk_log_write("swap: %s for %u MB", path, (unsigned)(bytes >> 20));
	return true;
}

void xsdk_swap_close(void)
{
	if (!swap.open)
		return;
	RtlEnterCriticalSection(&swap.lock);
	for (uint32_t page = 0; page < swap.pages; page++)
		restore(page);
	__atomic_store_n(&swap.open, false, __ATOMIC_RELEASE);
	RtlLeaveCriticalSection(&swap.lock);
	if (swap.clear)
		swap.clear(swap.handler);
	close(swap.fd);
	free(swap.state);
	free(swap.slot);
	free(swap.free_slots);
	swap.state = NULL;
}

// The pages wholly or partly under at to at + bytes, clipped to the block; false if none.
static bool page_span(const void *at, uint32_t bytes, uint32_t *first, uint32_t *end)
{
	const uint8_t *lo = at;
	const uint8_t *hi = lo + bytes;
	const uint8_t *block_end = swap.base + (size_t)swap.pages * PAGE;
	if (!swap.open || !bytes || hi <= swap.base || lo >= block_end)
		return false;
	if (lo < swap.base)
		lo = swap.base;
	if (hi > block_end)
		hi = block_end;
	*first = (uint32_t)(lo - swap.base) / PAGE;
	*end = (uint32_t)(hi - swap.base + PAGE - 1) / PAGE;
	return true;
}

void xsdk_swap_committed(void *at, uint32_t bytes)
{
	uint32_t page, end;
	if (!page_span(at, bytes, &page, &end))
		return;
	uint32_t lost = 0, first_lost = 0;
	RtlEnterCriticalSection(&swap.lock);
	for (; page < end; page++) {
		if (swap.state[page] == NONE)
			set_state(page, RESIDENT);
		// Committed while it was out: the kernel made a new page of zeros, and what was in the file is the title's
		// no longer. Its slot is let go, and the page is resident as it is now. The title should have held it first
		// (xsdk_swap_hold).
		else if (swap.state[page] == OUT) {
			if (!lost++)
				first_lost = page;
			swap.free_slots[swap.free_count++] = swap.slot[page];
			swap.slot[page] = NO_SLOT;
			set_state(page, RESIDENT);
		}
	}
	RtlLeaveCriticalSection(&swap.lock);
	if (lost)
		xsdk_log_write("swap: %u pages from page %u were committed while out, and lost what was in them",
			(unsigned)lost, (unsigned)first_lost);
}

void xsdk_swap_decommitted(void *at, uint32_t bytes)
{
	uint32_t page, end;
	if (!page_span(at, bytes, &page, &end))
		return;
	RtlEnterCriticalSection(&swap.lock);
	for (; page < end; page++) {
		if (swap.state[page] == OUT) {
			swap.free_slots[swap.free_count++] = swap.slot[page];
			swap.slot[page] = NO_SLOT;
		}
		// A watched page's protection goes with it; a page committed again is read-write.
		set_state(page, NONE);
	}
	RtlLeaveCriticalSection(&swap.lock);
}

uint32_t xsdk_swap_out(uint32_t bytes)
{
	if (!swap.open)
		return 0;
	uint32_t freed = 0;
	RtlEnterCriticalSection(&swap.lock);
	while (freed < bytes) {
		const uint32_t page = pick(NO_SLOT);
		if (page == NO_SLOT || !send_out(page))
			break;
		freed += PAGE;
	}
	RtlLeaveCriticalSection(&swap.lock);
	return freed;
}

void xsdk_swap_watch(uint32_t pages)
{
	if (!swap.open)
		return;
	RtlEnterCriticalSection(&swap.lock);
	for (uint32_t n = 0; n < swap.pages && pages; n++) {
		const uint32_t page = swap.watch_hand;
		swap.watch_hand = (swap.watch_hand + 1) % swap.pages;
		if (swap.state[page] == RESIDENT && !swap.held[page] && protect(page, PAGE_NOACCESS)) {
			set_state(page, WATCHED);
			pages--;
		}
	}
	RtlLeaveCriticalSection(&swap.lock);
}

void xsdk_swap_in(const void *at, uint32_t bytes)
{
	uint32_t page, end;
	if (!page_span(at, bytes, &page, &end))
		return;
	RtlEnterCriticalSection(&swap.lock);
	for (; page < end; page++)
		if (swap.state[page] == WATCHED || swap.state[page] == OUT)
			restore(page);
	RtlLeaveCriticalSection(&swap.lock);
}

void xsdk_swap_hold(const void *at, uint32_t bytes)
{
	uint32_t page, end;
	if (!page_span(at, bytes, &page, &end))
		return;
	RtlEnterCriticalSection(&swap.lock);
	for (; page < end; page++) {
		if (swap.state[page] == WATCHED || swap.state[page] == OUT)
			restore(page);
		if (swap.held[page] < UINT8_MAX)
			swap.held[page]++;
	}
	RtlLeaveCriticalSection(&swap.lock);
}

void xsdk_swap_let_go(const void *at, uint32_t bytes)
{
	uint32_t page, end;
	if (!page_span(at, bytes, &page, &end))
		return;
	RtlEnterCriticalSection(&swap.lock);
	for (; page < end; page++)
		if (swap.held[page] && swap.held[page] < UINT8_MAX)
			swap.held[page]--;
	RtlLeaveCriticalSection(&swap.lock);
}

void xsdk_swap_reserve(uint32_t bytes)
{
	__atomic_store_n(&swap.reserve, bytes, __ATOMIC_RELEASE);
}

void xsdk_swap_stats(XsdkSwapStats *stats)
{
	if (!swap.open) {
		*stats = (XsdkSwapStats){0};
		return;
	}
	RtlEnterCriticalSection(&swap.lock);
	*stats = swap.stats;
	RtlLeaveCriticalSection(&swap.lock);
}
