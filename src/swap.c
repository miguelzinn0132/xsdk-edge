// Swap for one block of 64 KB pages (include/xsdk/swap.h). Each page is in one of four states:
// - none: not committed, the title's to commit;
// - resident: committed and the title's;
// - watched: committed but no access, so the next touch faults and the handler lifts the watch: a page still watched
//   later wasn't used in between;
// - sending: read-only while the writer thread packs and writes it, the lock let go; a touch makes it resident again;
// - out: in the file, decommitted; the next touch faults and the handler commits the page and reads it back.
// Pages go out packed (src/swap_lz.c, LZ4's format), several to a write; all-zero ones aren't written at all.
// A page going out is made read-only first, so a thread writing to it meanwhile faults and waits on the lock until it's
// out, then reads it back: nothing written is lost.

#include "xsdk/swap.h"
#include "swap_lz.h"

#include <fcntl.h>
#include <stdarg.h>
#include <pthread.h>
#include <sched.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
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
	SENDING,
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
	// The slot of a page out that was all zeros: nothing in the file, a commit brings it back.
	ZERO_SLOT = UINT32_MAX - 1,
	// How many pages a commit that failed for want of memory makes room for, by sending others out, before it gives up.
	MAKE_ROOM_TRIES = 8,
	// The file grows this much at a time, its new bytes left as they were: growing it a page at a time wrote 48 MB at
	// 1 MB/s on a USB drive (results of tests/probe_page_swap.c), reading it back went at 17.
	GROW_BYTES = 16 << 20,
	// A write: pages packed one after another into at most so many slots next to each other, at a point going
	// through the file in order (on a USB stick 64 KB written to scattered slots took 112 ms, in order 10, and 256 KB
	// in order 20: tests/probe_swap_speed.c); at most so many pages picked for it. Bloons TD 5's memory packed to
	// 10-15% once it swapped hard, and 2 slots and 16 pages made writes of about 110 KB, 70 ms each with reads between,
	// the drive busy all the time; so 4 slots (256 KB) and 32 pages, for fewer, bigger writes.
	GROUP_SLOTS = 4,
	GROUP_PICK = 32,
	// How hard packing looks for matches (swap_lz_pack): on Bloons TD 5's memory, 1 packed to 28.8%, 8 to 25.9%, 128
	// to 24.9%, at 257, 152 and 68 MB/s on a PC. The console packed at 8 at 16 MB/s, and in Bloons the game waited on
	// packing where pages went out faster than the writer thread packed them, so 1, the fastest.
	PACK_DEPTH = 1,
	// The first reads of single pages, timed: when they take longer than BATCH_READ_US on average, a fault reads its
	// whole batch back, for the drive's seek is most of the time (a hard disk: 9 ms a scattered page, a 1 MB read 23).
	TIMED_READS = 16,
	BATCH_READ_US = 6000,
	// Pages a send with the lock held packs at most (a fault making room waits on it), and the bytes a fault reads at
	// most on a slow-seeking drive: from its page on, the others packed in that much come back with it.
	LOCKED_PICK = 8,
	READ_WINDOW = 64 * 1024,
	// How often the writer thread looks at what's free (xsdk_swap_keep_free).
	KEEPER_MS = 10,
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
	// The file's reads, writes and growing, one at a time: the writer thread writes with lock let go, and with a fault
	// reading meanwhile a page's packed bytes came back broken (Bloons TD 5). Taken after lock, never before it. The
	// drive does one thing at a time anyway (tests/probe_swap_overlap.c).
	RTL_CRITICAL_SECTION io_lock;
	// Per page: its state, and its slot in the file while out.
	uint8_t *state;
	uint32_t *slot;
	// Per page: how many of the kernel's reads and writes have it now (xsdk_swap_hold); a held page doesn't go out or
	// get watched, for the kernel may move data to and from it by DMA, past what the page's protection catches.
	uint8_t *held;
	// Per page out: the sum of what went to the file; per page back: the sum of what came back, kept to see whether
	// it's unchanged when it goes again. And when each went out last, counting pages sent, to see whether faults come
	// on pages that went out together.
	uint32_t *sums;
	uint32_t *sent_at;
	uint32_t sent_count, last_fault_sent;
	// While the handler brings a page in, not xsdk_swap_bring_back.
	bool in_fault;
	// Pages whose data came back other than it went out, or that changed while being copied.
	uint32_t bad_reads, changed_copies, bad_packs;
	// Per slot: the first slot of the write using it, or NO_SLOT when free. Per write, by its first slot: its pages
	// still out, its slots and its bytes. Per page out: where its packed bytes start in its write, and how many (PAGE
	// for a page stored as it was). Per page: a count of its goings out, to tell one from the next. Writes go on from
	// write_point.
	uint32_t *slot_page;
	uint16_t *group_live;
	uint8_t *group_slots;
	uint32_t *group_bytes;
	uint32_t *offset;
	uint32_t *packed;
	uint32_t *gen;
	uint32_t free_count;
	// While the writer thread packs and writes with the lock let go; and once closing, so it starts no more.
	bool keeper_busy, closing;
	// What a page has packed to lately, on average, for how many to pick for a write.
	uint32_t average_packed;
	uint32_t write_point;
	// The single reads timed so far and their time, and whether faults read whole batches.
	uint32_t timed_reads;
	uint64_t timed_us;
	bool read_batches;
	// What the writer thread keeps free, 0 for nothing.
	uint32_t keep_free;
	// Where xsdk_swap_out and xsdk_swap_watch go on from.
	uint32_t out_hand;
	uint32_t watch_hand;
	// Where xsdk_swap_bring_back goes on from.
	uint32_t back_hand;
	XsdkSwapStats stats;
	// What bring_in keeps free (xsdk_swap_reserve).
	uint32_t reserve;
	// Why the last page that couldn't be restored wasn't: the step and its status.
	const char *failed_step;
	NTSTATUS failed_status;
} swap;

// Where the swap's own lines go besides the log (xsdk_swap_on_line), and a line said both ways.
static void (*line_hook)(const char *line);
static void say(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void say(const char *format, ...)
{
	char line[256];
	va_list args;
	va_start(args, format);
	vsnprintf(line, sizeof line, format, args);
	va_end(args);
	xsdk_log_write("%s", line);
	void (*hook)(const char *) = __atomic_load_n(&line_hook, __ATOMIC_ACQUIRE);
	if (hook)
		hook(line);
}

// A page's sum, to tell whether what comes back from the file is what went out, and whether a page changed while it
// was read-only for its copy.
static uint32_t sum(const void *at)
{
	const uint64_t *words = at;
	uint64_t h = 0x9E3779B97F4A7C15ull;
	for (uint32_t i = 0; i < PAGE / 8; i++)
		h = (h ^ words[i]) * 0x100000001B3ull;
	return (uint32_t)(h ^ h >> 32);
}

// Pages go to and from the file through these, copied by the CPU: written or read in place, by the drive's DMA, a few
// atomic adds of 300,000 were lost with pages going out under four threads adding (tests/probe_page_swap.c, atomics).
// Reads into bounce, with the lock held; writes pack into packing, the writer thread's first, the second for sends
// with the lock held.
static uint8_t bounce[GROUP_SLOTS * PAGE] __attribute__((aligned(128)));
static uint8_t packing[2][GROUP_SLOTS * PAGE] __attribute__((aligned(128)));
// And packing's tables, the same way: two packers sharing one made matches no unpacking takes (Bloons TD 5).
static SwapLzTables pack_tables[2];
// Each page packed is unpacked again here and checked before it goes: one that wouldn't come back right stays in.
static uint8_t pack_check[2][PAGE] __attribute__((aligned(128)));
// A page unpacked, checked here before it's copied in: other threads may touch the page as soon as it's committed.
static uint8_t unpacked[PAGE] __attribute__((aligned(128)));

// The time base, 49,875,000 a second (src/time.c), for the stats' microseconds.
static uint32_t ticks(void)
{
	uint32_t t;
	__asm__ volatile("mftb %0" : "=r"(t));
	return t;
}
static uint64_t us_since(uint32_t start)
{
	return (uint64_t)(ticks() - start) * 1000 / 49875;
}

static uint8_t *page_at(uint32_t page)
{
	return swap.base + (size_t)page * PAGE;
}

static bool protect(uint32_t page, uint32_t protection)
{
	void *at = page_at(page);
	uint32_t bytes = PAGE;
	uint32_t old = 0;
	const uint32_t start = ticks();
	const bool done = NT_SUCCESS(NtProtectVirtualMemory(&at, &bytes, protection, &old, 0));
	swap.stats.protect_us += us_since(start);
	return done;
}

static bool all_zero(const void *at)
{
	const uint64_t *words = at;
	for (uint32_t i = 0; i < PAGE / 8; i++)
		if (words[i])
			return false;
	return true;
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

// The next page to send out, as a clock: from the hand on, a page watched as the hand last went by and not touched
// since goes; a resident one is watched as the hand passes, for a second chance, so the pages the title is using
// stay in. Before, the hand took pages in address order, and a script busy with more than fitted waited minutes on
// pages going out and straight back (Bloons TD 5's map pages). At most WATCH_PER_PICK watched a pick, so one fault
// doesn't wait long under the lock; then the next resident page goes. skip is a page not to pick. NO_SLOT when there's
// none. The lock is held.
enum { WATCH_PER_PICK = 512 };
static uint32_t pick(uint32_t skip)
{
	uint32_t watched = 0;
	for (uint32_t n = 0; n < 2 * swap.pages; n++) {
		const uint32_t page = (swap.out_hand + n) % swap.pages;
		if (page == skip || swap.held[page])
			continue;
		const uint8_t state = swap.state[page];
		const bool take = state == WATCHED || (state == RESIDENT && (watched >= WATCH_PER_PICK || n >= swap.pages));
		if (take) {
			swap.out_hand = (page + 1) % swap.pages;
			return page;
		}
		if (state == RESIDENT && protect(page, PAGE_NOACCESS)) {
			set_state(page, WATCHED);
			watched++;
		}
	}
	return NO_SLOT;
}

// Gives a write's slots back to the file. The lock is held.
static void free_group(uint32_t start)
{
	for (uint32_t i = 0; i < swap.group_slots[start]; i++)
		swap.slot_page[start + i] = NO_SLOT;
	swap.free_count += swap.group_slots[start];
	swap.group_slots[start] = 0;
	swap.group_live[start] = 0;
}

// A page out lets go of its place in the file: once no page of its write is out, the write's slots are free. The lock
// is held.
static void let_go(uint32_t page)
{
	const uint32_t start = swap.slot[page];
	swap.slot[page] = NO_SLOT;
	if (start == NO_SLOT || start == ZERO_SLOT)
		return;
	if (swap.group_live[start] && !--swap.group_live[start])
		free_group(start);
}

// The first of so many free slots next to each other from the write point on, going round; fewer if there's no such
// run, at least 1. NO_SLOT if none is free. The lock is held.
static uint32_t find_run(uint32_t *count)
{
	if (!swap.free_count)
		return NO_SLOT;
	for (uint32_t want = *count; want; want = want > 1 ? 1 : 0) {
		uint32_t at = swap.write_point;
		for (uint32_t n = 0; n < swap.pages; n++, at++) {
			if (at + want > swap.pages)
				at = 0;
			uint32_t free_here = 0;
			while (free_here < want && swap.slot_page[at + free_here] == NO_SLOT)
				free_here++;
			if (free_here == want) {
				*count = want;
				return at;
			}
		}
	}
	return NO_SLOT;
}

static void reserve_slots(uint32_t run, uint32_t from, uint32_t to, bool take)
{
	for (uint32_t i = from; i < to; i++)
		swap.slot_page[run + i] = take ? run : NO_SLOT;
	if (take)
		swap.free_count -= to - from;
	else
		swap.free_count += to - from;
}

// Up to GROUP_PICK pages, as the clock picks them, packed one after another into one write of at most GROUP_SLOTS
// slots, and decommitted; all-zero ones go with no write at all. The pages sent. skip is a page not to send.
//
// The lock is held. With unlock (the writer thread alone), it's let go while the pages are packed and written, so
// faults go on meanwhile: the pages are read-only and "sending", and one a thread touches meanwhile is made the title's
// again by the handler and stays in. Pages packed are read by the CPU, never by the drive's DMA (see packing).
static uint32_t send_batch(uint32_t skip, bool unlock)
{
	uint32_t count = GROUP_SLOTS;
	const uint32_t run = find_run(&count);
	if (run == NO_SLOT)
		count = 0;
	else
		reserve_slots(run, 0, count, true);
	// As many as should fit, by what pages packed to lately: one picked and put back loses its turn, the clock gone
	// past it, and too many of those took pages just used (tests/probe_page_swap.c).
	const uint32_t average = swap.average_packed ? swap.average_packed : PAGE;
	uint32_t want = count * PAGE / average;
	if (!want)
		want = 1;
	if (want > (unlock ? GROUP_PICK : LOCKED_PICK))
		want = unlock ? GROUP_PICK : LOCKED_PICK;
	uint32_t pages[GROUP_PICK], gens[GROUP_PICK], n = 0;
	uint8_t was[GROUP_PICK];
	for (uint32_t tries = 0; n < want && tries < 2 * GROUP_PICK; tries++) {
		const uint32_t page = pick(skip);
		if (page == NO_SLOT)
			break;
		const uint8_t before = swap.state[page];
		if (!protect(page, PAGE_READONLY))
			continue;
		set_state(page, SENDING);
		gens[n] = ++swap.gen[page];
		was[n] = before;
		pages[n++] = page;
	}
	if (!n) {
		if (count)
			reserve_slots(run, 0, count, false);
		return 0;
	}
	const uint64_t offset = (uint64_t)run * PAGE;
	IO_STATUS_BLOCK io_status;
	if (count && offset + (uint64_t)count * PAGE > swap.file_end) {
		const uint64_t limit = (uint64_t)swap.pages * PAGE;
		uint64_t end = (offset + (uint64_t)count * PAGE + GROW_BYTES - 1) / GROW_BYTES * GROW_BYTES;
		if (end > limit)
			end = limit;
		const FILE_END_OF_FILE_INFORMATION information = {.end_of_file = end};
		RtlEnterCriticalSection(&swap.io_lock);
		if (NT_SUCCESS(NtSetInformationFile(
				swap.file, &io_status, &information, sizeof information, FILE_END_OF_FILE_INFORMATION_CLASS)))
			swap.file_end = end;
		RtlLeaveCriticalSection(&swap.io_lock);
	}
	uint8_t *buffer = packing[unlock ? 0 : 1];
	if (unlock) {
		swap.keeper_busy = true;
		RtlLeaveCriticalSection(&swap.lock);
	}
	// Read-only, other threads' writes fault; what they wrote before is all in what's packed.
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	const uint32_t capacity = count * PAGE;
	uint32_t at = 0, offsets[GROUP_PICK], sizes[GROUP_PICK], sums_now[GROUP_PICK];
	bool zero[GROUP_PICK], fits[GROUP_PICK];
	uint32_t bad_packs = 0;
	const uint32_t pack_start = ticks();
	for (uint32_t i = 0; i < n; i++) {
		const uint8_t *from = page_at(pages[i]);
		sums_now[i] = sum(from);
		zero[i] = fits[i] = all_zero(from);
		if (zero[i] || at >= capacity)
			continue;
		const uint32_t room = capacity - at;
		uint32_t size = swap_lz_pack(&pack_tables[unlock ? 0 : 1], from, PAGE, buffer + at, room < PAGE ? room : PAGE - 1,
			PACK_DEPTH);
		if (!size && room >= PAGE) {
			memcpy(buffer + at, from, PAGE);
			size = PAGE;
		}
		if (!size)
			continue;
		if (size != PAGE
			&& (!swap_lz_unpack(buffer + at, size, pack_check[unlock ? 0 : 1], PAGE)
				|| sum(pack_check[unlock ? 0 : 1]) != sums_now[i])) {
			// Packed other than it is (or it changed meanwhile, past its protection): it stays in.
			bad_packs++;
			continue;
		}
		offsets[i] = at, sizes[i] = size, fits[i] = true;
		at += size;
	}
	const uint64_t pack_us = us_since(pack_start);
	bool wrote = true;
	uint64_t write_us = 0;
	if (at) {
		const uint32_t start = ticks();
		RtlEnterCriticalSection(&swap.io_lock);
		const NTSTATUS status = NtWriteFile(swap.file, 0, NULL, NULL, &io_status, buffer, at, &offset);
		RtlLeaveCriticalSection(&swap.io_lock);
		write_us = us_since(start);
		wrote = NT_SUCCESS(status) && io_status.information == at;
	}
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	if (unlock) {
		RtlEnterCriticalSection(&swap.lock);
		swap.keeper_busy = false;
	}
	swap.stats.pack_us += pack_us;
	if (bad_packs && (swap.bad_packs += bad_packs) <= 8)
		say("swap: %u pages packed other than they were; they stay in", (unsigned)bad_packs);
	swap.stats.write_us += write_us;
	if (!wrote)
		swap.stats.errors++;
	const uint32_t used = (at + PAGE - 1) / PAGE;
	for (uint32_t i = 0; i < n; i++)
		if (fits[i] && !zero[i])
			swap.average_packed = (swap.average_packed ? swap.average_packed * 7 + sizes[i] : sizes[i] * 8) / 8;
	uint32_t sent = 0, live = 0;
	for (uint32_t i = 0; i < n; i++) {
		const uint32_t page = pages[i];
		// Touched meanwhile: the handler made it the title's again, and it's another's to send now if anyone's.
		if (swap.state[page] != SENDING || swap.gen[page] != gens[i]) {
			swap.stats.given_back++;
			continue;
		}
		const bool lost_room = !fits[i] || (!zero[i] && !wrote) || swap.closing;
		// Read-only all this while: a page that changed anyway was written past its protection (by the kernel, or a
		// write already on its way), so it stays in, as it is now.
		const bool changed = !lost_room && sum(page_at(page)) != sums_now[i];
		if (changed && swap.changed_copies++ < 8)
			say("swap: page %u changed while it was read-only to go out; it stays in", (unsigned)page);
		void *where = page_at(page);
		uint32_t bytes = PAGE;
		NTSTATUS status = STATUS_UNSUCCESSFUL;
		if (!lost_room && !changed) {
			const uint32_t start = ticks();
			status = NtFreeVirtualMemory(&where, &bytes, MEM_DECOMMIT, 0);
			swap.stats.decommit_us += us_since(start);
			if (!NT_SUCCESS(status))
				swap.stats.errors++;
		}
		if (!NT_SUCCESS(status)) {
			// Back as it was: a page not touched yet stays watched, its turn kept.
			if (!changed && was[i] == WATCHED && !swap.held[page] && protect(page, PAGE_NOACCESS))
				set_state(page, WATCHED);
			else {
				protect(page, PAGE_READWRITE);
				set_state(page, RESIDENT);
			}
			continue;
		}
		if (zero[i]) {
			swap.slot[page] = ZERO_SLOT;
			swap.stats.zero_out++;
		} else {
			swap.slot[page] = run;
			swap.offset[page] = offsets[i];
			swap.packed[page] = sizes[i];
			swap.stats.written++;
			swap.stats.packed_in += PAGE;
			swap.stats.packed_out += sizes[i];
			live++;
		}
		swap.sums[page] = sums_now[i];
		swap.sent_at[page] = ++swap.sent_count;
		set_state(page, OUT);
		sent++;
	}
	// The write's slots: those it filled are its while a page of it is out, the rest free again.
	if (live) {
		swap.group_live[run] = (uint16_t)live;
		swap.group_slots[run] = (uint8_t)used;
		swap.group_bytes[run] = at;
		reserve_slots(run, used, count, false);
		swap.write_point = (run + used) % swap.pages;
		swap.stats.batches++;
	} else if (count)
		reserve_slots(run, 0, count, false);
	return sent;
}

static uint32_t free_bytes(void)
{
	MM_QUERY_STATISTICS_RESULT s = {.size = sizeof s};
	return NT_SUCCESS(MmQueryStatistics(&s)) ? s.title.available_pages * 4096 : UINT32_MAX;
}

static bool commit_page(uint32_t page)
{
	void *at = page_at(page);
	uint32_t bytes = PAGE;
	const uint32_t start = ticks();
	const NTSTATUS status = NtAllocateVirtualMemory(&at, &bytes, MEM_COMMIT | MEM_LARGE_PAGES, PAGE_READWRITE, 0);
	swap.stats.commit_us += us_since(start);
	swap.failed_status = status;
	return NT_SUCCESS(status);
}

// A page's packed bytes unpacked into unpacked and checked, before the page is committed: from its commit on, other
// threads may touch it without a fault, and what they write before it's filled is lost (tests/probe_page_swap.c,
// atomics), so that time is a copy and no more. A zero page needs nothing. The lock is held.
static bool unpack_page(uint32_t page, const uint8_t *from)
{
	if (swap.slot[page] == ZERO_SLOT)
		return true;
	const uint32_t start = ticks();
	bool good = true;
	if (swap.packed[page] == PAGE)
		memcpy(unpacked, from, PAGE);
	else
		good = swap_lz_unpack(from, swap.packed[page], unpacked, PAGE);
	swap.stats.unpack_us += us_since(start);
	if ((!good || sum(unpacked) != swap.sums[page]) && swap.bad_reads++ < 8)
		say("swap: page %u came back from slot %u other than it went out%s", (unsigned)page, (unsigned)swap.slot[page],
			good ? "" : ", its packed bytes broken");
	return good;
}

// A page just committed filled from unpacked (a commit is all zeros, so a zero page is filled already), and its place
// in the file let go. The lock is held.
static void fill_page(uint32_t page)
{
	if (swap.slot[page] != ZERO_SLOT) {
		memcpy(page_at(page), unpacked, PAGE);
		swap.stats.read++;
	}
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	let_go(page);
}

// Commits a page, sending others out to make room when there's no memory for it. The lock is held.
static bool commit_making_room(uint32_t page)
{
	bool committed = false;
	for (int tries = 0; tries <= MAKE_ROOM_TRIES && !(committed = commit_page(page)); tries++)
		if (!send_batch(page, false))
			break;
	if (!committed) {
		swap.stats.errors++;
		swap.failed_step = "commit";
	}
	return committed;
}

// Reads an out page back, unpacks it, then commits it and fills it. On a drive whose seeks are slow, READ_WINDOW of its
// write is read from it on, and the other pages packed in that come back too, while there's room, watched, so the ones not used go out again
// cheaply. The lock is held.
static bool bring_in(uint32_t page)
{
	// The reserve first, a page more than it, a batch or two at most so one fault doesn't wait long.
	for (int n = 0; swap.reserve && n < 2 && free_bytes() < swap.reserve + PAGE; n++)
		if (!send_batch(page, false))
			break;
	const uint32_t group = swap.slot[page];
	if (group == ZERO_SLOT) {
		if (!commit_making_room(page))
			return false;
		fill_page(page);
		set_state(page, RESIDENT);
		return true;
	}
	// On a slow-seeking drive, a window from the page on, the others packed inside it brought back too.
	const uint32_t first = swap.offset[page];
	uint32_t bytes = swap.packed[page];
	const bool whole = swap.read_batches && bytes < READ_WINDOW;
	if (whole) {
		const uint32_t window_end = first + READ_WINDOW < swap.group_bytes[group] ? first + READ_WINDOW : swap.group_bytes[group];
		bytes = window_end - first;
	}
	const uint64_t offset = (uint64_t)group * PAGE + first;
	IO_STATUS_BLOCK io_status;
	const uint32_t start = ticks();
	RtlEnterCriticalSection(&swap.io_lock);
	NTSTATUS status = NtReadFile(swap.file, 0, NULL, NULL, &io_status, bounce, bytes, &offset);
	RtlLeaveCriticalSection(&swap.io_lock);
	const uint64_t took = us_since(start);
	swap.stats.read_us += took;
	swap.stats.read_bytes += bytes;
	if (!whole && swap.timed_reads < TIMED_READS) {
		swap.timed_us += took;
		if (++swap.timed_reads == TIMED_READS) {
			swap.read_batches = swap.timed_us / TIMED_READS > BATCH_READ_US;
			say("swap: a page took %u.%u ms to read back on average, so faults read %s", (unsigned)(swap.timed_us / TIMED_READS / 1000),
				(unsigned)(swap.timed_us / TIMED_READS % 1000 / 100), swap.read_batches ? "whole writes" : "single pages");
		}
	}
	const uint32_t sent = swap.sent_at[page];
	if (swap.in_fault && swap.last_fault_sent && (sent > swap.last_fault_sent ? sent - swap.last_fault_sent : swap.last_fault_sent - sent) <= 16)
		swap.stats.near_faults++;
	if (swap.in_fault)
		swap.last_fault_sent = sent;
	if (!NT_SUCCESS(status) || io_status.information != bytes) {
		swap.stats.errors++;
		swap.failed_step = "read", swap.failed_status = status;
		return false;
	}
	if (!unpack_page(page, bounce)) {
		swap.stats.errors++;
		swap.failed_step = "unpack", swap.failed_status = 0;
		return false;
	}
	// Making room may send pages out with the lock held, through packing[1]: bounce and unpacked stay as they are.
	if (!commit_making_room(page))
		return false;
	fill_page(page);
	set_state(page, RESIDENT);
	if (!whole)
		return true;
	// The others of the write packed inside the window, while there's room beside the reserve: unpacked, committed,
	// filled and watched.
	for (uint32_t other = 0; other < swap.pages && swap.group_slots[group]; other++) {
		if (other == page || swap.state[other] != OUT || swap.slot[other] != group || swap.offset[other] < first
			|| swap.offset[other] + swap.packed[other] > first + bytes)
			continue;
		if (free_bytes() < swap.reserve + 2 * PAGE)
			break;
		// Bytes no good: it stays out, and says so again if the title reads it.
		if (!unpack_page(other, bounce + (swap.offset[other] - first)))
			continue;
		if (!commit_page(other))
			break;
		fill_page(other);
		set_state(other, RESIDENT);
		swap.stats.read_ahead++;
		if (!swap.held[other] && protect(other, PAGE_NOACCESS))
			set_state(other, WATCHED);
	}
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
	case SENDING:
		// Touched while the writer thread packs it: it stays in (send_batch sees it isn't sending any more).
		if (!protect(page, PAGE_READWRITE))
			return false;
		set_state(page, RESIDENT);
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
	say("%s", line);
	// The block's start, so an address in it reads as an offset, and the registers r0 to r12 (their low words).
	n = snprintf(line, sizeof line, "fault passed on: block at %08X; r0-r12:", (unsigned)(uintptr_t)swap.base);
	for (int r = 0; c && r <= 12 && n > 0 && n < (int)sizeof line - 10; r++)
		n += snprintf(line + n, sizeof line - n, " %08X", (unsigned)((const uint64_t *)(context + 0x18))[r]);
	say("%s", line);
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
	const uint32_t start = ticks();
	RtlEnterCriticalSection(&swap.lock);
	const uint64_t waited = us_since(start);
	const uint8_t state = swap.state[page];
	swap.failed_step = "state", swap.failed_status = 0;
	swap.in_fault = true;
	const bool restored = restore(page);
	swap.in_fault = false;
	const char *step = swap.failed_step;
	const NTSTATUS status = swap.failed_status;
	if (state == OUT) {
		swap.stats.hard_faults++;
		swap.stats.lock_wait_us += waited;
		swap.stats.fault_us += us_since(start);
	}
	RtlLeaveCriticalSection(&swap.lock);
	// The title ends after this, with nothing else to say why.
	if (!restored)
		say("swap: a %s at %08X, page %u, %s, wasn't restored: %s %08X, at %08X",
			record[RECORD_PARAMETERS + 1] ? "write" : "read", (unsigned)(uintptr_t)address, (unsigned)page,
			state == NONE ? "not committed" : state == RESIDENT ? "resident" : state == WATCHED ? "watched" : "out", step,
			(unsigned)status, (unsigned)record[3]);
	// The context still names the instruction that faulted, which runs again.
	return restored ? CONTINUE_EXECUTION : CONTINUE_SEARCH;
}

int32_t xsdk_swap_fault(const void *pointers)
{
	return handler((uint32_t)(uintptr_t)pointers, 0, 0, 0);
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
	uint32_t *slot_page = malloc(pages * sizeof *slot_page);
	uint16_t *group_live = calloc(pages, sizeof *group_live);
	uint8_t *group_slots = calloc(pages, sizeof *group_slots);
	uint32_t *group_bytes = calloc(pages, sizeof *group_bytes);
	uint32_t *offset = calloc(pages, sizeof *offset);
	uint32_t *packed = calloc(pages, sizeof *packed);
	uint32_t *gen = calloc(pages, sizeof *gen);
	uint8_t *held = calloc(pages, 1);
	uint32_t *sums = calloc(pages, sizeof *sums);
	uint32_t *sent_at = calloc(pages, sizeof *sent_at);
	SetHandler set = (SetHandler)kernel_export(ORDINAL_SET_HANDLER);
	const int fd = open(path, O_RDWR | O_CREAT | O_TRUNC, 0644);
	if (!state || !slot || !slot_page || !group_live || !group_slots || !group_bytes || !offset || !packed || !gen
		|| !held || !sums || !sent_at || !set || fd < 0) {
		xsdk_log_write("swap: can't open %s for %u MB", path, (unsigned)(bytes >> 20));
		free(held);
		free(sums);
		free(sent_at);
		free(state);
		free(slot);
		free(slot_page);
		free(group_live);
		free(group_slots);
		free(group_bytes);
		free(offset);
		free(packed);
		free(gen);
		if (fd >= 0)
			close(fd);
		return false;
	}
	// The write point starts at the file's start, so the file grows only as far as it's used.
	for (uint32_t n = 0; n < pages; n++)
		slot[n] = slot_page[n] = NO_SLOT;
	swap = (typeof(swap)){
		.base = base,
		.pages = pages,
		.file = xsdk_file_handle(fd),
		.fd = fd,
		.state = state,
		.slot = slot,
		.held = held,
		.sums = sums,
		.sent_at = sent_at,
		.slot_page = slot_page,
		.group_live = group_live,
		.group_slots = group_slots,
		.group_bytes = group_bytes,
		.offset = offset,
		.packed = packed,
		.gen = gen,
		.free_count = pages,
	};
	RtlInitializeCriticalSection(&swap.lock);
	RtlInitializeCriticalSection(&swap.io_lock);
	// Passed as both arguments, as milestone 40's probe did, so that either form takes it.
	swap.clear = (ClearHandler)kernel_export(ORDINAL_CLEAR_HANDLER);
	swap.handler = set((uint32_t)handler, (uint32_t)handler);
	__atomic_store_n(&swap.open, true, __ATOMIC_RELEASE);
	static bool ending_set;
	if (!ending_set) {
		ending_set = true;
		xsdk_terminate_also(swap_ending);
	}
	say("swap: %s for %u MB", path, (unsigned)(bytes >> 20));
	return true;
}

void xsdk_swap_close(void)
{
	if (!swap.open)
		return;
	// The writer thread out of the way first: it reads pages with the lock let go.
	RtlEnterCriticalSection(&swap.lock);
	swap.closing = true;
	while (swap.keeper_busy) {
		RtlLeaveCriticalSection(&swap.lock);
		sched_yield();
		RtlEnterCriticalSection(&swap.lock);
	}
	for (uint32_t page = 0; page < swap.pages; page++)
		restore(page);
	__atomic_store_n(&swap.open, false, __ATOMIC_RELEASE);
	RtlLeaveCriticalSection(&swap.lock);
	if (swap.clear)
		swap.clear(swap.handler);
	close(swap.fd);
	free(swap.state);
	free(swap.slot);
	free(swap.slot_page);
	free(swap.group_live);
	free(swap.group_slots);
	free(swap.group_bytes);
	free(swap.offset);
	free(swap.packed);
	free(swap.gen);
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
			let_go(page);
			set_state(page, RESIDENT);
		}
	}
	RtlLeaveCriticalSection(&swap.lock);
	if (lost)
		say("swap: %u pages from page %u were committed while out, and lost what was in them",
			(unsigned)lost, (unsigned)first_lost);
}

void xsdk_swap_decommitted(void *at, uint32_t bytes)
{
	uint32_t page, end;
	if (!page_span(at, bytes, &page, &end))
		return;
	RtlEnterCriticalSection(&swap.lock);
	// A page the writer thread is reading with the lock let go mustn't go from under it.
	for (bool sending = true; sending && swap.keeper_busy;) {
		sending = false;
		for (uint32_t p = page; p < end && !sending; p++)
			sending = swap.state[p] == SENDING;
		if (sending) {
			RtlLeaveCriticalSection(&swap.lock);
			sched_yield();
			RtlEnterCriticalSection(&swap.lock);
		}
	}
	for (; page < end; page++) {
		if (swap.state[page] == OUT)
			let_go(page);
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
		const uint32_t sent = send_batch(NO_SLOT, false);
		if (!sent)
			break;
		freed += sent * PAGE;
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

uint32_t xsdk_swap_bring_back(uint32_t bytes)
{
	if (!swap.open)
		return 0;
	uint32_t brought = 0;
	RtlEnterCriticalSection(&swap.lock);
	for (uint32_t n = 0; n < swap.pages && brought < bytes && swap.stats.out; n++) {
		const uint32_t page = swap.back_hand;
		swap.back_hand = (swap.back_hand + 1) % swap.pages;
		if (swap.state[page] != OUT)
			continue;
		// Only with room to spare beside what's kept free: bringing it in mustn't send another out, nor have the writer
		// thread send it straight back (Bloons TD 5: 20 MB out and the same 20 back every 5 s, at 2 frames a second).
		const uint32_t keep = swap.keep_free > swap.reserve ? swap.keep_free : swap.reserve;
		if (free_bytes() < keep + 4 * PAGE || !bring_in(page))
			break;
		brought += PAGE;
	}
	const uint32_t out = swap.stats.out;
	RtlLeaveCriticalSection(&swap.lock);
	return out * PAGE;
}

void xsdk_swap_on_line(void (*hook)(const char *line))
{
	__atomic_store_n(&line_hook, hook, __ATOMIC_RELEASE);
}

// The writer thread: while less than keep_free is free, batches go out, the lock taken for each alone so faults go on
// between them.
static void *keeper(void *unused)
{
	(void)unused;
	const struct timespec pause = {.tv_nsec = KEEPER_MS * 1000000L};
	for (;;) {
		nanosleep(&pause, NULL);
		const uint32_t target = __atomic_load_n(&swap.keep_free, __ATOMIC_ACQUIRE);
		if (!target || !__atomic_load_n(&swap.open, __ATOMIC_ACQUIRE))
			continue;
		for (int n = 0; n < 64 && free_bytes() < target; n++) {
			RtlEnterCriticalSection(&swap.lock);
			const uint32_t sent = swap.open && !swap.closing ? send_batch(NO_SLOT, true) : 0;
			if (sent)
				swap.stats.kept_ahead += sent;
			RtlLeaveCriticalSection(&swap.lock);
			if (!sent)
				break;
		}
	}
	return NULL;
}

void xsdk_swap_keep_free(uint32_t bytes)
{
	__atomic_store_n(&swap.keep_free, bytes, __ATOMIC_RELEASE);
	static bool started;
	if (bytes && !started) {
		pthread_t thread;
		started = pthread_create(&thread, NULL, keeper, NULL) == 0;
	}
}

void xsdk_swap_reserve(uint32_t bytes)
{
	__atomic_store_n(&swap.reserve, bytes, __ATOMIC_RELEASE);
}

void xsdk_swap_progress(uint32_t *out, uint32_t *moved)
{
	*out = __atomic_load_n(&swap.stats.out, __ATOMIC_RELAXED);
	*moved = __atomic_load_n(&swap.stats.written, __ATOMIC_RELAXED) + __atomic_load_n(&swap.stats.read, __ATOMIC_RELAXED);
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

bool xsdk_swap_covers(const void *address)
{
	const uint8_t *at = address;
	return swap.open && at >= swap.base && at < swap.base + (size_t)swap.pages * PAGE;
}
