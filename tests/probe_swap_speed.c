// What the swap's ways of moving pages cost (src/swap.c), to choose how to make it faster: the drive it runs from,
// through a file beside the .xex as the swap's is, in 64 KB pieces as the swap moves them now and in larger ones as a
// batch would, in order and scattered over the file; and the steps around each page in memory. Each line of the log
// says how many, how long, MB/s and the time of each; run from the drive to be measured, the USB stick or the HDD.

#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "xsdk/kernel.h"
#include "xsdk/log.h"

enum {
	PAGE = 64 * 1024,
	FILE_MB = 96,
	// Scattered tests take pieces from the file's last 64 MB, read and written, so the first 32 MB, written first and
	// read first, aren't still in a cache.
	FAR_MB = 32,
	PIECES = 256,
	BIG = 1 << 20,
	MEMORY_PAGES = 64,
};

static uint8_t buffer[BIG] __attribute__((aligned(128)));
static uint8_t other[PAGE] __attribute__((aligned(128)));
static uint32_t random_state = 0x2545F491;

static uint32_t ticks(void)
{
	uint32_t t;
	__asm__ volatile("mftb %0" : "=r"(t));
	return t;
}

static uint32_t next_random(void)
{
	random_state ^= random_state << 13;
	random_state ^= random_state >> 17;
	random_state ^= random_state << 5;
	return random_state;
}

// A line for count steps of so many bytes each, started at start.
static void say(const char *what, uint32_t count, uint32_t bytes, uint32_t start)
{
	const uint64_t us = (uint64_t)(ticks() - start) * 1000 / 49875;
	const uint64_t mb_s_10 = us ? (uint64_t)count * bytes * 10 * 1000000 / us / (1 << 20) : 0;
	xsdk_log_write("%s: %u of %u KB in %u ms, %u.%u MB/s, %u.%02u ms each", what, (unsigned)count, (unsigned)(bytes >> 10),
		(unsigned)(us / 1000), (unsigned)(mb_s_10 / 10), (unsigned)(mb_s_10 % 10), (unsigned)(us / count / 1000),
		(unsigned)(us / count % 1000 / 10));
}

static bool at(int fd, uint64_t offset)
{
	return lseek(fd, (off_t)offset, SEEK_SET) == (off_t)offset;
}

static bool write_pieces(int fd, const char *what, uint32_t bytes, uint64_t first, bool scattered)
{
	const uint32_t count = PIECES * PAGE / bytes;
	const uint32_t slots = (FILE_MB - FAR_MB) * (1u << 20) / bytes;
	const uint32_t start = ticks();
	for (uint32_t n = 0; n < count; n++) {
		const uint64_t offset = scattered ? (uint64_t)FAR_MB * (1u << 20) + (uint64_t)(next_random() % slots) * bytes
										  : first + (uint64_t)n * bytes;
		buffer[0] = (uint8_t)n;
		if (!at(fd, offset) || write(fd, buffer, bytes) != (ssize_t)bytes) {
			xsdk_log_write("%s: write %u failed", what, (unsigned)n);
			return false;
		}
	}
	say(what, count, bytes, start);
	return true;
}

static bool read_pieces(int fd, const char *what, uint32_t bytes, uint64_t first, bool scattered)
{
	const uint32_t count = PIECES * PAGE / bytes;
	const uint32_t slots = (FILE_MB - FAR_MB) * (1u << 20) / bytes;
	const uint32_t start = ticks();
	for (uint32_t n = 0; n < count; n++) {
		const uint64_t offset = scattered ? (uint64_t)FAR_MB * (1u << 20) + (uint64_t)(next_random() % slots) * bytes
										  : first + (uint64_t)n * bytes;
		if (!at(fd, offset) || read(fd, buffer, bytes) != (ssize_t)bytes) {
			xsdk_log_write("%s: read %u failed", what, (unsigned)n);
			return false;
		}
	}
	say(what, count, bytes, start);
	return true;
}

static uint32_t page_sum(const void *page)
{
	const uint64_t *words = page;
	uint64_t h = 0x9E3779B97F4A7C15ull;
	for (uint32_t i = 0; i < PAGE / 8; i++)
		h = (h ^ words[i]) * 0x100000001B3ull;
	return (uint32_t)(h ^ h >> 32);
}

static void memory_steps(void)
{
	void *base = NULL;
	uint32_t bytes = MEMORY_PAGES * PAGE;
	NTSTATUS status = NtAllocateVirtualMemory(&base, &bytes, MEM_RESERVE | MEM_LARGE_PAGES, PAGE_READWRITE, 0);
	if (!NT_SUCCESS(status)) {
		xsdk_log_write("memory: no block, %08X", (unsigned)status);
		return;
	}
	uint8_t *block = base;
	uint32_t start = ticks();
	for (uint32_t n = 0; n < MEMORY_PAGES; n++) {
		void *page = block + (size_t)n * PAGE;
		uint32_t size = PAGE;
		NtAllocateVirtualMemory(&page, &size, MEM_COMMIT | MEM_LARGE_PAGES, PAGE_READWRITE, 0);
	}
	say("commit a 64 KB page", MEMORY_PAGES, PAGE, start);
	memset(block, 1, (size_t)MEMORY_PAGES * PAGE);
	start = ticks();
	for (uint32_t n = 0; n < MEMORY_PAGES; n++) {
		void *page = block + (size_t)n * PAGE;
		uint32_t size = PAGE, old = 0;
		NtProtectVirtualMemory(&page, &size, PAGE_NOACCESS, &old, 0);
		page = block + (size_t)n * PAGE, size = PAGE;
		NtProtectVirtualMemory(&page, &size, PAGE_READWRITE, &old, 0);
	}
	say("protect a page and back (two calls)", MEMORY_PAGES, PAGE, start);
	start = ticks();
	for (uint32_t n = 0; n < PIECES; n++)
		memcpy(other, block + (size_t)(n % MEMORY_PAGES) * PAGE, PAGE);
	say("copy a page", PIECES, PAGE, start);
	volatile uint32_t sums = 0;
	start = ticks();
	for (uint32_t n = 0; n < PIECES; n++)
		sums += page_sum(block + (size_t)(n % MEMORY_PAGES) * PAGE);
	say("sum a page", PIECES, PAGE, start);
	start = ticks();
	for (uint32_t n = 0; n < MEMORY_PAGES; n++) {
		void *page = block + (size_t)n * PAGE;
		uint32_t size = PAGE;
		NtFreeVirtualMemory(&page, &size, MEM_DECOMMIT, 0);
	}
	say("decommit a page", MEMORY_PAGES, PAGE, start);
	start = ticks();
	void *whole = block;
	uint32_t size = MEMORY_PAGES * PAGE;
	NtAllocateVirtualMemory(&whole, &size, MEM_COMMIT | MEM_LARGE_PAGES, PAGE_READWRITE, 0);
	say("commit 4 MB at once, per page", MEMORY_PAGES, PAGE, start);
	start = ticks();
	whole = block, size = MEMORY_PAGES * PAGE;
	NtFreeVirtualMemory(&whole, &size, MEM_DECOMMIT, 0);
	say("decommit 4 MB at once, per page", MEMORY_PAGES, PAGE, start);
	whole = block, size = 0;
	NtFreeVirtualMemory(&whole, &size, MEM_RELEASE, 0);
	(void)sums;
}

static void drive_steps(void)
{
	const int fd = open("probe_swap_speed.bin", O_RDWR | O_CREAT | O_TRUNC, 0644);
	if (fd < 0) {
		xsdk_log_write("drive: can't open the file");
		return;
	}
	for (uint32_t i = 0; i < BIG; i++)
		buffer[i] = (uint8_t)next_random();
	// The whole file first, in order, as the swap's grows.
	const uint32_t start = ticks();
	for (uint32_t n = 0; n < FILE_MB; n++)
		if (write(fd, buffer, BIG) != BIG) {
			xsdk_log_write("drive: writing the file failed at %u MB", (unsigned)n);
			close(fd);
			return;
		}
	say("write the file whole, 1 MB at a time", FILE_MB, BIG, start);
	// Reads first, of what was written longest ago.
	read_pieces(fd, "read 64 KB in order (as now, if pages come back as they went)", PAGE, 0, false);
	read_pieces(fd, "read 256 KB in order", 256 << 10, 16u << 20, false);
	read_pieces(fd, "read 1 MB in order (a batch)", BIG, 0, false);
	read_pieces(fd, "read 64 KB scattered (as now)", PAGE, 0, true);
	read_pieces(fd, "read 1 MB scattered (a batch at a time)", BIG, 0, true);
	write_pieces(fd, "write 64 KB scattered (as now)", PAGE, 0, true);
	write_pieces(fd, "write 64 KB in order (appended)", PAGE, 0, false);
	write_pieces(fd, "write 256 KB in order", 256 << 10, 16u << 20, false);
	write_pieces(fd, "write 1 MB in order (a batch)", BIG, 0, false);
	write_pieces(fd, "write 1 MB scattered (a batch at a time)", BIG, 0, true);
	// A fault as it goes now, short of memory: a page written out, then one read back, both scattered.
	const uint32_t slots = (FILE_MB - FAR_MB) * (1u << 20) / PAGE;
	const uint32_t pairs_start = ticks();
	for (uint32_t n = 0; n < PIECES; n++) {
		const uint64_t out = (uint64_t)FAR_MB * (1u << 20) + (uint64_t)(next_random() % slots) * PAGE;
		const uint64_t in = (uint64_t)FAR_MB * (1u << 20) + (uint64_t)(next_random() % slots) * PAGE;
		if (!at(fd, out) || write(fd, buffer, PAGE) != PAGE || !at(fd, in) || read(fd, other, PAGE) != PAGE) {
			xsdk_log_write("drive: a write and read failed");
			break;
		}
	}
	say("a fault as now: write 64 KB and read 64 KB, scattered", PIECES, 2 * PAGE, pairs_start);
	close(fd);
	unlink("probe_swap_speed.bin");
}

int main(void)
{
	xsdk_log_write("probe_swap_speed: start");
	memory_steps();
	drive_steps();
	xsdk_log_write("probe_swap_speed: done");
	return 0;
}
