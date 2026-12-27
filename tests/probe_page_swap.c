// The swap's probe (include/xsdk/swap.h): a block of 64 KB pages, each filled with a pattern, sent to a file beside the
// .xex and brought back by touching it, while another thread writes to it, and through xsdk_swap_in for the kernel.
// Every check is logged as passed or failed; the log ends with the count.

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>

#include "xsdk/kernel.h"
#include "xsdk/log.h"
#include "xsdk/swap.h"

enum {
	PAGE = XSDK_SWAP_PAGE_BYTES,
	BLOCK_MB = 64,
	PAGES = BLOCK_MB * 1024 * 1024 / PAGE,
	WORDS = PAGE / 4,
	TOUCHED = 16,
	WRITER_PASSES = 4,
};

static unsigned passed_count;
static unsigned failed_count;
static uint32_t *block;

static void check(bool ok, const char *what)
{
	if (ok)
		passed_count++;
	else
		failed_count++;
	xsdk_log_write("%s: %s", ok ? "passed" : "FAILED", what);
}

static uint32_t free_mb(void)
{
	MM_QUERY_STATISTICS_RESULT s = {.size = sizeof s};
	return NT_SUCCESS(MmQueryStatistics(&s)) ? (uint32_t)(s.title.available_pages >> 8) : 0;
}

static uint64_t now_us(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t)t.tv_sec * 1000000 + (uint64_t)t.tv_nsec / 1000;
}

static uint32_t pattern(uint32_t page, uint32_t word, uint32_t pass)
{
	return (page * 0x9E3779B1u) ^ (word * 0x85EBCA77u) ^ (pass * 0xC2B2AE3Du);
}

static void fill(uint32_t page, uint32_t pass)
{
	uint32_t *words = block + (size_t)page * WORDS;
	for (uint32_t w = 0; w < WORDS; w++)
		words[w] = pattern(page, w, pass);
}

// The pages that don't hold their pattern for pass, each counted once.
static uint32_t wrong_pages(uint32_t first, uint32_t end, const uint32_t *passes)
{
	uint32_t wrong = 0;
	for (uint32_t page = first; page < end; page++) {
		const uint32_t *words = block + (size_t)page * WORDS;
		const uint32_t pass = passes ? passes[page] : 0;
		for (uint32_t w = 0; w < WORDS; w++) {
			if (words[w] != pattern(page, w, pass)) {
				if (wrong < 4)
					xsdk_log_write("page %u word %u: %08X, not %08X", (unsigned)page, (unsigned)w,
						(unsigned)words[w], (unsigned)pattern(page, w, pass));
				wrong++;
				break;
			}
		}
	}
	return wrong;
}

static uint32_t writer_passes[PAGES];
static volatile bool writer_done;

// Rewrites the block's second half, page by page, with a new pass each time round.
static void *writer(void *unused)
{
	(void)unused;
	for (uint32_t pass = 1; pass <= WRITER_PASSES; pass++)
		for (uint32_t page = PAGES / 2; page < PAGES; page++) {
			fill(page, pass);
			__atomic_store_n(&writer_passes[page], pass, __ATOMIC_RELEASE);
		}
	writer_done = true;
	return NULL;
}

int main(void)
{
	xsdk_log_write("probe_page_swap: %u MB free at the start", (unsigned)free_mb());
	void *base = NULL;
	uint32_t bytes = BLOCK_MB << 20;
	NTSTATUS status = NtAllocateVirtualMemory(&base, &bytes, MEM_RESERVE | MEM_COMMIT | MEM_LARGE_PAGES, PAGE_READWRITE, 0);
	check(NT_SUCCESS(status), "the block's 64 MB of 64 KB pages");
	if (!NT_SUCCESS(status))
		goto end;
	block = base;
	for (uint32_t page = 0; page < PAGES; page++)
		fill(page, 0);
	const uint32_t full_mb = free_mb();
	check(xsdk_swap_open("probe_page_swap.bin", base, BLOCK_MB << 20), "the swap file opens");
	xsdk_swap_committed(base, BLOCK_MB << 20);
	XsdkSwapStats stats;
	xsdk_swap_stats(&stats);
	check(stats.resident == PAGES, "every page resident");

	// Watching: the pages touched since lose the watch, through a fault the handler takes.
	xsdk_swap_watch(PAGES);
	xsdk_swap_stats(&stats);
	check(stats.watched == PAGES, "every page watched");
	volatile uint32_t sum = 0;
	for (uint32_t page = 0; page < TOUCHED; page++)
		sum += block[(size_t)page * WORDS + 7];
	xsdk_swap_stats(&stats);
	xsdk_log_write("after touching %u: %u soft faults, %u watched", TOUCHED, (unsigned)stats.soft_faults,
		(unsigned)stats.watched);
	check(stats.soft_faults == TOUCHED && stats.watched == PAGES - TOUCHED, "each touch lifts one watch");

	// Out: the untouched pages first, given back to the console.
	uint64_t started = now_us();
	const uint32_t freed = xsdk_swap_out(48 << 20);
	uint64_t took = now_us() - started;
	xsdk_swap_stats(&stats);
	xsdk_log_write("48 MB out: %u MB given back in %u ms, %u MB free (%u before)", (unsigned)(freed >> 20),
		(unsigned)(took / 1000), (unsigned)free_mb(), (unsigned)full_mb);
	check(freed == 48u << 20 && stats.out == 48 * 16, "48 MB of pages out");
	check(free_mb() >= full_mb + 40, "the console has the memory back");
	uint32_t touched_out = 0;
	for (uint32_t page = 0; page < TOUCHED; page++) {
		// A touched page reads without a fault: it stayed.
		const uint32_t before = stats.read;
		sum += block[(size_t)page * WORDS];
		XsdkSwapStats after;
		xsdk_swap_stats(&after);
		touched_out += after.read != before;
	}
	check(touched_out == 0, "the touched pages stayed in");

	// Back in by touching: every page holds its pattern.
	started = now_us();
	const uint32_t wrong = wrong_pages(0, PAGES, NULL);
	took = now_us() - started;
	xsdk_swap_stats(&stats);
	xsdk_log_write("all read back: %u pages read from the file in %u ms, %u errors", (unsigned)stats.read,
		(unsigned)(took / 1000), (unsigned)stats.errors);
	check(wrong == 0, "every page holds its pattern after coming back");
	check(stats.out == 0 && stats.errors == 0, "nothing left out, no errors");

	// A writer on another thread while pages go out and come back under it.
	pthread_t thread;
	check(pthread_create(&thread, NULL, writer, NULL) == 0, "the writer starts");
	uint32_t rounds = 0;
	while (!writer_done) {
		xsdk_swap_out(32 << 20);
		rounds++;
	}
	pthread_join(thread, NULL);
	xsdk_swap_stats(&stats);
	xsdk_log_write("with the writer: %u rounds out, %u written, %u read, %u errors", (unsigned)rounds,
		(unsigned)stats.written, (unsigned)stats.read, (unsigned)stats.errors);
	check(wrong_pages(0, PAGES / 2, NULL) == 0, "the first half held through it");
	check(wrong_pages(PAGES / 2, PAGES, writer_passes) == 0, "every write of the writer held");

	// The kernel's reads: a page out, handed to NtWriteFile, then the same after xsdk_swap_in.
	xsdk_swap_out(XSDK_SWAP_PAGE_BYTES * PAGES);
	const int fd = open("probe_page_swap_kernel.bin", O_WRONLY | O_CREAT | O_TRUNC, 0644);
	const ssize_t raw = write(fd, block, PAGE);
	xsdk_log_write("write() from a page out: %d", (int)raw);
	xsdk_swap_in(block, PAGE);
	check(write(fd, block, PAGE) == PAGE, "write() from a page brought back with xsdk_swap_in");
	close(fd);

	xsdk_swap_close();
	check(wrong_pages(0, PAGES / 2, NULL) == 0, "the block whole after the swap closed");
	unlink("probe_page_swap.bin");
	unlink("probe_page_swap_kernel.bin");
	(void)sum;
end:
	xsdk_log_write("probe_page_swap: %u passed, %u failed", passed_count, failed_count);
	return 0;
}
