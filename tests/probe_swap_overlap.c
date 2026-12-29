// Whether the swap's faults could read while its writer thread writes (src/swap.c): the writer now holds the lock for
// each 256 KB write, and faults wait on it. Measured on the drive it runs from, through a file beside the .xex as the
// swap's is: 64 KB reads scattered over the file, alone, then while another thread writes 256 KB pieces in order
// without a stop, first through the same handle, then through a second handle to the same file. Each line says the
// reads' average and longest time, and the writes made meanwhile. If reads through a second handle stay near their time
// alone, letting the lock go while writing pays; if they take about as long as a write, the drive does one thing at a
// time and it doesn't.

#include <fcntl.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "xsdk/kernel.h"
#include "xsdk/log.h"

// The kernel's handle under a file descriptor (src/file.c).
HANDLE xsdk_file_handle(int fd);

enum {
	PAGE = 64 * 1024,
	WRITE_BYTES = 256 * 1024,
	FILE_MB = 96,
	// Reads come from the file's first half, writes go through its second, so none reads what was just written.
	READ_MB = 48,
	READS = 128,
	ALONE_WRITES = 64,
};

static const char *const NAME = "probe_swap_overlap.bin";
static uint8_t read_buffer[PAGE] __attribute__((aligned(128)));
static uint8_t write_buffer[WRITE_BYTES] __attribute__((aligned(128)));
static uint8_t fill[1 << 20] __attribute__((aligned(128)));
static uint32_t random_state = 0x2545F491;

static volatile bool writer_stop;
static volatile uint32_t writes_done, write_failures;
static HANDLE writer_handle;

static uint32_t ticks(void)
{
	uint32_t t;
	__asm__ volatile("mftb %0" : "=r"(t));
	return t;
}

static uint32_t us_since(uint32_t start)
{
	return (uint32_t)((uint64_t)(ticks() - start) * 1000 / 49875);
}

static uint32_t next_random(void)
{
	random_state ^= random_state << 13;
	random_state ^= random_state >> 17;
	random_state ^= random_state << 5;
	return random_state;
}

static bool read_at(HANDLE file, uint64_t offset)
{
	IO_STATUS_BLOCK io;
	const NTSTATUS status = NtReadFile(file, 0, NULL, NULL, &io, read_buffer, PAGE, &offset);
	return NT_SUCCESS(status) && io.information == PAGE;
}

static bool write_at(HANDLE file, uint64_t offset)
{
	IO_STATUS_BLOCK io;
	const NTSTATUS status = NtWriteFile(file, 0, NULL, NULL, &io, write_buffer, WRITE_BYTES, &offset);
	return NT_SUCCESS(status) && io.information == WRITE_BYTES;
}

// Writes 256 KB pieces through the file's second half in order, going round, till told to stop.
static void *writer(void *unused)
{
	(void)unused;
	const uint32_t slots = (FILE_MB - READ_MB) * (1u << 20) / WRITE_BYTES;
	for (uint32_t n = 0; !writer_stop; n++) {
		write_buffer[0] = (uint8_t)n;
		if (write_at(writer_handle, (uint64_t)READ_MB * (1u << 20) + (uint64_t)(n % slots) * WRITE_BYTES))
			writes_done++;
		else
			write_failures++;
	}
	return NULL;
}

// READS scattered 64 KB reads through file, with a line for their times; with the writer on, through writer_handle.
static void reads(const char *what, HANDLE file, bool with_writer)
{
	pthread_t thread;
	writer_stop = false;
	writes_done = write_failures = 0;
	if (with_writer) {
		if (pthread_create(&thread, NULL, writer, NULL) != 0) {
			xsdk_log_write("%s: no writer thread", what);
			return;
		}
		// The writer under way first.
		while (!writes_done && !write_failures)
			sched_yield();
	}
	const uint32_t slots = READ_MB * (1u << 20) / PAGE;
	uint64_t total = 0;
	uint32_t longest = 0, failed = 0;
	const uint32_t start = ticks();
	const uint32_t writes_before = writes_done;
	for (uint32_t n = 0; n < READS; n++) {
		const uint32_t one = ticks();
		if (!read_at(file, (uint64_t)(next_random() % slots) * PAGE))
			failed++;
		const uint32_t took = us_since(one);
		total += took;
		if (took > longest)
			longest = took;
	}
	const uint32_t all = us_since(start);
	const uint32_t writes_meanwhile = writes_done - writes_before;
	if (with_writer) {
		writer_stop = true;
		pthread_join(thread, NULL);
	}
	const uint32_t average = (uint32_t)(total / READS);
	xsdk_log_write("%s: %u reads of 64 KB in %u ms, %u.%02u ms each on average, the longest %u.%02u ms; %u failed",
		what, (unsigned)READS, (unsigned)(all / 1000), (unsigned)(average / 1000), (unsigned)(average % 1000 / 10),
		(unsigned)(longest / 1000), (unsigned)(longest % 1000 / 10), (unsigned)failed);
	if (with_writer) {
		const uint64_t kb_s = all ? (uint64_t)writes_meanwhile * (WRITE_BYTES >> 10) * 1000000 / all : 0;
		xsdk_log_write("%s: meanwhile %u writes of 256 KB, %u KB/s; %u failed", what, (unsigned)writes_meanwhile,
			(unsigned)kb_s, (unsigned)write_failures);
	}
}

int main(void)
{
	xsdk_log_write("probe_swap_overlap: start");
	const int fd = open(NAME, O_RDWR | O_CREAT | O_TRUNC, 0644);
	if (fd < 0) {
		xsdk_log_write("can't make the file");
		return 0;
	}
	for (uint32_t i = 0; i < sizeof fill; i++)
		fill[i] = (uint8_t)next_random();
	memcpy(write_buffer, fill, WRITE_BYTES);
	const uint32_t start = ticks();
	for (uint32_t n = 0; n < FILE_MB; n++)
		if (write(fd, fill, sizeof fill) != (ssize_t)sizeof fill) {
			xsdk_log_write("writing the file failed at %u MB", (unsigned)n);
			close(fd);
			unlink(NAME);
			return 0;
		}
	xsdk_log_write("the file, %u MB, written in %u ms", (unsigned)FILE_MB, (unsigned)(us_since(start) / 1000));
	const HANDLE first = xsdk_file_handle(fd);
	writer_handle = first;

	// The writes alone: what a write holds the lock for now.
	const uint32_t writes_start = ticks();
	uint32_t failed = 0;
	for (uint32_t n = 0; n < ALONE_WRITES; n++)
		failed += !write_at(first, (uint64_t)READ_MB * (1u << 20) + (uint64_t)n * WRITE_BYTES);
	const uint32_t writes_us = us_since(writes_start);
	xsdk_log_write("writes alone: %u of 256 KB in %u ms, %u.%02u ms each; %u failed", (unsigned)ALONE_WRITES,
		(unsigned)(writes_us / 1000), (unsigned)(writes_us / ALONE_WRITES / 1000),
		(unsigned)(writes_us / ALONE_WRITES % 1000 / 10), (unsigned)failed);

	reads("reads alone", first, false);
	reads("reads while writing, the same handle", first, true);

	const int fd2 = open(NAME, O_RDWR);
	if (fd2 < 0)
		xsdk_log_write("a second handle to the file: can't open one");
	else {
		reads("reads while writing, a second handle", xsdk_file_handle(fd2), true);
		const int fd3 = open(NAME, O_RDONLY);
		if (fd3 < 0)
			xsdk_log_write("a second handle, read-only: can't open one");
		else {
			reads("reads while writing, a second handle opened read-only", xsdk_file_handle(fd3), true);
			close(fd3);
		}
		close(fd2);
	}
	// Alone again, to see the drive didn't slow down over the test.
	reads("reads alone, again", first, false);

	close(fd);
	unlink(NAME);
	xsdk_log_write("probe_swap_overlap: done");
	return 0;
}
