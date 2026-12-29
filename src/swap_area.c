// A block of memory backed by the swap (include/xsdk/swap.h, "The easy way"): flashpoint-xenon's game memory
// (host/platform_xenon.c there), made a part of xsdk. The numbers are that title's, measured on the console with
// Bloons TD 5 and Armor Mayhem: with less than 24 MB free the console's file system crawled, and 16 MB more kept
// free ahead of need let faults only read.

#include <stddef.h>

#include "xsdk/kernel.h"
#include "xsdk/log.h"
#include "xsdk/swap.h"

enum {
	STEP = 1 << 20,
	LEFT = 24 << 20,
	KEEP_FREE = 40 << 20,
	PAGES_PER_MB = 256,
};

static struct {
	uint8_t *base;
	uint32_t bytes, committed;
} area;

static uint32_t free_bytes(void)
{
	MM_QUERY_STATISTICS_RESULT s = { .size = sizeof s };
	if (!NT_SUCCESS(MmQueryStatistics(&s)))
		return 0;
	return (uint32_t)(s.title.available_pages / PAGES_PER_MB) * STEP;
}

void *xsdk_swap_area_open(const char *path, uint32_t bytes)
{
	if (area.base || bytes == 0 || bytes % STEP != 0)
		return NULL;
	void *base = NULL;
	uint32_t room = bytes;
	const NTSTATUS status = NtAllocateVirtualMemory(&base, &room, MEM_RESERVE | MEM_LARGE_PAGES, PAGE_READWRITE, 0);
	if (!NT_SUCCESS(status)) {
		xsdk_log_write("swap area: %u MB not reserved: %08X", (unsigned)(bytes >> 20), (unsigned)status);
		return NULL;
	}
	if (!xsdk_swap_open(path, base, room)) {
		uint32_t none = 0;
		(void)NtFreeVirtualMemory(&base, &none, MEM_RELEASE, 0);
		return NULL;
	}
	xsdk_swap_reserve(LEFT);
	xsdk_swap_keep_free(KEEP_FREE);
	area.base = base, area.bytes = room, area.committed = 0;
	return base;
}

bool xsdk_swap_area_grow(uint32_t bytes)
{
	if (!area.base || bytes > area.bytes)
		return false;
	while (area.committed < bytes) {
		const uint32_t free = free_bytes();
		if (free < LEFT + STEP && xsdk_swap_out(LEFT + STEP - free) == 0 && free_bytes() < STEP)
			return false;
		void *at = area.base + area.committed;
		uint32_t more = STEP;
		const NTSTATUS status = NtAllocateVirtualMemory(&at, &more, MEM_COMMIT | MEM_LARGE_PAGES, PAGE_READWRITE, 0);
		if (!NT_SUCCESS(status)) {
			xsdk_log_write("swap area: 1 MB more at %u MB: %08X", (unsigned)(area.committed >> 20), (unsigned)status);
			return false;
		}
		xsdk_swap_committed(at, more);
		area.committed += more;
	}
	return true;
}

uint32_t xsdk_swap_area_committed(void)
{
	return area.committed;
}

void xsdk_swap_area_close(void)
{
	if (!area.base)
		return;
	xsdk_swap_close();
	void *base = area.base;
	uint32_t none = 0;
	(void)NtFreeVirtualMemory(&base, &none, MEM_RELEASE, 0);
	area.base = NULL, area.bytes = 0, area.committed = 0;
}
