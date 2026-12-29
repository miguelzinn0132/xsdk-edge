// Whether a fault the swap takes leaves the faulting thread's registers as they were: the vector registers, which the
// context the kernel hands a handler has no room for, and the volatile general ones, CR, XER and CTR. A memcpy whose
// vector stores fault on a watched page, then the same through registers held across a load that faults.
// Super Smash Flash 2 on flashpoint-xenon froze on a mutex that read as held, with nothing holding it, only while the
// swap watched pages (2026-12-29); memcpy is xsdk's, through VMX (src/copy.c).

#include <altivec.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "xsdk/kernel.h"
#include "xsdk/log.h"
#include "xsdk/swap.h"

enum {
	PAGE = XSDK_SWAP_PAGE_BYTES,
	PAGES = 64,
	COPY_BYTES = 4096,
	ROUNDS = 32,
};

static unsigned passed_count, failed_count;

static void check(bool ok, const char *what)
{
	ok ? passed_count++ : failed_count++;
	xsdk_log_write("%s: %s", ok ? "passed" : "FAILED", what);
}

static uint8_t *block;
static uint8_t source[COPY_BYTES] __attribute__((aligned(128)));

// memcpy to the start of a watched page: its first store is a vector store, with eight quads loaded.
static uint32_t copies_wrong(uint32_t offset)
{
	uint32_t wrong = 0;
	for (uint32_t round = 0; round < ROUNDS; round++) {
		for (uint32_t i = 0; i < COPY_BYTES; i++)
			source[i] = (uint8_t)(i * 7 + round * 13 + 1);
		uint8_t *out = block + (size_t)(round % PAGES) * PAGE + offset;
		xsdk_swap_watch(PAGES);
		memcpy(out, source + (offset & 15), COPY_BYTES - 16);
		if (memcmp(out, source + (offset & 15), COPY_BYTES - 16)) {
			if (wrong < 3) {
				uint32_t at = 0;
				while (out[at] == source[(offset & 15) + at])
					at++;
				xsdk_log_write("copy %u (offset %u): byte %u is %02X, not %02X", (unsigned)round, (unsigned)offset,
					(unsigned)at, (unsigned)out[at], (unsigned)source[(offset & 15) + at]);
			}
			wrong++;
		}
	}
	return wrong;
}

// v20 to v27, r5 to r12, CTR, CR and XER set to a pattern, a load from a watched page, then each read back.
typedef struct {
	vector unsigned int v[8];
	uint32_t r[8];
	uint32_t ctr, cr, xer;
} Held;

static void hold_across(volatile uint32_t *watched, Held *after)
{
	const vector unsigned int pattern = { 0x11111111, 0x22222222, 0x33333333, 0x44444444 };
	__asm__ volatile(
		"vor 20, %[p], %[p]\n\t"
		"vadduwm 21, 20, 20\n\t"
		"vadduwm 22, 21, 20\n\t"
		"vadduwm 23, 22, 20\n\t"
		"vadduwm 24, 23, 20\n\t"
		"vadduwm 25, 24, 20\n\t"
		"vadduwm 26, 25, 20\n\t"
		"vadduwm 27, 26, 20\n\t"
		"lis 5, 0x5555\n\tori 5, 5, 0x0005\n\t"
		"lis 6, 0x5555\n\tori 6, 6, 0x0006\n\t"
		"lis 7, 0x5555\n\tori 7, 7, 0x0007\n\t"
		"lis 8, 0x5555\n\tori 8, 8, 0x0008\n\t"
		"lis 9, 0x5555\n\tori 9, 9, 0x0009\n\t"
		"lis 10, 0x5555\n\tori 10, 10, 0x000A\n\t"
		"lis 11, 0x5555\n\tori 11, 11, 0x000B\n\t"
		"lis 12, 0x5555\n\tori 12, 12, 0x000C\n\t"
		"lis 0, 0x7777\n\tori 0, 0, 0x7777\n\tmtctr 0\n\t"
		"lis 0, 0x2468\n\tori 0, 0, 0xACE0\n\tmtcr 0\n\t"
		"lis 0, 0x2000\n\tmtxer 0\n\t"
		"lwz 0, 0(%[w])\n\t"
		"stvx 20, 0, %[v0]\n\t"
		"stvx 21, 0, %[v1]\n\t"
		"stvx 22, 0, %[v2]\n\t"
		"stvx 23, 0, %[v3]\n\t"
		"stvx 24, 0, %[v4]\n\t"
		"stvx 25, 0, %[v5]\n\t"
		"stvx 26, 0, %[v6]\n\t"
		"stvx 27, 0, %[v7]\n\t"
		"stw 5, 0(%[r])\n\tstw 6, 4(%[r])\n\tstw 7, 8(%[r])\n\tstw 8, 12(%[r])\n\t"
		"stw 9, 16(%[r])\n\tstw 10, 20(%[r])\n\tstw 11, 24(%[r])\n\tstw 12, 28(%[r])\n\t"
		"mfctr 0\n\tstw 0, 0(%[c])\n\t"
		"mfcr 0\n\tstw 0, 4(%[c])\n\t"
		"mfxer 0\n\tstw 0, 8(%[c])\n\t"
		:
		: [p] "v"(pattern), [w] "b"(watched), [v0] "b"(&after->v[0]), [v1] "b"(&after->v[1]), [v2] "b"(&after->v[2]),
		[v3] "b"(&after->v[3]), [v4] "b"(&after->v[4]), [v5] "b"(&after->v[5]), [v6] "b"(&after->v[6]),
		[v7] "b"(&after->v[7]), [r] "b"(after->r), [c] "b"(&after->ctr)
		: "r0", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "ctr", "cr0", "cr1", "cr2", "cr3", "cr4", "cr5",
		"cr6", "cr7", "xer", "v20", "v21", "v22", "v23", "v24", "v25", "v26", "v27", "memory");
}

static void registers_case(void)
{
	uint32_t vector_wrong = 0, general_wrong = 0, special_wrong = 0;
	for (uint32_t round = 0; round < ROUNDS; round++) {
		Held after __attribute__((aligned(16)));
		memset(&after, 0, sizeof after);
		xsdk_swap_watch(PAGES);
		hold_across((volatile uint32_t *)(block + (size_t)(round % PAGES) * PAGE + 64), &after);
		for (uint32_t k = 0; k < 8; k++) {
			const uint32_t *w = (const uint32_t *)&after.v[k];
			const uint32_t want[4] = { 0x11111111u * (k + 1), 0x22222222u * (k + 1), 0x33333333u * (k + 1),
				0x44444444u * (k + 1) };
			if (w[0] != want[0] || w[1] != want[1] || w[2] != want[2] || w[3] != want[3]) {
				if (vector_wrong < 4)
					xsdk_log_write("round %u: v%u is %08X %08X %08X %08X, not %08X %08X %08X %08X", (unsigned)round,
						(unsigned)(20 + k), (unsigned)w[0], (unsigned)w[1], (unsigned)w[2], (unsigned)w[3],
						(unsigned)want[0], (unsigned)want[1], (unsigned)want[2], (unsigned)want[3]);
				vector_wrong++;
			}
		}
		for (uint32_t k = 0; k < 8; k++)
			if (after.r[k] != 0x55550005u + k) {
				if (general_wrong < 4)
					xsdk_log_write("round %u: r%u is %08X", (unsigned)round, (unsigned)(5 + k), (unsigned)after.r[k]);
				general_wrong++;
			}
		if (after.ctr != 0x77777777u || after.cr != 0x2468ACE0u || (after.xer & 0x20000000u) == 0) {
			if (special_wrong < 4)
				xsdk_log_write("round %u: ctr %08X, cr %08X, xer %08X", (unsigned)round, (unsigned)after.ctr,
					(unsigned)after.cr, (unsigned)after.xer);
			special_wrong++;
		}
	}
	XsdkSwapStats stats;
	xsdk_swap_stats(&stats);
	xsdk_log_write("registers: %u soft faults in all; wrong: %u vector, %u general, %u ctr/cr/xer", (unsigned)stats.soft_faults,
		(unsigned)vector_wrong, (unsigned)general_wrong, (unsigned)special_wrong);
	check(vector_wrong == 0, "v20-v27 held across a fault on a watched page");
	check(general_wrong == 0, "r5-r12 held across it");
	check(special_wrong == 0, "ctr, cr and xer held across it");
}

int main(void)
{
	void *base = NULL;
	uint32_t bytes = PAGES * PAGE;
	const NTSTATUS status =
		NtAllocateVirtualMemory(&base, &bytes, MEM_RESERVE | MEM_COMMIT | MEM_LARGE_PAGES, PAGE_READWRITE, 0);
	check(NT_SUCCESS(status), "the block's 64 KB pages");
	if (!NT_SUCCESS(status))
		goto end;
	block = base;
	memset(block, 0, PAGES * PAGE);
	check(xsdk_swap_open("probe_fault_vmx.bin", base, PAGES * PAGE), "the swap opens");
	xsdk_swap_committed(base, PAGES * PAGE);

	// The registers first: a vector store that faults hung the handler in NtProtectVirtualMemory (the first run).
	registers_case();
	xsdk_log_flush();
	const uint32_t aligned = copies_wrong(0), shifted = copies_wrong(3);
	XsdkSwapStats stats;
	xsdk_swap_stats(&stats);
	xsdk_log_write("memcpy: %u soft faults; %u of %u copies wrong to a quad's start, %u from off one",
		(unsigned)stats.soft_faults, (unsigned)aligned, (unsigned)ROUNDS, (unsigned)shifted);
	check(aligned == 0, "memcpy's vector stores onto a watched page");
	check(shifted == 0, "the same off a quad's boundary");
	xsdk_swap_close();
end:
	xsdk_log_write("probe_fault_vmx: %u passed, %u failed", passed_count, failed_count);
	return 0;
}
