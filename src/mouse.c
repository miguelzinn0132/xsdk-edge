// A USB mouse for the title, through hooks on the kernel's HID driver (include/xsdk/mouse.h). Proved by
// tests/probe_mouse.c on a 17559 console; hiddriver360 (github.com/UncreativeXenon/hiddriver360) gave the addresses and
// the driver's layout, and none of its code is used.
//
// - Each hook is four instructions at the start of the kernel's HidAddDevice (0x800E4D68) and HidRemoveDevice
//   (0x800E4D28): lis, ori, mtctr, bctr into xsdk, as a title's code is too far for one branch. The four they replace
//   run in a stub here, which goes back to the fifth.
// - A device whose interface is a boot mouse (class 3, protocol 2) is xsdk's: its interrupt endpoint opened, its
//   reports summed as they come. Every other device goes to the kernel's own HidAddDevice.
// - Each mouse's extension and buffer are in the system's pool (ExAllocatePoolTypeWithTag, type 2), which outlives the
//   title; plain ExAllocatePool gives the title's memory, and the console froze once the title ended.
// - At the end, a mouse still plugged in is marked cleaned up, which the kernel's HidRemoveDevice returns on, and its
//   queued transfer calls kernel export 666 (li r3, 0; blr) in place of xsdk's routine. Never closed: closing an
//   endpoint with its transfer queued froze x360remap's consoles.

#include "xsdk/mouse.h"

#include <stdlib.h>

#include "xsdk/kernel.h"
#include "xsdk/log.h"
#include "xsdk/swap.h"
#include "xsdk/terminate.h"

enum {
	KERNEL_BUILD = 17559,
	ADD_DEVICE = 0x800E4D68,
	REMOVE_DEVICE = 0x800E4D28,
	GET_INTERFACE_DESCRIPTOR = 0x800D8500,
	HOOK_WORDS = 4,
	CHECKED_WORDS = 8,
	ORDINAL_ALLOCATE_POOL_TYPE = 11,
	ORDINAL_FREE_POOL = 15,
	ORDINAL_ADD_DEVICE_COMPLETE = 740,
	ORDINAL_GET_ENDPOINT_DESCRIPTOR = 744,
	ORDINAL_OPEN_DEFAULT_ENDPOINT = 746,
	ORDINAL_OPEN_ENDPOINT = 747,
	ORDINAL_QUEUE_ASYNC_TRANSFER = 748,
	ORDINAL_GET_DEVICE_DESCRIPTOR = 759,
	ORDINAL_SET_HANDLER = 0x36D,
	ORDINAL_CLEAR_HANDLER = 0x36E,
	EXPORTS_SCANNED = 1000,
	POOL_TITLE = 1,
	POOL_SYSTEM = 2,
	POOL_TAG = 0x4D6F7573, // 'Mous'
	CODE_ACCESS_VIOLATION = 0xC0000005,
	CONTINUE_SEARCH = 0,
	CONTINUE_EXECUTION = -1,
	ENDPOINT_INTERRUPT = 3,
	DIRECTION_IN = 1,
	MICE = 4,
	REPORT_BYTES = 64,
	EVENTS = 16,
	WIDE_REPORT = 7,
};

static const uint32_t add_expected[CHECKED_WORDS] = { 0x7D8802A6, 0x48027E41, 0x9421FF50, 0x7C7B1B78, 0x4BFF3649,
	0x7C7F1B79, 0x7F63DB78, 0x40820014 };
static const uint32_t remove_expected[CHECKED_WORDS] = { 0x81630000, 0x39400000, 0x39200001, 0x994B0071, 0x894B0074,
	0x992B0073, 0x280A0000, 0x4C820020 };

// The kernel's first four instructions, then on to its fifth through the count register.
// - add: mflr r12; bl __savegprlr (0x8010CBAC), made a call through ctr; stwu r1,-176(r1); mr r27,r3. r11 is free:
//   the hook's own lis/ori set it, and the save routine saves from r14 up.
// - remove: lwz r11,0(r3); li r10,0; li r9,1; stb r10,0x71(r11). It reads r9 to r11 after, but never r12.
__asm__(".text\n"
		".globl xsdk_mouse_add_original\n"
		"xsdk_mouse_add_original:\n"
		"	mflr 12\n"
		"	lis 11, 0x8010\n"
		"	ori 11, 11, 0xCBAC\n"
		"	mtctr 11\n"
		"	bctrl\n"
		"	stwu 1, -176(1)\n"
		"	mr 27, 3\n"
		"	lis 11, 0x800E\n"
		"	ori 11, 11, 0x4D78\n"
		"	mtctr 11\n"
		"	bctr\n"
		".globl xsdk_mouse_remove_original\n"
		"xsdk_mouse_remove_original:\n"
		"	lwz 11, 0(3)\n"
		"	li 10, 0\n"
		"	li 9, 1\n"
		"	stb 10, 0x71(11)\n"
		"	lis 12, 0x800E\n"
		"	ori 12, 12, 0x4D38\n"
		"	mtctr 12\n"
		"	bctr\n");
int xsdk_mouse_add_original(void *handle);
int xsdk_mouse_remove_original(void *handle);

// The HID driver's extension for a device, as hiddriver360's HidControllerExtension has it, padded to 0x80.
typedef struct {
	void *handle;             // 0x00
	uint32_t interrupt;       // 0x04, the interrupt endpoint
	uint32_t handler;         // 0x08
	uint32_t interrupt_again; // 0x0C
	uint8_t gap10[4];
	uint8_t byte14; // 0x14
	uint8_t gap15[3];
	uint32_t data;   // 0x18, where reports go
	uint32_t packet; // 0x1C
	uint8_t gap20[4];
	uint32_t control; // 0x24, the default endpoint
	uint8_t gap28[12];
	uint8_t byte34; // 0x34
	uint8_t gap35[15];
	uint8_t byte44;     // 0x44
	uint8_t byte45;     // 0x45
	uint16_t word46;    // 0x46
	uint16_t interface; // 0x48
	uint8_t gap4a[38];
	uint8_t one;        // 0x70
	uint8_t one_again;  // 0x71
	uint8_t flag;       // 0x72
	uint8_t zero;       // 0x73
	uint8_t cleaned_up; // 0x74
	uint8_t byte75;     // 0x75
	uint8_t zero_again; // 0x76
	uint8_t type;       // 0x77
	uint8_t gap78[8];
} Extension;
_Static_assert(sizeof(Extension) == 0x80, "the extension's layout");
_Static_assert(__builtin_offsetof(Extension, interface) == 0x48, "the extension's layout");
_Static_assert(__builtin_offsetof(Extension, cleaned_up) == 0x74, "the extension's layout");

typedef struct {
	void *driver;
} Handle;

typedef const uint8_t *(*GetDescriptor)(void *handle);
typedef const uint8_t *(*GetEndpointDescriptor)(void *handle, int index, int type, int direction);
typedef int (*AddDeviceComplete)(void *handle, int status);
typedef NTSTATUS (*OpenDefaultEndpoint)(void *handle, uint32_t *endpoint);
typedef NTSTATUS (*OpenEndpoint)(void *handle, int type, int address, int packet, int interval, uint32_t *endpoint);
typedef int (*QueueAsyncTransfer)(void *handle, uint32_t *endpoint);
typedef void *(*AllocatePool)(uint32_t bytes, uint32_t tag, uint32_t type);
typedef void (*FreePool)(void *block);
// The console takes the handler first; passed twice, as the swap does (set as (1, handler), it took address 1).
typedef uint32_t (*SetHandler)(uint32_t handler, uint32_t handler_again);
typedef uint32_t (*ClearHandler)(uint32_t handle);

typedef struct {
	Extension *ext;
	uint8_t *buffer;
	Handle *handle;
	uint32_t packet;
	bool used, gone;
	uint32_t reports;
	// Whether the reports may be buttons, a byte, x and y as 16 bits and the wheel (Logitech's gaming mice): none
	// moving has broken the pattern yet. Otherwise a boot report, buttons, x, y and the wheel.
	bool wide;
	uint32_t buttons;
} Mouse;

typedef struct {
	bool added;
	uint16_t vendor, product;
	int32_t mouse;
	uint32_t status;
} Event;

static struct {
	bool open, hooked;
	GetDescriptor device_descriptor;
	GetEndpointDescriptor endpoint_descriptor;
	AddDeviceComplete add_complete;
	OpenDefaultEndpoint open_default;
	OpenEndpoint open_endpoint;
	QueueAsyncTransfer queue;
	uint32_t quiet_routine;
	uint32_t handler;
	ClearHandler clear;
	Mouse mice[MICE];
	int32_t dx, dy, wheel;
	Event events[EVENTS];
	uint32_t events_written, events_read;
} mouse;

// Byte at a time, so nothing the kernel's USB work runs calls a library routine that may use vector registers.
__attribute__((optimize("no-tree-loop-distribute-patterns"))) static void zero_bytes(volatile uint8_t *to, uint32_t bytes)
{
	for (uint32_t i = 0; i < bytes; i++)
		to[i] = 0;
}

static inline uint16_t little16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

static void note(const Event *e)
{
	const uint32_t at = __atomic_load_n(&mouse.events_written, __ATOMIC_RELAXED);
	if (at - __atomic_load_n(&mouse.events_read, __ATOMIC_ACQUIRE) >= EVENTS)
		return;
	mouse.events[at % EVENTS] = *e;
	__atomic_store_n(&mouse.events_written, at + 1, __ATOMIC_RELEASE);
}

// A report came, or the transfer ended: summed, and the next asked for unless the mouse is gone. The kernel passes the
// extension's interrupt endpoint.
__attribute__((noinline)) static int interrupt_done(uint32_t endpoint, int32_t status)
{
	Extension *ext = (Extension *)(endpoint - 4);
	Mouse *m = NULL;
	for (int i = 0; i < (int)MICE; i++)
		if (mouse.mice[i].ext == ext)
			m = &mouse.mice[i];
	if (!m || m->gone || ext->cleaned_up)
		return 0;
	if (status == 0) {
		const volatile uint8_t *r = m->buffer;
		const uint32_t bytes = m->packet < REPORT_BYTES ? m->packet : REPORT_BYTES;
		bool moved = false;
		for (uint32_t i = 1; i < bytes; i++)
			moved |= r[i] != 0;
		if (m->reports++ == 0)
			m->wide = bytes >= WIDE_REPORT;
		if (moved && m->wide) {
			const uint8_t x_sign = r[2] & 0x80 ? 0xFF : 0, y_sign = r[4] & 0x80 ? 0xFF : 0;
			if (r[1] != 0 || r[3] != x_sign || r[5] != y_sign)
				m->wide = false;
		}
		int32_t dx, dy, wheel;
		if (m->wide)
			dx = (int16_t)(r[2] | r[3] << 8), dy = (int16_t)(r[4] | r[5] << 8), wheel = (int8_t)r[6];
		else
			dx = (int8_t)r[1], dy = (int8_t)r[2], wheel = bytes > 3 ? (int8_t)r[3] : 0;
		m->buttons = r[0] & 7;
		__atomic_add_fetch(&mouse.dx, dx, __ATOMIC_RELAXED);
		__atomic_add_fetch(&mouse.dy, dy, __ATOMIC_RELAXED);
		__atomic_add_fetch(&mouse.wheel, wheel, __ATOMIC_RELAXED);
	}
	return mouse.queue(m->handle, &ext->interrupt);
}

__attribute__((noinline)) static int add_hook(Handle *handle)
{
	const uint8_t *device = mouse.device_descriptor(handle);
	const uint8_t *interface = ((GetDescriptor)GET_INTERFACE_DESCRIPTOR)(handle);
	const uint8_t *endpoint = mouse.endpoint_descriptor(handle, 0, ENDPOINT_INTERRUPT, DIRECTION_IN);
	Event e = { .added = true, .mouse = -1 };
	if (device)
		e.vendor = little16(device + 8), e.product = little16(device + 10);
	const uint16_t packet = endpoint ? little16(endpoint + 4) & 0x7FF : 0;
	int slot = -1;
	if (interface && endpoint && interface[5] == 3 && interface[7] == 2 && packet)
		for (int i = 0; i < (int)MICE && slot < 0; i++)
			if (!mouse.mice[i].used && mouse.mice[i].ext)
				slot = i;
	if (slot < 0)
		return xsdk_mouse_add_original(handle);
	Mouse *m = &mouse.mice[slot];
	Extension *ext = m->ext;
	zero_bytes((volatile uint8_t *)ext, sizeof *ext);
	zero_bytes(m->buffer, 2 * REPORT_BYTES);
	m->used = true, m->gone = false, m->handle = handle, m->packet = packet, m->reports = 0, m->buttons = 0;
	ext->one = 1;
	handle->driver = ext;
	ext->handle = handle;
	ext->one_again = 1;
	ext->byte14 = 1;
	(void)mouse.add_complete(handle, 0);
	NTSTATUS status = mouse.open_default(handle, &ext->control);
	if (NT_SUCCESS(status))
		status = mouse.open_endpoint(handle, ENDPOINT_INTERRUPT, endpoint[2], packet, endpoint[6], &ext->interrupt);
	if (!NT_SUCCESS(status)) {
		e.status = (uint32_t)status, e.mouse = slot;
		m->gone = true;
		note(&e);
		return status;
	}
	ext->interrupt_again = ext->interrupt;
	ext->packet = packet;
	ext->byte75 = 1;
	ext->byte44 = 33;
	ext->byte45 = 10;
	ext->interface = interface[2];
	ext->byte34 = 1;
	ext->handler = (uint32_t)(uintptr_t)interrupt_done;
	ext->data = (uint32_t)(uintptr_t)m->buffer;
	e.mouse = slot;
	note(&e);
	return mouse.queue(handle, &ext->interrupt);
}

__attribute__((noinline)) static int remove_hook(Handle *handle)
{
	for (int i = 0; i < (int)MICE; i++) {
		Mouse *m = &mouse.mice[i];
		if (m->used && !m->gone && m->handle == handle) {
			m->ext->cleaned_up = 1;
			m->gone = true;
			m->buttons = 0;
			handle->driver = NULL;
			const Event e = { .added = false, .mouse = i };
			note(&e);
			return 0;
		}
	}
	return xsdk_mouse_remove_original(handle);
}

static void write_code(uint32_t address, uint32_t word)
{
	volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)address;
	*p = word;
	__asm__ volatile("dcbst 0, %0\n\tsync\n\ticbi 0, %0\n\tsync\n\tisync" : : "r"(address) : "memory");
}

// Four words at a function's start, the first a branch to itself meanwhile: a call starting then waits there till the
// rest is in, then runs the whole new first word.
static void replace(uint32_t at, const uint32_t *words)
{
	write_code(at, 0x48000000);
	for (int i = 1; i < (int)HOOK_WORDS; i++)
		write_code(at + 4 * (uint32_t)i, words[i]);
	write_code(at, words[0]);
}

// lis r11, ori r11, mtctr r11, bctr to the hook.
static void hook(uint32_t at, uint32_t to)
{
	const uint32_t words[HOOK_WORDS] = { 0x3D600000u | to >> 16, 0x616B0000u | (to & 0xFFFF), 0x7D6903A6, 0x4E800420 };
	replace(at, words);
}

static void unhook(uint32_t at, const uint32_t *original)
{
	replace(at, original);
}

static void close_raw(void)
{
	if (mouse.hooked) {
		unhook(ADD_DEVICE, add_expected);
		unhook(REMOVE_DEVICE, remove_expected);
		mouse.hooked = false;
	}
	for (int i = 0; i < (int)MICE; i++) {
		Mouse *m = &mouse.mice[i];
		if (!m->used || m->gone)
			continue;
		m->ext->cleaned_up = 1;
		m->ext->handler = mouse.quiet_routine;
		m->gone = true;
		__asm__ volatile("sync" : : : "memory");
	}
}

static bool (*fault_hook)(const XsdkFault *fault);
static volatile int faulting;

void xsdk_mouse_on_fault(bool (*hook)(const XsdkFault *fault))
{
	fault_hook = hook;
}

// The fault as the kernel gave it (docs/HARDWARE.md, "How the kernel hands a title its faults"): the record's code,
// instruction and parameters; the context's LR at 0x0C and r1's low word at 0x18 + 8 + 4; and the stack's back chain
// from r1, each caller's return address 4 bytes into the frame above.
static void describe(const uint32_t *record, const uint8_t *context, XsdkFault *fault)
{
	fault->code = record[0], fault->pc = record[3];
	if (record[0] == CODE_ACCESS_VIOLATION && record[4] >= 2)
		fault->write = record[5] != 0, fault->address = record[6];
	if (!context)
		return;
	fault->lr = *(const uint32_t *)(context + 0x0C);
	uint32_t frame = *(const uint32_t *)(context + 0x18 + 8 + 4);
	for (int n = 0; n < 12; n++) {
		if (frame < 0x40000000 || frame >= 0xC0000000 || frame % 8 != 0)
			break;
		const uint32_t above = *(const uint32_t *)(uintptr_t)frame;
		if (above <= frame || above - frame > (1u << 20) || above % 8 != 0)
			break;
		fault->callers[n] = *(const uint32_t *)(uintptr_t)(above + 4);
		frame = above;
	}
}

// A fault outside the swap's block: the hooks out and the mice quiet, the title's hook told, then the title ended, as
// passing the fault on could leave the title stopped with the hooks in (tests/probe_mouse.c).
static int32_t fault_handler(uint32_t pointers, uint32_t second, uint32_t third, uint32_t fourth)
{
	(void)second, (void)third, (void)fourth;
	const uint32_t *record = pointers ? (const uint32_t *)((const uint32_t *)pointers)[0] : NULL;
	// The swap's pages, through its handler, as the console calls only the handler set last (xsdk/swap.h): one it
	// can't bring back is a fault as any other.
	if (record && record[0] == CODE_ACCESS_VIOLATION && record[4] >= 2 &&
		xsdk_swap_covers((const void *)(uintptr_t)record[6]) &&
		xsdk_swap_fault((const void *)(uintptr_t)pointers) == CONTINUE_EXECUTION)
		return CONTINUE_EXECUTION;
	close_raw();
	// Only the first fault is told: one in the hook, or on another thread meanwhile, goes straight to the end.
	const int64_t tenth = -1000 * 1000; // 100 ms, in 100 ns units, relative
	if (record && fault_hook && !__atomic_exchange_n(&faulting, 1, __ATOMIC_ACQ_REL)) {
		XsdkFault fault = { 0 };
		describe(record, (const uint8_t *)(uintptr_t)((const uint32_t *)pointers)[1], &fault);
		// XamLoaderTerminateTitle from here left the console on a black screen, the title's threads gone, until it was
		// turned off (a test fault on flashpoint-xenon's game thread, 2026-12-29), where its exit got to the
		// dashboard: the title's own exit first.
		if (fault_hook(&fault))
			for (int n = 0; n < 100; n++)
				KeDelayExecutionThread(1, false, &tenth);
	}
	XamLoaderTerminateTitle();
	// Never back to the kernel: passed on, the fault went to the swap's handler and on to the debug monitor while the
	// title was ending. The title ends around this thread.
	for (;;)
		KeDelayExecutionThread(1, false, &tenth);
}

static void *export_of(HANDLE module, uint32_t ordinal)
{
	void *address = NULL;
	(void)XexGetProcedureAddress(module, ordinal, &address);
	return address;
}

static bool matches(uint32_t address, const uint32_t *expected)
{
	const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)address;
	for (int i = 0; i < (int)CHECKED_WORDS; i++)
		if (p[i] != expected[i])
			return false;
	return true;
}

static void at_exit(void)
{
	xsdk_mouse_close();
}

bool xsdk_mouse_open(void)
{
	if (mouse.open)
		return mouse.hooked;
	mouse.open = true;
	HANDLE kernel = 0;
	if (XboxKrnlVersion->build != KERNEL_BUILD) {
		xsdk_log_write("mouse: kernel %u, not %u: no mouse", (unsigned)XboxKrnlVersion->build, (unsigned)KERNEL_BUILD);
		return false;
	}
	if (!matches(ADD_DEVICE, add_expected) || !matches(REMOVE_DEVICE, remove_expected) ||
		((const volatile uint32_t *)GET_INTERFACE_DESCRIPTOR)[0] != 0x8943000B ||
		XexGetModuleHandle("xboxkrnl.exe", &kernel) != 0) {
		xsdk_log_write("mouse: the kernel's HID code isn't as expected: no mouse");
		return false;
	}
	mouse.device_descriptor = (GetDescriptor)export_of(kernel, ORDINAL_GET_DEVICE_DESCRIPTOR);
	mouse.endpoint_descriptor = (GetEndpointDescriptor)export_of(kernel, ORDINAL_GET_ENDPOINT_DESCRIPTOR);
	mouse.add_complete = (AddDeviceComplete)export_of(kernel, ORDINAL_ADD_DEVICE_COMPLETE);
	mouse.open_default = (OpenDefaultEndpoint)export_of(kernel, ORDINAL_OPEN_DEFAULT_ENDPOINT);
	mouse.open_endpoint = (OpenEndpoint)export_of(kernel, ORDINAL_OPEN_ENDPOINT);
	mouse.queue = (QueueAsyncTransfer)export_of(kernel, ORDINAL_QUEUE_ASYNC_TRANSFER);
	const AllocatePool pool = (AllocatePool)export_of(kernel, ORDINAL_ALLOCATE_POOL_TYPE);
	const FreePool free_pool = (FreePool)export_of(kernel, ORDINAL_FREE_POOL);
	const SetHandler set = (SetHandler)export_of(kernel, ORDINAL_SET_HANDLER);
	mouse.clear = (ClearHandler)export_of(kernel, ORDINAL_CLEAR_HANDLER);
	for (uint32_t ordinal = 1; ordinal < EXPORTS_SCANNED && !mouse.quiet_routine; ordinal++) {
		const uint32_t *code = export_of(kernel, ordinal);
		if (code && (uintptr_t)code >= 0x80000000u && (uintptr_t)code < 0x80200000u && code[0] == 0x38600000 &&
			code[1] == 0x4E800020)
			mouse.quiet_routine = (uint32_t)(uintptr_t)code;
	}
	if (!mouse.device_descriptor || !mouse.endpoint_descriptor || !mouse.add_complete || !mouse.open_default ||
		!mouse.open_endpoint || !mouse.queue || !pool || !free_pool || !set || !mouse.clear || !mouse.quiet_routine) {
		xsdk_log_write("mouse: a kernel function is missing: no mouse");
		return false;
	}
	// The system's pool must be another region than the title's (0x3A1xxxxx and 0x3001xxxx on 17559).
	void *title_block = pool(64, POOL_TAG, POOL_TITLE), *system_block = pool(64, POOL_TAG, POOL_SYSTEM);
	const uintptr_t title_region = (uintptr_t)title_block >> 24, system_region = (uintptr_t)system_block >> 24;
	if (title_block)
		free_pool(title_block);
	if (system_block)
		free_pool(system_block);
	if (!title_block || !system_block || title_region == system_region) {
		xsdk_log_write("mouse: the system's pool isn't apart from the title's (%p, %p): no mouse", title_block,
			system_block);
		return false;
	}
	for (int i = 0; i < (int)MICE; i++) {
		uint8_t *block = pool(sizeof(Extension) + 2 * REPORT_BYTES, POOL_TAG, POOL_SYSTEM);
		if (block && (uintptr_t)block >> 24 == system_region)
			mouse.mice[i].ext = (Extension *)block, mouse.mice[i].buffer = block + sizeof(Extension);
	}
	if (!mouse.mice[0].ext) {
		xsdk_log_write("mouse: no memory in the system's pool: no mouse");
		return false;
	}
	xsdk_on_terminate(close_raw);
	(void)atexit(at_exit);
	mouse.handler = set((uint32_t)(uintptr_t)fault_handler, (uint32_t)(uintptr_t)fault_handler);
	hook(REMOVE_DEVICE, (uint32_t)(uintptr_t)remove_hook);
	hook(ADD_DEVICE, (uint32_t)(uintptr_t)add_hook);
	mouse.hooked = true;
	xsdk_log_write("mouse: hooks in; a mouse plugged in from now on is the title's");
	return true;
}

void xsdk_mouse_take(XsdkMouseState *state)
{
	state->dx = __atomic_exchange_n(&mouse.dx, 0, __ATOMIC_RELAXED);
	state->dy = __atomic_exchange_n(&mouse.dy, 0, __ATOMIC_RELAXED);
	state->wheel = __atomic_exchange_n(&mouse.wheel, 0, __ATOMIC_RELAXED);
	state->buttons = 0;
	state->mice = 0;
	for (int i = 0; i < (int)MICE; i++) {
		const Mouse *m = &mouse.mice[i];
		if (m->used && !m->gone) {
			state->buttons |= m->buttons;
			state->mice++;
		}
	}
	while (mouse.events_read != __atomic_load_n(&mouse.events_written, __ATOMIC_ACQUIRE)) {
		const Event *e = &mouse.events[mouse.events_read % EVENTS];
		if (!e->added)
			xsdk_log_write("mouse: mouse %d unplugged", (int)e->mouse);
		else if (e->status)
			xsdk_log_write("mouse: %04X:%04X plugged in, but its endpoints didn't open: %08X", (unsigned)e->vendor,
				(unsigned)e->product, (unsigned)e->status);
		else
			xsdk_log_write("mouse: %04X:%04X plugged in, mouse %d", (unsigned)e->vendor, (unsigned)e->product,
				(int)e->mouse);
		__atomic_store_n(&mouse.events_read, mouse.events_read + 1, __ATOMIC_RELEASE);
	}
}

void xsdk_mouse_close(void)
{
	const bool was = mouse.hooked;
	close_raw();
	// The handler's handle may be 0 (milestone 40's probe: set returned 0, and clear(0) took it out).
	if (was && mouse.clear)
		(void)mouse.clear(mouse.handler);
}
