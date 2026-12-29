// Whether a title can read a USB mouse: the system has no mouse driver, so the probe hooks the kernel's HID driver as
// hiddriver360 does (github.com/UncreativeXenon/hiddriver360, hiddriver/main.cpp), for its own time only, and claims a
// mouse plugged in while it runs. No code of hiddriver360's is used; its addresses and the driver's layout are.
//
// - Only kernel 17559, whose HidAddDevice (0x800E4D68) and HidRemoveDevice (0x800E4D28) must have the bytes hiddriver360's
//   signatures give, checked first; on anything else nothing is touched.
// - Each hook is one instruction, a branch into the probe (within 32 MB of the kernel's code), written where the
//   function starts; the instruction it replaces runs in a stub in the probe's code before branching back. Whether
//   the kernel's code can be written is tried first by writing its own instruction back, a fault caught.
// - A device the kernel adds whose interface is a boot mouse (class 3, protocol 2) is the probe's: its interrupt
//   endpoint opened and its reports kept as they come. Every other device goes to the kernel's own HidAddDevice.
// - A mouse still plugged in when the probe ends, by Back or by Xbox Home (xsdk's terminate routine), is left to the
//   kernel silent, never closed (closing an endpoint with its transfer queued froze x360remap's consoles): its
//   extension and buffer are in the system's pool (type 2: plain ExAllocatePool gives title memory, freed with the
//   title, and the console froze), it's marked cleaned up, which the kernel's HidRemoveDevice returns on, and its
//   queued transfer calls a kernel routine that only returns 0. The hooks are taken out first.
//
// The mouse must be plugged in after the probe starts: one plugged in before was added to the kernel already.

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "xsdk/gpu.h"
#include "xsdk/kernel.h"
#include "xsdk/log.h"
#include "xsdk/present.h"
#include "xsdk/splash.h"
#include "xsdk/terminate.h"
#include "xsdk/text.h"

enum {
	SPLASH_MS = 1500,
	BUFFERS = 2,
	SWAP_INTERVAL = 1,
	BEGIN_TIMEOUT_MS = 5000,
	KERNEL_BUILD = 17559,
	ADD_DEVICE = 0x800E4D68,
	REMOVE_DEVICE = 0x800E4D28,
	GET_INTERFACE_DESCRIPTOR = 0x800D8500,
	// xboxkrnl's ordinals (hiddriver360's initFunctionPointers).
	ORDINAL_ADD_DEVICE_COMPLETE = 740,
	ORDINAL_GET_DEVICE_SPEED = 742,
	ORDINAL_GET_ENDPOINT_DESCRIPTOR = 744,
	ORDINAL_OPEN_DEFAULT_ENDPOINT = 746,
	ORDINAL_OPEN_ENDPOINT = 747,
	ORDINAL_QUEUE_ASYNC_TRANSFER = 748,
	ORDINAL_GET_DEVICE_DESCRIPTOR = 759,
	// ExAllocatePoolTypeWithTag and ExFreePool; the pool types as xkelib's POOL_TYPE has them: 0 thread, 1 title,
	// 2 system, 3 title debug, 4 system debug. ExAllocatePool gave title memory (0x3001xxxx), freed with the title.
	ORDINAL_ALLOCATE_POOL_TYPE = 11,
	ORDINAL_FREE_POOL = 15,
	POOL_SYSTEM = 2,
	POOL_TAG = 0x4D6F7573, // 'Mous'
	EXPORTS_SCANNED = 1000,
	ORDINAL_SET_HANDLER = 0x36D,
	ORDINAL_CLEAR_HANDLER = 0x36E,
	CODE_ACCESS_VIOLATION = 0xC0000005,
	CONTINUE_EXECUTION = -1,
	CONTINUE_SEARCH = 0,
	ENDPOINT_INTERRUPT = 3,
	DIRECTION_IN = 1,
	MICE = 2,
	REPORT_BYTES = 64,
	REPORTS_KEPT = 48,
	SUMMED = 16,
	EVENTS = 32,
	BACKGROUND_ARGB = 0xFF101820,
	TEXT_ARGB = 0xFFFFFFFF,
	DIM_ARGB = 0xFF9AA4B0,
	GOOD_ARGB = 0xFF7CDB7C,
	BAD_ARGB = 0xFFFF7070,
	KEY_ARGB = 0xFFFFC83A,
	MARGIN_X = 60,
	TOP_Y = 40,
	LINE = 24,
};

// The kernel's add and remove, as they start (hiddriver360's signatures, wildcards filled from a 17559 console).
static const uint32_t add_expected[8] = { 0x7D8802A6, 0x48027E41, 0x9421FF50, 0x7C7B1B78, 0x4BFF3649, 0x7C7F1B79,
	0x7F63DB78, 0x40820014 };
static const uint32_t remove_expected[8] = { 0x81630000, 0x39400000, 0x39200001, 0x994B0071, 0x894B0074, 0x992B0073,
	0x280A0000, 0x4C820020 };

// The kernel's first instructions, run here before going back to the second through the count register (they hold
// no branch relative to where they are, so they run the same anywhere). The register for the address is one the
// kernel's code sets before reading: r11 in add (its next call saves registers from r14 up), r10 in remove.
__asm__(".text\n"
		".globl add_original\n"
		"add_original:\n"
		"	mflr 12\n"
		"	lis 11, 0x800E\n"
		"	ori 11, 11, 0x4D6C\n"
		"	mtctr 11\n"
		"	bctr\n"
		".globl remove_original\n"
		"remove_original:\n"
		"	lwz 11, 0(3)\n"
		"	lis 10, 0x800E\n"
		"	ori 10, 10, 0x4D2C\n"
		"	mtctr 10\n"
		"	bctr\n");
int add_original(void *handle);
int remove_original(void *handle);

// The HID driver's extension for a device, as hiddriver360's HidControllerExtension has it: the fields set, at their
// offsets, padded to 0x80.
typedef struct {
	void *handle;              // 0x00
	uint32_t interrupt;        // 0x04, the interrupt endpoint
	uint32_t handler;          // 0x08
	uint32_t interrupt_again;  // 0x0C
	uint8_t gap10[4];
	uint8_t byte14;            // 0x14
	uint8_t gap15[3];
	uint32_t data;             // 0x18, where reports go
	uint32_t packet;           // 0x1C
	uint8_t gap20[4];
	uint32_t control;          // 0x24, the default endpoint
	uint32_t keyboard_done;    // 0x28
	uint32_t control_again;    // 0x2C
	uint8_t gap30[4];
	uint8_t byte34;            // 0x34
	uint8_t gap35[3];
	uint32_t dword38;          // 0x38
	uint32_t dword3c;          // 0x3C
	uint8_t gap40[4];
	uint8_t byte44;            // 0x44
	uint8_t byte45;            // 0x45
	uint16_t word46;           // 0x46
	uint16_t interface;        // 0x48
	uint16_t word4a;           // 0x4A
	uint8_t gap4c[4];
	uint32_t cleanup;          // 0x50
	uint8_t gap54[24];
	uint32_t queue;            // 0x6C
	uint8_t one;               // 0x70
	uint8_t one_again;         // 0x71
	uint8_t flag;              // 0x72
	uint8_t zero;              // 0x73
	uint8_t cleaned_up;        // 0x74
	uint8_t byte75;            // 0x75
	uint8_t zero_again;        // 0x76
	uint8_t type;              // 0x77
	uint8_t zero_3;            // 0x78
	uint8_t zero_4;            // 0x79
	uint8_t gap7a[6];
} Extension;
_Static_assert(sizeof(Extension) == 0x80, "the extension's layout");

typedef struct {
	void *driver;
} Handle;

typedef const uint8_t *(*GetDescriptor)(void *handle);
typedef const uint8_t *(*GetEndpointDescriptor)(void *handle, int index, int type, int direction);
typedef int (*AddDeviceComplete)(void *handle, int status);
typedef int (*GetDeviceSpeed)(void *handle);
typedef NTSTATUS (*OpenDefaultEndpoint)(void *handle, uint32_t *endpoint);
typedef NTSTATUS (*OpenEndpoint)(void *handle, int type, int address, int packet, int interval, uint32_t *endpoint);
typedef int (*QueueAsyncTransfer)(void *handle, uint32_t *endpoint);
// RtlSetVectoredExceptionHandler takes the handler first on the console; passed twice, as xsdk's swap does
// (tests/probe_fault.c). Set as (1, handler), Windows' order, the kernel took address 1 and a fault froze the console.
typedef uint32_t (*SetHandler)(uint32_t handler, uint32_t handler_again);
typedef uint32_t (*ClearHandler)(uint32_t handle);

static struct {
	GetDescriptor device_descriptor;
	GetEndpointDescriptor endpoint_descriptor;
	AddDeviceComplete add_complete;
	GetDeviceSpeed speed;
	OpenDefaultEndpoint open_default;
	OpenEndpoint open;
	QueueAsyncTransfer queue;
} usbd;

// A mouse of the probe's: its extension and its reports' buffer, in the kernel's pool so the USB stack still finds
// them after the probe ends (see neutralize), and what came.
typedef struct {
	Extension *ext;
	Handle *handle;
	uint8_t *buffer;
	uint32_t packet;
	bool used, gone;
	uint32_t reports, failures, last_status;
	uint8_t last[REPORT_BYTES];
	uint32_t last_bytes;
	int32_t x, y, wheel;
	// For finding the report's layout: each byte's sum as a signed 8-bit number, and each pair's from that byte as
	// a signed 16-bit little-endian one; whether the first byte was always the same (a report id).
	int32_t sum8[SUMMED], sum16[SUMMED - 1];
	uint8_t first_byte;
	bool first_same;
	// Whether the reports may be buttons, a byte, x and y as 16 bits and the wheel (Logitech's gaming mice): none
	// moving has broken the pattern yet.
	bool wide;
	uint32_t moving;
	uint8_t buttons;
	uint8_t kept[REPORTS_KEPT][REPORT_BYTES];
	uint32_t kept_count;
} Mouse;
static Mouse mice[MICE];

// What the hooks saw, for the main loop to log: they run in the kernel's USB work and only note.
typedef struct {
	uint32_t kind; // 1 added, 2 removed, 3 open failed
	uint16_t vendor, product;
	uint8_t class_, subclass, protocol, interface;
	uint8_t endpoint, interval;
	uint16_t packet;
	int32_t speed;
	int32_t mouse;
	uint32_t status;
} Event;
static Event events[EVENTS];
static uint32_t events_written, events_read;

static uint32_t write_faults;
static uint32_t fault_at;

static uint64_t now_ms(void)
{
	struct timespec t;
	(void)clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t)t.tv_sec * 1000 + (uint64_t)t.tv_nsec / 1000000;
}

static void note(const Event *e)
{
	const uint32_t at = __atomic_load_n(&events_written, __ATOMIC_RELAXED);
	if (at - __atomic_load_n(&events_read, __ATOMIC_ACQUIRE) >= EVENTS)
		return;
	events[at % EVENTS] = *e;
	__atomic_store_n(&events_written, at + 1, __ATOMIC_RELEASE);
}

// Byte at a time, so nothing the kernel's USB work runs calls a library routine that may use vector registers.
__attribute__((optimize("no-tree-loop-distribute-patterns"))) static void copy_bytes(volatile uint8_t *to,
	const volatile uint8_t *from, uint32_t bytes)
{
	for (uint32_t i = 0; i < bytes; i++)
		to[i] = from[i];
}
__attribute__((optimize("no-tree-loop-distribute-patterns"))) static void zero_bytes(volatile uint8_t *to,
	uint32_t bytes)
{
	for (uint32_t i = 0; i < bytes; i++)
		to[i] = 0;
}

static bool same_bytes(const volatile uint8_t *a, const volatile uint8_t *b, uint32_t bytes)
{
	for (uint32_t i = 0; i < bytes; i++)
		if (a[i] != b[i])
			return false;
	return true;
}

static inline uint16_t little16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

// A report came, or the transfer ended: kept, and the next asked for unless the mouse is gone. The kernel passes the
// extension's interrupt endpoint (hiddriver360's interruptHandler).
__attribute__((noinline, used)) static int interrupt_done(uint32_t endpoint, int32_t status)
{
	Extension *ext = (Extension *)(endpoint - 4);
	Mouse *m = NULL;
	for (int i = 0; i < MICE; i++)
		if (mice[i].ext == ext)
			m = &mice[i];
	if (!m || m->gone || ext->cleaned_up)
		return 0;
	m->last_status = (uint32_t)status;
	if (status != 0) {
		m->failures++;
	} else {
		const uint32_t bytes = m->packet < REPORT_BYTES ? m->packet : REPORT_BYTES;
		copy_bytes(m->last, m->buffer, bytes);
		m->last_bytes = bytes;
		// Reports kept for the log: those unlike the one before, the first so many.
		if (m->kept_count < REPORTS_KEPT && (m->kept_count == 0 || !same_bytes(m->kept[m->kept_count - 1], m->buffer, bytes)))
			copy_bytes(m->kept[m->kept_count++], m->buffer, bytes);
		const volatile uint8_t *r = m->buffer;
		for (uint32_t i = 0; i < SUMMED && i < bytes; i++)
			m->sum8[i] += (int8_t)r[i];
		for (uint32_t i = 0; i + 1 < SUMMED && i + 1 < bytes; i++)
			m->sum16[i] += (int16_t)(r[i] | r[i + 1] << 8);
		if (m->reports == 0)
			m->first_byte = r[0], m->first_same = true;
		else if (r[0] != m->first_byte)
			m->first_same = false;
		if (m->reports == 0)
			m->wide = bytes >= 7;
		bool moved = false;
		for (uint32_t i = 1; i < bytes; i++)
			moved |= r[i] != 0;
		if (moved) {
			m->moving++;
			const uint8_t x_sign = r[2] & 0x80 ? 0xFF : 0, y_sign = r[4] & 0x80 ? 0xFF : 0;
			if (bytes < 7 || r[1] != 0 || r[3] != x_sign || r[5] != y_sign)
				m->wide = false;
		}
		if (m->wide) {
			m->buttons = r[0];
			m->x += (int16_t)(r[2] | r[3] << 8);
			m->y += (int16_t)(r[4] | r[5] << 8);
			m->wheel += (int8_t)r[6];
		} else {
			// As a boot mouse's report, buttons, x, y, wheel, after a report id if the first byte never changes.
			const uint32_t at = m->first_same && m->first_byte && bytes > 4 ? 1 : 0;
			m->buttons = r[at];
			m->x += (int8_t)r[at + 1];
			m->y += (int8_t)r[at + 2];
			if (bytes > at + 3)
				m->wheel += (int8_t)r[at + 3];
		}
		__atomic_add_fetch(&m->reports, 1, __ATOMIC_RELEASE);
	}
	return usbd.queue(m->handle, &ext->interrupt);
}

__attribute__((noinline, used)) static int add_hook(Handle *handle)
{
	const uint8_t *device = usbd.device_descriptor(handle);
	const uint8_t *interface = ((GetDescriptor)GET_INTERFACE_DESCRIPTOR)(handle);
	const uint8_t *endpoint = usbd.endpoint_descriptor(handle, 0, ENDPOINT_INTERRUPT, DIRECTION_IN);
	Event e = { .kind = 1, .mouse = -1, .speed = usbd.speed(handle) };
	if (device)
		e.vendor = little16(device + 8), e.product = little16(device + 10);
	if (interface)
		e.interface = interface[2], e.class_ = interface[5], e.subclass = interface[6], e.protocol = interface[7];
	if (endpoint)
		e.endpoint = endpoint[2], e.packet = little16(endpoint + 4) & 0x7FF, e.interval = endpoint[6];
	int slot = -1;
	if (interface && endpoint && e.class_ == 3 && e.protocol == 2 && e.packet)
		for (int i = 0; i < MICE && slot < 0; i++)
			if (!mice[i].used && mice[i].ext)
				slot = i;
	if (slot < 0) {
		note(&e);
		return add_original(handle);
	}
	Mouse *m = &mice[slot];
	Extension *ext = m->ext;
	uint8_t *buffer = m->buffer;
	zero_bytes((volatile uint8_t *)m, sizeof *m);
	m->ext = ext;
	m->buffer = buffer;
	zero_bytes((volatile uint8_t *)ext, sizeof *ext);
	zero_bytes(buffer, 2 * REPORT_BYTES);
	m->used = true;
	m->handle = handle;
	m->packet = e.packet;
	ext->type = 0;
	ext->one = 1;
	handle->driver = ext;
	ext->handle = handle;
	ext->one_again = 1;
	ext->byte14 = 1;
	(void)usbd.add_complete(handle, 0);
	NTSTATUS status = usbd.open_default(handle, &ext->control);
	if (NT_SUCCESS(status))
		status = usbd.open(handle, ENDPOINT_INTERRUPT, e.endpoint, e.packet, e.interval, &ext->interrupt);
	if (!NT_SUCCESS(status)) {
		e.kind = 3, e.status = (uint32_t)status, e.mouse = slot;
		m->gone = true;
		note(&e);
		return status;
	}
	ext->interrupt_again = ext->interrupt;
	ext->packet = e.packet;
	ext->byte75 = 1;
	ext->byte44 = 33;
	ext->byte45 = 10;
	ext->interface = e.interface;
	ext->byte34 = 1;
	ext->handler = (uint32_t)(uintptr_t)interrupt_done;
	ext->data = (uint32_t)(uintptr_t)buffer;
	e.mouse = slot;
	note(&e);
	return usbd.queue(handle, &ext->interrupt);
}

__attribute__((noinline, used)) static int remove_hook(Handle *handle)
{
	for (int i = 0; i < MICE; i++) {
		Mouse *m = &mice[i];
		if (m->used && !m->gone && m->handle == handle) {
			m->ext->cleaned_up = 1;
			m->gone = true;
			handle->driver = NULL;
			const Event e = { .kind = 2, .mouse = i };
			note(&e);
			return 0;
		}
	}
	return remove_original(handle);
}

static bool hooked;
static uint32_t quiet_routine;
static void write_code(uint32_t address, uint32_t word);

// The probe ending: the hooks taken out, and each mouse still plugged in left to the kernel, silent. Its extension
// and buffer stay in the pool; it's marked cleaned up, which the kernel's HidRemoveDevice checks first and returns
// on, and the transfer still queued calls a kernel routine that only returns, instead of the probe's, and isn't
// queued again. Runs at exit and from Xbox Home's terminate routine: raw stores and cache operations only.
static void neutralize(void)
{
	if (hooked) {
		write_code(ADD_DEVICE, add_expected[0]);
		write_code(REMOVE_DEVICE, remove_expected[0]);
		hooked = false;
	}
	for (int i = 0; i < MICE; i++) {
		Mouse *m = &mice[i];
		if (!m->used || m->gone)
			continue;
		m->ext->cleaned_up = 1;
		m->ext->handler = quiet_routine;
		m->gone = true;
		__asm__ volatile("sync" : : : "memory");
	}
}

// Any fault of the probe's own, kept on all the time once the hooks are in: the hooks out and the mice quiet, then the
// title ended (docs/HARDWARE.md, milestone 40: back at the dashboard in about 2 s). Passed on instead, the fault left
// the title stopped on its screen for good, the debug monitor likely holding it. A stack overflow never reaches a
// handler.
static uint32_t crashes;
static uint32_t crash_handle;
static ClearHandler clear_handler;
static int32_t crash_handler(uint32_t pointers, uint32_t second, uint32_t third, uint32_t fourth)
{
	(void)pointers, (void)second, (void)third, (void)fourth;
	crashes++;
	// Each step said and flushed, as a freeze leaves only what reached the drive.
	const uint32_t *record = pointers ? (const uint32_t *)((const uint32_t *)pointers)[0] : NULL;
	xsdk_log_write("RESULT crash handler: fault %u, code %08X at %08X", (unsigned)crashes, record ? (unsigned)record[0] : 0,
		record ? (unsigned)record[3] : 0);
	xsdk_log_flush();
	neutralize();
	xsdk_log_write("RESULT crash handler: hooks out, mouse quiet; ending the title");
	xsdk_log_flush();
	XamLoaderTerminateTitle();
	xsdk_log_write("RESULT crash handler: XamLoaderTerminateTitle returned");
	xsdk_log_flush();
	return CONTINUE_SEARCH;
}

// A write to the kernel's code that faults: noted, and the store skipped.
static int32_t fault_handler(uint32_t pointers, uint32_t second, uint32_t third, uint32_t fourth)
{
	(void)second, (void)third, (void)fourth;
	if (!pointers)
		return CONTINUE_SEARCH;
	const uint32_t *record = (const uint32_t *)((const uint32_t *)pointers)[0];
	uint32_t *context = (uint32_t *)((const uint32_t *)pointers)[1];
	if (!record || !context || record[0] != CODE_ACCESS_VIOLATION || record[4] < 2)
		return CONTINUE_SEARCH;
	const uint32_t address = record[6];
	if (address < 0x80000000u || address >= 0x80200000u)
		return CONTINUE_SEARCH;
	write_faults++;
	fault_at = address;
	// The context: flags, msr, iar; past the store.
	context[2] += 4;
	return CONTINUE_EXECUTION;
}

static void write_code(uint32_t address, uint32_t word)
{
	volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)address;
	*p = word;
	__asm__ volatile("dcbst 0, %0\n\tsync\n\ticbi 0, %0\n\tsync\n\tisync" : : "r"(address) : "memory");
}

static void *export_of(HANDLE module, uint32_t ordinal)
{
	void *address = NULL;
	(void)XexGetProcedureAddress(module, ordinal, &address);
	return address;
}

static bool matches(uint32_t address, const uint32_t *expected, const char *name)
{
	const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)address;
	bool same = true;
	for (int i = 0; i < 8; i++)
		same &= p[i] == expected[i];
	xsdk_log_write("RESULT %s at %08X: %08X %08X %08X %08X %08X %08X %08X %08X, %s", name, (unsigned)address,
		(unsigned)p[0], (unsigned)p[1], (unsigned)p[2], (unsigned)p[3], (unsigned)p[4], (unsigned)p[5],
		(unsigned)p[6], (unsigned)p[7], same ? "as expected" : "NOT as expected");
	return same;
}

static uint32_t branch(uint32_t from, uint32_t to)
{
	const int32_t offset = (int32_t)(to - from);
	if (offset < -0x2000000 || offset >= 0x2000000)
		return 0;
	return 0x48000000u | ((uint32_t)offset & 0x03FFFFFCu);
}

static void log_events(void)
{
	while (events_read != __atomic_load_n(&events_written, __ATOMIC_ACQUIRE)) {
		const Event *e = &events[events_read % EVENTS];
		const char *what = e->kind == 1 ? (e->mouse >= 0 ? "added, a mouse: the probe's" : "added, the kernel's")
			: e->kind == 2 ? "removed (the probe's mouse)" : "added, a mouse, but its endpoints didn't open";
		xsdk_log_write("RESULT device %s: vendor %04X product %04X, interface %u class %u subclass %u protocol %u, "
					   "endpoint %02X packet %u interval %u, speed %d, mouse %d, status %08X",
			what, (unsigned)e->vendor, (unsigned)e->product, (unsigned)e->interface, (unsigned)e->class_,
			(unsigned)e->subclass, (unsigned)e->protocol, (unsigned)e->endpoint, (unsigned)e->packet,
			(unsigned)e->interval, (int)e->speed, (int)e->mouse, (unsigned)e->status);
		__atomic_store_n(&events_read, events_read + 1, __ATOMIC_RELEASE);
	}
}

static char state_line[160] = "Starting";
static uint32_t state_argb = DIM_ARGB;
static char device_lines[4][160];
static uint32_t device_count;

static void draw_screen(bool hooks)
{
	char line[200];
	int32_t y = TOP_Y;
	xsdk_text_draw(MARGIN_X, y, 2, TEXT_ARGB, "Mouse test");
	y += 2 * LINE;
	xsdk_text_draw(MARGIN_X, y, 1, state_argb, state_line);
	y += 2 * LINE;
	if (hooks) {
		xsdk_text_draw(MARGIN_X, y, 1, DIM_ARGB, "1. Plug the USB mouse in now (unplug it first if it was in).");
		y += LINE;
		xsdk_text_draw(MARGIN_X, y, 1, DIM_ARGB, "2. Move it, click its buttons, turn its wheel.");
		y += LINE;
		xsdk_text_draw(MARGIN_X, y, 1, DIM_ARGB,
			"3. End with Back, or with the Guide button, or Y to crash on purpose. The mouse may stay plugged in.");
		y += 2 * LINE;
	}
	for (uint32_t i = 0; i < device_count; i++, y += LINE)
		xsdk_text_draw(MARGIN_X, y, 1, TEXT_ARGB, device_lines[i]);
	y += LINE;
	for (int i = 0; i < MICE; i++) {
		const Mouse *m = &mice[i];
		if (!m->used)
			continue;
		snprintf(line, sizeof line, "Mouse %d%s%s: %u reports, %u failed, position %d, %d, wheel %d, buttons %c%c%c", i,
			m->gone ? " (unplugged)" : "", m->wide ? " (16-bit)" : "", (unsigned)m->reports, (unsigned)m->failures, (int)m->x, (int)m->y,
			(int)m->wheel, m->buttons & 1 ? 'L' : '-', m->buttons & 2 ? 'R' : '-', m->buttons & 4 ? 'M' : '-');
		xsdk_text_draw(MARGIN_X, y, 2, m->gone ? DIM_ARGB : KEY_ARGB, line);
		y += 2 * LINE;
		size_t at = (size_t)snprintf(line, sizeof line, "Last report:");
		for (uint32_t b = 0; b < m->last_bytes && b < 16; b++)
			at += (size_t)snprintf(line + at, sizeof line - at, " %02X", m->last[b]);
		xsdk_text_draw(MARGIN_X, y, 1, TEXT_ARGB, line);
		y += LINE;
		at = (size_t)snprintf(line, sizeof line, "Byte sums: ");
		for (uint32_t b = 0; b < m->last_bytes && b < 10; b++)
			at += (size_t)snprintf(line + at, sizeof line - at, " [%u] %d", (unsigned)b, (int)m->sum8[b]);
		xsdk_text_draw(MARGIN_X, y, 1, TEXT_ARGB, line);
		y += LINE;
		at = (size_t)snprintf(line, sizeof line, "Pair sums: ");
		for (uint32_t b = 0; b + 1 < m->last_bytes && b < 9; b++)
			at += (size_t)snprintf(line + at, sizeof line - at, " [%u] %d", (unsigned)b, (int)m->sum16[b]);
		xsdk_text_draw(MARGIN_X, y, 1, TEXT_ARGB, line);
		y += 2 * LINE;
		// The pointer, from the position, about the screen's middle.
		int32_t px = 640 + m->x, py = 360 + m->y;
		px = px < 0 ? 0 : px > 1270 ? 1270 : px;
		py = py < 0 ? 0 : py > 700 ? 700 : py;
		xsdk_text_draw(px, py, 2, GOOD_ARGB, "+");
	}
}

int main(void)
{
	xsdk_log_write("probe_mouse: kernel %u.%u.%u.%u", XboxKrnlVersion->major, XboxKrnlVersion->minor,
		XboxKrnlVersion->build, XboxKrnlVersion->qfe);
	(void)xsdk_splash_show(SPLASH_MS);

	uint32_t width = 0, height = 0;
	if (!NT_SUCCESS(xsdk_gpu_open()) || !NT_SUCCESS(xsdk_text_open()) ||
		!NT_SUCCESS(xsdk_present_open(XSDK_DISPLAY_720P, BUFFERS, SWAP_INTERVAL, &width, &height))) {
		xsdk_log_write("RESULT no display");
		return 0;
	}

	const uint32_t add_branch = branch(ADD_DEVICE, (uint32_t)(uintptr_t)add_hook);
	const uint32_t remove_branch = branch(REMOVE_DEVICE, (uint32_t)(uintptr_t)remove_hook);
	xsdk_log_write("RESULT hooks at %p and %p, stubs at %p and %p; branches %08X and %08X", (void *)add_hook,
		(void *)remove_hook, (void *)add_original, (void *)remove_original, (unsigned)add_branch,
		(unsigned)remove_branch);
	HANDLE kernel = 0;
	if (XboxKrnlVersion->build != KERNEL_BUILD) {
		snprintf(state_line, sizeof state_line, "This needs kernel %u; the console has %u. Nothing was touched.",
			(unsigned)KERNEL_BUILD, (unsigned)XboxKrnlVersion->build);
		state_argb = BAD_ARGB;
	} else if (!matches(ADD_DEVICE, add_expected, "HidAddDevice") ||
			   !matches(REMOVE_DEVICE, remove_expected, "HidRemoveDevice") ||
			   ((const volatile uint32_t *)GET_INTERFACE_DESCRIPTOR)[0] != 0x8943000B) {
		snprintf(state_line, sizeof state_line, "The kernel's code isn't what was expected. Nothing was touched.");
		state_argb = BAD_ARGB;
	} else if (!add_branch || !remove_branch || XexGetModuleHandle("xboxkrnl.exe", &kernel) != 0) {
		snprintf(state_line, sizeof state_line, "The hooks can't reach the probe's code. Nothing was touched.");
		state_argb = BAD_ARGB;
	} else {
		usbd.device_descriptor = (GetDescriptor)export_of(kernel, ORDINAL_GET_DEVICE_DESCRIPTOR);
		usbd.endpoint_descriptor = (GetEndpointDescriptor)export_of(kernel, ORDINAL_GET_ENDPOINT_DESCRIPTOR);
		usbd.add_complete = (AddDeviceComplete)export_of(kernel, ORDINAL_ADD_DEVICE_COMPLETE);
		usbd.speed = (GetDeviceSpeed)export_of(kernel, ORDINAL_GET_DEVICE_SPEED);
		usbd.open_default = (OpenDefaultEndpoint)export_of(kernel, ORDINAL_OPEN_DEFAULT_ENDPOINT);
		usbd.open = (OpenEndpoint)export_of(kernel, ORDINAL_OPEN_ENDPOINT);
		usbd.queue = (QueueAsyncTransfer)export_of(kernel, ORDINAL_QUEUE_ASYNC_TRANSFER);
		xsdk_log_write("RESULT Usbd: descriptors %p %p, add complete %p, speed %p, open %p %p, queue %p",
			(void *)usbd.device_descriptor, (void *)usbd.endpoint_descriptor, (void *)usbd.add_complete,
			(void *)usbd.speed, (void *)usbd.open_default, (void *)usbd.open, (void *)usbd.queue);
		// What each pool type gives, for the record, each block freed again.
		void *(*pool)(uint32_t bytes, uint32_t tag, uint32_t type) =
			(void *(*)(uint32_t, uint32_t, uint32_t))export_of(kernel, ORDINAL_ALLOCATE_POOL_TYPE);
		void (*free_pool)(void *block) = (void (*)(void *))export_of(kernel, ORDINAL_FREE_POOL);
		uintptr_t given[5] = { 0 };
		for (uint32_t type = 0; type <= 4 && pool && free_pool; type++) {
			void *block = pool(64, POOL_TAG, type);
			given[type] = (uintptr_t)block;
			xsdk_log_write("RESULT pool type %u: %p", (unsigned)type, block);
			if (block)
				free_pool(block);
		}
		// Each mouse's extension and buffer, from the system's pool, which the probe ending leaves (a few hundred
		// bytes for each mouse plugged in, kept until the console restarts). The system's pool isn't at kernel
		// addresses (0x3A15xxxx on 17559, where the title's is 0x3001xxxx), so it only has to be another region
		// than the title's: a different top 8 bits.
		const bool system_apart = given[POOL_SYSTEM] && given[1] && (given[POOL_SYSTEM] >> 24) != (given[1] >> 24);
		for (int i = 0; i < MICE && pool && system_apart; i++) {
			uint8_t *block = pool(sizeof(Extension) + 2 * REPORT_BYTES, POOL_TAG, POOL_SYSTEM);
			if (block && ((uintptr_t)block >> 24) == (given[POOL_SYSTEM] >> 24))
				mice[i].ext = (Extension *)block, mice[i].buffer = block + sizeof(Extension);
		}
		// The routine a neutralized mouse's transfer calls: a kernel export that is exactly "li r3, 0; blr", so it
		// answers 0 as the probe's own routine did and touches nothing.
		uint32_t quiet_ordinal = 0;
		for (uint32_t ordinal = 1; ordinal < EXPORTS_SCANNED && !quiet_routine; ordinal++) {
			const uint32_t *code = export_of(kernel, ordinal);
			if (code && (uintptr_t)code >= 0x80000000u && (uintptr_t)code < 0x80200000u && code[0] == 0x38600000 &&
				code[1] == 0x4E800020)
				quiet_routine = (uint32_t)(uintptr_t)code, quiet_ordinal = ordinal;
		}
		xsdk_log_write("RESULT mouse blocks %p %p (system pool); quiet routine: ordinal %u at %08X",
			(void *)mice[0].ext, (void *)mice[1].ext, (unsigned)quiet_ordinal, (unsigned)quiet_routine);
		const SetHandler set = (SetHandler)export_of(kernel, ORDINAL_SET_HANDLER);
		const ClearHandler clear = (ClearHandler)export_of(kernel, ORDINAL_CLEAR_HANDLER);
		if (!usbd.device_descriptor || !usbd.endpoint_descriptor || !usbd.add_complete || !usbd.speed ||
			!usbd.open_default || !usbd.open || !usbd.queue || !set || !clear || !mice[0].ext || !quiet_routine) {
			snprintf(state_line, sizeof state_line, "A kernel function or memory is missing. Nothing was touched.");
			state_argb = BAD_ARGB;
		} else {
			// Whether the kernel's code can be written: its own first instruction, written back.
			const uint32_t handler = set((uint32_t)(uintptr_t)fault_handler, (uint32_t)(uintptr_t)fault_handler);
			write_code(ADD_DEVICE, add_expected[0]);
			(void)clear(handler);
			xsdk_log_write("RESULT writing the kernel's code: %s (fault at %08X)",
				write_faults ? "it faulted" : "no fault", (unsigned)fault_at);
			if (write_faults) {
				snprintf(state_line, sizeof state_line,
					"The kernel's code can't be written from a title (fault at %08X). Nothing was changed.",
					(unsigned)fault_at);
				state_argb = BAD_ARGB;
			} else {
				// Xbox Home ending the probe takes the hooks out too, and so does a crash.
				xsdk_on_terminate(neutralize);
				crash_handle = set((uint32_t)(uintptr_t)crash_handler, (uint32_t)(uintptr_t)crash_handler);
				clear_handler = clear;
				write_code(REMOVE_DEVICE, remove_branch);
				write_code(ADD_DEVICE, add_branch);
				hooked = *(volatile uint32_t *)ADD_DEVICE == add_branch &&
					*(volatile uint32_t *)REMOVE_DEVICE == remove_branch;
				xsdk_log_write("RESULT hooks %s: %08X at HidAddDevice, %08X at HidRemoveDevice",
					hooked ? "installed" : "NOT in place", (unsigned)*(volatile uint32_t *)ADD_DEVICE,
					(unsigned)*(volatile uint32_t *)REMOVE_DEVICE);
				snprintf(state_line, sizeof state_line, hooked ? "Hooks installed." : "The hooks didn't stay written.");
				state_argb = hooked ? GOOD_ARGB : BAD_ARGB;
			}
		}
	}

	uint32_t reports_logged[MICE] = { 0 }, kept_logged[MICE] = { 0 };
	const char *why = "Back";
	for (uint64_t last_log = 0;;) {
		log_events();
		device_count = 0;
		for (uint32_t s = 0; s < events_read && s < EVENTS && device_count < 4; s++) {
			const Event *e = &events[(events_read - 1 - s) % EVENTS];
			snprintf(device_lines[device_count++], sizeof device_lines[0],
				"%s: %04X:%04X class %u subclass %u protocol %u, packet %u",
				e->kind == 1 ? (e->mouse >= 0 ? "Mouse plugged in" : "Device (left to the kernel)")
					: e->kind == 2 ? "Mouse unplugged" : "Mouse, but it didn't open",
				(unsigned)e->vendor, (unsigned)e->product, (unsigned)e->class_, (unsigned)e->subclass,
				(unsigned)e->protocol, (unsigned)e->packet);
		}
		for (int i = 0; i < MICE; i++) {
			Mouse *m = &mice[i];
			while (kept_logged[i] < m->kept_count) {
				char line[200];
				size_t at = (size_t)snprintf(line, sizeof line, "RESULT mouse %d report %u:", i, (unsigned)kept_logged[i]);
				for (uint32_t b = 0; b < m->last_bytes && b < 16; b++)
					at += (size_t)snprintf(line + at, sizeof line - at, " %02X", m->kept[kept_logged[i]][b]);
				xsdk_log_write("%s", line);
				kept_logged[i]++;
			}
		}
		if (now_ms() - last_log >= 5000) {
			last_log = now_ms();
			for (int i = 0; i < MICE; i++)
				if (mice[i].used && mice[i].reports != reports_logged[i]) {
					reports_logged[i] = mice[i].reports;
					xsdk_log_write("RESULT mouse %d: %u reports, %u failed (status %08X), position %d %d, wheel %d, "
								   "buttons %02X, first byte %02X %s",
						i, (unsigned)mice[i].reports, (unsigned)mice[i].failures, (unsigned)mice[i].last_status,
						(int)mice[i].x, (int)mice[i].y, (int)mice[i].wheel, (unsigned)mice[i].buttons,
						(unsigned)mice[i].first_byte, mice[i].first_same ? "always" : "changing");
					char line[300];
					size_t at = (size_t)snprintf(line, sizeof line, "RESULT mouse %d byte sums:", i);
					for (uint32_t b = 0; b < mice[i].last_bytes && b < SUMMED; b++)
						at += (size_t)snprintf(line + at, sizeof line - at, " %d", (int)mice[i].sum8[b]);
					at += (size_t)snprintf(line + at, sizeof line - at, "; pair sums:");
					for (uint32_t b = 0; b + 1 < mice[i].last_bytes && b + 1 < SUMMED; b++)
						at += (size_t)snprintf(line + at, sizeof line - at, " %d", (int)mice[i].sum16[b]);
					xsdk_log_write("%s", line);
				}
		}
		INPUT_STATE state;
		const bool read = XamInputGetState(0, 0, &state) == ERROR_SUCCESS;
		if (read && (state.gamepad.buttons & INPUT_GAMEPAD_BACK))
			break;
		// Y crashes the probe on purpose: a store to address 0, which the crash handler sees first.
		if (read && hooked && (state.gamepad.buttons & INPUT_GAMEPAD_Y)) {
			xsdk_log_write("RESULT crashing on purpose (Y), the mouse %s",
				mice[0].used && !mice[0].gone ? "plugged in" : "not plugged in");
			xsdk_log_flush();
			*(volatile uint32_t *)(uintptr_t)(crashes & 0) = 1;
			xsdk_log_write("RESULT after the crash: hooks %s, %u faults seen", hooked ? "still in" : "out",
				(unsigned)crashes);
		}
		uint32_t address;
		if (!NT_SUCCESS(xsdk_present_begin(&address, BEGIN_TIMEOUT_MS))) {
			why = "the display";
			break;
		}
		xsdk_gpu_set_target(width, height);
		draw_screen(hooked);
		xsdk_gpu_resolve(address, width, height, BACKGROUND_ARGB);
		xsdk_present_end();
	}
	bool plugged[MICE];
	for (int i = 0; i < MICE; i++)
		plugged[i] = mice[i].used && !mice[i].gone;
	const bool had_hooks = hooked;
	neutralize();
	if (clear_handler)
		(void)clear_handler(crash_handle);
	if (had_hooks)
		xsdk_log_write("RESULT hooks taken out: %08X at HidAddDevice, %08X at HidRemoveDevice",
			(unsigned)*(volatile uint32_t *)ADD_DEVICE, (unsigned)*(volatile uint32_t *)REMOVE_DEVICE);
	for (int i = 0; i < MICE; i++)
		if (plugged[i])
			xsdk_log_write("RESULT mouse %d was still plugged in: left to the kernel, silent", i);
	log_events();
	for (int i = 0; i < MICE; i++)
		if (mice[i].used)
			xsdk_log_write("RESULT mouse %d at the end: %u reports, %u failed, position %d %d, wheel %d", i,
				(unsigned)mice[i].reports, (unsigned)mice[i].failures, (int)mice[i].x, (int)mice[i].y,
				(int)mice[i].wheel);
	xsdk_log_write("RESULT ended by %s", why);
	xsdk_present_close();
	xsdk_text_close();
	(void)xsdk_gpu_close();
	return 0;
}
