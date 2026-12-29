// Whether a USB keyboard reaches a title through XAM's keystrokes, without hooking the kernel's HID driver
// (hiddriver360 hooks it and turns keys into a controller's buttons). Each frame drains XamInputGetKeystroke and
// XamInputGetKeystrokeEx (xam ordinals 0x193 and 0x198, resolved at run time as the SDK doesn't import them) for any
// user, keyboard and then any device, and shows the keys held and the last ones that came; every keystroke is logged
// with its raw fields, and each call's result when it changes. The controllers' capabilities are logged at the start
// and when they change, for a keyboard showing up as a user's device. Back on a controller, Escape on the keyboard, or
// three minutes end it.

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
#include "xsdk/text.h"

enum {
	SPLASH_MS = 1500,
	BUFFERS = 2,
	SWAP_INTERVAL = 1,
	BEGIN_TIMEOUT_MS = 5000,
	MOST_MS = 180000,
	XAM_INPUT_GET_CAPABILITIES = 0x190,
	XAM_INPUT_GET_KEYSTROKE = 0x193,
	XAM_INPUT_GET_KEYSTROKE_EX = 0x198,
	ANY_USER = 0xFF,
	FLAG_KEYBOARD = 0x2,
	FLAG_ANY_DEVICE = 0xFF,
	KEY_DOWN = 0x1,
	KEY_UP = 0x2,
	VK_ESCAPE = 0x1B,
	DRAINED_MOST = 32,
	SHOWN = 20,
	HELD_MOST = 16,
	CAPABILITIES_BYTES = 32,
	CHECK_EVERY = 60,
	BACKGROUND_ARGB = 0xFF101820,
	TEXT_ARGB = 0xFFFFFFFF,
	DIM_ARGB = 0xFF9AA4B0,
	KEY_ARGB = 0xFFFFC83A,
	MARGIN_X = 60,
	TOP_Y = 40,
	LINE = 24,
};

// XINPUT_KEYSTROKE as the console's XAM has it: 8 bytes.
typedef struct {
	uint16_t virtual_key;
	uint16_t unicode;
	uint16_t flags;
	uint8_t user_index;
	uint8_t hid_code;
} Keystroke;

typedef uint32_t (*GetKeystroke)(uint32_t user_index, uint32_t flags, Keystroke *keystroke);
typedef uint32_t (*GetKeystrokeEx)(uint32_t *user_index, uint32_t flags, Keystroke *keystroke);
typedef uint32_t (*GetCapabilities)(uint32_t user_index, uint32_t flags, void *capabilities);

// The ways asked, each frame in this order; what each answered last.
enum { WAYS = 4 };
static const char *const way_names[WAYS] = { "GetKeystroke(any user, keyboard)", "GetKeystroke(any user, any device)",
	"GetKeystrokeEx(any user, keyboard)", "GetKeystrokeEx(any user, any device)" };
static uint32_t last_result[WAYS] = { UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX };
static uint32_t got_by_way[WAYS];

static char shown[SHOWN][96];
static uint32_t shown_count;
static uint16_t held[HELD_MOST];
static uint32_t held_count;
static uint32_t keystrokes;

static uint64_t now_ms(void)
{
	struct timespec t;
	(void)clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t)t.tv_sec * 1000 + (uint64_t)t.tv_nsec / 1000000;
}

static void key_name(uint16_t vk, uint16_t unicode, char *out, size_t bytes)
{
	static const struct {
		uint16_t vk;
		const char *name;
	} names[] = { { 0x08, "Backspace" }, { 0x09, "Tab" }, { 0x0D, "Enter" }, { 0x10, "Shift" }, { 0x11, "Ctrl" },
		{ 0x12, "Alt" }, { 0x14, "CapsLock" }, { 0x1B, "Escape" }, { 0x20, "Space" }, { 0x21, "PageUp" },
		{ 0x22, "PageDown" }, { 0x23, "End" }, { 0x24, "Home" }, { 0x25, "Left" }, { 0x26, "Up" }, { 0x27, "Right" },
		{ 0x28, "Down" }, { 0x2D, "Insert" }, { 0x2E, "Delete" }, { 0xA0, "LShift" }, { 0xA1, "RShift" },
		{ 0xA2, "LCtrl" }, { 0xA3, "RCtrl" }, { 0xA4, "LAlt" }, { 0xA5, "RAlt" } };
	for (size_t i = 0; i < sizeof names / sizeof names[0]; i++) {
		if (names[i].vk == vk) {
			snprintf(out, bytes, "%s", names[i].name);
			return;
		}
	}
	if ((vk >= '0' && vk <= '9') || (vk >= 'A' && vk <= 'Z'))
		snprintf(out, bytes, "%c", (char)vk);
	else if (vk >= 0x70 && vk <= 0x87)
		snprintf(out, bytes, "F%u", (unsigned)(vk - 0x6F));
	else if (vk >= 0x5800 && vk < 0x5900)
		snprintf(out, bytes, "pad %04X", (unsigned)vk);
	else if (unicode >= 0x20 && unicode < 0x7F)
		snprintf(out, bytes, "'%c' (VK %02X)", (char)unicode, (unsigned)vk);
	else
		snprintf(out, bytes, "VK %02X", (unsigned)vk);
}

static void hold(uint16_t vk, bool down)
{
	for (uint32_t i = 0; i < held_count; i++) {
		if (held[i] == vk) {
			if (!down)
				held[i] = held[--held_count];
			return;
		}
	}
	if (down && held_count < HELD_MOST)
		held[held_count++] = vk;
}

// One keystroke: logged, listed on screen, and held or let go. Whether it was Escape going down.
static bool take(uint32_t way, const Keystroke *k)
{
	keystrokes++;
	got_by_way[way]++;
	char name[32];
	key_name(k->virtual_key, k->unicode, name, sizeof name);
	const char *what = k->flags & KEY_DOWN ? "down" : k->flags & KEY_UP ? "up" : "?";
	xsdk_log_write("RESULT key %s %s: vk %04X unicode %04X flags %04X user %u hid %02X, by %s", name, what,
		(unsigned)k->virtual_key, (unsigned)k->unicode, (unsigned)k->flags, (unsigned)k->user_index,
		(unsigned)k->hid_code, way_names[way]);
	memmove(shown[1], shown[0], sizeof shown[0] * (SHOWN - 1));
	snprintf(shown[0], sizeof shown[0], "%-14s %-4s vk %04X char %04X flags %04X user %u hid %02X", name, what,
		(unsigned)k->virtual_key, (unsigned)k->unicode, (unsigned)k->flags, (unsigned)k->user_index,
		(unsigned)k->hid_code);
	if (shown_count < SHOWN)
		shown_count++;
	if (k->flags & (KEY_DOWN | KEY_UP))
		hold(k->virtual_key, k->flags & KEY_DOWN);
	return k->virtual_key == VK_ESCAPE && (k->flags & KEY_DOWN);
}

static void noted(uint32_t way, uint32_t result)
{
	if (result == last_result[way])
		return;
	last_result[way] = result;
	xsdk_log_write("RESULT %s = %08X", way_names[way], (unsigned)result);
}

// Every way, drained; whether Escape went down.
static bool poll(GetKeystroke get, GetKeystrokeEx get_ex)
{
	bool escape = false;
	for (uint32_t way = 0; way < WAYS; way++) {
		const uint32_t flags = way % 2 ? FLAG_ANY_DEVICE : FLAG_KEYBOARD;
		for (uint32_t n = 0; n < DRAINED_MOST; n++) {
			Keystroke k = { 0 };
			uint32_t user = ANY_USER;
			const uint32_t result = way < 2 ? get(ANY_USER, flags, &k) : get_ex(&user, flags, &k);
			noted(way, result);
			if (result != ERROR_SUCCESS)
				break;
			escape |= take(way, &k);
		}
	}
	return escape;
}

static void log_capabilities(GetCapabilities get, bool always)
{
	static uint8_t was[4][2][CAPABILITIES_BYTES];
	static uint32_t was_result[4][2];
	for (uint32_t user = 0; user < 4; user++) {
		for (uint32_t f = 0; f < 2; f++) {
			uint8_t c[CAPABILITIES_BYTES] = { 0 };
			const uint32_t flags = f ? FLAG_KEYBOARD : 0;
			const uint32_t result = get(user, flags, c);
			if (!always && result == was_result[user][f] && !memcmp(c, was[user][f], sizeof c))
				continue;
			was_result[user][f] = result;
			memcpy(was[user][f], c, sizeof c);
			xsdk_log_write("RESULT capabilities user %u flags %X = %08X: type %02X subtype %02X flags %04X, bytes "
						   "%02X%02X%02X%02X %02X%02X%02X%02X",
				(unsigned)user, (unsigned)flags, (unsigned)result, c[0], c[1], (unsigned)(c[2] << 8 | c[3]), c[0],
				c[1], c[2], c[3], c[4], c[5], c[6], c[7]);
		}
	}
}

static void draw_screen(uint64_t left_ms)
{
	char line[160];
	int32_t y = TOP_Y;
	xsdk_text_draw(MARGIN_X, y, 2, TEXT_ARGB, "Keyboard test");
	y += 2 * LINE;
	snprintf(line, sizeof line,
		"Press keys on a USB keyboard. Escape or Back on a controller ends it (%u s left).", (unsigned)(left_ms / 1000));
	xsdk_text_draw(MARGIN_X, y, 1, DIM_ARGB, line);
	y += LINE;
	snprintf(line, sizeof line, "%u keystrokes so far", (unsigned)keystrokes);
	xsdk_text_draw(MARGIN_X, y, 1, DIM_ARGB, line);
	y += 2 * LINE;
	size_t at = (size_t)snprintf(line, sizeof line, "Held:");
	for (uint32_t i = 0; i < held_count && at < sizeof line - 20; i++) {
		char name[32];
		key_name(held[i], 0, name, sizeof name);
		at += (size_t)snprintf(line + at, sizeof line - at, " %s", name);
	}
	if (!held_count)
		snprintf(line + at, sizeof line - at, " nothing");
	xsdk_text_draw(MARGIN_X, y, 2, KEY_ARGB, line);
	y += 3 * LINE;
	if (!shown_count)
		xsdk_text_draw(MARGIN_X, y, 1, DIM_ARGB, "No keystroke has come yet.");
	for (uint32_t i = 0; i < shown_count; i++, y += LINE)
		xsdk_text_draw(MARGIN_X, y, 1, i ? TEXT_ARGB : KEY_ARGB, shown[i]);
}

int main(void)
{
	xsdk_log_write("probe_keystroke: kernel %u.%u.%u.%u", XboxKrnlVersion->major, XboxKrnlVersion->minor,
		XboxKrnlVersion->build, XboxKrnlVersion->qfe);
	(void)xsdk_splash_show(SPLASH_MS);

	HANDLE xam;
	void *get = NULL, *get_ex = NULL, *capabilities = NULL;
	if (XexGetModuleHandle("xam.xex", &xam) != 0) {
		xsdk_log_write("RESULT no xam.xex");
		return 0;
	}
	(void)XexGetProcedureAddress(xam, XAM_INPUT_GET_KEYSTROKE, &get);
	(void)XexGetProcedureAddress(xam, XAM_INPUT_GET_KEYSTROKE_EX, &get_ex);
	(void)XexGetProcedureAddress(xam, XAM_INPUT_GET_CAPABILITIES, &capabilities);
	xsdk_log_write("RESULT XamInputGetKeystroke at %p, XamInputGetKeystrokeEx at %p, XamInputGetCapabilities at %p",
		get, get_ex, capabilities);
	if (!get || !get_ex || !capabilities)
		return 0;
	log_capabilities((GetCapabilities)capabilities, true);

	uint32_t width = 0, height = 0;
	if (!NT_SUCCESS(xsdk_gpu_open()) || !NT_SUCCESS(xsdk_text_open()) ||
		!NT_SUCCESS(xsdk_present_open(XSDK_DISPLAY_720P, BUFFERS, SWAP_INTERVAL, &width, &height))) {
		xsdk_log_write("RESULT no display");
		return 0;
	}
	const uint64_t started = now_ms();
	const char *why = "three minutes";
	for (uint32_t frame = 0;; frame++) {
		const uint64_t ran = now_ms() - started;
		if (ran >= MOST_MS)
			break;
		if (poll((GetKeystroke)get, (GetKeystrokeEx)get_ex)) {
			why = "Escape";
			break;
		}
		INPUT_STATE state;
		if (XamInputGetState(0, 0, &state) == ERROR_SUCCESS && (state.gamepad.buttons & INPUT_GAMEPAD_BACK)) {
			why = "Back";
			break;
		}
		if (frame % CHECK_EVERY == 0)
			log_capabilities((GetCapabilities)capabilities, false);
		uint32_t address;
		if (!NT_SUCCESS(xsdk_present_begin(&address, BEGIN_TIMEOUT_MS)))
			break;
		xsdk_gpu_set_target(width, height);
		draw_screen(MOST_MS - ran);
		xsdk_gpu_resolve(address, width, height, BACKGROUND_ARGB);
		xsdk_present_end();
	}
	xsdk_log_write("RESULT ended by %s after %u keystrokes: %u by %s, %u by %s, %u by %s, %u by %s", why,
		(unsigned)keystrokes, (unsigned)got_by_way[0], way_names[0], (unsigned)got_by_way[1], way_names[1],
		(unsigned)got_by_way[2], way_names[2], (unsigned)got_by_way[3], way_names[3]);
	xsdk_present_close();
	xsdk_text_close();
	(void)xsdk_gpu_close();
	return 0;
}
