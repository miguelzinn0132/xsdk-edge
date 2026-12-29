#pragma once

// A USB keyboard, through XAM's key queue (XamInputGetKeystroke in kernel.h): each key going down, repeating while
// held, and up, with the character it types. Plugged in at any time; tests/probe_keystroke.c proved it on the console
// (docs/HARDWARE.md, "A USB keyboard, from a title").
//
//	XsdkKey key;
//	while (xsdk_keyboard_next(&key))
//		if (key.down && key.key == XSDK_KEY_ENTER)
//			start_game();
//
// A title that wants text uses `key.character` as it is: Shift and the layout are already in it.

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Windows virtual keys, as XAM gives them; letters and digits are their capital ASCII ('A', '0').
enum {
	XSDK_KEY_BACKSPACE = 0x08,
	XSDK_KEY_TAB = 0x09,
	XSDK_KEY_ENTER = 0x0D,
	XSDK_KEY_SHIFT = 0x10,
	XSDK_KEY_CONTROL = 0x11,
	XSDK_KEY_ALT = 0x12,
	XSDK_KEY_ESCAPE = 0x1B,
	XSDK_KEY_SPACE = 0x20,
	XSDK_KEY_PAGE_UP = 0x21,
	XSDK_KEY_PAGE_DOWN = 0x22,
	XSDK_KEY_END = 0x23,
	XSDK_KEY_HOME = 0x24,
	XSDK_KEY_LEFT = 0x25,
	XSDK_KEY_UP = 0x26,
	XSDK_KEY_RIGHT = 0x27,
	XSDK_KEY_DOWN = 0x28,
	XSDK_KEY_INSERT = 0x2D,
	XSDK_KEY_DELETE = 0x2E,
	XSDK_KEY_F1 = 0x70,
	XSDK_KEY_LEFT_SHIFT = 0xA0,
	XSDK_KEY_RIGHT_SHIFT = 0xA1,
	XSDK_KEY_LEFT_CONTROL = 0xA2,
	XSDK_KEY_RIGHT_CONTROL = 0xA3,
	XSDK_KEY_LEFT_ALT = 0xA4,
	XSDK_KEY_RIGHT_ALT = 0xA5,
};

typedef struct {
	// The Windows virtual key (XSDK_KEY_*), and the character it types, 0 for none.
	uint16_t key;
	uint16_t character;
	// Going down, or up; a repeat while it's held is down with `repeat` set.
	bool down;
	bool repeat;
} XsdkKey;

// The next key since the last call: false when there's none. Without a keyboard it asks XAM again only every second,
// so it's cheap to call each frame. Any thread, one at a time.
bool xsdk_keyboard_next(XsdkKey *key);
// Whether a keyboard was there at the last call.
bool xsdk_keyboard_plugged(void);

#ifdef __cplusplus
}
#endif
