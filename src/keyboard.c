// A USB keyboard through XAM's key queue (include/xsdk/keyboard.h). XamInputGetKeystroke answers ERROR_EMPTY with a
// keyboard and nothing queued, and ERROR_DEVICE_NOT_CONNECTED without one (tests/probe_keystroke.c, on the console).

#include "xsdk/keyboard.h"

#include <time.h>

#include "xsdk/kernel.h"

enum {
	ABSENT_RETRY_MS = 1000,
};

static uint64_t next_try_ms;
static bool plugged;

static uint64_t now_ms(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t)t.tv_sec * 1000 + (uint64_t)t.tv_nsec / 1000000;
}

bool xsdk_keyboard_next(XsdkKey *key)
{
	const uint64_t now = now_ms();
	if (now < next_try_ms)
		return false;
	INPUT_KEYSTROKE k;
	const uint32_t result = XamInputGetKeystroke(INPUT_USER_ANY, INPUT_FLAG_KEYBOARD, &k);
	plugged = result != ERROR_DEVICE_NOT_CONNECTED;
	if (!plugged)
		next_try_ms = now + ABSENT_RETRY_MS;
	if (result != ERROR_SUCCESS)
		return false;
	key->key = k.virtual_key;
	key->character = k.unicode;
	key->down = (k.flags & (INPUT_KEYSTROKE_KEY_DOWN | INPUT_KEYSTROKE_REPEAT)) != 0;
	key->repeat = (k.flags & INPUT_KEYSTROKE_REPEAT) != 0;
	return true;
}

bool xsdk_keyboard_plugged(void)
{
	return plugged;
}
