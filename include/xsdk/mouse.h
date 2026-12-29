#pragma once

// A USB mouse for the title. The console has no mouse driver: xsdk hooks the kernel's HID driver while the title runs
// and takes a mouse plugged in meanwhile, as tests/probe_mouse.c proved on a 17559 console (docs/HARDWARE.md, "A USB
// mouse, from a title"). Only kernel 17559 whose code is as expected; on anything else xsdk_mouse_open touches nothing
// and says no.
//
// - A mouse plugged in before xsdk_mouse_open was given to the kernel already, which ignores it: it's seen once
//   plugged in again.
// - The hooks come out, and each mouse still plugged in is left to the kernel quiet, when the title ends: by
//   xsdk_mouse_close, exit, Xbox Home (the terminate routine is xsdk's: a title with its own calls xsdk_mouse_close
//   from it) or a fault outside the swap's block, which then ends the title.

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
	XSDK_MOUSE_LEFT = 1,
	XSDK_MOUSE_RIGHT = 2,
	XSDK_MOUSE_MIDDLE = 4,
};

typedef struct {
	// Movement since the last xsdk_mouse_take, in the mouse's counts, right and down positive; the wheel's notches,
	// away from the user positive.
	int32_t dx, dy, wheel;
	// XSDK_MOUSE_* held now.
	uint32_t buttons;
	// Mice plugged in and taken.
	uint32_t mice;
} XsdkMouseState;

// Hooks the HID driver. Whether mice can be taken; false with nothing changed when the kernel isn't one xsdk knows.
bool xsdk_mouse_open(void);
// The movement since the last call and the buttons held; logs mice plugged in and out.
void xsdk_mouse_take(XsdkMouseState *state);
// The hooks out and the mice left quiet. Raw stores only: safe from a terminate routine or a fault handler.
void xsdk_mouse_close(void);

#ifdef __cplusplus
}
#endif
