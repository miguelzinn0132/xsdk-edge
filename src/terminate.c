#include "xsdk/terminate.h"

#include <stdbool.h>
#include <stdint.h>

#include "terminate_private.h"
#include "xsdk/kernel.h"

// Xbox Home's hook: the kernel's title-terminate notification, whose routine here runs the title's.

// Xenia keeps the priority and says nothing of what it means (xenia:src/xenia/kernel/kernel_state.cc:153-160).
enum { NOTIFY_PRIORITY = 0 };

// In the kernel's list while registered, and in the title's memory, which the kernel frees once the routines return.
static EX_TITLE_TERMINATE_REGISTRATION registration;
static void (*title_routine)(void);
// Set by the first xsdk_on_terminate; registered while the kernel has it in its list.
static bool claimed;
static bool registered;
// xsdk's own routines, run first, once each.
enum { OWN_ROUTINES = 4 };
static void (*own_routines[OWN_ROUTINES])(void);
static uint32_t own_count;
static bool own_run;

static void run_own(void)
{
	if (__atomic_exchange_n(&own_run, true, __ATOMIC_ACQ_REL))
		return;
	const uint32_t count = __atomic_load_n(&own_count, __ATOMIC_ACQUIRE);
	for (uint32_t i = 0; i < count && i < OWN_ROUTINES; i++)
		own_routines[i]();
}

static void unregister(void)
{
	if (__atomic_exchange_n(&registered, false, __ATOMIC_ACQ_REL))
		ExRegisterTitleTerminateNotification(&registration, 0);
}

// Runs on the console's own thread, with the title's frozen (docs/HARDWARE.md).
static void on_terminate(void)
{
	run_own();
	void (*const routine)(void) = __atomic_load_n(&title_routine, __ATOMIC_ACQUIRE);
	if (routine)
		routine();
	// Left in place, the registration froze the console as the next title started (docs/HARDWARE.md).
	unregister();
}

static void claim(void)
{
	if (__atomic_exchange_n(&claimed, true, __ATOMIC_ACQ_REL))
		return;
	registration.notification_routine = on_terminate;
	registration.priority = NOTIFY_PRIORITY;
	// Marked first, so the routine takes the registration out even if it runs as soon as it's in.
	__atomic_store_n(&registered, true, __ATOMIC_RELEASE);
	ExRegisterTitleTerminateNotification(&registration, 1);
}

void xsdk_on_terminate(void (*routine)(void))
{
	__atomic_store_n(&title_routine, routine, __ATOMIC_RELEASE);
	claim();
}

void xsdk_terminate_also(void (*routine)(void))
{
	const uint32_t n = __atomic_load_n(&own_count, __ATOMIC_ACQUIRE);
	if (n >= OWN_ROUTINES)
		return;
	own_routines[n] = routine;
	__atomic_store_n(&own_count, n + 1, __ATOMIC_RELEASE);
	claim();
}

void xsdk_terminate_close(void)
{
	run_own();
	unregister();
}
