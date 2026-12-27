#ifndef XSDK_TERMINATE_PRIVATE_H
#define XSDK_TERMINATE_PRIVATE_H

// Runs xsdk's own routines (xsdk_terminate_also) and takes xsdk_on_terminate's registration out, if it's in, before
// the title exits by itself.
void xsdk_terminate_close(void);
// Has an routine of xsdk's run when the title ends, from outside or by itself, before the title's own: something left
// with the kernel that points into the title, such as the swap's fault handler, which, left in place, froze the
// console as Xbox Home ended the title. The same limits as xsdk_on_terminate's routine; up to four.
void xsdk_terminate_also(void (*routine)(void));

#endif
