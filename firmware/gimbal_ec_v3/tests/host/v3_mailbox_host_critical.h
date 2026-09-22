#ifndef V3_MAILBOX_HOST_CRITICAL_H
#define V3_MAILBOX_HOST_CRITICAL_H

/* Test-only shims: they do not model or claim host-thread synchronization. */
#define V3_MAILBOX_ENTER_CRITICAL() ((void)0)
#define V3_MAILBOX_EXIT_CRITICAL() ((void)0)
#define V3_MAILBOX_ASSERT(condition) ((void)(condition))

#endif
