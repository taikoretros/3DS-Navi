/*
 * soc_poll_wrap.c  --  Stops any one thread from monopolising the network.
 *
 * Every libctru socket call goes through a single shared session with the SOC
 * service. A poll or select with a timeout holds that session for the whole
 * wait, so anything else needing a socket queues behind it. With the GPS server
 * waiting on the phone, that starved tile downloads until they timed out.
 *
 * The linker's --wrap=poll sends every poll, including select and the ones
 * inside libcurl, through here. Waiting happens in svcSleepThread, outside the
 * session, and the service is only ever asked "is anything ready right now?".
 */

#include <3ds.h>
#include <poll.h>

#define POLL_MIN_NS 3000000LL   /* 3 ms: first re-check after a quiet poll */
#define POLL_MAX_NS 12000000LL  /* 12 ms: longest wait between checks */

int __real_poll(struct pollfd *fds, nfds_t nfds, int timeout_ms);

/* POWER: the wait between checks grows by half each time nothing is ready, up to
 * POLL_MAX_NS, so a long idle wait (the GPS link, a slow download) wakes the CPU about
 * 80 times a second instead of 330. A ready socket is still seen within 12 ms. */
int __wrap_poll(struct pollfd *fds, nfds_t nfds, int timeout_ms) {
    u64 start = osGetTime();
    s64 interval = POLL_MIN_NS;

    for (;;) {
        if (nfds > 0) {
            int ready = __real_poll(fds, nfds, 0);
            if (ready != 0) return ready;
        }

        if (timeout_ms == 0) return 0;
        if (timeout_ms > 0 && osGetTime() - start >= (u64)timeout_ms) return 0;

        svcSleepThread(interval);
        if (interval < POLL_MAX_NS) {
            interval += interval / 2;
            if (interval > POLL_MAX_NS) interval = POLL_MAX_NS;
        }
    }
}
