/*
 * platform_3ds.c  --  Console hooks for the 3DS. Behaviour is unchanged: time
 * comes straight from osGetTime(), and sleeping is svcSleepThread().
 */

#include "platform.h"
#include <3ds.h>

uint64_t plat_time_ms(void) {
    return (uint64_t)osGetTime();
}

void plat_sleep_ms(uint32_t ms) {
    svcSleepThread((s64)ms * 1000000LL);
}
