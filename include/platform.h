#ifndef PLATFORM_H
#define PLATFORM_H

/*
 * platform.h  --  The few things the portable core needs from the console.
 *
 * Everything else the core uses (routes, guidance, GPS parsing, speedometer,
 * dashboard logic, tile maths) is plain C with no console calls. Only these
 * differ per console:
 *
 *   plat_time_ms()    wall-clock milliseconds. On the 3DS it is osGetTime(),
 *                     unchanged. Values are only compared with other values
 *                     from the same platform, so the epoch doesn't matter.
 *   plat_sleep_ms()   block the calling thread.
 *   PLAT_SD_ROOT      the storage root that paths are built on:
 *                     "sdmc:/" on the 3DS, "ms0:/" on the PSP (Memory Stick).
 *   PLAT_HAS_LOCAL_GPS 1 when the console has its own GPS receiver. No PSP
 *                     has one, so PSP fixes come from a phone over Wi-Fi.
 *
 * Implementations: platform/3ds/ and platform/psp/. The PC tests provide their
 * own in tests/host/stubs/stubs.c.
 */

#include <stdint.h>

#if defined(__3DS__)
#define PLAT_NAME           "3DS"
#define PLAT_HAS_LOCAL_GPS  1
#define PLAT_SD_ROOT        "sdmc:/"
#elif defined(__PSP__)
#define PLAT_NAME           "PSP"
#define PLAT_HAS_LOCAL_GPS  0
#define PLAT_SD_ROOT        "ms0:/"
#else
#define PLAT_NAME           "host"
#define PLAT_HAS_LOCAL_GPS  0
#define PLAT_SD_ROOT        "./"
#endif

uint64_t plat_time_ms(void);
void     plat_sleep_ms(uint32_t ms);

#endif /* PLATFORM_H */
