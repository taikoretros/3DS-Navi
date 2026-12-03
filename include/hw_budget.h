#ifndef HW_BUDGET_H
#define HW_BUDGET_H

#include <stdbool.h>

/* Hardware class and memory budgets. An Old 3DS / 2DS (ARM11 at 268 MHz, no L2,
 * 64 MB app memory mode) cannot hold what a New 3DS can, so the caches and the
 * 3D city scale down when the console is not a New 3DS. Detected once, with
 * APT_CheckNew3DS, then cached. */

bool hw_is_new3ds(void);

/* Main-screen tile cache slots, each one 256x256 RGB565 texture (128 KB). */
int hw_tile_cache_slots(void);

/* Core for worker thread `index` (-2 = default). New 3DS: both on core 2, the UI keeps
 * core 0. Old 3DS: worker 0 on core 1, which needs hw_grant_core1() first. */
int hw_worker_core(int index);

/* Old 3DS only: allow the app up to 30% of core 1. Returns false if refused, in
 * which case workers stay on the default core. */
bool hw_grant_core1(void);

#endif
