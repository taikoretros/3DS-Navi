#include <3ds.h>

#include "hw_budget.h"

#define TILE_CACHE_NEW   96
#define TILE_CACHE_OLD   48

static bool  g_checked = false;
static bool  g_new3ds = true;

static void detect(void) {
    if (g_checked) return;
    bool is_new = false;
    if (R_SUCCEEDED(APT_CheckNew3DS(&is_new))) g_new3ds = is_new;
    g_checked = true;
}

bool hw_is_new3ds(void) {
    detect();
    return g_new3ds;
}

int hw_tile_cache_slots(void) {
    return hw_is_new3ds() ? TILE_CACHE_NEW : TILE_CACHE_OLD;
}

static bool g_core1_granted = false;

bool hw_grant_core1(void) {
    if (hw_is_new3ds()) return false;
    if (!g_core1_granted) g_core1_granted = R_SUCCEEDED(APT_SetAppCpuTimeLimit(30));
    return g_core1_granted;
}

int hw_worker_core(int index) {
    if (hw_is_new3ds()) return 2;
    return (index == 0 && hw_grant_core1()) ? 1 : -2;
}
