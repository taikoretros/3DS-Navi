#ifndef MAP_TILES_H
#define MAP_TILES_H

#include <3ds.h>
#include <citro2d.h>
#include <stdbool.h>

// Map tile system functions
bool map_tiles_init(void);
void map_tiles_cleanup(void);
void map_tiles_render(double lat, double lon, int zoom, int offset_x, int offset_y, 
                     int screen_width, int screen_height, bool is_top_screen);
void map_tiles_clear_cache(void);

// Call once per frame from the main thread to finish GPU texture uploads
// for tiles that were downloaded in the background.
// Returns how many tiles were uploaded, so the caller knows the view changed.
int map_tiles_process_downloads(void);

// Prefetch tiles in a ring around the current view.
// Call periodically (e.g., once per frame) when the user is idle.
// Internally throttled to avoid downloading too many tiles at once.
void map_tiles_prefetch_step(double lat, double lon, int zoom,
                             int screen_width, int screen_height,
                             int ring);

// Reset any in-progress prefetch work (useful after a big jump/zoom).
void map_tiles_prefetch_reset(void);

// Cache stats (RAM tile cache)
u32 map_tiles_get_cache_used(void);
u32 map_tiles_get_cache_capacity(void);

// Tiles on their way, and tiles that failed recently, for the status line.
u32 map_tiles_get_loading_count(void);
u32 map_tiles_get_failed_count(void);

// Direct access for views that do their own drawing, like the bird's-eye map.
//
// A texture and the part of it that shows a tile: the whole texture for an exact
// tile, a corner of one when an ancestor is standing in. Valid until the next
// map_tiles_process_downloads.
typedef struct {
    C3D_Tex *tex;
    float u0, v0;       // texture coordinates of the tile's top left corner
    float u1, v1;       // and bottom right
    int   levels_up;    // 0 for the exact tile
} MapTileSample;

// Call once per frame before the two below. near_zoom and far_zoom bound the
// zooms in use, near_zoom being the larger. view_tile_x and view_tile_y are the
// tile at near_zoom the view is centred on; queued requests that fall too far
// from it are dropped, as they are for the flat map.
void map_tiles_view_begin(int near_zoom, int far_zoom, int view_tile_x, int view_tile_y);

// Finds the best texture for a tile, looking up to max_levels_up ancestors, and
// marks it as used so it isn't evicted. Doesn't request anything.
bool map_tiles_sample(int tile_x, int tile_y, int zoom, int max_levels_up, MapTileSample *out);

// Asks for a tile if it isn't cached, on its way or backing off after a failure.
// Requests made last are served first. Returns true if a request was queued.
bool map_tiles_request(int tile_x, int tile_y, int zoom);

// Tile coordinate conversion functions
void lat_lon_to_tile(double lat, double lon, int zoom, int* tile_x, int* tile_y);
void tile_to_lat_lon(int tile_x, int tile_y, int zoom, double* lat, double* lon);
void lat_lon_to_pixel(double lat, double lon, int zoom, int* pixel_x, int* pixel_y);

#endif // MAP_TILES_H
