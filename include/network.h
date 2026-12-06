#ifndef NETWORK_H
#define NETWORK_H

#include <3ds.h>
#include <stdbool.h>

/* Sent with every HTTP request. Tile and search servers ask for an accurate one;
 * other builds (the PSP's GoNavi) set their own with -D. */
#ifndef APP_USER_AGENT
#define APP_USER_AGENT "3DSNavi/1.0 (Nintendo 3DS)"
#endif
#ifndef APP_USER_AGENT_ALERTS
#define APP_USER_AGENT_ALERTS "3DSNavi/1.0 (Nintendo 3DS; road alerts)"
#endif

#define TILE_BASE_URL "https://tile.openstreetmap.org"
#define PROXY_BASE_URL "http://192.168.1.118:8080"

/* One tile source: the OpenStreetMap street map (or the user's own proxy). */
typedef enum {
	TILE_SOURCE_STREET = 0
} TileSource;

// Network initialization and cleanup
bool network_init(void);
void network_cleanup(void);
bool network_has_proxy(void);
bool network_proxy_available(void);
bool network_get_proxy_enabled(void);
void network_set_proxy_enabled(bool enabled);
void network_set_proxy_base_url(const char* url);
const char* network_get_proxy_base_url(void);
TileSource network_get_tile_source(void);
void network_set_tile_source(TileSource source);
const char* network_get_tile_source_name(void);
bool network_tile_requests_use_proxy(void);
const char* network_get_effective_tile_backend_name(void);

// Map tile downloading
bool is_connected(void);

// OSM's tile policy forbids fetching anything ahead of what the user is viewing,
// so prefetch and region download are refused for tiles coming straight from OSM.
bool network_prefetch_allowed(void);

// Persistent curl handle for download worker threads.
// Allocate one handle per thread; reusing it across requests keeps the
// TLS connection alive so only the first tile per thread pays handshake cost.
void *network_alloc_tile_curl(void);
void  network_free_tile_curl(void *curl_handle);
/* Certificate checking for a curl handle: on, against the app's trusted roots,
 * unless those couldn't be saved or the console's clock was never set. */
void  network_curl_tls(void *curl_handle);
// source is passed in rather than read from the current setting: the setting can
// change while a request is in flight, and the tile must land in the right cache.
bool  download_tile_with_curl(TileSource source, int tile_x, int tile_y, int zoom,
                              void *curl_handle, u8 **buffer, u32 *size);

// SD tile cache toggle
void network_set_disk_cache_enabled(bool enabled);
bool network_get_disk_cache_enabled(void);

// Deletes all files under sdmc:/3ds_google_maps/tiles (persistent tile cache).
// Returns true if the cache was cleared (or didn't exist).
bool network_clear_disk_tile_cache(void);

// Last tile fetch metrics (for on-screen status).
// If the last tile was served from SD cache, download_ms will be 0.
u32 network_get_last_tile_download_ms(void);
u32 network_get_last_tile_size_bytes(void);
bool network_get_last_tile_was_cache_hit(void);

// Generic HTTP downloading (for proxy endpoints like /geocode)
bool download_url(const char* url, u8** buffer, u32* size);

// URL building for different map providers
void build_tile_url(TileSource source, int tile_x, int tile_y, int zoom, char* url, size_t url_size);

#endif // NETWORK_H
