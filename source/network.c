#include "network.h"
#include "tilepack.h"
#include "logging.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>
#include <errno.h>
#include <malloc.h>
#include <curl/curl.h>
#include <time.h>
#include "ca_roots.h"

#define CA_ROOTS_PATH "sdmc:/3ds_google_maps/ca_roots.pem"
/* 2025-12-01. A clock before this was never set (every certificate would look
 * not yet valid), so certificates go unchecked rather than every download fail. */
#define CLOCK_SANE_AFTER ((time_t)1764547200)

static bool g_ca_ready = false;
static void install_ca_roots(void);

#define WEB_MERCATOR_HALF_WORLD 20037508.342789244

#define WIFI_POLL_INTERVAL_MS 1000
#define WIFI_STARTUP_WAIT_SECONDS 3

static bool network_initialized = false;
static bool tile_cache_dirs_ready = false;
static bool disk_cache_enabled = false;
static bool proxy_enabled = false;
// Street tiles are the default: they decode faster and read better while driving.
static TileSource tile_source = TILE_SOURCE_STREET;
static char g_proxy_base_url[256] = PROXY_BASE_URL;

/* Updated on the main thread only: ACU may not work from background threads, and
 * asking the service every frame is a pointless IPC round trip. */
static volatile bool g_wifi_up = false;
static u64 g_wifi_checked_ms = 0;

static u32 last_tile_download_ms = 0;
static u32 last_tile_size_bytes = 0;
static bool last_tile_cache_hit = false;

/* Offline tile packs — one per source type */
static TilePack g_tilepack_street;
static bool g_tilepacks_loaded = false;

/* =========================================================================
 * libcurl + mbedTLS HTTPS client
 *
 * libctru's httpc service uses the 3DS system SSL module which only supports
 * TLS 1.0 with old cipher suites. Modern HTTPS servers (OSM and the rest) reject
 * that handshake with error 0xD8A0A03C. We use libcurl with the mbedTLS
 * backend (official devkitPro portlibs packages) for HTTPS URLs over BSD
 * sockets from the SOC service.
 * ========================================================================= */

/* SOC buffer for BSD sockets. This module owns the SOC service for the whole app:
 * a second socInit fails, so gps.c and gps_server.c must not call it themselves. */
static u32  *g_soc_buf    = NULL;
static bool  g_curl_ready = false;

struct curl_buf {
    u8  *data;
    u32  size;
};

/* FIX: a response past this size aborts the transfer. The old callback grew without
 * limit, so a runaway server could exhaust the 3DS heap. Routes can be large, so the
 * cap is 1 MB, not the 256 KB a search alone would need. */
#define NET_MAX_RESPONSE_BYTES (1024u * 1024u)

static size_t curl_write_cb(void *ptr, size_t size, size_t nmemb, void *userdata) {
    size_t realsize = size * nmemb;
    struct curl_buf *buf = (struct curl_buf *)userdata;
    if (realsize > NET_MAX_RESPONSE_BYTES - buf->size) return 0;
    u8 *tmp = (u8 *)realloc(buf->data, buf->size + realsize);
    if (!tmp) return 0;
    memcpy(tmp + buf->size, ptr, realsize);
    buf->data = tmp;
    buf->size += (u32)realsize;
    return realsize;
}

static void net_curl_init(void) {
    if (g_curl_ready) return;

    /* SOC service for BSD sockets — needed by libcurl and the GPS code */
    if (!g_soc_buf) {
        g_soc_buf = (u32 *)memalign(0x1000, 0x80000); /* 512 KB */
        if (g_soc_buf) {
            Result soc_ret = socInit(g_soc_buf, 0x80000);
            if (R_FAILED(soc_ret)) {
                log_write("[NET] socInit failed: 0x%08lX\n", soc_ret);
                free(g_soc_buf);
                g_soc_buf = NULL;
            }
        }
    }

    CURLcode res = curl_global_init(CURL_GLOBAL_DEFAULT);
    if (res != CURLE_OK) {
        log_write("[NET] curl_global_init failed: %s\n", curl_easy_strerror(res));
        return;
    }
    g_curl_ready = true;
    log_write("[NET] curl init OK (%s)\n", curl_version());
    install_ca_roots();
}

/* The trusted root certificates (include/ca_roots.h) go on the SD card for curl,
 * rewritten whenever the copy there differs from the one in the app. */
static void install_ca_roots(void) {
    const size_t len = sizeof(CA_ROOTS_PEM) - 1;
    bool same = false;
    FILE *f = fopen(CA_ROOTS_PATH, "rb");
    if (f) {
        char *have = (char *)malloc(len + 1);
        if (have) {
            size_t n = fread(have, 1, len + 1, f);
            same = n == len && memcmp(have, CA_ROOTS_PEM, len) == 0;
            free(have);
        }
        fclose(f);
    }
    if (!same) {
        mkdir("sdmc:/3ds_google_maps", 0777);
        f = fopen(CA_ROOTS_PATH, "wb");
        if (f) {
            same = fwrite(CA_ROOTS_PEM, 1, len, f) == len;
            fclose(f);
        }
    }
    g_ca_ready = same;
    log_write("[NET] trusted roots %s\n", same ? "ready" : "NOT written, HTTPS unchecked");
}

void network_curl_tls(void *curl_handle) {
    CURL *curl = (CURL *)curl_handle;
    /* A console whose clock was never set sees every certificate as not yet
     * valid. Rather than lose maps and search, it goes unchecked, and says so. */
    bool clock_ok = time(NULL) > CLOCK_SANE_AFTER;
    if (g_ca_ready && clock_ok) {
        curl_easy_setopt(curl, CURLOPT_CAINFO, CA_ROOTS_PATH);
        /* A certificate folder built into curl (a Linux path) doesn't exist here. */
        curl_easy_setopt(curl, CURLOPT_CAPATH, NULL);
        curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 1L);
        curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 2L);
        return;
    }
    static bool warned;
    if (!warned) {
        warned = true;
        log_write("[NET] certificates NOT checked: %s\n",
                  clock_ok ? "no trusted roots on the SD card" : "the console's clock is wrong");
    }
    curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 0L);
    curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 0L);
}

static void net_curl_cleanup(void) {
    if (g_curl_ready) {
        curl_global_cleanup();
        g_curl_ready = false;
    }
    if (g_soc_buf) {
        socExit();
        free(g_soc_buf);
        g_soc_buf = NULL;
    }
}

/* Forward declarations for static helpers used by download_tile_with_curl */
static bool load_tile_from_disk(TileSource source, int tile_x, int tile_y, int zoom, u8** buffer, u32* size);
static void save_tile_to_disk(TileSource source, int tile_x, int tile_y, int zoom, const u8* buffer, u32 size);

/* Download any URL via libcurl — handles HTTPS, redirects, chunked, etc. */
static bool download_url_curl(const char *url, u8 **buffer, u32 *size) {
    if (!g_curl_ready) {
        net_curl_init();
        if (!g_curl_ready) return false;
    }

    CURL *curl = curl_easy_init();
    if (!curl) {
        log_write("[CURL] easy_init failed\n");
        return false;
    }

    struct curl_buf buf = { NULL, 0 };

    curl_easy_setopt(curl, CURLOPT_URL, url);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, curl_write_cb);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &buf);
    curl_easy_setopt(curl, CURLOPT_USERAGENT, APP_USER_AGENT);
    curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);
    curl_easy_setopt(curl, CURLOPT_MAXREDIRS, 5L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 15L);
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 10L);
    network_curl_tls(curl);
    curl_easy_setopt(curl, CURLOPT_BUFFERSIZE, 16384L);
    /* Route JSON compresses well. An empty string means whatever curl supports. */
    curl_easy_setopt(curl, CURLOPT_ACCEPT_ENCODING, "");

    log_write("[CURL] GET %s\n", url);
    CURLcode res = curl_easy_perform(curl);

    if (res != CURLE_OK) {
        log_write("[CURL] failed: %s\n", curl_easy_strerror(res));
        free(buf.data);
        curl_easy_cleanup(curl);
        return false;
    }

    long http_code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);
    log_write("[CURL] status=%ld bytes=%lu\n", http_code, (unsigned long)buf.size);

    curl_easy_cleanup(curl);

    if (http_code != 200 || !buf.data || buf.size == 0) {
        free(buf.data);
        return false;
    }

    *buffer = buf.data;
    *size = buf.size;
    return true;
}

/* -------------------------------------------------------------------------
 * Persistent-handle API for background download worker threads.
 *
 * Creating a new curl handle per tile means a full TLS handshake on every
 * request (~300-500 ms on 3DS).  Reusing the same handle across requests
 * lets libcurl keep the connection alive so only the *first* tile per thread
 * pays the handshake cost.  Subsequent tiles on the same connection take only
 * the actual transfer time (typically 100-300 ms instead of 3-5 s).
 * ------------------------------------------------------------------------- */
void *network_alloc_tile_curl(void) {
    if (!g_curl_ready) {
        net_curl_init();
        if (!g_curl_ready) return NULL;
    }

    CURL *curl = curl_easy_init();
    if (!curl) {
        log_write("[NET] network_alloc_tile_curl: curl_easy_init failed\n");
        return NULL;
    }

    /* Set options that do not change between tile requests */
    curl_easy_setopt(curl, CURLOPT_USERAGENT,      APP_USER_AGENT);
    curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION,  1L);
    curl_easy_setopt(curl, CURLOPT_MAXREDIRS,        5L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT,         15L);
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT,  10L);
    network_curl_tls(curl);
    curl_easy_setopt(curl, CURLOPT_BUFFERSIZE,    16384L);
    /* Keep the TCP connection alive between requests */
    curl_easy_setopt(curl, CURLOPT_TCP_KEEPALIVE,    1L);
    curl_easy_setopt(curl, CURLOPT_TCP_KEEPIDLE,    30L);
    curl_easy_setopt(curl, CURLOPT_TCP_KEEPINTVL,   10L);
    curl_easy_setopt(curl, CURLOPT_FORBID_REUSE,     0L);

    log_write("[NET] allocated persistent curl handle %p\n", (void *)curl);
    return (void *)curl;
}

void network_free_tile_curl(void *curl_handle) {
    if (curl_handle) {
        log_write("[NET] freeing persistent curl handle %p\n", curl_handle);
        curl_easy_cleanup((CURL *)curl_handle);
    }
}

bool download_tile_with_curl(TileSource source, int tile_x, int tile_y, int zoom, void *curl_handle,
                             u8 **buffer, u32 *size) {
    if (!network_initialized) return false;

    /* 1) Offline tile pack first: the lookup is in RAM and one read is enough,
     *    while the loose cache costs a directory walk even when it misses. */
    {
        (void)source;
        TilePack *pack = &g_tilepack_street;
        size_t tp_size = 0;
        u8 *tp_buf = tilepack_read_tile(pack, zoom, tile_x, tile_y, &tp_size);
        if (tp_buf) {
            *buffer = tp_buf;
            *size   = (u32)tp_size;
            last_tile_cache_hit  = true;
            last_tile_download_ms = 0;
            last_tile_size_bytes  = (u32)tp_size;
            return true;
        }
    }

    /* 2) SD card tile cache — no network */
    if (load_tile_from_disk(source, tile_x, tile_y, zoom, buffer, size)) {
        last_tile_cache_hit  = true;
        last_tile_download_ms = 0;
        last_tile_size_bytes  = *size;
        return true;
    }

    /* Everything below needs WiFi. Without it the map runs on the offline data. */
    if (!g_wifi_up) return false;

    /* 3) Build the tile URL */
    char url[512];
    build_tile_url(source, tile_x, tile_y, zoom, url, sizeof(url));

    last_tile_cache_hit = false;
    u64 t0 = osGetTime();
    bool ok = false;

    /* 4a) Use the persistent handle to reuse the connection */
    if (curl_handle) {
        CURL *curl = (CURL *)curl_handle;
        struct curl_buf buf = { NULL, 0 };

        curl_easy_setopt(curl, CURLOPT_URL,           url);
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, curl_write_cb);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA,     &buf);

        log_trace("[CURL-P] GET %s\n", url);
        CURLcode res = curl_easy_perform(curl);

        if (res == CURLE_OK) {
            long http_code = 0;
            curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);
            log_trace("[CURL-P] status=%ld bytes=%lu\n", http_code, (unsigned long)buf.size);
            if (http_code == 200 && buf.data && buf.size > 0) {
                *buffer = buf.data;
                *size   = buf.size;
                ok = true;
                buf.data = NULL;  /* ownership transferred */
            }
        } else {
            log_write("[CURL-P] failed: %s\n", curl_easy_strerror(res));
        }
        if (buf.data) free(buf.data);

    /* 4b) No persistent handle — fall back to the per-request path */
    } else {
        ok = download_url(url, buffer, size);
    }

    u64 t1 = osGetTime();
    last_tile_download_ms = (u32)(t1 - t0);
    last_tile_size_bytes  = ok ? *size : 0;

    if (ok) {
        save_tile_to_disk(source, tile_x, tile_y, zoom, *buffer, *size);
    }
    return ok;
}

bool network_has_proxy(void) {
    return proxy_enabled && g_proxy_base_url[0] != '\0';
}

bool network_proxy_available(void) {
    return g_proxy_base_url[0] != '\0';
}

void network_set_proxy_base_url(const char* url) {
    if (!url) { g_proxy_base_url[0] = '\0'; return; }
    snprintf(g_proxy_base_url, sizeof(g_proxy_base_url), "%s", url);
    // Trim trailing slash
    size_t len = strlen(g_proxy_base_url);
    while (len > 0 && g_proxy_base_url[len - 1] == '/') {
        g_proxy_base_url[--len] = '\0';
    }
}

const char* network_get_proxy_base_url(void) {
    return g_proxy_base_url;
}

bool network_get_proxy_enabled(void) {
    return proxy_enabled && network_proxy_available();
}

void network_set_proxy_enabled(bool enabled) {
    proxy_enabled = enabled && network_proxy_available();
}

TileSource network_get_tile_source(void) {
    return tile_source;
}

void network_set_tile_source(TileSource source) {
    (void)source;
    tile_source = TILE_SOURCE_STREET;
}

const char* network_get_tile_source_name(void) {
    return "Street";
}

bool network_tile_requests_use_proxy(void) {
    return network_get_proxy_enabled();
}

const char* network_get_effective_tile_backend_name(void) {
    return network_tile_requests_use_proxy() ? "Proxy" : "Direct";
}

void network_set_disk_cache_enabled(bool enabled) {
    disk_cache_enabled = enabled;
}

bool network_get_disk_cache_enabled(void) {
    return disk_cache_enabled;
}

u32 network_get_last_tile_download_ms(void) {
    return last_tile_download_ms;
}

u32 network_get_last_tile_size_bytes(void) {
    return last_tile_size_bytes;
}

bool network_get_last_tile_was_cache_hit(void) {
    return last_tile_cache_hit;
}

#define TILE_CACHE_ROOT "sdmc:/3ds_google_maps/tiles"

static int remove_tree(const char* path) {
    DIR* dir = opendir(path);
    if (!dir) {
        // If it doesn't exist, treat as already cleared.
        if (errno == ENOENT) return 0;
        return -1;
    }

    struct dirent* ent;
    while ((ent = readdir(dir)) != NULL) {
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) continue;

        char child[512];
        snprintf(child, sizeof(child), "%s/%s", path, ent->d_name);

        struct stat st;
        if (stat(child, &st) == 0 && S_ISDIR(st.st_mode)) {
            (void)remove_tree(child);
            (void)rmdir(child);
        } else {
            (void)unlink(child);
        }
    }

    closedir(dir);
    (void)rmdir(path);
    return 0;
}

bool network_clear_disk_tile_cache(void) {
    // Remove the entire cache directory; it will be recreated lazily on next save.
    int rc = remove_tree(TILE_CACHE_ROOT);
    tile_cache_dirs_ready = false;
    return rc == 0;
}

static void ensure_dir(const char* path) {
    if (!path || !path[0]) return;

    int rc = mkdir(path, 0777);
    if (rc == 0) return;
    if (errno == EEXIST) return;
}

static void build_tile_cache_path(TileSource source, int tile_x, int tile_y, int zoom, char* out_path, size_t out_size) {
    (void)source;
    const char* source_dir = "street";
    // sdmc:/3ds_google_maps/tiles/<source>/<z>/<x>/<y>.png
    snprintf(out_path, out_size, TILE_CACHE_ROOT "/%s/%d/%d/%d.png", source_dir, zoom, tile_x, tile_y);
}

static bool load_tile_from_disk(TileSource source, int tile_x, int tile_y, int zoom, u8** buffer, u32* size) {
    if (!buffer || !size) return false;
    if (!disk_cache_enabled) return false;

    char path[256];
    build_tile_cache_path(source, tile_x, tile_y, zoom, path, sizeof(path));

    FILE* f = fopen(path, "rb");
    if (!f) return false;

    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return false;
    }
    long file_size = ftell(f);
    if (file_size <= 0 || file_size > (1024 * 1024)) { // sanity cap at 1MB
        fclose(f);
        return false;
    }
    rewind(f);

    u8* buf = (u8*)malloc((size_t)file_size);
    if (!buf) {
        fclose(f);
        return false;
    }

    size_t read = fread(buf, 1, (size_t)file_size, f);
    fclose(f);
    if (read != (size_t)file_size) {
        free(buf);
        return false;
    }

    *buffer = buf;
    *size = (u32)file_size;
    return true;
}

static void save_tile_to_disk(TileSource source, int tile_x, int tile_y, int zoom, const u8* buffer, u32 size) {
    if (!buffer || size == 0) return;
    if (!disk_cache_enabled) return;

    // Skip disk work if the file already exists.
    char path[256];
    build_tile_cache_path(source, tile_x, tile_y, zoom, path, sizeof(path));
    FILE* existing = fopen(path, "rb");
    if (existing) {
        fclose(existing);
        return;
    }

    // Try writing immediately; if it fails because dirs don't exist, create them once and retry.
    FILE* f = fopen(path, "wb");
    if (!f) {
        // Ensure base directories exist only once.
        if (!tile_cache_dirs_ready) {
            ensure_dir("sdmc:/3ds_google_maps");
            ensure_dir("sdmc:/3ds_google_maps/tiles");
            tile_cache_dirs_ready = true;
        }

        char source_dir[96];
        snprintf(source_dir, sizeof(source_dir), TILE_CACHE_ROOT "/%s", "street");
        ensure_dir(source_dir);

        // Ensure directories exist: sdmc:/3ds_google_maps/tiles/<z>/<x>/
        char z_dir[128];
        snprintf(z_dir, sizeof(z_dir), "%s/%d", source_dir, zoom);
        ensure_dir(z_dir);

        char zx_dir[160];
        snprintf(zx_dir, sizeof(zx_dir), "%s/%d/%d", source_dir, zoom, tile_x);
        ensure_dir(zx_dir);

        f = fopen(path, "wb");
        if (!f) return;
    }

    // Use a larger stdio buffer to reduce SD write overhead. This runs on both
    // worker threads at once, so the buffer can't be static.
    char file_buf[8 * 1024];
    setvbuf(f, file_buf, _IOFBF, sizeof(file_buf));
    fwrite(buffer, 1, (size_t)size, f);
    fclose(f);
}

bool network_init(void) {
    if (network_initialized) return true;
    
    // Initialize AC (wireless) service
    Result ret = acInit();
    if (R_FAILED(ret)) {
        log_write("[NET] acInit failed: 0x%08lX\n", ret);
    }

    // Give WiFi a moment to come up, but don't insist on it: offline tile packs
    // and the SD cache work without it, and it can connect later.
    for (int i = 0; i < WIFI_STARTUP_WAIT_SECONDS && !g_wifi_up; i++) {
        u32 wifi_status = 0;
        ret = ACU_GetWifiStatus(&wifi_status);
        if (R_SUCCEEDED(ret) && wifi_status) {
            g_wifi_up = true;
            break;
        }
        svcSleepThread(1000000000LL); // Sleep for 1 second
    }
    log_write("[NET] WiFi %s at startup\n", g_wifi_up ? "up" : "down");

    // Initialise libcurl + mbedTLS for HTTPS downloads.
    net_curl_init();
    log_write("[NET] curl client init %s\n", g_curl_ready ? "OK" : "FAILED");

    // Load proxy URL from config file if present.
    // File format: one line containing the proxy base URL, e.g. http://192.168.1.118:8080
    {
        FILE* cfg = fopen("sdmc:/3ds_google_maps/proxy.cfg", "r");
        if (cfg) {
            char line[256] = {0};
            if (fgets(line, sizeof(line), cfg)) {
                // Trim trailing whitespace / newlines
                size_t len = strlen(line);
                while (len > 0 && (line[len-1] == '\n' || line[len-1] == '\r' ||
                                   line[len-1] == ' '  || line[len-1] == '\t')) {
                    line[--len] = '\0';
                }
                if (len > 0) {
                    network_set_proxy_base_url(line);
                    proxy_enabled = true;
                    log_write("[NET] proxy.cfg loaded: %s\n", g_proxy_base_url);
                    printf("Proxy configured: %s\n", g_proxy_base_url);
                }
            }
            fclose(cfg);
        }
    }

    /* Load offline tile packs if present on the SD card.
     * These are single binary files filled by Download region (see include/tilepack.h)
     * and are MUCH faster to transfer than thousands of individual tiles. */
    if (!g_tilepacks_loaded) {
        memset(&g_tilepack_street, 0, sizeof(g_tilepack_street));
        tilepack_open(&g_tilepack_street, TILE_CACHE_ROOT "/street.tilepack");
        g_tilepacks_loaded = true;
    }

    network_initialized = true;
    return true;
}

void network_cleanup(void) {
    if (!network_initialized) return;

    tilepack_close(&g_tilepack_street);
    g_tilepacks_loaded = false;

    net_curl_cleanup();
    acExit();
    network_initialized = false;
}

bool download_url(const char* url, u8** buffer, u32* size) {
    if (!network_initialized || !url || !buffer || !size) {
        return false;
    }

    // Route everything through libcurl + mbedTLS when it is available.
    // libctru's httpc SSL sysmodule only supports TLS 1.0 with old cipher
    // suites that modern servers reject (error 0xD8A0A03C). libcurl with
    // mbedTLS handles TLS 1.2 correctly, and has real timeouts for plain HTTP.
    if (strncmp(url, "https://", 8) == 0 || g_curl_ready) {
        return download_url_curl(url, buffer, size);
    }

    Result ret;
    httpcContext context;
    u32 statuscode = 0;
    u32 contentsize = 0, readsize = 0, downloaded_size = 0;
    u8 *buf = NULL, *lastbuf = NULL;

    // Work with a local copy of the URL so we can follow redirects.
    char cur_url[512];
    snprintf(cur_url, sizeof(cur_url), "%s", url);
    log_write("[DL] start url=%s\n", cur_url);

    int redirects = 0;
    while (redirects <= 3) {
        log_write("[DL] httpcOpenContext url=%s\n", cur_url);
        ret = httpcOpenContext(&context, HTTPC_METHOD_GET, cur_url, 0);
        if (R_FAILED(ret)) {
            log_write("[DL] httpcOpenContext FAILED ret=0x%08lX\n", ret);
            return false;
        }

        httpcSetSSLOpt(&context, SSLCOPT_DisableVerify);

        ret = httpcAddRequestHeaderField(&context, "User-Agent",
                                        APP_USER_AGENT);
        if (R_FAILED(ret)) { httpcCloseContext(&context); return false; }

        ret = httpcBeginRequest(&context);
        if (R_FAILED(ret)) {
            log_write("[DL] httpcBeginRequest FAILED ret=0x%08lX\n", ret);
            httpcCloseContext(&context); return false;
        }
        log_write("[DL] httpcBeginRequest OK, getting status...\n");

        ret = httpcGetResponseStatusCode(&context, &statuscode);
        if (R_FAILED(ret)) {
            log_write("[DL] httpcGetResponseStatusCode FAILED ret=0x%08lX\n", ret);
            httpcCloseContext(&context); return false;
        }
        log_write("[DL] HTTP status=%lu url=%s\n", statuscode, cur_url);

        if (statuscode == 301 || statuscode == 302 || statuscode == 303) {
            char location[512];
            ret = httpcGetResponseHeader(&context, "Location", location, sizeof(location));
            httpcCloseContext(&context);
            if (R_FAILED(ret) || location[0] == '\0') {
                log_write("[DL] redirect but no Location header, ret=0x%08lX\n", ret);
                return false;
            }
            log_write("[DL] redirect %d -> %s\n", redirects, location);
            snprintf(cur_url, sizeof(cur_url), "%s", location);
            redirects++;
            continue;
        }
        break;
    }

    if (statuscode != 200) {
        log_write("[DL] non-200 status=%lu, aborting\n", statuscode);
        httpcCloseContext(&context);
        return false;
    }

    // Get content length (may be 0 if not provided)
    ret = httpcGetDownloadSizeState(&context, NULL, &contentsize);
    if (R_FAILED(ret)) {
        httpcCloseContext(&context);
        return false;
    }

    // Start with a single page buffer
    buf = (u8*)malloc(0x1000);
    if (!buf) {
        httpcCloseContext(&context);
        return false;
    }

    // Download data in chunks with a 15-second wall-clock timeout.
    // httpc has no built-in connect/read timeout on 3DS hardware, so a
    // stalled remote server would block the download thread forever.
    u64 dl_start = osGetTime();
    do {
        if (osGetTime() - dl_start > 15000) {
            free(buf);
            httpcCloseContext(&context);
            return false;
        }
        ret = httpcDownloadData(&context, buf + downloaded_size, 0x1000, &readsize);
        downloaded_size += readsize;

        if (ret == (s32)HTTPC_RESULTCODE_DOWNLOADPENDING) {
            lastbuf = buf;
            buf = (u8*)realloc(buf, downloaded_size + 0x1000);
            if (!buf) {
                free(lastbuf);
                httpcCloseContext(&context);
                return false;
            }
        }
    } while (ret == (s32)HTTPC_RESULTCODE_DOWNLOADPENDING);

    if (R_FAILED(ret)) {
        log_write("[DL] download loop FAILED ret=0x%08lX downloaded=%lu\n", ret, downloaded_size);
        free(buf);
        httpcCloseContext(&context);
        return false;
    }
    log_write("[DL] download complete bytes=%lu url=%s\n", downloaded_size, cur_url);

    // Resize buffer to final size
    if (downloaded_size > 0) {
        lastbuf = buf;
        buf = (u8*)realloc(buf, downloaded_size);
        if (!buf) {
            buf = lastbuf;
        }
    }

    *buffer = buf;
    *size = downloaded_size;
    httpcCloseContext(&context);

    return true;
}

// Main thread only. Cached because this is called every frame.
bool is_connected(void) {
    if (!network_initialized) return false;

    u64 now = osGetTime();
    if (now - g_wifi_checked_ms >= WIFI_POLL_INTERVAL_MS) {
        u32 wifi_status = 0;
        Result ret = ACU_GetWifiStatus(&wifi_status);
        g_wifi_up = R_SUCCEEDED(ret) && wifi_status;
        g_wifi_checked_ms = now;
    }
    return g_wifi_up;
}

bool network_prefetch_allowed(void) {
    /* OSM's tile policy forbids bulk and ahead-of-view downloads; only the user's own
     * proxy may be prefetched from. */
    return network_get_proxy_enabled();
}

void build_tile_url(TileSource source, int tile_x, int tile_y, int zoom, char* url, size_t url_size) {
    (void)source;
    if (network_get_proxy_enabled()) {
        snprintf(url, url_size,
                 "%s/%d/%d/%d.png",
                 g_proxy_base_url, zoom, tile_x, tile_y);
    } else {
        // Direct OSM raster tile URL. This keeps the core map usable without a proxy.
        snprintf(url, url_size,
                 TILE_BASE_URL "/%d/%d/%d.png",
                 zoom, tile_x, tile_y);
    }
}
