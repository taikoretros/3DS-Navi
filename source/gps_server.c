/*
 * gps_server.c  —  HTTPS GPS bridge for Nintendo 3DS
 *
 * Architecture overview:
 *   - gps_server_start() creates an mbedTLS ssl_config with this console's
 *     own self-signed certificate (made on first use, kept on the SD card),
 *     opens a TCP listen socket on port 8443, and spawns a single thread.
 *     Requests must carry the pairing code from the QR link (?k=...).
 *
 *   - The thread loops doing a non-blocking accept() (50 ms sleep when
 *     nothing arrives).  For each accepted connection it does a TLS
 *     handshake (~200-500 ms on O3DS, <200 ms on N3DS), then serves requests
 *     until the client goes quiet:
 *       GET  /  or  /gps   →  serve the GPS capture HTML page
 *       POST /location      →  parse the JSON fix, call gps_offer_fix()
 *       POST /page/hidden   →  the page was closed, hidden or the phone locked
 *       POST /page/visible  →  the page came back
 *     Connections stay open between fixes. The expensive part of TLS is the
 *     RSA signature in the handshake, and paying that once a second would keep
 *     a core busy and put a large, variable delay on every fix.
 *
 *   - All socket reads have a timeout. The server handles one connection at a
 *     time, and browsers open speculative connections they never use, so a
 *     read with no timeout could hang the thread, and app exit with it.
 *
 *   - gps_server_stop() signals the thread via a flag, joins it, then closes
 *     the listen socket.
 *
 * Thread safety:
 *   gps_offer_fix() and gps_note_page() in gps.c take a LightLock around the
 *   shared state.
 *
 * SOC:
 *   network.c owns the SOC service. A second socInit fails and socExit is not
 *   reference counted, so this file must call neither.
 */

#include "gps_server.h"
#include "gps.h"
#include "logging.h"

#include <mbedtls/ssl.h>
#include <mbedtls/entropy.h>
#include <mbedtls/ctr_drbg.h>
#include <mbedtls/x509_crt.h>
#include <mbedtls/pk.h>
#include <mbedtls/ecp.h>
#include <mbedtls/bignum.h>
#include <mbedtls/platform_util.h>
#include <mbedtls/error.h>

#include <3ds.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/select.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

/* =========================================================================
 * HTML page served to the phone browser
 * ========================================================================= */

#ifdef __PSP__
#define DEVICE_NAME "PSP"
#else
#define DEVICE_NAME "3DS"
#endif

static const char GPS_PAGE[] =
    "<!DOCTYPE html><html><head>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>" DEVICE_NAME " GPS</title>"
    "<style>"
    "body{font-family:sans-serif;padding:20px;background:#1a1a2e;color:#eee;max-width:480px}"
    "h2{color:#7ec8e3;margin-top:0}"
    ".box{padding:12px;background:#16213e;border-radius:8px;margin:10px 0;font-size:.9em;line-height:1.6}"
    ".ok{color:#6fcf97}.err{color:#eb5757}"
    "</style></head><body>"
    "<h2>" DEVICE_NAME " GPS Bridge</h2>"
    "<div class='box' id='s'>Requesting location permission...</div>"
    "<div class='box'>Keep this page open with the screen on.<br>"
    "Phone browsers stop location updates when the screen locks or the tab "
    "is hidden. This page asks the phone to stay awake while it is visible.</div>"
    "<div class='box'>For GPS during calls or with the phone locked, use the "
    "GPS2IP app instead. The " DEVICE_NAME " finds it by itself.</div>"
    "<script>\n"
    "var n=0,busy=false,next=null,fails=0,wake=null,shown='visible',bad=false;\n"
    /* The pairing code from the QR link goes with every request. The server
     * turns away positions without it. */
    "var m=location.search.match(/[?&]k=([a-z0-9]+)/),q=m?'?k='+m[1]:'';\n"
    /* Only the newest fix is worth sending. One request at a time, so a slow
     * 3DS never builds up a queue of old positions. */
    "function post(){\n"
    "  if(busy||!next||bad)return;\n"
    "  busy=true;var b=next;next=null;\n"
    "  fetch('/location'+q,{method:'POST',\n"
    "    headers:{'Content-Type':'application/json'},body:b})\n"
    "  .then(function(r){fails=0;if(r.status==403)wrong();})\n"
    "  .catch(function(){fails++;})\n"
    "  .then(function(){busy=false;post();});\n"
    "}\n"
    "function wrong(){\n"
    "  bad=true;document.getElementById('s').innerHTML=\n"
    "    '<span class=\\'err\\'>This link is out of date. Scan the QR code on the " DEVICE_NAME " again.</span>';}\n"
    "function send(p){\n"
    "  if(bad)return;\n"
    "  var c=p.coords;n++;\n"
    "  next=JSON.stringify({lat:c.latitude,lon:c.longitude,acc:c.accuracy,\n"
    "    spd:c.speed,hdg:c.heading,alt:c.altitude});\n"
    "  post();\n"
    "  document.getElementById('s').innerHTML=\n"
    "    '<span class=\\'ok\\'>Fix #'+n+'</span><br>'\n"
    "    +c.latitude.toFixed(6)+', '+c.longitude.toFixed(6)\n"
    "    +'<br><small>\\xb1'+Math.round(c.accuracy)+'m accuracy'\n"
    "    +(c.speed!=null?', '+(c.speed*3.6).toFixed(1)+' km/h':'')+'</small>'\n"
    "    +(fails>2?'<br><span class=\\'err\\'>" DEVICE_NAME " not answering, retrying</span>':'');\n"
    "}\n"
    "function onerr(e){\n"
    "  document.getElementById('s').innerHTML=\n"
    "    '<span class=\\'err\\'>GPS error: '+e.message+'</span>';}\n"
    "function lock(){\n"
    "  if(navigator.wakeLock)navigator.wakeLock.request('screen')\n"
    "    .then(function(l){wake=l;}).catch(function(){});\n"
    "}\n"
    /* Location stops the moment the page is hidden, so say so while there's
     * still a chance. Otherwise all the 3DS sees is silence. */
    "function tell(s){\n"
    "  if(s===shown)return;\n"
    "  shown=s;\n"
    "  if(navigator.sendBeacon)navigator.sendBeacon('/page/'+s+q);\n"
    "}\n"
    "document.addEventListener('visibilitychange',function(){\n"
    "  if(document.visibilityState==='visible'){lock();tell('visible');}\n"
    "  else tell('hidden');});\n"
    "window.addEventListener('pagehide',function(){tell('hidden');});\n"
    "lock();\n"
    "if(navigator.geolocation){\n"
    "  navigator.geolocation.watchPosition(send,onerr,\n"
    "    {enableHighAccuracy:true,maximumAge:0,timeout:15000});\n"
    "}else{\n"
    "  document.getElementById('s').textContent='Geolocation not supported';}\n"
    "</script></body></html>\n";

/* =========================================================================
 * Module state
 * ========================================================================= */

#define SVR_STACK_SIZE  (128 * 1024)   /* 128 KB – generous for TLS ops      */
#define SVR_THREAD_PRIO  0x35          /* lower priority than main UI (0x30) */
#define HDR_BUF_SIZE     2048          /* max HTTP request header size       */
#define MAX_BODY_SIZE    256           /* largest POST body we accept        */
#define SVR_IDLE_TIMEOUT_MS 5000       /* drop a silent connection           */
#define SVR_YIELD_AFTER_MS  1000       /* ...sooner if another client waits  */
#define SVR_POLL_SLICE_US   200000     /* how often to check the stop flag   */
#define PAIR_CODE_LEN       8          /* characters in the pairing code     */

static mbedtls_ssl_config       s_ssl_conf;
static mbedtls_x509_crt         s_cert;
static mbedtls_pk_context        s_pkey;
static mbedtls_entropy_context   s_entropy;
static mbedtls_ctr_drbg_context  s_ctr_drbg;
static bool                      s_ssl_ready     = false;
static int                       s_listen_fd     = -1;
static Thread                    s_thread        = NULL;
static volatile bool             s_thread_alive  = false;
static volatile bool             s_stop_flag     = false;
static char                      s_local_ip[32]  = {0};
static int                       s_port          = 0;
static volatile unsigned int     s_fix_count     = 0;
static char                      s_code[PAIR_CODE_LEN + 1] = {0};

/* =========================================================================
 * This device's key, certificate and pairing code
 *
 * Each console makes its own P-256 key and self-signed certificate the first
 * time the server starts, and keeps them on the SD card, so no two consoles share
 * a key. The pairing code goes in the QR link; requests without it are turned
 * away, so another device on the same Wi-Fi can't feed in positions.
 * ========================================================================= */

#define IDENTITY_KEY_PATH  "sdmc:/3ds_google_maps/phone_link_key.der"
#define IDENTITY_CERT_PATH "sdmc:/3ds_google_maps/phone_link_cert.der"
#define IDENTITY_CODE_PATH "sdmc:/3ds_google_maps/phone_link_code.txt"
#define IDENTITY_MAX_DER   1024

static const char PAIR_CODE_CHARS[] = "abcdefghjkmnpqrstuvwxyz23456789";

static int read_small_file(const char *path, unsigned char *buf, int max)
{
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    int n = (int)fread(buf, 1, (size_t)max, f);
    bool more = fgetc(f) != EOF;
    fclose(f);
    return (n <= 0 || more) ? -1 : n;
}

static void write_small_file(const char *path, const unsigned char *buf, int len)
{
    FILE *f = fopen(path, "wb");
    if (!f) {
        log_write("[GPS-SVR] can't save %s\n", path);
        return;
    }
    if (fwrite(buf, 1, (size_t)len, f) != (size_t)len)
        log_write("[GPS-SVR] short write to %s\n", path);
    fclose(f);
}

static bool code_is_valid(const char *code)
{
    if (strlen(code) != PAIR_CODE_LEN) return false;
    for (int i = 0; i < PAIR_CODE_LEN; i++)
        if (!strchr(PAIR_CODE_CHARS, code[i])) return false;
    return true;
}

static bool load_code(void)
{
    unsigned char buf[PAIR_CODE_LEN + 4];
    int n = read_small_file(IDENTITY_CODE_PATH, buf, (int)sizeof(buf) - 1);
    if (n < PAIR_CODE_LEN) return false;
    memcpy(s_code, buf, PAIR_CODE_LEN);
    s_code[PAIR_CODE_LEN] = '\0';
    return code_is_valid(s_code);
}

static bool make_code(void)
{
    unsigned char rnd[PAIR_CODE_LEN];
    if (mbedtls_ctr_drbg_random(&s_ctr_drbg, rnd, sizeof(rnd)) != 0) return false;
    const int nchars = (int)sizeof(PAIR_CODE_CHARS) - 1;
    for (int i = 0; i < PAIR_CODE_LEN; i++)
        s_code[i] = PAIR_CODE_CHARS[rnd[i] % nchars];
    s_code[PAIR_CODE_LEN] = '\0';
    write_small_file(IDENTITY_CODE_PATH, (const unsigned char *)s_code, PAIR_CODE_LEN);
    return true;
}

/* The saved key and certificate, if both are there and belong together. */
static bool load_identity(void)
{
    unsigned char buf[IDENTITY_MAX_DER];
    int n = read_small_file(IDENTITY_KEY_PATH, buf, (int)sizeof(buf));
    if (n <= 0 || mbedtls_pk_parse_key(&s_pkey, buf, (size_t)n, NULL, 0) != 0)
        return false;
    n = read_small_file(IDENTITY_CERT_PATH, buf, (int)sizeof(buf));
    if (n <= 0 || mbedtls_x509_crt_parse_der(&s_cert, buf, (size_t)n) != 0)
        return false;
    return mbedtls_pk_check_pair(&s_cert.pk, &s_pkey) == 0;
}

static bool make_identity(void)
{
    int ret = mbedtls_pk_setup(&s_pkey, mbedtls_pk_info_from_type(MBEDTLS_PK_ECKEY));
    if (ret == 0)
        ret = mbedtls_ecp_gen_key(MBEDTLS_ECP_DP_SECP256R1, mbedtls_pk_ec(s_pkey),
                                  mbedtls_ctr_drbg_random, &s_ctr_drbg);
    if (ret != 0) {
        log_write("[GPS-SVR] key generation failed: -0x%04X\n", (unsigned)-ret);
        return false;
    }

    mbedtls_x509write_cert crt;
    mbedtls_mpi serial;
    mbedtls_x509write_crt_init(&crt);
    mbedtls_mpi_init(&serial);

    unsigned char buf[IDENTITY_MAX_DER];
    int len = -1;
    const char *name = "CN=" DEVICE_NAME " Navi phone link,O=" DEVICE_NAME " Navi";
    ret = mbedtls_mpi_fill_random(&serial, 16, mbedtls_ctr_drbg_random, &s_ctr_drbg);
    if (ret == 0) ret = mbedtls_mpi_set_bit(&serial, 127, 0); /* keep it positive */
    if (ret == 0) {
        mbedtls_x509write_crt_set_version(&crt, MBEDTLS_X509_CRT_VERSION_3);
        mbedtls_x509write_crt_set_md_alg(&crt, MBEDTLS_MD_SHA256);
        mbedtls_x509write_crt_set_subject_key(&crt, &s_pkey);
        mbedtls_x509write_crt_set_issuer_key(&crt, &s_pkey);
        ret = mbedtls_x509write_crt_set_subject_name(&crt, name);
    }
    if (ret == 0) ret = mbedtls_x509write_crt_set_issuer_name(&crt, name);
    if (ret == 0) ret = mbedtls_x509write_crt_set_serial(&crt, &serial);
    if (ret == 0) ret = mbedtls_x509write_crt_set_validity(&crt, "20260101000000", "20491231235959");
    if (ret == 0) ret = mbedtls_x509write_crt_set_basic_constraints(&crt, 0, -1);
    if (ret == 0) {
        len = mbedtls_x509write_crt_der(&crt, buf, sizeof(buf),
                                        mbedtls_ctr_drbg_random, &s_ctr_drbg);
        if (len <= 0) ret = len ? len : -1;
    }
    mbedtls_x509write_crt_free(&crt);
    mbedtls_mpi_free(&serial);

    /* The writer fills the buffer from the end. */
    if (ret == 0)
        ret = mbedtls_x509_crt_parse_der(&s_cert, buf + sizeof(buf) - len, (size_t)len);
    if (ret != 0) {
        log_write("[GPS-SVR] certificate failed: -0x%04X\n", (unsigned)-ret);
        return false;
    }
    write_small_file(IDENTITY_CERT_PATH, buf + sizeof(buf) - len, len);

    len = mbedtls_pk_write_key_der(&s_pkey, buf, sizeof(buf));
    if (len > 0) write_small_file(IDENTITY_KEY_PATH, buf + sizeof(buf) - len, len);
    mbedtls_platform_zeroize(buf, sizeof(buf));
    log_write("[GPS-SVR] made a new key and certificate for this console\n");
    return true;
}

/* True when the request line's target carries ?k=<this console's code>. */
static bool has_pair_code(const char *hdr)
{
    const char *target = strchr(hdr, ' ');
    if (!target) return false;
    target++;
    const char *end = strchr(target, ' ');
    if (!end) return false;
    for (const char *p = target; p + 2 < end; p++) {
        if ((*p == '?' || *p == '&') && p[1] == 'k' && p[2] == '=') {
            const char *v = p + 3;
            size_t vlen = 0;
            while (v + vlen < end && v[vlen] != '&') vlen++;
            return vlen == PAIR_CODE_LEN && s_code[0] &&
                   memcmp(v, s_code, PAIR_CODE_LEN) == 0;
        }
    }
    return false;
}

/* =========================================================================
 * BSD socket send/recv callbacks for mbedTLS
 * ========================================================================= */

static int my_net_send(void *ctx, const unsigned char *buf, size_t len)
{
    int fd = *(int *)ctx;
    int ret = (int)send(fd, buf, len, 0);
    if (ret < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK)
            return MBEDTLS_ERR_SSL_WANT_WRITE;
        return -1;
    }
    return ret;
}

/*
 * Waits for data on the client socket. Gives up after timeout_ms, when the
 * server is stopping, or after SVR_YIELD_AFTER_MS of silence if another client
 * is waiting to connect, since only one connection is served at a time.
 */
static int my_net_recv_timeout(void *ctx, unsigned char *buf, size_t len, uint32_t timeout_ms)
{
    int fd = *(int *)ctx;
    u64 start = osGetTime();

    for (;;) {
        if (s_stop_flag) return MBEDTLS_ERR_SSL_TIMEOUT;

        int listen_fd = s_listen_fd;
        int max_fd = (listen_fd > fd) ? listen_fd : fd;
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(fd, &rfds);
        if (listen_fd >= 0) FD_SET(listen_fd, &rfds);

        struct timeval tv = { 0, SVR_POLL_SLICE_US };
        int ready = select(max_fd + 1, &rfds, NULL, NULL, &tv);
        if (ready < 0) return -1;

        if (ready > 0 && FD_ISSET(fd, &rfds)) {
            int ret = (int)recv(fd, buf, len, 0);
            if (ret < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                    return MBEDTLS_ERR_SSL_WANT_READ;
                return -1;
            }
            return ret;
        }

        u64 elapsed = osGetTime() - start;
        if (elapsed >= timeout_ms) return MBEDTLS_ERR_SSL_TIMEOUT;
        if (ready > 0 && elapsed >= SVR_YIELD_AFTER_MS) return MBEDTLS_ERR_SSL_TIMEOUT;
    }
}

/* =========================================================================
 * Internal helpers
 * ========================================================================= */

/* Write the entire string via mbedTLS — retries on WANT_WRITE. */
static bool ssl_send_all(mbedtls_ssl_context *ssl, const char *data, int len)
{
    int sent = 0;
    while (sent < len) {
        int n = mbedtls_ssl_write(ssl, (const unsigned char *)(data + sent), len - sent);
        if (n > 0) {
            sent += n;
        } else {
            if (n == MBEDTLS_ERR_SSL_WANT_WRITE) {
                svcSleepThread(1000000LL); /* 1 ms */
                continue;
            }
            return false;
        }
    }
    return true;
}

/*
 * Read HTTP headers byte-by-byte until "\r\n\r\n".
 * Returns total bytes in buf (including the terminal \r\n\r\n), or -1.
 */
static int read_headers(mbedtls_ssl_context *ssl, char *buf, int buf_size)
{
    int total = 0;
    while (total < buf_size - 1) {
        int n = mbedtls_ssl_read(ssl, (unsigned char *)(buf + total), 1);
        if (n <= 0) return -1;
        total++;
        buf[total] = '\0';
        if (total >= 4
            && buf[total - 4] == '\r' && buf[total - 3] == '\n'
            && buf[total - 2] == '\r' && buf[total - 1] == '\n')
            return total;
    }
    return -1; /* buffer full without finding end of headers */
}

/* Read exactly `len` bytes. Returns true on success. */
static bool read_exact(mbedtls_ssl_context *ssl, char *buf, int len)
{
    int got = 0;
    while (got < len) {
        int n = mbedtls_ssl_read(ssl, (unsigned char *)(buf + got), len - got);
        if (n <= 0) return false;
        got += n;
    }
    return true;
}

/* =========================================================================
 * Per-connection handler
 * ========================================================================= */

/* Responses are declared here so their lengths come from the compiler. Hand
 * counted lengths in the original code were short, which cut every one of these
 * off mid-header. */
#define RESP_NO_CONTENT \
    "HTTP/1.1 204 No Content\r\n" \
    "Cache-Control: no-store\r\n" \
    "Connection: keep-alive\r\n" \
    "\r\n"
#define RESP_BAD_REQUEST \
    "HTTP/1.1 400 Bad Request\r\n" \
    "Content-Length: 0\r\n" \
    "Connection: close\r\n" \
    "\r\n"
#define RESP_FORBIDDEN \
    "HTTP/1.1 403 Forbidden\r\n" \
    "Content-Length: 0\r\n" \
    "Connection: close\r\n" \
    "\r\n"
#define RESP_NOT_FOUND \
    "HTTP/1.1 404 Not Found\r\n" \
    "Content-Length: 0\r\n" \
    "Connection: keep-alive\r\n" \
    "\r\n"
#define RESP_OPTIONS \
    "HTTP/1.1 204 No Content\r\n" \
    "Access-Control-Allow-Origin: *\r\n" \
    "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n" \
    "Access-Control-Allow-Headers: Content-Type\r\n" \
    "Connection: keep-alive\r\n" \
    "\r\n"
#define SEND_CONST(ssl, text) ssl_send_all((ssl), (text), (int)sizeof(text) - 1)

/* Handles one request. Returns true if the connection can serve another. */
static bool handle_client(mbedtls_ssl_context *ssl)
{
    char hdr[HDR_BUF_SIZE];
    if (read_headers(ssl, hdr, sizeof(hdr)) < 0) return false;

    /* --- Identify request ------------------------------------------------ */
    bool want_page = strncmp(hdr, "GET / ",    6) == 0 ||
                     strncmp(hdr, "GET /?",    6) == 0 ||
                     strncmp(hdr, "GET /gps ", 9) == 0;
    bool want_loc  = strncmp(hdr, "POST /location", 14) == 0;
    bool page_hide = strncmp(hdr, "POST /page/hidden", 17) == 0;
    bool page_show = strncmp(hdr, "POST /page/visible", 18) == 0;
    bool is_opt    = strncmp(hdr, "OPTIONS ",  8) == 0;
    bool paired    = has_pair_code(hdr);

    /* Positions and page reports only count with this console's pairing code. */
    if ((want_loc || page_hide || page_show) && !paired) {
        SEND_CONST(ssl, RESP_FORBIDDEN);
        return false;
    }

    /* --- Serve GPS capture page ----------------------------------------- */
    if (want_page) {
        if (paired) gps_note_page(GPS_PAGE_OPENED);

        int  page_len = (int)strlen(GPS_PAGE);
        char resp[256];
        int  resp_len = snprintf(resp, sizeof(resp),
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/html; charset=utf-8\r\n"
            "Content-Length: %d\r\n"
            "Cache-Control: no-cache, no-store\r\n"
            "Connection: keep-alive\r\n"
            "\r\n",
            page_len);
        return ssl_send_all(ssl, resp, resp_len) &&
               ssl_send_all(ssl, GPS_PAGE, page_len);
    }

    /* --- Receive GPS fix ------------------------------------------------- */
    if (want_loc) {
        int body_len = gps_http_content_length(hdr);

        /* Without a usable length the stream can't be resynchronised. */
        if (body_len <= 0 || body_len >= MAX_BODY_SIZE) {
            SEND_CONST(ssl, RESP_BAD_REQUEST);
            return false;
        }

        char body[MAX_BODY_SIZE];
        if (!read_exact(ssl, body, body_len)) return false;
        body[body_len] = '\0';

        GpsFix fix;
        if (gps_parse_location_json(body, &fix)) {
            (void)gps_offer_fix(GPS_SRC_BROWSER, &fix);
            s_fix_count++;
        }
        return SEND_CONST(ssl, RESP_NO_CONTENT);
    }

    /* --- Page shown or hidden -------------------------------------------- */
    if (page_hide || page_show) {
        gps_note_page(page_hide ? GPS_PAGE_HIDDEN : GPS_PAGE_VISIBLE);

        /* A beacon has no body, but keep the stream in step if one turns up. */
        int body_len = gps_http_content_length(hdr);
        if (body_len >= MAX_BODY_SIZE) {
            SEND_CONST(ssl, RESP_BAD_REQUEST);
            return false;
        }
        if (body_len > 0) {
            char body[MAX_BODY_SIZE];
            if (!read_exact(ssl, body, body_len)) return false;
        }
        return SEND_CONST(ssl, RESP_NO_CONTENT);
    }

    /* --- CORS pre-flight (OPTIONS) --------------------------------------- */
    if (is_opt) {
        return SEND_CONST(ssl, RESP_OPTIONS);
    }

    /* --- Anything else → 404 -------------------------------------------- */
    return SEND_CONST(ssl, RESP_NOT_FOUND);
}

/* =========================================================================
 * Background server thread
 * ========================================================================= */

static void server_thread_func(void *arg)
{
    (void)arg;

    while (!s_stop_flag) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);

        int client_fd = accept(s_listen_fd,
                               (struct sockaddr *)&client_addr, &client_len);

        if (client_fd < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                /* Nothing ready yet — yield for 50 ms and try again */
                svcSleepThread(50000000LL);
                continue;
            }
            /* Any other error means the socket is finished. */
            break;
        }

        /*
         * Make the client socket blocking so mbedtls_ssl_read/write work
         * without WANT_READ loops in handle_client.
         */
        int cf = fcntl(client_fd, F_GETFL, 0);
        if (cf >= 0) fcntl(client_fd, F_SETFL, cf & ~O_NONBLOCK);

        /* TLS handshake -------------------------------------------------- */
        mbedtls_ssl_context ssl;
        mbedtls_ssl_init(&ssl);

        if (mbedtls_ssl_setup(&ssl, &s_ssl_conf) != 0) {
            mbedtls_ssl_free(&ssl);
            close(client_fd);
            continue;
        }
        mbedtls_ssl_set_bio(&ssl, &client_fd, my_net_send, NULL, my_net_recv_timeout);

        /*
         * mbedtls_ssl_handshake() may need to be retried if the underlying
         * socket signals WANT_READ / WANT_WRITE.  We retry up to 1000 times
         * with 10 ms pauses (10 seconds total max).
         *
         * On an O3DS (268 MHz ARM11) the RSA-2048 signature step takes
         * approximately 200-500 ms; on an N3DS (804 MHz) under 200 ms.
         * The phone typically waits patiently through the delay.
         */
        int hs_result;
        int retries = 0;
        do {
            hs_result = mbedtls_ssl_handshake(&ssl);
            if (hs_result == MBEDTLS_ERR_SSL_WANT_READ ||
                hs_result == MBEDTLS_ERR_SSL_WANT_WRITE) {
                svcSleepThread(10000000LL); /* 10 ms */
                if (++retries > 1000) break;
            }
        } while (hs_result == MBEDTLS_ERR_SSL_WANT_READ ||
                 hs_result == MBEDTLS_ERR_SSL_WANT_WRITE);

        if (hs_result != 0) {
            log_write("[GPS-SVR] handshake failed: -0x%04X\n", (unsigned)-hs_result);
        }

        if (hs_result == 0) {
            while (!s_stop_flag && handle_client(&ssl)) {
                /* keep serving this connection */
            }
        }

        mbedtls_ssl_close_notify(&ssl);
        mbedtls_ssl_free(&ssl);
        close(client_fd);
    }

    s_thread_alive = false;
}

/* =========================================================================
 * Public API
 * ========================================================================= */

bool gps_server_start(int port)
{
    log_write("[GPS-SVR] gps_server_start(port=%d) called\n", port);

    if (s_thread_alive) {
        log_write("[GPS-SVR] already running, returning true\n");
        return true;
    }

    /* The thread exits by itself if the listen socket fails, and that leaves it
     * and the TLS state to be cleaned up. */
    gps_server_stop();

    s_fix_count    = 0;
    s_port         = port;
    s_stop_flag    = false;
    s_local_ip[0]  = '\0';

    /* ---- Determine local WiFi IP --------------------------------------- */
    u32 raw_ip = (u32)gethostid(); /* network-byte-order IP */
    unsigned char *ip_b = (unsigned char *)&raw_ip;
    snprintf(s_local_ip, sizeof(s_local_ip),
             "%u.%u.%u.%u", ip_b[0], ip_b[1], ip_b[2], ip_b[3]);
    log_write("[GPS-SVR] local IP = %s\n", s_local_ip);

    /* ---- Build mbedTLS context ----------------------------------------- */

    mbedtls_ssl_config_init(&s_ssl_conf);
    mbedtls_x509_crt_init(&s_cert);
    mbedtls_pk_init(&s_pkey);
    mbedtls_entropy_init(&s_entropy);
    mbedtls_ctr_drbg_init(&s_ctr_drbg);

    /* Seed the DRBG — mbedTLS on 3DS uses sslcGenerateRandomData as
     * hardware entropy source (MBEDTLS_ENTROPY_HARDWARE_ALT). */
    int ret_tls;
    ret_tls = mbedtls_ctr_drbg_seed(&s_ctr_drbg, mbedtls_entropy_func,
                                     &s_entropy,
                                     (const unsigned char *)"3ds_gps", 7);
    if (ret_tls != 0) {
        log_write("[GPS-SVR] ctr_drbg_seed FAILED: -0x%04X\n", -ret_tls);
        goto fail_ssl;
    }
    log_write("[GPS-SVR] DRBG seeded OK\n");

    /* This console's own key and certificate: the saved ones, or new ones. */
    if (!load_identity()) {
        mbedtls_x509_crt_free(&s_cert);
        mbedtls_pk_free(&s_pkey);
        mbedtls_x509_crt_init(&s_cert);
        mbedtls_pk_init(&s_pkey);
        if (!make_identity()) goto fail_ssl;
    }
    if (!load_code() && !make_code()) {
        log_write("[GPS-SVR] no pairing code\n");
        goto fail_ssl;
    }
    log_write("[GPS-SVR] key, certificate and pairing code ready\n");

    /* Configure as TLS server */
    ret_tls = mbedtls_ssl_config_defaults(&s_ssl_conf,
                                           MBEDTLS_SSL_IS_SERVER,
                                           MBEDTLS_SSL_TRANSPORT_STREAM,
                                           MBEDTLS_SSL_PRESET_DEFAULT);
    if (ret_tls != 0) {
        log_write("[GPS-SVR] ssl_config_defaults FAILED: -0x%04X\n", -ret_tls);
        goto fail_ssl;
    }

    mbedtls_ssl_conf_rng(&s_ssl_conf, mbedtls_ctr_drbg_random, &s_ctr_drbg);
    mbedtls_ssl_conf_own_cert(&s_ssl_conf, &s_cert, &s_pkey);
    mbedtls_ssl_conf_authmode(&s_ssl_conf, MBEDTLS_SSL_VERIFY_NONE);
    mbedtls_ssl_conf_read_timeout(&s_ssl_conf, SVR_IDLE_TIMEOUT_MS);
    /* Require at least TLS 1.2 */
    mbedtls_ssl_conf_min_version(&s_ssl_conf,
                                  MBEDTLS_SSL_MAJOR_VERSION_3,
                                  MBEDTLS_SSL_MINOR_VERSION_3);

    s_ssl_ready = true;
    log_write("[GPS-SVR] TLS config ready\n");

    /* ---- Create listen socket ------------------------------------------ */
    s_listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (s_listen_fd < 0) {
        log_write("[GPS-SVR] socket() failed: %d\n", errno);
        goto fail_ssl;
    }
    log_write("[GPS-SVR] listen socket fd=%d\n", s_listen_fd);

    {
        int optval = 1;
        setsockopt(s_listen_fd, SOL_SOCKET, SO_REUSEADDR,
                   &optval, sizeof(optval));
    }

    /* Non-blocking so accept() yields immediately when nothing is pending */
    {
        int flags = fcntl(s_listen_fd, F_GETFL, 0);
        if (flags >= 0) fcntl(s_listen_fd, F_SETFL, flags | O_NONBLOCK);
    }

    {
        struct sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family      = AF_INET;
        addr.sin_addr.s_addr = INADDR_ANY;
        addr.sin_port        = htons((u16)port);

        if (bind(s_listen_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
            log_write("[GPS-SVR] bind() failed: %d\n", errno);
            goto fail_sock;
        }
        log_write("[GPS-SVR] bind OK on port %d\n", port);
        if (listen(s_listen_fd, 4) < 0) {
            log_write("[GPS-SVR] listen() failed: %d\n", errno);
            goto fail_sock;
        }
        log_write("[GPS-SVR] listen OK\n");
    }

    /* ---- Spawn background thread --------------------------------------- */
    s_thread_alive = true;
    s_thread = threadCreate(server_thread_func, NULL,
                            SVR_STACK_SIZE,
                            SVR_THREAD_PRIO,
                            -2,    /* any available core */
                            false  /* joinable */);
    if (!s_thread) {
        log_write("[GPS-SVR] threadCreate FAILED\n");
        s_thread_alive = false;
        goto fail_sock;
    }

    log_write("[GPS-SVR] server thread spawned — listening on https://%s:%d\n", s_local_ip, port);
    return true;

fail_sock:
    close(s_listen_fd);
    s_listen_fd = -1;
fail_ssl:
    mbedtls_ssl_config_free(&s_ssl_conf);
    mbedtls_x509_crt_free(&s_cert);
    mbedtls_pk_free(&s_pkey);
    mbedtls_ctr_drbg_free(&s_ctr_drbg);
    mbedtls_entropy_free(&s_entropy);
    s_ssl_ready = false;
    return false;
}

void gps_server_stop(void)
{
    if (!s_thread_alive && !s_thread) return;

    /* Signal the thread to exit. It checks at least every poll slice. */
    s_stop_flag = true;

    /* Wait for the thread to finish cleanly */
    if (s_thread) {
        threadJoin(s_thread, U64_MAX);
        threadFree(s_thread);
        s_thread = NULL;
    }

    /* Only now: the thread waits on this socket, and closing it underneath a
     * running thread could hand it a descriptor reused by something else. */
    if (s_listen_fd >= 0) {
        close(s_listen_fd);
        s_listen_fd = -1;
    }

    s_thread_alive = false;
    s_stop_flag    = false;

    if (s_ssl_ready) {
        mbedtls_ssl_config_free(&s_ssl_conf);
        mbedtls_x509_crt_free(&s_cert);
        mbedtls_pk_free(&s_pkey);
        mbedtls_ctr_drbg_free(&s_ctr_drbg);
        mbedtls_entropy_free(&s_entropy);
        s_ssl_ready = false;
    }

    s_local_ip[0] = '\0';
    s_fix_count   = 0;
}

bool gps_server_is_running(void)
{
    return s_thread_alive;
}

void gps_server_update(void)
{
    /* No-op — the server is fully driven by its background thread. */
}

void gps_server_get_url(char *buf, size_t len)
{
    if (!buf || len == 0) return;

    if (!s_thread_alive || s_local_ip[0] == '\0') {
        buf[0] = '\0';
        return;
    }
    snprintf(buf, len, "https://%s:%d/?k=%s", s_local_ip, s_port, s_code);
}

unsigned int gps_server_get_fix_count(void)
{
    return s_fix_count;
}
