/*
 * gps_nmea.c  --  NMEA over TCP, in both directions, on one thread.
 *
 * The sources this serves:
 *
 *   Outbound.  The 3DS connects to its default gateway, which is the phone on
 *   the phone's hotspot. This is GPS2IP's Socket mode. gps.cfg can name another
 *   address.
 *
 *   Inbound.  The 3DS listens, and a phone app connects to it. This is GPS2IP's
 *   TCP Client mode.
 *
 *   Scan.  On home Wi-Fi the gateway is the router, so a few addresses at a time
 *   are tried on the same port. A hit becomes the outbound connection.
 *
 * Nothing here blocks. Connects are non-blocking and every wait is the one poll
 * in hub_thread, which soc_poll_wrap.c turns into sleeps outside the shared SOC
 * session. A blocking call here would stall tile downloads.
 *
 * SOC:
 *   network.c owns the SOC service, so this file never calls socInit. Sockets
 *   fail until the network is up, and everything here retries.
 */

#include "gps_nmea.h"
#include "gps.h"
#include "gps_parse.h"
#include "gps_source.h"
#include "logging.h"

#include <3ds.h>
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

/* The port in all of GPS2IP's documentation. The app lets you change it, and its
 * docs show it only as an example, so gps.cfg can override it. */
#define GPS_DEFAULT_PORT  11123
#define GPS_FALLBACK_HOST "172.20.10.1"
#define GPS_CONFIG_FILE   "sdmc:/3ds_google_maps/gps.cfg"
#define GPS_CONFIG_LINES  8

#define CONNECT_TIMEOUT_MS   3000
#define RECONNECT_DELAY_MS   2000
#define RECONNECT_IDLE_MS    10000  /* nothing to gain from hurrying while another link works */
#define IDLE_TIMEOUT_MS      8000   /* a phone that left the network sends no FIN */
#define POLL_SLICE_MS        250    /* how often the stop flag is checked         */
#define HOLD_SLICE_MS        20     /* while a fix is held for the rest of its burst */
#define LISTEN_RETRY_MS      5000
#define LISTEN_BACKLOG       2
#define IN_REPLACE_QUIET_MS  2000   /* a new client only displaces a quiet one    */

#define SCAN_PARALLEL        3      /* probes at once, each one a SOC socket      */
#define SCAN_CONNECT_MS      1000
#define SCAN_PROBE_GAP_MS    50     /* a dead subnet refuses fast; don't race it  */
#define SCAN_FIRST_DELAY_MS  4000   /* give the gateway a chance first            */
#define SCAN_SWEEP_GAP_MS    60000  /* doubles after each empty sweep...          */
#define SCAN_SWEEP_GAP_MAX   300000 /* ...up to this                              */
#define SCAN_VERIFY_MS       4000   /* a hit must speak NMEA this soon            */
#define SCAN_SLOW_CLOSE_MS   200    /* see probe_close                            */

#define READ_CHUNK      256
#define HUB_STACK_SIZE  (32 * 1024)
#define HUB_THREAD_PRIO 0x35
#define POLL_MAX        (1 + 2 + SCAN_PARALLEL)
#define POLL_ERRORS_MAX 8

typedef enum { LINK_IDLE, LINK_CONNECTING, LINK_STREAM } LinkState;

typedef struct {
    GpsSourceId src;
    LinkState   state;
    int         fd;
    u64         since_ms;     /* entered this state                 */
    u64         alive_ms;     /* last usable sentence               */
    u32         sentences;    /* stream.sentences at the last check */
    bool        from_scan;    /* not yet shown to speak NMEA        */
    NmeaStream  stream;
} Link;

typedef struct {
    int fd;
    u64 started_ms;
    struct in_addr ip;
} Probe;

/* Only the hub thread touches these, apart from the volatiles. */
static Thread        g_thread = NULL;
static volatile bool g_stop = false;
static volatile bool g_link_up[2] = { false, false };
static bool          g_automatic = false;

static GpsConfig g_cfg;
static char      g_host[64] = GPS_FALLBACK_HOST;
static int       g_port = GPS_DEFAULT_PORT;

static Link g_out;
static Link g_in;
static int  g_listen_fd = -1;
static u64  g_listen_retry_ms = 0;
static u64  g_out_retry_ms = 0;
static unsigned int g_out_attempts = 0;
static struct in_addr g_out_ip;          /* what g_host says, as an address */
static struct in_addr g_last_good;       /* where a scan last found a phone */
static bool g_have_last_good = false;

static Probe       g_probes[SCAN_PARALLEL];
static GpsScanPlan g_plan;
static bool        g_sweeping = false;
static bool        g_scan_broken = false;
static volatile bool g_scan_allowed = true;
static u64         g_next_sweep_ms = 0;
static u64         g_next_probe_ms = 0;
static u64         g_sweep_gap_ms = SCAN_SWEEP_GAP_MS;

/* -------------------------------------------------------------------------
 * Sockets
 * ------------------------------------------------------------------------- */

static void set_nonblocking(int fd) {
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

/* Starts a connect. Returns a socket, or -1 if it failed at once. */
static int connect_start(struct in_addr ip, int port, bool *connected) {
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((u16)port);
    addr.sin_addr = ip;

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    set_nonblocking(fd);

    *connected = false;
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) == 0) {
        *connected = true;
        return fd;
    }
    if (errno == EINPROGRESS || errno == EALREADY || errno == EWOULDBLOCK) return fd;

    close(fd);
    return -1;
}

static bool connect_succeeded(int fd) {
    int so_error = 0;
    socklen_t len = sizeof(so_error);
    return getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_error, &len) == 0 && so_error == 0;
}

/* The default route's gateway. SOCU_GetIPInfo doesn't give this. */
static bool default_gateway(struct in_addr *out) {
    SOCU_RoutingTableEntry routes[8];
    socklen_t size = sizeof(routes);

    if (SOCU_GetNetworkOpt(SOL_CONFIG, NETOPT_ROUTING_TABLE, routes, &size) != 0) return false;

    int count = (int)(size / sizeof(routes[0]));
    for (int i = 0; i < count; i++) {
        if ((routes[i].flags & ROUTING_FLAG_G) && routes[i].gateway.s_addr != 0) {
            *out = routes[i].gateway;
            return true;
        }
    }
    return false;
}

/* -------------------------------------------------------------------------
 * Links
 * ------------------------------------------------------------------------- */

static void link_set_up(Link *link, bool up) {
    g_link_up[link == &g_in] = up;
    gps_note_link(link->src, up);
}

static void link_close(Link *link) {
    if (link->fd >= 0) close(link->fd);
    link->fd = -1;
    if (link->state == LINK_STREAM) link_set_up(link, false);
    link->state = LINK_IDLE;
    link->from_scan = false;
}

static void link_stream(Link *link, int fd, u64 now_ms) {
    link->fd = fd;
    link->state = LINK_STREAM;
    link->since_ms = now_ms;
    link->alive_ms = now_ms;
    link->sentences = 0;
    nmea_stream_init(&link->stream);
    link_set_up(link, true);
}

static void link_deliver(Link *link, u64 now_ms) {
    GpsFix fix;
    while (nmea_stream_take(&link->stream, now_ms, &fix)) {
        (void)gps_offer_fix(link->src, &fix);
    }
}

static void link_read(Link *link, u64 now_ms) {
    char data[READ_CHUNK];
    int n = (int)recv(link->fd, data, sizeof(data), 0);

    if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
        /* No more of this burst is coming, so hand over what's being held. */
        link_deliver(link, now_ms + NMEA_STREAM_SETTLE_MS);
        link_close(link);
        return;
    }
    if (n < 0) return;

    nmea_stream_feed(&link->stream, data, n, now_ms);
    if (link->stream.sentences != link->sentences) {
        link->sentences = link->stream.sentences;
        link->alive_ms = now_ms;

        if (link->from_scan) {
            link->from_scan = false;
            g_sweeping = false;
            g_sweep_gap_ms = SCAN_SWEEP_GAP_MS;
            g_last_good = g_out_ip;
            g_have_last_good = true;
            log_write("[GPS] found a phone at %s:%d\n", g_host, g_port);
        }
    }
}

/* Only usable sentences count as life, so something that merely holds the port
 * open and sends rubbish doesn't keep its slot. */
static void link_check_idle(Link *link, u64 now_ms) {
    if (link->state != LINK_STREAM) return;

    u64 limit = link->from_scan ? SCAN_VERIFY_MS : IDLE_TIMEOUT_MS;
    if (now_ms - link->alive_ms > limit) {
        log_write("[GPS] %s went quiet\n", gps_source_name(link->src));
        link_close(link);
    }
}

/* -------------------------------------------------------------------------
 * Outbound
 * ------------------------------------------------------------------------- */

static void out_set_host(struct in_addr ip) {
    char text[64];
    g_out_ip = ip;
    snprintf(text, sizeof(text), "%s", inet_ntoa(ip));
    if (strcmp(text, g_host) != 0) {
        snprintf(g_host, sizeof(g_host), "%s", text);
        log_write("[GPS] trying %s:%d\n", g_host, g_port);
    }
}

/* gps.cfg, then alternating between where a scan found a phone and the gateway,
 * as the same phone may be back on either. Read fresh on each attempt, as the
 * console can change networks while the app runs. */
static bool out_pick_target(struct in_addr *ip) {
    if (g_cfg.host[0]) {
        if (inet_aton(g_cfg.host, ip) != 0) return true;
        log_write("[GPS] bad address %s\n", g_cfg.host);
        return false;
    }

    g_out_attempts++;
    if (g_have_last_good && (g_out_attempts & 1u)) {
        *ip = g_last_good;
        return true;
    }
    if (default_gateway(ip)) return true;
    return inet_aton(GPS_FALLBACK_HOST, ip) != 0;
}

static void out_retry_later(u64 now_ms) {
    bool other_works = g_in.state == LINK_STREAM;
    g_out_retry_ms = now_ms + (other_works ? RECONNECT_IDLE_MS : RECONNECT_DELAY_MS);
}

static void out_tick(u64 now_ms) {
    if (g_out.state == LINK_CONNECTING && now_ms - g_out.since_ms > CONNECT_TIMEOUT_MS) {
        link_close(&g_out);
        out_retry_later(now_ms);
    }
    if (g_out.state != LINK_IDLE || now_ms < g_out_retry_ms) return;

    struct in_addr ip;
    if (!out_pick_target(&ip)) {
        out_retry_later(now_ms);
        return;
    }
    out_set_host(ip);

    bool connected = false;
    int fd = connect_start(ip, g_port, &connected);
    if (fd < 0) {
        out_retry_later(now_ms);
    } else if (connected) {
        link_stream(&g_out, fd, now_ms);
        log_write("[GPS] connected to %s:%d\n", g_host, g_port);
    } else {
        g_out.fd = fd;
        g_out.state = LINK_CONNECTING;
        g_out.since_ms = now_ms;
    }
}

/* -------------------------------------------------------------------------
 * Listener
 * ------------------------------------------------------------------------- */

static void listener_close(u64 now_ms) {
    if (g_listen_fd >= 0) close(g_listen_fd);
    g_listen_fd = -1;
    g_listen_retry_ms = now_ms + LISTEN_RETRY_MS;
}

static void listener_tick(u64 now_ms) {
    if (g_listen_fd >= 0 || now_ms < g_listen_retry_ms) return;

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        g_listen_retry_ms = now_ms + LISTEN_RETRY_MS;
        return;
    }

    int optval = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &optval, sizeof(optval));
    set_nonblocking(fd);

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons((u16)g_cfg.listen_port);

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(fd, LISTEN_BACKLOG) < 0) {
        close(fd);
        g_listen_retry_ms = now_ms + LISTEN_RETRY_MS;
        return;
    }

    g_listen_fd = fd;
    log_write("[GPS] listening on port %d\n", g_cfg.listen_port);
}

static void listener_accept(u64 now_ms) {
    struct sockaddr_in peer;
    socklen_t peer_len = sizeof(peer);

    int fd = accept(g_listen_fd, (struct sockaddr *)&peer, &peer_len);
    if (fd < 0) {
        /* Anything but "nothing there" means the socket is finished, as it is
         * when the console changes networks. */
        if (errno != EAGAIN && errno != EWOULDBLOCK) listener_close(now_ms);
        return;
    }

    /* A phone that reconnected leaves a dead connection behind with no FIN, so
     * the newcomer wins unless the existing one is actually working. */
    if (g_in.state == LINK_STREAM) {
        if (now_ms - g_in.alive_ms <= IN_REPLACE_QUIET_MS) {
            close(fd);
            return;
        }
        link_close(&g_in);
    }

    set_nonblocking(fd);
    link_stream(&g_in, fd, now_ms);
    log_write("[GPS] phone connected in from %s\n", inet_ntoa(peer.sin_addr));
}

/* -------------------------------------------------------------------------
 * Scan
 * ------------------------------------------------------------------------- */

/* The SOC session is shared, so a close that blocks until the stack gives up on
 * the connect would stall the whole network. It shouldn't, but that hasn't been
 * measured on a real console, and the scan isn't worth risking tile downloads
 * for. If it ever happens the scan switches itself off. */
static void probe_close(Probe *probe) {
    if (probe->fd < 0) return;

    u64 start = osGetTime();
    close(probe->fd);
    probe->fd = -1;

    if (osGetTime() - start > SCAN_SLOW_CLOSE_MS && !g_scan_broken) {
        g_scan_broken = true;
        log_write("[GPS] closing a probe took too long, scan disabled\n");
    }
}

static void probes_close_all(void) {
    for (int i = 0; i < SCAN_PARALLEL; i++) probe_close(&g_probes[i]);
}

static bool probes_active(void) {
    for (int i = 0; i < SCAN_PARALLEL; i++) {
        if (g_probes[i].fd >= 0) return true;
    }
    return false;
}

void gps_nmea_allow_scan(bool allowed) {
    g_scan_allowed = allowed;
}

static bool scan_begin_sweep(u64 now_ms) {
    if (!g_scan_allowed) return false;

    struct in_addr ip, netmask, broadcast, gateway;

    g_next_sweep_ms = now_ms + g_sweep_gap_ms;

    if (SOCU_GetIPInfo(&ip, &netmask, &broadcast) != 0) return false;
    if (!default_gateway(&gateway)) gateway.s_addr = 0;

    if (!gps_scan_plan(&g_plan, ntohl(ip.s_addr), ntohl(netmask.s_addr), ntohl(gateway.s_addr))) {
        return false;
    }
    g_sweeping = true;
    return true;
}

/* A port that answers becomes the outbound link, which then has to prove it
 * speaks NMEA. The sweep picks up where it left off if it doesn't. */
static void scan_promote(Probe *probe, u64 now_ms) {
    struct in_addr ip = probe->ip;
    int fd = probe->fd;
    probe->fd = -1;

    link_close(&g_out);
    probes_close_all();

    out_set_host(ip);
    link_stream(&g_out, fd, now_ms);
    g_out.from_scan = true;
}

static void scan_tick(u64 now_ms) {
    if (g_scan_broken || !g_automatic || !g_cfg.scan || g_cfg.host[0]) {
        if (probes_active()) probes_close_all();
        return;
    }

    /* Either stream is what a scan would be looking for. A hit that hasn't
     * proved itself only pauses the sweep. */
    if (g_out.state == LINK_STREAM || g_in.state == LINK_STREAM) {
        if (probes_active()) probes_close_all();
        if (g_in.state == LINK_STREAM || !g_out.from_scan) g_sweeping = false;
        g_next_sweep_ms = now_ms + SCAN_FIRST_DELAY_MS;
        return;
    }

    if (!g_sweeping) {
        if (now_ms < g_next_sweep_ms || !scan_begin_sweep(now_ms)) return;
    }

    for (int i = 0; i < SCAN_PARALLEL; i++) {
        Probe *probe = &g_probes[i];

        if (probe->fd >= 0) {
            if (now_ms - probe->started_ms > SCAN_CONNECT_MS) probe_close(probe);
            if (g_scan_broken) return;
            if (probe->fd >= 0) continue;
        }
        if (now_ms < g_next_probe_ms) continue;

        uint32_t next;
        if (!gps_scan_next(&g_plan, &next)) {
            if (!probes_active()) {
                g_sweeping = false;
                g_next_sweep_ms = now_ms + g_sweep_gap_ms;
                g_sweep_gap_ms = g_sweep_gap_ms * 2 > SCAN_SWEEP_GAP_MAX ? SCAN_SWEEP_GAP_MAX
                                                                        : g_sweep_gap_ms * 2;
            }
            return;
        }

        struct in_addr ip;
        ip.s_addr = htonl(next);

        bool connected = false;
        int fd = connect_start(ip, g_port, &connected);
        g_next_probe_ms = now_ms + SCAN_PROBE_GAP_MS;

        /* Probably out of sockets, and tile downloads need them more. */
        if (fd < 0) {
            g_sweeping = false;
            g_next_sweep_ms = now_ms + g_sweep_gap_ms;
            return;
        }

        probe->fd = fd;
        probe->ip = ip;
        probe->started_ms = now_ms;
        if (connected) {
            scan_promote(probe, now_ms);
            return;
        }
    }
}

/* -------------------------------------------------------------------------
 * The thread
 * ------------------------------------------------------------------------- */

static void hub_load_config(void) {
    gps_config_defaults(&g_cfg, GPS_DEFAULT_PORT);

    FILE *file = fopen(GPS_CONFIG_FILE, "r");
    if (file) {
        char line[96];
        for (int i = 0; i < GPS_CONFIG_LINES && fgets(line, sizeof(line), file); i++) {
            gps_config_parse_line(&g_cfg, line);
        }
        fclose(file);
        log_write("[GPS] gps.cfg: host '%s' port %d listen %d\n",
                  g_cfg.host, g_cfg.port, g_cfg.listen_port);
    }
    g_port = g_cfg.port;
}

static void hub_reset(void) {
    memset(&g_out, 0, sizeof(g_out));
    memset(&g_in, 0, sizeof(g_in));
    g_out.src = GPS_SRC_NMEA_OUT;
    g_out.fd = -1;
    g_in.src = GPS_SRC_NMEA_IN;
    g_in.fd = -1;
    for (int i = 0; i < SCAN_PARALLEL; i++) g_probes[i].fd = -1;

    g_listen_fd = -1;
    g_listen_retry_ms = 0;
    g_out_retry_ms = 0;
    g_out_attempts = 0;
    g_have_last_good = false;
    g_sweeping = false;
    g_scan_broken = false;
    g_sweep_gap_ms = SCAN_SWEEP_GAP_MS;
    g_next_probe_ms = 0;
    g_next_sweep_ms = osGetTime() + SCAN_FIRST_DELAY_MS;
}

static void hub_close_all(u64 now_ms) {
    link_close(&g_out);
    link_close(&g_in);
    probes_close_all();
    listener_close(now_ms);
}

static void poll_add(struct pollfd *fds, int *count, int fd, short events) {
    fds[*count].fd = fd;
    fds[*count].events = events;
    fds[*count].revents = 0;
    (*count)++;
}

static void hub_handle_connect(u64 now_ms) {
    int fd = g_out.fd;
    if (connect_succeeded(fd)) {
        g_out.fd = -1;
        g_out.state = LINK_IDLE;
        link_stream(&g_out, fd, now_ms);
        log_write("[GPS] connected to %s:%d\n", g_host, g_port);
    } else {
        link_close(&g_out);
        out_retry_later(now_ms);
    }
}

static void hub_thread(void *arg) {
    (void)arg;

    struct pollfd fds[POLL_MAX];
    int poll_errors = 0;

    hub_load_config();

    while (!g_stop) {
        u64 now_ms = osGetTime();

        out_tick(now_ms);
        if (g_automatic) listener_tick(now_ms);
        scan_tick(now_ms);

        int count = 0;
        int out_slot = -1, in_slot = -1, listen_slot = -1;
        int probe_slot[SCAN_PARALLEL];

        if (g_out.state != LINK_IDLE) {
            out_slot = count;
            poll_add(fds, &count, g_out.fd, g_out.state == LINK_CONNECTING ? POLLOUT : POLLIN);
        }
        if (g_in.state != LINK_IDLE) {
            in_slot = count;
            poll_add(fds, &count, g_in.fd, POLLIN);
        }
        if (g_listen_fd >= 0) {
            listen_slot = count;
            poll_add(fds, &count, g_listen_fd, POLLIN);
        }
        for (int i = 0; i < SCAN_PARALLEL; i++) {
            probe_slot[i] = -1;
            if (g_probes[i].fd >= 0) {
                probe_slot[i] = count;
                poll_add(fds, &count, g_probes[i].fd, POLLOUT);
            }
        }

        bool holding = (g_out.state == LINK_STREAM && nmea_stream_waiting(&g_out.stream)) ||
                       (g_in.state == LINK_STREAM && nmea_stream_waiting(&g_in.stream));
        int timeout = holding ? HOLD_SLICE_MS : POLL_SLICE_MS;

        if (count == 0) {
            svcSleepThread((s64)timeout * 1000000LL);
            continue;
        }

        LinkState out_before = g_out.state;

        int ready = poll(fds, (nfds_t)count, timeout);
        now_ms = osGetTime();

        if (ready < 0) {
            /* One of the sockets has gone bad, as when the network drops. Which
             * one can't be told, so start again rather than spin. */
            if (++poll_errors >= POLL_ERRORS_MAX) {
                log_write("[GPS] poll keeps failing, reopening sockets\n");
                hub_close_all(now_ms);
                poll_errors = 0;
                out_retry_later(now_ms);
            }
            svcSleepThread((s64)POLL_SLICE_MS * 1000000LL);
            continue;
        }
        poll_errors = 0;

        const short readable = POLLIN | POLLHUP | POLLERR | POLLNVAL;
        const short writable = POLLOUT | POLLHUP | POLLERR | POLLNVAL;

        for (int i = 0; ready > 0 && i < SCAN_PARALLEL; i++) {
            if (probe_slot[i] < 0 || !(fds[probe_slot[i]].revents & writable)) continue;

            Probe *probe = &g_probes[i];
            if (probe->fd < 0) continue;  /* a promotion just closed it */
            if (connect_succeeded(probe->fd)) {
                out_slot = -1;
                scan_promote(probe, now_ms);
            } else {
                probe_close(probe);
            }
        }

        if (out_slot >= 0 && g_out.state != LINK_IDLE) {
            short revents = fds[out_slot].revents;
            if (g_out.state == LINK_CONNECTING) {
                if (revents & writable) hub_handle_connect(now_ms);
            } else if (revents & readable) {
                link_read(&g_out, now_ms);
            }
        }
        if (in_slot >= 0 && g_in.state == LINK_STREAM && (fds[in_slot].revents & readable)) {
            link_read(&g_in, now_ms);
        }
        if (listen_slot >= 0 && g_listen_fd >= 0 && (fds[listen_slot].revents & readable)) {
            listener_accept(now_ms);
        }

        if (g_out.state == LINK_STREAM) link_deliver(&g_out, now_ms);
        if (g_in.state == LINK_STREAM) link_deliver(&g_in, now_ms);

        link_check_idle(&g_out, now_ms);
        link_check_idle(&g_in, now_ms);

        /* Only when it has just dropped: doing this whenever the link is idle
         * would keep pushing the retry back and it would never happen. */
        if (out_before != LINK_IDLE && g_out.state == LINK_IDLE) out_retry_later(now_ms);
    }

    hub_close_all(osGetTime());
}

/* -------------------------------------------------------------------------
 * Public API
 * ------------------------------------------------------------------------- */

bool gps_nmea_start(bool automatic) {
    if (g_thread) return true;

    g_stop = false;
    g_automatic = automatic;
    g_link_up[0] = g_link_up[1] = false;
    hub_reset();

    g_thread = threadCreate(hub_thread, NULL, HUB_STACK_SIZE, HUB_THREAD_PRIO, -2, false);
    if (!g_thread) {
        log_write("[GPS] threadCreate failed\n");
        return false;
    }
    return true;
}

void gps_nmea_stop(void) {
    if (!g_thread) return;

    g_stop = true;
    threadJoin(g_thread, U64_MAX);
    threadFree(g_thread);
    g_thread = NULL;
    g_link_up[0] = g_link_up[1] = false;
}

bool gps_nmea_is_running(void) {
    return g_thread != NULL;
}

bool gps_nmea_link_up(void) {
    return g_link_up[0] || g_link_up[1];
}

const char *gps_nmea_host(void) {
    return g_host;
}

int gps_nmea_port(void) {
    return g_port;
}
