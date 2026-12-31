// SPDX-License-Identifier: GPL-2.0-or-later
/* busmatic-concentrator — userspace path to HomeMatic radio modules.
 *
 * bmcond has two ways of working:
 *
 * 1. --raw-uart=PATH replaces the kernel path to the module, nothing else:
 *
 *      piVCCU:   hb_rf_usb_2.ko / hb_rf_eth.ko / generic_raw_uart.ko
 *                → /dev/raw-uart (char device)
 *      bmcond:   transport_{uart,tcp,usb,eth}  +  PTY
 *                → PATH (symlink to the PTY's slave side)
 *
 *    It is a byte pump between the transport and the PTY (pump_run) and NOT a
 *    MAC layer: duty cycle, CSMA, AES, LLMAC translation and 3-burst retry
 *    belong to the program that opens the PTY.  That is
 *
 *      multimacd    BidCoS and HmIP (eq-3, with GPLv2 eq3_char_loop behind it)
 *      HMIPServer   HmIP only, directly on the PTY.  It cannot start the
 *                   module's application by itself, so use --start-app.
 *
 * 2. --bidcos=PATH and --hmip=PATH make bmcond take the place of multimacd: rfd
 *    and HMIPServer open one PTY each and share the module (pump_run_direct,
 *    direct.c).  The BidCoS MAC layer is then ours (bidcos_mac.c).  A server in
 *    another container cannot see the PTY; unix:PATH is a socket instead.
 *
 * Besides that: starting the module's application on request (-C,
 * --start-app), an optional .eq3 firmware update, and confgen output for
 * rfd.conf and /var/run/bmcd-config.json.  See usage() for the options.
 *
 * Lizenz: GPL-2.0-or-later
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <termios.h>
#include <time.h>
#include <getopt.h>

#include "api.h"
#include "confgen.h"
#include "copro_query.h"
#include "direct.h"
#include "eq3_image.h"
#include "frame.h"
#include "hardware.h"
#include "hmip_setup.h"
#include "io_write.h"
#include "linkstate.h"
#include "port.h"
#include "radio_dualcopro.h"
#include "radio_id.h"
#include "transport.h"
#include "transport_uart.h"
#include "transport_tcp.h"
#include "transport_usb.h"
#include "transport_eth.h"
#include "version.h"

static atomic_int g_stop = 0;       /* read by more than one thread */

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

/* ─── bridge_init (Identitätsdaten-Default) ──────────────────────────── */

void bridge_init(bridge_state_t *st)
{
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->mode = BRIDGE_MODE_BIDCOS_ONLY;
    st->identify_as_dual = true;
    /* Defaults für CLI-Snapshot — werden via -H/-S/-F/-G überschrieben. */
    st->hmid[0] = 0x32; st->hmid[1] = 0xf1; st->hmid[2] = 0xdf;
    snprintf(st->serial, sizeof(st->serial), "BMC0000001");
    st->firmware[0] = 2; st->firmware[1] = 8; st->firmware[2] = 6;
}

/* ─── Inline-Flash (API-getriggert, läuft im main-loop) ──────────────── */

pthread_mutex_t  g_flash_mu = PTHREAD_MUTEX_INITIALIZER;
pthread_cond_t   g_flash_done_cv = PTHREAD_COND_INITIALIZER;
int              g_flash_request = 0;
static char      g_flash_path[256];
static char      g_flash_target_be[16];
static int       g_flash_force = 0;
static int       g_flash_status = 0;     /* 0=running 1=ok 2=skipped 4=fail */
static char      g_flash_msg[160];
/* hw_kind-Name ("HMIP-RFUSB", "RPI-RF-MOD", ...) aus der Start-Inventur;
 * leer = unbekannt.  Das Inline-Flash-Gate erlaubt nur Images aus dem
 * passenden copro_fw_dir_for_hw_kind()-Verzeichnis. */
static char      g_fw_hw_kind[32];

/* progress-callback fürs flash-job — log alle 8 frames + start/end */
static void conc_flash_progress(void *ctx, size_t i, size_t n)
{
    (void)ctx;
    if (i == 0 || i == n || (i % 8) == 0) {
        fprintf(stderr, "CONC: flash-job progress %zu/%zu (%.0f%%)\n",
                i, n, n ? (100.0 * (double)i / (double)n) : 0.0);
    }
}

/* Synchroner API-Aufruf: signal request, wait for done.
 * Returns: 0=OK, 1=SKIPPED, 2=FAIL, 3=TIMEOUT */
int bmcd_inline_flash_request(const char *image_path, const char *backend_name,
                              int force, int timeout_ms,
                              char *msg_out, size_t msg_cap);
int bmcd_inline_flash_request(const char *image_path, const char *backend_name,
                              int force, int timeout_ms,
                              char *msg_out, size_t msg_cap)
{
    pthread_mutex_lock(&g_flash_mu);
    snprintf(g_flash_path, sizeof(g_flash_path), "%s", image_path ? image_path : "");
    snprintf(g_flash_target_be, sizeof(g_flash_target_be), "%s", backend_name ? backend_name : "");
    g_flash_force = force;
    g_flash_status = 0;
    g_flash_msg[0] = 0;
    g_flash_request = 1;
    struct timespec deadline; clock_gettime(CLOCK_REALTIME, &deadline);
    deadline.tv_sec += (timeout_ms / 1000);
    deadline.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (deadline.tv_nsec >= 1000000000L) { deadline.tv_sec++; deadline.tv_nsec -= 1000000000L; }
    int rc = 0;
    while (g_flash_status == 0 && rc == 0) {
        rc = pthread_cond_timedwait(&g_flash_done_cv, &g_flash_mu, &deadline);
    }
    int st = g_flash_status;
    if (st == 0 && rc == ETIMEDOUT) st = 3;
    if (g_flash_request) {
        /* Not even started because the transport is down.  Withdraw it: nobody
         * expects a firmware update to run when the module is back, hours after
         * it was reported as failed. */
        g_flash_request = 0;
        snprintf(g_flash_msg, sizeof(g_flash_msg), "not started — module not reachable");
    }
    if (msg_out && msg_cap) snprintf(msg_out, msg_cap, "%s", g_flash_msg);
    pthread_mutex_unlock(&g_flash_mu);
    if (st == 1) return 0;        /* OK */
    if (st == 2) return 1;        /* SKIPPED */
    if (st == 4) return 2;        /* FAIL */
    return 3;                     /* TIMEOUT */
}

/* 1 wenn image_path direkt in dir liegt (dir/<datei>, kein Unterverzeichnis). */
static int image_in_dir(const char *image_path, const char *dir)
{
    size_t dl = strlen(dir);
    return strncmp(image_path, dir, dl) == 0 && image_path[dl] == '/'
        && strchr(image_path + dl + 1, '/') == NULL;
}

/* Gate: Image muss direkt im Firmware-Verzeichnis der erkannten Hardware
 * liegen (/firmware/<Familie>/<datei>.eq3).
 *
 * Ist die Hardware-Familie unbekannt (keine Copro-Inventur, z.B. HB-RF-USB,
 * HB-RF-ETH oder ein Modul, das nicht mehr bootet — genau der Recovery-Fall),
 * lässt force=true ein Image aus einem der bekannten Familien-Verzeichnisse
 * zu — die Familienzuordnung liegt dann beim Aufrufer.
 * Returns 0 = ok, -1 + msg. */
static int flash_image_matches_hw(const char *image_path, int force,
                                  char *msg, size_t cap)
{
    const char *dir = copro_fw_dir_for_hw_kind(g_fw_hw_kind);
    if (dir) {
        if (!image_in_dir(image_path, dir)) {
            snprintf(msg, cap, "refused — image not in %s (hardware %s)",
                     dir, g_fw_hw_kind);
            return -1;
        }
        return 0;
    }
    static const char *const kinds[] = { "HMIP-RFUSB", "RPI-RF-MOD", "HM-MOD-RPI-PCB" };
    int in_family_dir = 0;
    for (size_t i = 0; i < sizeof(kinds) / sizeof(kinds[0]); ++i) {
        if (image_in_dir(image_path, copro_fw_dir_for_hw_kind(kinds[i]))) in_family_dir = 1;
    }
    if (!in_family_dir) {
        snprintf(msg, cap, "refused — image not in a known module firmware directory");
        return -1;
    }
    if (!force) {
        snprintf(msg, cap, "refused — hardware kind unknown, image family cannot "
                 "be verified (use force=true to flash anyway)");
        return -1;
    }
    fprintf(stderr, "CONC: inline-flash WARN — hardware kind unknown, "
            "flashing '%s' on force=true without family check\n", image_path);
    return 0;
}

/* Nach einem Abbruch, bei dem der Transport schon neu geöffnet wurde (Reset-Puls
 * bei FTDI/CP2102N/ETH → Modul evtl. im BL), das Modul in die Application
 * zurückholen — multimacd erwartet sie weiterhin. */
static void inline_flash_abort_to_app(struct transport *t)
{
    char tag[32] = {0};
    int rc = radio_dualcopro_boot_to_app(t->fd, tag, sizeof(tag));
    fprintf(stderr, "CONC: inline-flash abort — boot_back=%s tag='%s'\n",
            rc == 0 ? "ok" : "FAIL", tag);
}

static void run_inline_flash(struct transport *t)
{
    if (!t) {
        snprintf(g_flash_msg, sizeof(g_flash_msg), "transport NULL");
        g_flash_status = 4; return;
    }
    fprintf(stderr, "CONC: inline-flash START image='%s' force=%d hw='%s'\n",
            g_flash_path, g_flash_force, g_fw_hw_kind);

    /* 1. Host-seitige Prüfungen, bevor ein Byte ans Modul geht:
     *    Image-Familie passt zur Hardware, Image vollständig + CRC ok. */
    if (flash_image_matches_hw(g_flash_path, g_flash_force,
                               g_flash_msg, sizeof(g_flash_msg)) < 0) {
        g_flash_status = 4;
        fprintf(stderr, "CONC: inline-flash FAIL — %s\n", g_flash_msg);
        return;
    }
    eq3_image_t img;
    if (eq3_image_load(g_flash_path, &img) < 0) {
        /* basename-style trim to keep msg buffer overflow-free. */
        const char *base = strrchr(g_flash_path, '/');
        base = base ? base + 1 : g_flash_path;
        snprintf(g_flash_msg, sizeof(g_flash_msg),
                 "eq3_image_load(%.100s) failed: %s", base, strerror(errno));
        g_flash_status = 4;
        fprintf(stderr, "CONC: inline-flash FAIL — %s\n", g_flash_msg);
        return;
    }
    fprintf(stderr, "CONC: inline-flash %zu chunks (chunk_size=%u)\n",
            img.n_frames, img.chunk_size);

    /* 2. close + re-open (Transports mit Reset-Pin: Puls → Modul im BL;
     *    HmIP-RFUSB: kein Reset, Modul bleibt wo es war). */
    transport_close(t);
    if (transport_open(t) < 0) {
        snprintf(g_flash_msg, sizeof(g_flash_msg),
                 "transport_open after close failed: %s", strerror(errno));
        g_flash_status = 4;
        fprintf(stderr, "CONC: inline-flash FAIL — %s\n", g_flash_msg);
        eq3_image_free(&img);
        return;
    }
    usleep(500 * 1000);  /* settle */

    /* 3. Modul identifizieren statt den Zustand anzunehmen. */
    char cur_tag[32] = {0};
    if (copro_query_identify(t->fd, cur_tag, sizeof(cur_tag), 0) < 0) {
        snprintf(g_flash_msg, sizeof(g_flash_msg),
                 "refused — module did not answer identify");
        g_flash_status = 4;
        fprintf(stderr, "CONC: inline-flash FAIL — %s\n", g_flash_msg);
        eq3_image_free(&img);
        inline_flash_abort_to_app(t);
        return;
    }
    copro_mode_t mode = copro_classify_tag(cur_tag);
    fprintf(stderr, "CONC: inline-flash module identifies as '%s' (%s)\n",
            cur_tag, mode == COPRO_MODE_BOOTLOADER ? "bootloader"
                   : mode == COPRO_MODE_APPLICATION ? "application" : "unknown");
    if (mode == COPRO_MODE_UNKNOWN || strcmp(cur_tag, "Co_CPU_App") == 0) {
        /* Co_CPU_App bräuchte den SYSTEM-Layer-Umschalter (0x00/0x03), den
         * dieser Pfad nicht implementiert. */
        snprintf(g_flash_msg, sizeof(g_flash_msg),
                 "refused — unsupported module state '%.31s' for inline flash", cur_tag);
        g_flash_status = 4;
        fprintf(stderr, "CONC: inline-flash FAIL — %s\n", g_flash_msg);
        eq3_image_free(&img);
        inline_flash_abort_to_app(t);
        return;
    }

    /* 4. Application: Version prüfen (nur hier lesbar), dann in den BL. */
    if (mode == COPRO_MODE_APPLICATION) {
        uint8_t cur_v[3] = {0};
        if (!g_flash_force && img.version_known
            && copro_query_app_version(t->fd, cur_v, 0) == 0
            && memcmp(cur_v, img.expected_version, 3) == 0) {
            fprintf(stderr, "CONC: inline-flash current %u.%u.%u == image, skip\n",
                    cur_v[0], cur_v[1], cur_v[2]);
            eq3_image_free(&img);
            snprintf(g_flash_msg, sizeof(g_flash_msg),
                     "skipped — version match (use force=true to override)");
            g_flash_status = 2;
            return;
        }
        char bl_tag[32] = {0};
        if (copro_start_bootloader(t->fd, bl_tag, sizeof(bl_tag), 0) < 0) {
            snprintf(g_flash_msg, sizeof(g_flash_msg),
                     "FAIL_BL_ENTER — start_bootloader from '%.31s' failed", cur_tag);
            g_flash_status = 4;
            fprintf(stderr, "CONC: inline-flash FAIL — %s\n", g_flash_msg);
            eq3_image_free(&img);
            inline_flash_abort_to_app(t);
            return;
        }
        fprintf(stderr, "CONC: inline-flash entered BL '%s'\n", bl_tag);
    }

    /* 5. Flash — Modul steht jetzt im BL.  Versionscheck ist erledigt (bzw.
     *    im BL nicht möglich), deshalb force_overwrite. */
    copro_flash_opts_t opts = {
        .force_overwrite = 1,
        .per_frame_timeout_ms = 4000,
        .assume_in_bl = 1,
        .skip_app_after = 1,
        .bl_retry_on_first_frame = 1,
        .on_progress = conc_flash_progress,
    };
    char err[128] = {0};
    copro_flash_result_t r = copro_flash_image(t->fd, &img, &opts, err, sizeof(err));
    eq3_image_free(&img);

    char tag[32] = {0};
    int boot_rc = radio_dualcopro_boot_to_app(t->fd, tag, sizeof(tag));
    fprintf(stderr,
        "CONC: inline-flash result=%s err='%s' boot_back=%s tag='%s'\n",
        copro_flash_result_name(r), err, boot_rc == 0 ? "ok" : "FAIL", tag);

    if (r == COPRO_FLASH_OK) {
        snprintf(g_flash_msg, sizeof(g_flash_msg), "OK — back in App ('%s')", tag);
        g_flash_status = 1;
        /* A start script can wait for this file: the module has its new
         * firmware, and the servers behind it can be started again. */
        FILE *ok = fopen("/var/run/bmcd-flash-ok", "w");
        if (ok) { fprintf(ok, "%s\n", tag); fclose(ok); }
    } else if (r == COPRO_FLASH_SKIPPED_VERSION_MATCH) {
        snprintf(g_flash_msg, sizeof(g_flash_msg),
                 "skipped — version match (use force=true to override)");
        g_flash_status = 2;
    } else {
        snprintf(g_flash_msg, sizeof(g_flash_msg), "%s — %s",
                 copro_flash_result_name(r), err[0] ? err : "(no detail)");
        g_flash_status = 4;
    }
}

/* ─── frame capture (env BMCOND_CAPTURE_FILE) ─────────────────────────
 * Optional copro-wire tap: dumps every raw byte chunk crossing the shim
 * with a monotonic-ms timestamp + direction.  TX = multimacd→EFM32 (host
 * commands), RX = EFM32→multimacd (copro replies/events).  FULL bytes, no
 * truncation — an offline HMU reassembler turns the log into frames.
 * Zero behaviour change / overhead unless BMCOND_CAPTURE_FILE is set.
 * Line format:  "<mono_ms> <TX|RX> <hexbytes>\n".
 */
static FILE *g_cap = NULL;
static void cap_open(void)
{
    const char *p = getenv("BMCOND_CAPTURE_FILE");
    if (!p || !p[0]) return;
    g_cap = fopen(p, "a");
    if (g_cap) {
        setvbuf(g_cap, NULL, _IOLBF, 0);
        fprintf(stderr, "shim: CAPTURE → %s\n", p);
    } else {
        fprintf(stderr, "shim: CAPTURE open %s failed: %s\n", p, strerror(errno));
    }
}
static void cap_dump(const char *dir, const uint8_t *b, ssize_t n)
{
    if (!g_cap || n <= 0) return;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    unsigned long long ms = (unsigned long long)ts.tv_sec * 1000ull
                          + (unsigned long long)ts.tv_nsec / 1000000ull;
    fprintf(g_cap, "%llu %s ", ms, dir);
    for (ssize_t k = 0; k < n; ++k) fprintf(g_cap, "%02x", b[k]);
    fputc('\n', g_cap);
    fflush(g_cap);
}

/* ─── pump — byte pump between transport and PTY ──────────────────────
 *
 * The client opens the slave side of the PTY through the `link_path` symlink
 * as its coprocessor device and speaks to the module by itself: multimacd (HMU
 * demux, LLMAC translation, 3-burst retry, duty cycle, CSMA, AES) or, for
 * HmIP without multimacd, HMIPServer.  We only deliver raw bytes.
 *
 * On top of that the pump gives the client what it could rely on with the
 * kernel drivers, and what a bare PTY does not provide:
 *
 *   open         finds an empty receive buffer.  What the module sent while
 *                nobody had the PTY open is discarded, not kept for later.
 *   lost link    writes are dropped while the module cannot be reached.  They
 *                are not delivered when it comes back, minutes later.  (What is
 *                written while the module is being started waits: seconds.)
 *   visibility   the state is kept in linkstate.h and shown by the API, where
 *                the kernel drivers have `is_connected` in sysfs.
 *   no client    costs no CPU time.
 *
 * The PTY stays open while the transport reconnects; the client just sees
 * silence.
 *
 * With --start-app the client is HMIPServer, which cannot cope with silence
 * while it sets the module up: it sends each request once and waits for the
 * answer without a time limit.  Once the module can be reached again, or if
 * HMIPServer has stopped although the link is up, we help it along, see
 * hmip_setup.h.  After the setup it gives up on a lost request by itself.  It is
 * left alone then if the module has certainly kept running.  Only the HB-RF-ETH
 * transport knows that.
 */

#define PUMP_POLL_MS            1000   /* normal operation */
#define PUMP_POLL_NO_LINK_MS    100    /* react quickly when the link is back */
#define PUMP_POLL_NO_CLIENT_MS  50     /* nothing reports an open(), so look */
#define PUMP_POLL_HOLD_MS       20     /* while the client waits, see struct hold */
#define PUMP_START_RETRY_MS     5000
#define PUMP_ASK_MS             5000   /* --bidcos/--hmip: time for the module to
                                        * answer our own questions */
#define PUMP_LATE_MS            15000  /* the same if it has stopped answering: on a
                                        * bad network it may be that late */
#define PUMP_STABLE_MS          5000   /* a connection that has lasted so long */
#define PUMP_RETRY_MAX_S        30
#define PUMP_RETRY_LOCAL_S      2      /* the same for a device at this computer */

/* The parts of the module that recognise a repeated command by its counter, see
 * radio_dualcopro.h, each with a harmless question. */
static const struct { uint8_t dst, question, answer; } g_part[] = {
    { HMU_DST_COMMON, 0x01, 0x05 },     /* identify */
    { HMU_DST_APP,    0x03, 0x04 },     /* duty cycle */
    { HMU_DST_HMIP,   0x0a, 0x06 },     /* frame counter */
};
#define PARTS   (sizeof(g_part) / sizeof(g_part[0]))

/* The commands to such a part.  One may get lost, and the module does not take one
 * that it refuses as "busy".  So until it has answered, there may be several that
 * can be the last one it has taken. */
struct sent {
    bool        maybe[256];     /* one of these has this counter */
    int         cnt;            /* the last one passed on, -1 = none */
};

/* We have asked the module something ourselves.  Until it has answered, it would
 * refuse the client's command, so the client's bytes wait. */
#define PUMP_HOLD_MS            1000   /* nearly every answer comes within 300 ms */

struct hold {
    uint64_t    until;          /* no longer than that (mono_ms); 0 = not waiting */
    uint8_t     dst, cnt, answer;
    uint8_t     buf[2048];
    size_t      len;
};

struct pump {
    struct transport *t;
    int         verbose;
    bool        start_app;      /* --start-app */

    uint64_t    connected_at;   /* mono_ms() of the last success */
    int         brief;          /* so many connections in a row did not last */

    struct port port;           /* --raw-uart */
    size_t      dropped;        /* client bytes since the link was last up */

    /* --start-app only: */
    struct hmip_setup setup;    /* does the client get through with that? */
    hmu_decoder_t from_client;  /* what it sends … */
    hmu_decoder_t to_client;    /* … and what it gets */
    bool        passing;        /* … goes to the module now, … */
    bool        cut;            /* … but part of the frame has gone before */
    struct sent sent[PARTS];    /* see pump_note_command() */
    struct hold hold;
    hmu_decoder_t watch;        /* looks for a module reset in passing, … */
    bool        reset_seen;     /* … has found one; also for the end of hold */
    uint8_t     hello_dst;      /* it was in a message from here */
    bool        state_lost;     /* the client has to set the module up again and
                                 * has not been told yet */
    bool        fresh;          /* transport was just opened */
    bool        failed;         /* the last attempt to start the module failed */
    bool        bidcos_only;    /* its firmware is of no use to HMIPServer */
    uint64_t    start_at;       /* do not try again before (mono_ms) */

    /* --bidcos/--hmip: two ports instead of the one above */
    struct direct *direct;
    char        app[32];        /* the application the module is running */
    uint64_t    ask_end;        /* started, but it has to answer our questions
                                 * until then before it is ready; 0 = no */
};

static uint64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)(ts.tv_nsec / 1000000);
}

/* Called from the transport's thread.  Only this callback moves the link
 * between "down" and "starting" while such a transport is open; the pump then
 * takes it from "starting" to "up". */
static atomic_bool g_peer_back;        /* reported since the pump last looked */
static atomic_bool g_peer_restarted;   /* … and it was a new session */

static void on_transport_link(void *arg, enum transport_link ev)
{
    (void)arg;
    if (ev == TRANSPORT_LINK_LOST) {
        link_set(LINK_DOWN, "the box does not answer");
        return;
    }
    if (ev == TRANSPORT_LINK_RESTARTED) atomic_store(&g_peer_restarted, true);
    atomic_store(&g_peer_back, true);
    link_set(LINK_STARTING, NULL);
}

static void pump_dump(const struct pump *p, const char *what,
                      const uint8_t *buf, ssize_t n)
{
    if (p->verbose <= 1) return;
    fprintf(stderr, "shim: %s %zd:", what, n);
    for (ssize_t k = 0; k < n && k < 64; ++k) fprintf(stderr, " %02x", buf[k]);
    fprintf(stderr, "\n");
}

static int pump_to_module(struct pump *p, const uint8_t *buf, size_t n)
{
    int rc = 0;
    /* Full write with bounded back-pressure: a single write() to a non-blocking
     * transport (USB/TCP/UART) silently drops the tail of a command frame on
     * EAGAIN/short-write.  ETH's fd is blocking → fast path.  With --bidcos rfd
     * is waiting for an answer meanwhile. */
    if (io_write_all(p->t->fd, buf, n, p->direct ? 500 : 2000) < 0) {
        fprintf(stderr, "shim: transport write (%zu bytes dropped): %s\n",
                n, strerror(errno));
        link_count_tx(0, n);
        rc = -1;
    } else {
        link_count_tx(n, 0);
    }
    cap_dump("TX", buf, (ssize_t)n);
    pump_dump(p, "tx", buf, (ssize_t)n);
    return rc;
}

/* From the client to the module, as soon as it is its turn. */
static void pump_pass(struct pump *p, const uint8_t *buf, size_t n)
{
    struct hold *h = &p->hold;
    if (h->until && n <= sizeof(h->buf) - h->len) {
        memcpy(h->buf + h->len, buf, n);
        h->len += n;
    } else {
        pump_to_module(p, buf, n);
    }
}

/* This command is the next one for the module.  See radio_dualcopro.h: if it has
 * the counter of the last one the module has taken, the module takes it for that
 * one.  HMIPServer begins to count at random, so every 256th time it would get the
 * name of the application when it asks for the SGTIN, and it asks only once.  So
 * put a harmless question in between if that may happen and it is not too late.
 * (When HMIPServer itself repeats a command, it uses a new counter.) */
static void pump_note_command(struct pump *p, uint8_t dst, uint8_t cnt, bool too_late)
{
    for (size_t i = 0; i < PARTS; ++i) {
        if (g_part[i].dst != dst) continue;
        struct sent *s = &p->sent[i];
        bool in_between = s->maybe[cnt] && !too_late;
        s->maybe[cnt] = true;
        s->cnt = cnt;
        if (!in_between) continue;

        uint8_t frame[HMU_MAX_FRAME_ESC], own = cnt ^ 0x80;
        int len = hmu_frame_encode(dst, own, &g_part[i].question, 1, frame, sizeof(frame));
        if (len < 0) continue;
        pump_to_module(p, frame, (size_t)len);
        s->maybe[own] = true;
        p->hold.until  = mono_ms() + PUMP_HOLD_MS;
        p->hold.dst    = dst;
        p->hold.cnt    = own;
        p->hold.answer = g_part[i].answer;
    }
}

/* If the module has taken the last command that was passed on, it can only be that
 * one. */
static void pump_note_answer(struct pump *p, uint8_t dst, uint8_t cnt,
                             const uint8_t *payload, size_t plen)
{
    if (p->hold.until && p->hold.dst == dst) return;    /* that one is still here */
    for (size_t i = 0; i < PARTS; ++i) {
        struct sent *s = &p->sent[i];
        if (g_part[i].dst != dst || s->cnt != cnt || plen < 2
            || payload[0] != g_part[i].answer || payload[1] == 0x02 /* busy */) continue;
        memset(s->maybe, false, sizeof(s->maybe));
        s->maybe[cnt] = true;
    }
}

static void on_client_frame(void *ctx, uint8_t dst, uint8_t cnt,
                            const uint8_t *payload, size_t plen)
{
    struct pump *p = ctx;
    hmip_setup_request(&p->setup, mono_ms(), dst, cnt, payload, plen);
    if (p->passing) pump_note_command(p, dst, cnt, p->cut);
}

static void on_frame_for_client(void *ctx, uint8_t dst, uint8_t cnt,
                                const uint8_t *payload, size_t plen)
{
    struct pump *p = ctx;
    /* not if we have asked, see pump_note_command() */
    if (p->hold.until && dst == p->hold.dst && cnt == p->hold.cnt) return;
    hmip_setup_answer(&p->setup, mono_ms(), dst, cnt, payload, plen);
}

static void pump_look_for_client(struct pump *p)
{
    if (!port_look_for_client(&p->port)) return;
    hmip_setup_reset(&p->setup);
    hmu_decoder_init(&p->from_client, on_client_frame, p);
    link_note_client(true);
}

static void pump_client_left(struct pump *p)
{
    hmip_setup_reset(&p->setup);
    port_client_left(&p->port);
    link_note_client(false);
}

static void pump_drop(struct pump *p, const uint8_t *buf, ssize_t n)
{
    p->dropped += (size_t)n;
    link_count_tx(0, (size_t)n);
    pump_dump(p, "dropped tx", buf, n);
}

static bool pump_module_usable(const struct pump *p)
{
    link_state_t s = link_get_state();
    return p->t->fd >= 0 && (s == LINK_UP || (s == LINK_STARTING && p->ask_end));
}

static int pump_direct_to_module(void *ctx, const uint8_t *frame, size_t n)
{
    struct pump *p = ctx;
    if (!pump_module_usable(p)) {
        pump_drop(p, frame, (ssize_t)n);
        return -1;
    }
    return pump_to_module(p, frame, n);
}

/* The module has answered our question, or it is not going to. */
static void pump_end_hold(struct pump *p)
{
    struct hold *h = &p->hold;
    size_t n = h->len;
    h->until = 0;
    h->len = 0;
    if (n == 0) return;
    if (p->t->fd >= 0 && link_get_state() == LINK_UP) pump_to_module(p, h->buf, n);
    else pump_drop(p, h->buf, (ssize_t)n);
}

/* Client → module */
static void pump_from_client(struct pump *p, short revents)
{
    uint8_t buf[2048];
    ssize_t n = read(p->port.master_fd, buf, sizeof(buf));
    if (n <= 0) {
        if (revents & POLLHUP) pump_client_left(p);
        /* EIO: closed just now, the next poll() will tell */
        else if (n < 0 && errno != EAGAIN && errno != EINTR && errno != EIO)
            fprintf(stderr, "shim: pty read: %s\n", strerror(errno));
        return;
    }
    p->passing = p->t->fd >= 0 && link_get_state() == LINK_UP;
    if (p->start_app) {
        p->cut = p->from_client.state != HMU_DEC_HUNT_MAGIC;
        hmu_decoder_feed(&p->from_client, buf, (size_t)n);
    }
    if (p->passing) pump_pass(p, buf, (size_t)n);
    else pump_drop(p, buf, n);
}

/* The client has been writing while the module was being started, and nobody has
 * read that.  Drop it; the link is not up yet.  hmip_setup.c gets to know it. */
static void pump_drop_waiting(struct pump *p)
{
    /* no longer than that, or a client that never stops would keep us here */
    for (int i = 0; i < 4 && p->port.client; ++i) {
        short ev = port_events(&p->port);
        if (!(ev & POLLIN)) return;
        pump_from_client(p, ev);
    }
}

/* Something that may take many seconds. */
struct job {
    void   (*work)(struct job *);
    struct transport *t;
    int      rc, err;           /* the result, and errno */
    int      done;              /* eventfd */
    /* job_start_app() only, see radio_dualcopro.h: */
    int      settle_ms;
    uint8_t  ask_first;
    char     tag[32];
    radio_start_event_t *ev;
};

static void job_open(struct job *j)
{
    j->rc = transport_open(j->t);
}

static void job_close(struct job *j)
{
    transport_close(j->t);
}

static void job_start_app(struct job *j)
{
    j->rc = radio_dualcopro_start_app(j->t->fd, j->settle_ms, j->ask_first,
                                      j->tag, sizeof(j->tag), j->ev, &g_stop);
}

static void job_flash(struct job *j)
{
    run_inline_flash(j->t);
}

static void *job_thread(void *arg)
{
    struct job *j = arg;
    j->work(j);
    j->err = errno;
    eventfd_write(j->done, 1);
    return NULL;
}

/* rfd relies on an answer to every command within 4 s; without one it takes the
 * answer to the previous command.  So with --bidcos/--hmip another thread does
 * the work, and this one goes on serving the two ports.  For direct.c the module
 * is away meanwhile, so it leaves the transport alone. */
static int pump_do(struct pump *p, struct job *j)
{
    pthread_t worker;
    if (p->direct) direct_module_down(p->direct);
    j->done = p->direct ? eventfd(0, EFD_CLOEXEC) : -1;
    if (j->done >= 0 && pthread_create(&worker, NULL, job_thread, j) == 0) {
        while (direct_poll(p->direct, j->done, PUMP_POLL_MS) == 0)
            if (g_stop && j->work != job_flash) pthread_kill(worker, SIGTERM);  /* wake it up */
        pthread_join(worker, NULL);
    } else {
        j->work(j);
        j->err = errno;
    }
    if (j->done >= 0) close(j->done);
    errno = j->err;
    return j->rc;
}

static int pump_open(struct pump *p)
{
    struct job j = { .work = job_open, .t = p->t };
    int rc = pump_do(p, &j);
    if (rc == 0) p->connected_at = mono_ms();
    return rc;
}

static void pump_close(struct pump *p)
{
    struct job j = { .work = job_close, .t = p->t };
    pump_do(p, &j);
}

/* Let time pass while the transport is not connected.  The client keeps
 * writing meanwhile; its bytes must not pile up in the PTY. */
static void pump_wait(struct pump *p, int ms)
{
    uint64_t end = mono_ms() + (uint64_t)ms;
    for (uint64_t now; !g_stop && (now = mono_ms()) < end; ) {
        /* never for long: a signal may come just before poll() */
        int step = p->direct || p->port.client ? PUMP_POLL_MS : PUMP_POLL_NO_CLIENT_MS;
        if ((uint64_t)step > end - now) step = (int)(end - now);
        if (p->direct) {
            if (direct_poll(p->direct, -1, step) < 0) return;
            continue;
        }
        pump_look_for_client(p);
        struct pollfd m = { .fd = p->port.client ? p->port.master_fd : -1, .events = POLLIN };
        if (poll(&m, 1, step) > 0) pump_from_client(p, m.revents);
    }
}

/* 1, 2, 4 … 30 s.  Not for a device at this computer: whoever plugs it in again
 * does not want to wait. */
static int pump_pause_s(const struct pump *p, int nth)
{
    int s = nth < 1 ? 0 : nth > 5 ? PUMP_RETRY_MAX_S : 1 << (nth - 1);
    return p->t->ops->local && s > PUMP_RETRY_LOCAL_S ? PUMP_RETRY_LOCAL_S : s;
}

/* Open the transport, however long it takes.  Returns -1 only on g_stop. */
static int pump_connect(struct pump *p, const char *why)
{
    struct transport *t = p->t;
    link_state_t down = link_get_state() == LINK_CONNECTING ? LINK_CONNECTING : LINK_DOWN;
    if (t->fd >= 0) pump_close(p);
    link_set(down, why);
    p->ask_end = 0;

    /* A connection that ends at once is no success: a server that already has a
     * client would be called without a pause. */
    bool brief = p->connected_at && mono_ms() - p->connected_at < PUMP_STABLE_MS;
    p->brief = brief ? p->brief + 1 : 0;
    int pause = pump_pause_s(p, p->brief);
    if (pause)
        fprintf(stderr, "CONC: %s connection to %s did not last — retry in %ds\n",
                t->label, t->target, pause);

    /* Nobody knows what has happened to the module until the next connection.  If
     * it was without power, HMIPServer has to set it up again.  Not every module
     * waits in its bootloader then, so that would go unnoticed. */
    if (p->connected_at) p->state_lost = true;

    int told = 0;
    uint64_t told_at = 0;
    for (int nth = 1;; ++nth) {
        pump_wait(p, pause * 1000);
        if (g_stop) return -1;
        if (pump_open(p) == 0) break;
        int err = errno;
        pause = pump_pause_s(p, nth);
        if (nth <= 5 || err != told || mono_ms() - told_at >= PUMP_RETRY_MAX_S * 1000u) {
            fprintf(stderr, "CONC: %s connect to %s failed: %s — retry in %ds\n",
                    t->label, t->target, strerror(err), pause);
            told = err;
            told_at = mono_ms();
        }
        link_set(down, strerror(err));
    }
    fprintf(stderr, "CONC: %s connected to %s\n", t->label, t->target);
    p->fresh = true;
    p->reset_seen = false;
    p->failed = false;
    p->start_at = 0;
    link_set(LINK_STARTING, NULL);
    return 0;
}

/* The module can be used: create the path a client waits for. */
static void pump_publish(struct pump *p)
{
    if (p->port.published) return;
    port_publish(&p->port);
    fprintf(stderr, "shim: raw-uart PTY %s <- %s <-> transport %s (%s)\n",
            p->port.slave_name, p->port.link_path, p->t->target, p->t->label);
}

static void watch_on_frame(void *ctx, uint8_t dst, uint8_t cnt,
                           const uint8_t *payload, size_t plen)
{
    struct pump *p = ctx;
    struct hold *h = &p->hold;
    /* A client on the raw port gets the application's message itself. */
    if (radio_dualcopro_is_bootloader_event(dst, payload, plen)
        || (p->direct && radio_dualcopro_is_application_event(dst, payload, plen))) {
        p->reset_seen = true;
        p->hello_dst = dst;
    }
    pump_note_answer(p, dst, cnt, payload, plen);
    if (h->until && dst == h->dst && cnt == h->cnt && plen > 0 && payload[0] == h->answer)
        h->until = mono_ms();
}

/* --start-app: the client has no way to get the module out of its bootloader,
 * so we do it — after every (re)connect and whenever the module was reset.
 * Returns -1 if the module is not running its application afterwards. */
static int pump_start_module(struct pump *p, radio_start_event_t *ev)
{
    struct transport *t = p->t;

    if (p->failed) {
        /* Transports with a reset line give the module another reset. */
        pump_close(p);
        /* The transport's thread is gone.  Forget a loss it reported just
         * before; from here on the new connection counts. */
        link_move(LINK_DOWN, LINK_STARTING, NULL);
        if (pump_open(p) < 0 && pump_connect(p, strerror(errno)) < 0) return -1;
        p->fresh = true;
        p->reset_seen = false;
    }
    /* If the module has said hello after its reset, it is ready to answer. */
    struct job j = {
        .work      = job_start_app,
        .t         = t,
        .settle_ms = !p->reset_seen && (p->fresh || p->state_lost) ? RADIO_START_SETTLE_MS : 0,
        .ask_first = p->reset_seen ? p->hello_dst : HMU_DST_COMMON,
        .ev        = ev,
    };
    p->reset_seen = false;
    if (pump_do(p, &j) < 0) return -1;
    link_note_module(j.tag, ev->started);
    snprintf(p->app, sizeof(p->app), "%s", j.tag);
    /* If the application has kept running, somebody else may have used it before.
     * One that has just started knows nothing yet, but it may still get commands
     * that have been on their way for a while. */
    for (size_t i = 0; i < PARTS; ++i) {
        if (!ev->started) memset(p->sent[i].maybe, true, sizeof(p->sent[i].maybe));
        p->sent[i].cnt = -1;
    }
    memset(p->sent[0].maybe, true, RADIO_START_COUNTERS);   /* those just now */
    p->bidcos_only = radio_dualcopro_tag_is_bidcos_only(j.tag);
    /* No other module has that firmware.  Knowing this, the API can check
     * whether the image for the update is the right one. */
    if (p->bidcos_only && !g_fw_hw_kind[0])
        snprintf(g_fw_hw_kind, sizeof(g_fw_hw_kind), "HM-MOD-RPI-PCB");
    return 0;
}

static void pump_start_failed(struct pump *p, const char *why)
{
    fprintf(stderr, "shim: %s — next attempt in %d s\n", why, PUMP_START_RETRY_MS / 1000);
    p->failed = true;
    /* It has been reset, or it may have been.  The next attempt may find the
     * application running; the client still has to be told. */
    p->state_lost = true;
    p->start_at = mono_ms() + PUMP_START_RETRY_MS;
    /* only the reason; the transport may have reported a loss meanwhile */
    link_move(LINK_STARTING, LINK_STARTING, why);
}

/* The application runs, but it is of no use to the client.  Trying again is no
 * use either: whatever can change this (an update, a reset, a new connection)
 * gets us back here anyway. */
static void pump_unsuitable(struct pump *p, const char *why, const char *advice)
{
    fprintf(stderr, "shim: ERROR — %s (%s)%s\n", why, p->app, advice);
    p->failed = p->fresh = p->reset_seen = false;
    p->state_lost = true;
    p->start_at = UINT64_MAX;
    link_move(LINK_STARTING, LINK_STARTING, why);
}

static const char *pump_why_not_started(const radio_start_event_t *ev)
{
    return ev->found[0] ? "module does not leave its bootloader" : "module does not answer";
}

static void pump_ask_again(struct pump *p, const struct hmip_command *q)
{
    uint8_t frame[HMU_MAX_FRAME_ESC];
    int len = hmu_frame_encode(HMU_DST_COMMON, q->cnt, &q->cmd, 1, frame, sizeof(frame));
    if (len < 0) return;
    fprintf(stderr, "shim: repeating the client's question to the module\n");
    pump_note_command(p, HMU_DST_COMMON, q->cnt, false);
    pump_pass(p, frame, (size_t)len);
}

/* Tell the client that the module's application has started.  msg is what the
 * module has said, radio_dualcopro_start_app() took it off the stream.  If that
 * got lost (len 0), say the same in its place. */
static void pump_tell_started(struct pump *p, const uint8_t *msg, size_t len)
{
    uint8_t frame[HMU_MAX_FRAME_ESC];
    bool own = len == 0;
    if (own) {
        struct link_info li;
        link_get(&li);
        uint8_t hello[1 + sizeof(li.module)] = { 0x00 };
        size_t n = strcspn(li.module, " ");
        memcpy(hello + 1, li.module, n);
        int rc = hmu_frame_encode(HMU_DST_COMMON, 0, hello, n + 1, frame, sizeof(frame));
        msg = frame;
        len = rc < 0 ? 0 : (size_t)rc;
    }
    if (!len || io_write_all(p->port.master_fd, msg, len, 2000) < 0) {
        fprintf(stderr, "shim: client could not be told about the module restart\n");
        return;
    }
    pump_dump(p, own ? "rx (from bmcond)" : "rx", msg, (ssize_t)len);
    if (own) return;
    cap_dump("RX", msg, (ssize_t)len);
    link_count_rx(len, 0);
}

/* --start-app: make the client set the module up (again).  ev is NULL if the
 * application has not just been started. */
static void pump_set_up(struct pump *p, const radio_start_event_t *ev)
{
    const struct hmip_command *q = hmip_setup_question(&p->setup);
    if (ev || !q) pump_tell_started(p, ev ? ev->frame : NULL, ev ? ev->len : 0);
    if (q) pump_ask_again(p, q);
}

/* The transport is connected: get the module ready, then let bytes through. */
static void pump_start(struct pump *p)
{
    radio_start_event_t ev = {0};

    pump_end_hold(p);           /* from before: too late for that */
    if (p->start_app && pump_start_module(p, &ev) < 0) {
        if (!g_stop) pump_start_failed(p, pump_why_not_started(&ev));
        return;
    }
    p->failed = p->fresh = p->reset_seen = false;
    p->start_at = 0;
    hmu_decoder_init(&p->watch, watch_on_frame, p);
    hmu_decoder_init(&p->to_client, on_frame_for_client, p);

    if (p->start_app && p->bidcos_only) {
        /* HMIPServer would ask its first question and wait for ever. */
        pump_unsuitable(p, "the module's firmware knows BidCoS only, it needs an update",
                        ": HMIPServer needs DualCoPro_App");
        return;
    }
    /* If HMIPServer has to begin again, it does not wait for the answers to its
     * earlier commands any more.  One of them, a telegram, would keep the module
     * busy for five seconds, and HMIPServer would not get through. */
    if (p->start_app && (ev.started || p->state_lost || hmip_setup_running(&p->setup)))
        pump_drop_waiting(p);

    pump_publish(p);            /* first: whoever waits for "ready" opens it at once */
    if (!link_move(LINK_STARTING, LINK_UP, NULL)) {
        /* Lost again in the meantime, before the client could be told. */
        if (ev.started) p->state_lost = true;
        return;
    }
    if (p->dropped)
        fprintf(stderr, "shim: %zu bytes from the client were dropped, the module "
                "was not reachable\n", p->dropped);
    p->dropped = 0;

    if (!p->start_app) return;

    pump_look_for_client(p);
    if (p->port.client && (ev.started || p->state_lost || hmip_setup_running(&p->setup))) {
        pump_set_up(p, ev.started ? &ev : NULL);
        hmip_setup_begins(&p->setup, mono_ms());
    }
    p->state_lost = false;
}

/* The same for --bidcos/--hmip, in two steps: start the application and ask it
 * a few things … */
static void pump_start_direct(struct pump *p)
{
    radio_start_event_t ev = {0};
    if (pump_start_module(p, &ev) < 0) {
        if (!g_stop) pump_start_failed(p, pump_why_not_started(&ev));
        return;
    }
    if (!direct_can_serve(p->direct, p->app)) {
        pump_unsuitable(p, "the module's firmware does not support this mode", "");
        return;
    }
    p->fresh = p->reset_seen = false;
    p->start_at = 0;
    hmu_decoder_init(&p->watch, watch_on_frame, p);
    p->ask_end = mono_ms() + PUMP_ASK_MS;
    direct_module_up(p->direct, p->app, ev.started || p->state_lost);
    p->state_lost = false;      /* direct.c keeps it in mind from here on */
}

/* … and as soon as it has answered, let the servers in.  Returns -1 if that is not
 * possible. */
static int pump_finish_direct(struct pump *p)
{
    if (direct_ready(p->direct)) {
        p->ask_end = 0;
        p->failed = false;
        if (direct_begin(p->direct) < 0) return -1; /* first, as in pump_start() */
        link_move(LINK_STARTING, LINK_UP, NULL);    /* unless lost again */
    } else if (mono_ms() >= p->ask_end) {
        p->ask_end = 0;
        direct_module_down(p->direct);
        pump_start_failed(p, "module does not answer");
    } else if (direct_silent(p->direct)) {
        direct_module_late(p->direct);      /* ask again from the beginning */
    }
    return 0;
}

/* Module → client.  Returns -1 if the transport is gone. */
static int pump_from_module(struct pump *p)
{
    uint8_t buf[2048];
    ssize_t n = read(p->t->fd, buf, sizeof(buf));
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return 0;
    if (n <= 0) {
        const char *why = n < 0 ? strerror(errno) : "connection closed";
        fprintf(stderr, "shim: transport read returned %zd (%s) — reconnect\n", n, why);
        return pump_connect(p, why);
    }
    cap_dump("RX", buf, n);

    if (p->start_app) {
        hmu_decoder_feed(&p->watch, buf, (size_t)n);
        if (p->reset_seen) {
            /* Not for the client: it cannot leave the bootloader anyway, and it
             * will be told once the application is running again. */
            fprintf(stderr, "shim: module was reset — starting its application\n");
            p->failed = false;
            p->state_lost = true;
            p->start_at = p->ask_end = 0;
            link_move(LINK_UP, LINK_STARTING, "module was reset");
            link_count_rx(0, (size_t)n);
            pump_dump(p, "dropped rx", buf, n);
            return 0;
        }
    }

    if (p->direct) {
        bool usable = pump_module_usable(p);
        link_count_rx(usable ? (size_t)n : 0, usable ? 0 : (size_t)n);
        pump_dump(p, usable ? "rx" : "dropped rx", buf, n);
        if (usable) direct_from_module(p->direct, buf, (size_t)n);
        return 0;
    }

    /* Look again right now: for a client that left since the last poll() these
     * bytes would stay behind and greet the next one. */
    pump_look_for_client(p);
    bool pass = link_get_state() == LINK_UP && !(port_events(&p->port) & POLLHUP);
    if (pass && io_write_all(p->port.master_fd, buf, (size_t)n, 2000) < 0) {
        /* Bounded back-pressure as above, for a client that does not read. */
        fprintf(stderr, "shim: pty write (%zd bytes dropped): %s\n", n, strerror(errno));
        pass = false;
    }
    if (pass && p->start_app) hmu_decoder_feed(&p->to_client, buf, (size_t)n);
    link_count_rx(pass ? (size_t)n : 0, pass ? 0 : (size_t)n);
    pump_dump(p, pass ? "rx" : "dropped rx", buf, n);
    return 0;
}

/* --bidcos/--hmip: the module has not answered anything for some seconds. */
static int pump_silent(struct pump *p)
{
    static const char why[] = "module does not answer";
    int queued = 0;
    fprintf(stderr, "shim: %s\n", why);
    /* Commands that are still here, e.g. because a TCP connection is stalled, must
     * not reach it later.  The connection goes, and they with it. */
    if (ioctl(p->t->fd, TIOCOUTQ, &queued) == 0 && queued > 0) {
        tcflush(p->t->fd, TCOFLUSH);
        return pump_connect(p, why);
    }
    /* Otherwise it may only be late.  If not, pump_finish_direct() gives up. */
    p->ask_end = mono_ms() + PUMP_LATE_MS;
    direct_module_late(p->direct);
    link_move(LINK_UP, LINK_STARTING, why);
    return 0;
}

/* Firmware update requested through the API?  Nothing else touches the
 * transport until it is finished. */
static int pump_flash(struct pump *p)
{
    pthread_mutex_lock(&g_flash_mu);
    int do_flash = g_flash_request;
    if (do_flash) g_flash_request = 0;
    pthread_mutex_unlock(&g_flash_mu);
    if (!do_flash) return 0;

    FILE *busy = fopen("/var/run/bmcd-flash-busy", "w");
    if (busy) { fprintf(busy, "%ld\n", (long)time(NULL)); fclose(busy); }
    link_set(LINK_STARTING, "firmware update");
    p->ask_end = 0;
    struct job j = { .work = job_flash, .t = p->t };
    pump_do(p, &j);
    unlink("/var/run/bmcd-flash-busy");
    pthread_mutex_lock(&g_flash_mu);
    bool untouched = g_flash_status == 2;
    pthread_cond_broadcast(&g_flash_done_cv);
    pthread_mutex_unlock(&g_flash_mu);

    if (!untouched) p->state_lost = true;
    p->start_at = 0;
    if (p->t->fd >= 0) return 0;
    /* Re-open failed mid-flash, e.g. the USB device dropped during the reset
     * pulse.  Nothing would ever watch the transport again. */
    fprintf(stderr, "shim: transport down after inline-flash — reconnecting\n");
    return pump_connect(p, "lost during the firmware update");
}

/* What the transport's thread has reported since the last call. */
static void pump_peer(struct pump *p)
{
    if (atomic_exchange(&g_peer_restarted, false)) {
        p->state_lost = true;
        p->reset_seen = false;      /* that was before the module was reset again */
        link_move(LINK_UP, LINK_STARTING, NULL);
    }
    if (atomic_exchange(&g_peer_back, false)) {
        /* Whatever made the last attempt fail may be over. */
        p->failed = false;
        p->start_at = p->ask_end = 0;
    }
}

/* Has the link come back while we were waiting?  Then the module has to be started
 * before anybody reads what it sends.  Otherwise pump_peer() would take its hello
 * for one from before. */
static bool pump_has_to_start(const struct pump *p)
{
    return atomic_load(&g_peer_back)
        || (link_get_state() == LINK_STARTING && !p->ask_end && mono_ms() >= p->start_at);
}

static void pump_stopped(void)
{
    struct link_info li;
    link_get(&li);
    fprintf(stderr, "shim: stop — tx=%llu rx=%llu\n",
            (unsigned long long)li.tx_bytes, (unsigned long long)li.rx_bytes);
    if (g_cap) { fclose(g_cap); g_cap = NULL; }
}

static int pump_run(struct pump *p)
{
    if (port_open(&p->port) < 0) return 1;
    hmu_decoder_init(&p->watch, watch_on_frame, p);
    cap_open();

    while (!g_stop) {
        if (pump_flash(p) < 0) break;
        pump_peer(p);
        if (link_get_state() == LINK_STARTING && mono_ms() >= p->start_at)
            pump_start(p);
        if (g_stop) break;

        pump_look_for_client(p);
        if (p->start_app && link_get_state() == LINK_UP
            && hmip_setup_stopped(&p->setup, mono_ms())) {
            fprintf(stderr, "shim: the client has not finished setting the module up — once more\n");
            pump_set_up(p, NULL);
        }
        bool hold = p->hold.until != 0;
        struct pollfd pfd[2] = {
            { .fd = p->t->fd,                                        .events = POLLIN },
            { .fd = p->port.client && !hold ? p->port.master_fd : -1, .events = POLLIN },
        };
        int r = poll(pfd, 2, hold                         ? PUMP_POLL_HOLD_MS
                           : !p->port.client              ? PUMP_POLL_NO_CLIENT_MS
                           : link_get_state() != LINK_UP  ? PUMP_POLL_NO_LINK_MS
                                                          : PUMP_POLL_MS);
        if (r < 0) {
            if (errno == EINTR) continue;
            fprintf(stderr, "shim: poll: %s\n", strerror(errno));
            break;
        }
        if (pump_has_to_start(p)) continue;

        if (pfd[0].revents && pump_from_module(p) < 0) break;
        if (p->hold.until && mono_ms() >= p->hold.until) pump_end_hold(p);
        /* pump_from_module() may have taken long: another client by now? */
        if (pfd[1].revents && p->port.client) pump_from_client(p, port_events(&p->port));
    }

    pump_stopped();
    port_close(&p->port);
    return 0;
}

/* --bidcos/--hmip: direct.c serves the two ports. */
static int pump_run_direct(struct pump *p)
{
    int rc = 0;
    hmu_decoder_init(&p->watch, watch_on_frame, p);
    cap_open();

    while (!g_stop) {
        if (pump_flash(p) < 0) break;
        pump_peer(p);
        /* Before the module is started: rfd's commands do not wait longer than
         * for any other reason. */
        if (!pump_module_usable(p)) direct_module_down(p->direct);
        if (link_get_state() == LINK_STARTING) {
            if (p->ask_end) rc = pump_finish_direct(p) < 0;
            else if (mono_ms() >= p->start_at) pump_start_direct(p);
        }
        if (g_stop || rc) break;

        int ev = direct_poll(p->direct, p->t->fd,
                             pump_module_usable(p) ? PUMP_POLL_MS : PUMP_POLL_NO_LINK_MS);
        if (ev < 0) break;
        if (pump_has_to_start(p)) continue;
        if (ev && pump_from_module(p) < 0) break;
        if (!p->ask_end && direct_silent(p->direct) && pump_silent(p) < 0) break;
    }

    pump_stopped();
    return rc;
}

/* ─── CLI parsing helpers ────────────────────────────────────────────── */

static int parse_hmid(const char *s, uint8_t out[3])
{
    int got = 0, v = 0, hi_set = 0;
    for (const char *p = s; *p && got < 3; ++p) {
        if (*p == ':' || *p == '-' || *p == ' ') continue;
        int c;
        if (*p >= '0' && *p <= '9') c = *p - '0';
        else if (*p >= 'a' && *p <= 'f') c = *p - 'a' + 10;
        else if (*p >= 'A' && *p <= 'F') c = *p - 'A' + 10;
        else return -1;
        if (!hi_set) { v = c << 4; hi_set = 1; }
        else { v |= c; out[got++] = (uint8_t)v; hi_set = 0; }
    }
    return got == 3 ? 0 : -1;
}

static int parse_sgtin(const char *s, uint8_t out[12])
{
    int got = 0, v = 0, hi_set = 0;
    for (const char *p = s; *p && got < 12; ++p) {
        if (*p == ':' || *p == '-' || *p == ' ') continue;
        int c;
        if (*p >= '0' && *p <= '9') c = *p - '0';
        else if (*p >= 'a' && *p <= 'f') c = *p - 'a' + 10;
        else if (*p >= 'A' && *p <= 'F') c = *p - 'A' + 10;
        else return -1;
        if (!hi_set) { v = c << 4; hi_set = 1; }
        else { v |= c; out[got++] = (uint8_t)v; hi_set = 0; }
    }
    return got == 12 ? 0 : -1;
}

static int parse_firmware(const char *s, uint8_t out[3])
{
    unsigned a = 0, b = 0, c = 0;
    if (sscanf(s, "%u.%u.%u", &a, &b, &c) != 3) return -1;
    if (a > 255 || b > 255 || c > 255) return -1;
    out[0] = (uint8_t)a; out[1] = (uint8_t)b; out[2] = (uint8_t)c;
    return 0;
}

/* "VID:PID" für -U; reject everything else. */
static int looks_like_vid_pid(const char *s)
{
    unsigned v = 0, p = 0;
    return sscanf(s, "%x:%x", &v, &p) == 2;
}

static void usage(const char *prog)
{
    fprintf(stderr,
        "busmatic-concentrator  v" FW_VERSION_STRING "  (built " FW_BUILD_DATE ")\n"
        "Userspace path to HomeMatic radio modules.  Replaces piVCCU's hb_rf_usb_2 /\n"
        "hb_rf_eth / generic_raw_uart kernel modules, and on request multimacd too.\n"
        "\n"
        "Usage: %s -U|-t|-N|-E <spec> --raw-uart=PATH [options]\n"
        "       %s -U|-t|-N|-E <spec> --bidcos=PATH --hmip=PATH [options]\n"
        "\n"
        "Transport (exactly one, default `-U 1b1f:c020`):\n"
        "  -t DEV               local UART device (e.g. /dev/ttyAMA0)\n"
        "  -b BAUD              its speed                  (default: 115200)\n"
        "  -N HOST:PORT         TCP (e.g. 127.0.0.1:5000 for ser2net)\n"
        "  -U VID:PID           USB through libusb (1b1f:c020 = HmIP-RFUSB)\n"
        "  -E HOST[:PORT]       HB-RF-ETH box, UDP (default port 3008)\n"
        "\n"
        "PTY for one program that does the rest itself:\n"
        "  --raw-uart=PATH      Symlink to the PTY, e.g. /dev/raw-uart.  multimacd or\n"
        "                       HMIPServer opens this path.  It appears as soon as the\n"
        "                       module can be used.\n"
        "  --start-app          Keep the module's application running: start it from\n"
        "                       the bootloader now, after every reconnect and after\n"
        "                       every reset of the module.  For HMIPServer directly on\n"
        "                       the PTY; do not use it with multimacd, which starts the\n"
        "                       module itself.\n"
        "\n"
        "PTYs for rfd and HMIPServer without multimacd (instead of --raw-uart):\n"
        "  --bidcos=PATH        Symlink to the PTY for rfd (ComPortFile, type CCU2)\n"
        "  --hmip=PATH          Symlink to the PTY for HMIPServer (Adapter.1.Port)\n"
        "                       One of the two is enough.  They appear as soon as the\n"
        "                       module can be used; --start-app is implied.\n"
        "  --bidcos=unix:PATH   The same with a Unix socket instead of a PTY, for servers\n"
        "  --hmip=unix:PATH     in other containers.  PATH has to be absolute.  rfd and\n"
        "                       HMIPServer cannot open a socket; a helper such as socat\n"
        "                       has to make a PTY of it where they run.\n"
        "\n"
        "Identity snapshot (for confgen and the JSON API):\n"
        "  -H HMID              3 bytes hex                (default: 32f1df)\n"
        "  -S SERIAL            10 ASCII characters        (default: BMC0000001)\n"
        "  -F FW                M.m.p                      (default: 2.8.6)\n"
        "  -G SGTIN             24 hex digits (12 bytes)\n"
        "\n"
        "Configuration and logging:\n"
        "  -C                   confgen: write /etc/config/rfd.conf and\n"
        "                       /var/run/bmcd-config.json (backup *.bmcd-pre)\n"
        "  -D                   confgen dry-run\n"
        "  -B                   Force the module into its bootloader once before the\n"
        "                       PTY appears (recovery tool, not for normal use)\n"
        "  -v                   verbose\n"
        "  -V                   very verbose (hex dump of all bytes)\n"
        "  -h                   this help\n"
        "\n"
        "Environment:\n"
        "  BMCOND_API_BIND      Address the API and web interface listen on, port 9126\n"
        "                       (default: 127.0.0.1).  There is no login, and the API can\n"
        "                       change the configuration and update the module's\n"
        "                       firmware.  Use 0.0.0.0 only in a trusted network.\n"
        "  BMCOND_API_PORT      Another port than 9126, 0 = no API at all\n",
        prog, prog);
}

/* ─── main ───────────────────────────────────────────────────────────── */

int main(int argc, char *argv[])
{
    bridge_state_t bridge;
    bridge_init(&bridge);

    /* Stale-config-cleanup: alte bmcd-config.json aus VORHERIGEM Start
     * löschen, BEVOR confgen_emit (nach erfolgreichem Probe) eine neue
     * schreibt.  Sonst zeigt das Frontend nach Transport-Wechsel
     * weiterhin die Modul-Daten der vorigen Backend-Identität — selbst
     * wenn der neue Transport (z.B. nicht-resolvbares mDNS-Ziel) gar
     * nicht öffnet. */
    if (unlink("/var/run/bmcd-config.json") == 0) {
        fprintf(stderr, "CONC: removed stale /var/run/bmcd-config.json\n");
    }

    /* Backend-Specification — exakt eins. */
    char     be_path[128]  = {0};
    int      be_is_tcp     = 0;
    int      be_is_usb     = 0;
    int      be_is_eth     = 0;
    int      baud          = B115200;

    char     raw_uart_link[128] = {0};
    char     bidcos_link[128]   = {0};
    char     hmip_link[128]     = {0};

    int      verbose      = 0;
    int      very_verbose = 0;
    int      conf_emit    = 0;
    int      conf_dry     = 0;
    int      force_bl     = 0;
    int      start_app    = 0;

    static struct option long_opts[] = {
        { "raw-uart",  required_argument, 0, 0x102 },
        { "start-app", no_argument,       0, 0x103 },
        { "bidcos",    required_argument, 0, 0x104 },
        { "hmip",      required_argument, 0, 0x105 },
        { 0, 0, 0, 0 }
    };

    /* Legacy: -U/-N/-t/-E also take a value with a name in front of it,
     * `name=value` (e.g. `rfusb=1b1f:c020`).  There is only one module, so
     * the name is ignored.  Start scripts written for several modules work
     * unchanged that way.
     * `name` may only contain [a-zA-Z0-9_-]; otherwise nothing is cut off.
     * A value without `=`, such as `1b1f:c020`, stays as it is. */
    #define STRIP_BACKEND_NAME(dst, cap) do { \
        const char *eq = strchr(optarg, '='); \
        const char *src = optarg; \
        if (eq && eq != optarg) { \
            bool ok = true; \
            for (const char *q = optarg; q < eq; ++q) { \
                if (!((*q >= 'a' && *q <= 'z') || (*q >= 'A' && *q <= 'Z') \
                      || (*q >= '0' && *q <= '9') || *q == '_' || *q == '-')) { \
                    ok = false; break; \
                } \
            } \
            if (ok) src = eq + 1; \
        } \
        snprintf(dst, cap, "%s", src); \
    } while (0)

    int c;
    while ((c = getopt_long(argc, argv, "t:N:U:E:b:H:S:F:G:vVCDBh",
                              long_opts, NULL)) != -1) {
        switch (c) {
        case 't':
            if (be_path[0]) {
                fprintf(stderr, "CONC: nur ein Backend erlaubt (-t/-N/-U/-E)\n");
                return 2;
            }
            STRIP_BACKEND_NAME(be_path, sizeof(be_path));
            /* be_is_uart implied — handled in fallback branch */
            break;
        case 'N':
            if (be_path[0]) {
                fprintf(stderr, "CONC: nur ein Backend erlaubt (-t/-N/-U/-E)\n");
                return 2;
            }
            STRIP_BACKEND_NAME(be_path, sizeof(be_path));
            be_is_tcp = 1;
            break;
        case 'U':
            if (be_path[0]) {
                fprintf(stderr, "CONC: nur ein Backend erlaubt (-t/-N/-U/-E)\n");
                return 2;
            }
            STRIP_BACKEND_NAME(be_path, sizeof(be_path));
            if (!looks_like_vid_pid(be_path)) {
                fprintf(stderr, "CONC: -U erwartet VID:PID hex (got '%s')\n", be_path);
                return 2;
            }
            be_is_usb = 1;
            break;
        case 'E':
            if (be_path[0]) {
                fprintf(stderr, "CONC: nur ein Backend erlaubt (-t/-N/-U/-E)\n");
                return 2;
            }
            STRIP_BACKEND_NAME(be_path, sizeof(be_path));
            be_is_eth = 1;
            break;
        case 'b': {
            int b = atoi(optarg);
            switch (b) {
            case 9600:   baud = B9600;   break;
            case 19200:  baud = B19200;  break;
            case 38400:  baud = B38400;  break;
            case 57600:  baud = B57600;  break;
            case 115200: baud = B115200; break;
            case 230400: baud = B230400; break;
            default: fprintf(stderr, "unsupported baud: %s\n", optarg); return 2;
            }
            break;
        }
        case 'H':
            if (parse_hmid(optarg, bridge.hmid) < 0) {
                fprintf(stderr, "bad HMID: %s\n", optarg); return 2;
            }
            break;
        case 'S':
            if (strlen(optarg) != 10) {
                fprintf(stderr, "serial must be exactly 10 chars\n"); return 2;
            }
            memcpy(bridge.serial, optarg, 10);
            bridge.serial[10] = 0;
            break;
        case 'F':
            if (parse_firmware(optarg, bridge.firmware) < 0) {
                fprintf(stderr, "bad firmware version\n"); return 2;
            }
            break;
        case 'G':
            if (parse_sgtin(optarg, bridge.sgtin) < 0) {
                fprintf(stderr, "bad SGTIN (need 24 hex chars): %s\n", optarg); return 2;
            }
            break;
        case 'C': conf_emit = 1; break;
        case 'D': conf_dry  = 1; break;
        case 'B': force_bl  = 1; break;
        case 'v': verbose = 1; break;
        case 'V': verbose = 1; very_verbose = 1; break;
        case 0x102:
            snprintf(raw_uart_link, sizeof(raw_uart_link), "%s", optarg);
            break;
        case 0x103: start_app = 1; break;
        case 0x104: snprintf(bidcos_link, sizeof(bidcos_link), "%s", optarg); break;
        case 0x105: snprintf(hmip_link,   sizeof(hmip_link),   "%s", optarg); break;
        case 'h': usage(argv[0]); return 0;
        default:  usage(argv[0]); return 2;
        }
    }

    /* Default: HmIP-RFUSB via libusb-direct (`1b1f:c020`).  Das ist der
     * canonical use-case — lokaler eq-3-Stick am USB-Port.  User kann
     * jeden anderen Transport mit -t/-N/-U/-E explizit setzen. */
    if (!be_path[0]) {
        snprintf(be_path, sizeof(be_path), "1b1f:c020");
        be_is_usb = 1;
        fprintf(stderr, "CONC: kein Backend angegeben — Default -U 1b1f:c020 (HmIP-RFUSB)\n");
    }
    bool two_ports = bidcos_link[0] || hmip_link[0];
    if (!raw_uart_link[0] == !two_ports) {
        fprintf(stderr, "CONC: either --raw-uart=PATH or --bidcos=PATH and/or --hmip=PATH "
                        "is required\n");
        usage(argv[0]);
        return 2;
    }
    if (port_socket_path(raw_uart_link)) {
        fprintf(stderr, "CONC: --raw-uart cannot be a socket: multimacd needs a terminal, "
                        "and for HMIPServer there is --hmip\n");
        return 2;
    }
    const char *bidcos_socket = port_socket_path(bidcos_link);
    const char *hmip_socket   = port_socket_path(hmip_link);
    const char *fault = bidcos_socket ? port_socket_fault(bidcos_socket) : NULL;
    if (fault) {
        fprintf(stderr, "CONC: --bidcos=%s: %s\n", bidcos_link, fault);
        return 2;
    }
    fault = hmip_socket ? port_socket_fault(hmip_socket) : NULL;
    if (fault) {
        fprintf(stderr, "CONC: --hmip=%s: %s\n", hmip_link, fault);
        return 2;
    }
    if (two_ports && !strcmp(bidcos_socket ? bidcos_socket : bidcos_link,
                             hmip_socket ? hmip_socket : hmip_link)) {
        fprintf(stderr, "CONC: --bidcos and --hmip need a path each\n");
        return 2;
    }
    if (two_ports) start_app = 1;

    signal(SIGINT,  on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    /* A symlink left behind by a killed instance points to a PTY that is gone,
     * or belongs to somebody else by now.  Whoever waits for the path must not
     * find it before the module can be used. */
    const char *links[] = { raw_uart_link, bidcos_link, hmip_link };
    for (size_t i = 0; i < sizeof(links) / sizeof(links[0]); ++i) {
        struct stat lst;
        if (links[i][0] && lstat(links[i], &lst) == 0 && S_ISLNK(lst.st_mode)) unlink(links[i]);
    }

    /* Early API-Start — JSON-API ist verfügbar bevor (potenziell lange
     * retryende) Transport-Setup beginnt. */
    char ts_buf[256] = "";
    const char *cfg_path     = getenv("BMCOND_CFG_PATH");
    const char *sources_path = getenv("BMCOND_SOURCES_JSON");
    if (!sources_path || !*sources_path) {
        sources_path = (access("/data/etc-config", W_OK) == 0)
                     ? "/data/etc-config/bmcond.sources.json"
                     : "/etc/bmcond/sources.json";
    }
    const char *transport_letter = be_is_usb ? "usb"
                                 : be_is_tcp ? "tcp"
                                 : be_is_eth ? "eth"
                                 : "uart";
    snprintf(ts_buf, sizeof(ts_buf), "%s=%s", transport_letter, be_path);

    struct api_context apictx = {
        .port           = 9126,
        .bridge         = &bridge,
        .cfg_transport  = ts_buf,
        .cfg_bidcos     = two_ports ? bidcos_link : "/dev/mmd_bidcos",
        .cfg_hmip       = two_ports ? hmip_link   : "/dev/mmd_hmip",
        .cfg_extra      = (verbose ? (very_verbose ? "-V -C" : "-v -C") : "-C"),
        .cfg_path       = cfg_path,
        .sources_path   = sources_path,
    };
    const char *port_env = getenv("BMCOND_API_PORT");
    if (port_env && *port_env) {
        char *end;
        long v = strtol(port_env, &end, 10);
        if (*end || v < 0 || v > 65535) {
            fprintf(stderr, "CONC: BMCOND_API_PORT must be a port number, or 0 for no API\n");
            return 2;
        }
        apictx.port = (int)v;
    }
    if (apictx.port) api_init(&apictx);

    /* Transport-Setup. */
    struct transport *t = NULL;
    if (be_is_usb)       t = transport_usb_new_str(be_path, 115200);
    else if (be_is_tcp)  t = transport_tcp_new(be_path);
    else if (be_is_eth)  t = transport_eth_new(be_path);
    else                 t = transport_uart_new(be_path, baud);

    if (!t) {
        fprintf(stderr, "CONC: transport_new(%s) failed: %s\n",
                be_path, strerror(errno));
        api_shutdown();
        return 1;
    }
    struct pump pump = {
        .t          = t,
        .verbose    = verbose + (very_verbose ? 1 : 0),
        .start_app  = start_app,
        .port       = { .tag = "shim", .link_path = raw_uart_link,
                        .verbose = verbose, .master_fd = -1 },
    };
    if (two_ports) {
        struct direct_cfg dc = {
            .bidcos_path = bidcos_link[0] ? bidcos_link : NULL,
            .hmip_path   = hmip_link[0]   ? hmip_link   : NULL,
            .verbose     = pump.verbose,
            .to_module   = pump_direct_to_module,
            .ctx         = &pump,
        };
        pump.direct = direct_new(&dc);
        if (!pump.direct) {
            transport_free(t);
            api_shutdown();
            return 1;
        }
    }
    t->on_link = on_transport_link;
    if (pump_connect(&pump, NULL) < 0) {
        direct_free(pump.direct);
        transport_free(t);
        api_shutdown();
        return 1;
    }

    /* Hardware-Identifikation (vor multimacd-Übergabe).
     * Kein boot_to_app im shim-Mode by default — multimacd macht eigenen
     * Boot-Handshake.  Wir machen nur passive hw_identify falls confgen
     * was schreiben soll. */
    hw_radio_info_t hw;
    memset(&hw, 0, sizeof(hw));
    hw_identify(t->fd, t->target, &hw);
    if (hw.devinfo[0]) {
        fprintf(stderr, "CONC: backend = %s  [%s]%s%s\n",
                hw_kind_name(hw.kind), hw.devinfo,
                hw.dual_stack ? "  dual-stack(BidCoS+HmIP)" : "",
                hw.supports_radio_reset ? "  hw-reset" : "");
    } else {
        fprintf(stderr, "CONC: backend = %s\n", t->target);
    }

    /* Boot-to-App + read-only Inventarisierung — nur wenn confgen aktiv
     * ist (sonst wäre der Probe-Verkehr stören für multimacd's eigene
     * Boot-Sequenz). */
    char app_tag[32] = {0};
    uint8_t  probed_sgtin[12] = {0};
    bool     probed_sgtin_valid = false;
    uint8_t  probed_fw[3] = {0};
    bool     probed_fw_valid = false;
    copro_hw_type_t probed_hw = 0;
    bool     probed_hw_valid = false;

    if (conf_emit) {
        fprintf(stderr, "CONC: boot-to-app probe (for confgen)\n");
        if (radio_dualcopro_boot_to_app(t->fd, app_tag, sizeof(app_tag)) == 0) {
            link_note_module(app_tag, false);
            pump.fresh = false;     /* no reset pending, --start-app need not wait */
            const char *fw_hint = radio_dualcopro_tag_incompatible_hint(app_tag);
            if (fw_hint) {
                fprintf(stderr, "CONC: ERROR — %s\n", fw_hint);
            }
            /* Inventur-Queries (SGTIN/Version/HW-Typ) funktionieren auch mit
             * HMIP_TRX_App — nur der multimacd-Stack nicht. */
            int is_dualcopro = (radio_dualcopro_tag_is_dualcopro_app(app_tag) ||
                                strcmp(app_tag, "HMIP_TRX_App") == 0);
            if (is_dualcopro) {
                if (copro_query_sgtin(t->fd, probed_sgtin, 0) == 0) {
                    probed_sgtin_valid = true;
                    fprintf(stderr,
                        "CONC: verified SGTIN="
                        "%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X\n",
                        probed_sgtin[0], probed_sgtin[1], probed_sgtin[2],
                        probed_sgtin[3], probed_sgtin[4], probed_sgtin[5],
                        probed_sgtin[6], probed_sgtin[7], probed_sgtin[8],
                        probed_sgtin[9], probed_sgtin[10], probed_sgtin[11]);
                }
                if (copro_query_app_version(t->fd, probed_fw, 0) == 0) {
                    probed_fw_valid = true;
                    fprintf(stderr, "CONC: verified FW=%u.%u.%u\n",
                            probed_fw[0], probed_fw[1], probed_fw[2]);
                }
                if (copro_query_mcu_type(t->fd, &probed_hw, 0) == 0) {
                    probed_hw_valid = true;
                    char sgtin_hex[28] = {0};
                    for (int k = 0; k < 12; ++k)
                        sprintf(sgtin_hex + k*2, "%02X", probed_sgtin[k]);
                    fprintf(stderr,
                        "CONC: verified hw_type=%s (enum=%d)\n",
                        copro_hw_type_name(probed_hw,
                            probed_sgtin_valid ? sgtin_hex : NULL),
                        (int)probed_hw);
                }
                /* The first thing HMIPServer asks here is the version, as it is the
                 * SGTIN at the other part.  Should it happen to use the counter
                 * of our last question, it has to get the right answer. */
                uint8_t again[3];
                copro_query_app_version(t->fd, again, 0);
            } else if (strstr(app_tag, "Co_CPU_App")) {
                probed_hw = COPRO_HW_HM_MOD_RPI_PCB;
                probed_hw_valid = true;
                fprintf(stderr,
                    "CONC: verified hw_type=HM-MOD-RPI-PCB (via Co_CPU_App tag)\n");
            }
        } else {
            fprintf(stderr, "CONC: WARN — boot-to-app fehlgeschlagen, confgen uses defaults\n");
        }

        /* confgen-Eingang vorbereiten. */
        confgen_backend_t cgbe = {0};
        snprintf(cgbe.name, sizeof(cgbe.name), "%s", "default");
        if (probed_hw_valid) {
            char sgtin_hex[28] = {0};
            for (int k = 0; k < 12; ++k) sprintf(sgtin_hex + k*2, "%02X", probed_sgtin[k]);
            snprintf(cgbe.hw_kind, sizeof(cgbe.hw_kind), "%s",
                     copro_hw_type_name(probed_hw,
                         probed_sgtin_valid ? sgtin_hex : NULL));
        } else {
            snprintf(cgbe.hw_kind, sizeof(cgbe.hw_kind), "%s",
                     hw_kind_name(hw.kind));
        }
        if (probed_hw_valid) {
            snprintf(g_fw_hw_kind, sizeof(g_fw_hw_kind), "%s", cgbe.hw_kind);
        }
        snprintf(cgbe.transport_path, sizeof(cgbe.transport_path), "%s", be_path);
        snprintf(cgbe.app_tag, sizeof(cgbe.app_tag), "%s", app_tag);
        if (probed_fw_valid) memcpy(cgbe.firmware, probed_fw, 3);
        else                  memcpy(cgbe.firmware, bridge.firmware, 3);
        if (probed_sgtin_valid) {
            char *p = cgbe.sgtin;
            for (int k = 0; k < 12 && p < cgbe.sgtin + sizeof(cgbe.sgtin) - 3; ++k) {
                snprintf(p, 3, "%02X", probed_sgtin[k]);
                p += 2;
            }
        } else if (hw.dual_stack) {
            char *p = cgbe.sgtin;
            for (int k = 0; k < 12 && p < cgbe.sgtin + sizeof(cgbe.sgtin) - 3; ++k) {
                snprintf(p, 3, "%02X", bridge.sgtin[k]);
                p += 2;
            }
        }
        snprintf(cgbe.serial, sizeof(cgbe.serial), "%s", bridge.serial);
        snprintf(cgbe.bidcos_address, sizeof(cgbe.bidcos_address),
                 "0x%02X%02X%02X",
                 bridge.hmid[0], bridge.hmid[1], bridge.hmid[2]);
        cgbe.dual_stack = hw.dual_stack;
        /* ComPort-Pfade — im shim-Mode sind das die multimacd-Symlinks, mit
         * --bidcos/--hmip unsere eigenen. */
        snprintf(cgbe.bidcos_comport, sizeof(cgbe.bidcos_comport), "%s",
                 two_ports ? bidcos_link : "/dev/mmd_bidcos");
        if (two_ports || hw.dual_stack)
            snprintf(cgbe.hmip_comport, sizeof(cgbe.hmip_comport), "%s",
                     two_ports ? hmip_link : "/dev/mmd_hmip");

        confgen_input_t cgin = {
            .backends = &cgbe, .n_backends = 1,
            .backup_before_write = true,
            .dry_run = conf_dry ? true : false,
            .keep_rfd_conf = bidcos_socket != NULL,     /* rfd cannot open a socket */
        };
        fprintf(stderr, "CONC: --conf-emit%s ...\n",
                conf_dry ? " (dry-run)" : "");
        if (cgin.keep_rfd_conf)
            fprintf(stderr, "CONC: rfd.conf is left as it is, because rfd cannot open a socket\n");
        if (confgen_emit(&cgin) < 0) {
            fprintf(stderr, "CONC: WARN — confgen had errors (continuing).\n");
        }
    }

    /* Fallback für das Inline-Flash-Gate ohne Copro-Inventur (-C fehlt oder
     * Probe scheiterte): nur eindeutige Transport-Kennungen übernehmen.
     * HB-RF-USB/-2 tragen HM-MOD-RPI-PCB ODER RPI-RF-MOD → bleibt leer. */
    if (!g_fw_hw_kind[0]) {
        const char *k = hw.kind == HW_KIND_HMIP_RFUSB     ? "HMIP-RFUSB"
                      : hw.kind == HW_KIND_RPI_RF_MOD     ? "RPI-RF-MOD"
                      : hw.kind == HW_KIND_HM_MOD_RPI_PCB ? "HM-MOD-RPI-PCB"
                      : "";
        snprintf(g_fw_hw_kind, sizeof(g_fw_hw_kind), "%s", k);
    }

    /* Optional opt-in recovery tool: EFM explizit in den Bootloader zwingen
     * BEVOR multimacd übernimmt.  Marginal nützlich falls man weiß dass das
     * Modul in einem hängenden App-State steckt; multimacd's eigene
     * Boot-Sequenz funktioniert in der Regel auch ohne -B.  No-op wenn
     * EFM bereits in BL ist.  Kein Production-Default. */
    if (force_bl) {
        char bl_tag[32] = {0};
        if (copro_start_bootloader(t->fd, bl_tag, sizeof(bl_tag), 0) == 0) {
            fprintf(stderr, "CONC: forced BL — tag='%s'\n", bl_tag);
        } else {
            fprintf(stderr, "CONC: WARN — force-BL fehlgeschlagen "
                    "(multimacd-handoff dürfte trotzdem klappen wenn EFM "
                    "bereits in BL ist)\n");
        }
        /* Drain residual frames (Push-confirmations from force-BL handshake)
         * to ensure multimacd sees a clean state when it opens the PTY. */
        uint8_t drain_buf[256];
        int drain_total = 0;
        for (int i = 0; i < 10; ++i) {
            usleep(50000);  /* 50ms */
            fd_set rfds; FD_ZERO(&rfds); FD_SET(t->fd, &rfds);
            struct timeval tv = {0, 0};
            if (select(t->fd + 1, &rfds, NULL, NULL, &tv) > 0) {
                ssize_t n = read(t->fd, drain_buf, sizeof(drain_buf));
                if (n > 0) { drain_total += n; i = 0; }  /* extend drain if data found */
            }
        }
        if (drain_total > 0) {
            fprintf(stderr, "CONC: drained %d residual bytes after force-BL\n",
                    drain_total);
        }
    }

    if (two_ports)
        fprintf(stderr, "CONC: started v" FW_VERSION_STRING "  bidcos=%s hmip=%s\n",
                bidcos_link[0] ? bidcos_link : "-", hmip_link[0] ? hmip_link : "-");
    else
        fprintf(stderr, "CONC: started v" FW_VERSION_STRING "  raw-uart=%s\n",
                raw_uart_link);

    int rc = two_ports ? pump_run_direct(&pump) : pump_run(&pump);

    direct_free(pump.direct);
    transport_free(t);
    api_shutdown();
    return rc;
}
