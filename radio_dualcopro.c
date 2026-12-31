// SPDX-License-Identifier: GPL-2.0-or-later
/* radio_dualcopro.c — DualCoPro-Funkmodul-Treiber
 *
 * Deckt: HM-MOD-RPI-PCB, HmIP-RFUSB (alle Varianten), RPI-RF-MOD und
 * andere Module die das DualCoPro-Frame-Format mit 0xfd-Magic +
 * COMMON_IDENTIFY-Probe sprechen.
 *
 * Boot-Sequenz (empirisch verifiziert):
 *   1. Drain Boot-Banner (~600ms)
 *   2. COMMON_IDENTIFY (dst=0xfe cmd=0x01) — kanonischer DualCoPro-Probe
 *      (Fallback OS_GET_APP für Legacy-Module die kein COMMON kennen)
 *   3. Reply auswerten:
 *        DUAL_ERR     → Modul ist schon im App-Mode, fertig
 *        Tag '_App'   → App-Mode, fertig
 *        Tag '_Bl|BL' → Bootloader, weiter
 *   4. CHANGE_APP via dst=COMMON cmd=0x03 (HmIP-RFUSB-BL akzeptiert nur
 *      via dst=COMMON; HM-MOD-RPI-PCB beides)
 *   5. ~700ms warten, COMMON-Push mit App-Tag liest
 *   6. Drain Rest
 *
 * caps_actual aus app_tag-Pattern abgeleitet:
 *    "DualCoPro_App"   → BidCoS+HmIP+DualCoPro
 *    "Co_CPU_App"      → BidCoS+DualCoPro (Legacy-BidCoS-FW, von multimacd
 *                        abgelehnt)
 *    "HMIP_TRX_App"    → HmIP+DualCoPro (reine HmIP-FW, von multimacd
 *                        abgelehnt)
 *    sonst (inkl. BL)  → DualCoPro nur
 *
 * v0.3.0-alpha Phase 2: Boot-Logik vollständig aus concentrator.c migriert.
 * Phase 3: on_frame_from_module wird ausgebaut für Multi-Backend-Routing.
 *
 * Lizenz: GPL-2.0-or-later
 */

#include "radio.h"
#include "radio_dualcopro.h"
#include "backend.h"
#include "frame.h"
#include "hardware.h"
#include "io_write.h"
#include "transport.h"

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/select.h>
#include <sys/time.h>

/* ───── App-Tag Klassifikation ────────────────────────────────────── */

int radio_dualcopro_tag_is_dualcopro_app(const char *tag)
{
    /* "DualCoPro_App" exakt oder die Pseudo-Variante "DualCoPro_App (DUAL_ERR)". */
    return tag && strncmp(tag, "DualCoPro_App", 13) == 0
               && (tag[13] == 0 || tag[13] == ' ');
}

int radio_dualcopro_tag_is_bidcos_only(const char *tag)
{
    return tag && !strcmp(tag, "Co_CPU_App");
}

const char *radio_dualcopro_tag_incompatible_hint(const char *tag)
{
    if (!tag) return NULL;
    if (!strcmp(tag, "HMIP_TRX_App"))
        return "HmIP-only firmware (HMIP_TRX_App) — multimacd requires "
               "DualCoPro_App; flash the DualCoPro update image for this module";
    if (!strcmp(tag, "Co_CPU_App"))
        return "legacy BidCoS firmware (Co_CPU_App) — multimacd requires "
               "DualCoPro_App; flash the DualCoPro update image for this module";
    return NULL;
}

static radio_caps_t caps_from_app_tag(const char *tag)
{
    if (!tag) return RADIO_CAP_DUALCOPRO;
    /* Inkl. DUAL_ERR-Pseudotag — Modul ist im App, antwortet aber DUAL_ERR
     * auf OS-Anfrage. Voll-capable. */
    if (radio_dualcopro_tag_is_dualcopro_app(tag))
        return RADIO_CAP_DUALCOPRO | RADIO_CAP_BIDCOS_RX | RADIO_CAP_BIDCOS_TX
             | RADIO_CAP_HMIP_RX | RADIO_CAP_HMIP_TX;
    if (!strcmp(tag, "Co_CPU_App"))
        return RADIO_CAP_DUALCOPRO | RADIO_CAP_BIDCOS_RX | RADIO_CAP_BIDCOS_TX;
    if (!strcmp(tag, "HMIP_TRX_App"))
        return RADIO_CAP_DUALCOPRO | RADIO_CAP_HMIP_RX | RADIO_CAP_HMIP_TX;
    /* Bootloader-Tags (HMIP_TRX_Bl, Co_CPU_BL) und Unbekanntes: kein Stack. */
    return RADIO_CAP_DUALCOPRO;
}

/* ───── Boot-State (intern) ─────────────────────────────────────────── */

struct boot_state {
    enum { BOOT_NONE, BOOT_BL, BOOT_APP, BOOT_OTHER } got;
    char  app_tag[32];
    /* Welcher dst lieferte den BL-Tag? Bestimmt CHANGE_APP-Layer.  Der
     * Layer folgt der Bootloader-Familie, nicht der Hardware:
     *   HMU_DST_OS    (0x00) → Co_CPU_BL:   OS-CHANGE_APP (cmd 0x03)
     *   HMU_DST_COMMON(0xfe) → HMIP_TRX_Bl: COMMON-StartApplication (cmd 0x03)
     * Empirisch belegt am HmIP-RFUSB. */
    uint8_t bl_dst;
    /* The unsolicited identification (cmd 0x00) the tag was taken from, if it
     * was one — re-encoded, i.e. byte for byte what the module sent. */
    uint8_t event[RADIO_START_EVENT_MAX];
    size_t  event_len;
    uint8_t asked_dst, asked_cnt;   /* our last command */
    int     refused_os;         /* how often HMU_DST_OS has been refused */
    const atomic_int *stop;     /* optional: give up when non-zero */
};

static int boot_stopped(const struct boot_state *bs)
{
    return bs->stop && *bs->stop;
}

static void boot_on_frame(void *ctx, uint8_t dst, uint8_t cnt,
                          const uint8_t *p, size_t plen)
{
    struct boot_state *bs = ctx;

    /* DUAL_ERR auf OS_GET_APP: DualCoPro_App weigert sich, OS-Layer-Anfragen
     * anzunehmen.  A bootloader of the other family may do the same, so ask on
     * the other layer before believing it.  An answer to somebody else's command
     * from before a reset says nothing at all, and what the module has just said
     * about itself counts more. */
    if (dst == HMU_DST_DUAL_ERR) {
        if (bs->got != BOOT_NONE || bs->asked_dst != HMU_DST_OS || cnt != bs->asked_cnt) return;
        bs->refused_os++;
        bs->got = BOOT_OTHER;
        return;
    }

    if (plen < 2) return;

    /* An old bootloader that is asked on a layer it does not know: "input
     * error".  Go on with the other question instead of waiting. */
    if (dst == HMU_DST_OS && p[0] == 0x04 && p[1] == 0x04) {
        if (bs->got == BOOT_NONE && cnt == bs->asked_cnt) bs->got = BOOT_OTHER;
        return;
    }

    /* Vier Quellen für den App-Tag (alle empirisch belegt):
     *  - OS reply auf GET_APP:        dst=0x00, cmd=0x04 ACK_INFO, info=0x02, tag
     *  - alternativ Legacy:           dst=0x00, cmd=0x00, tag
     *  - COMMON-Push nach Boot:       dst=0xfe, cmd=0x00, tag
     *  - COMMON reply auf IDENTIFY:   dst=0xfe, cmd=0x05 ACK_INFO, info=0x01, tag
     *                                 (HmIP-RFUSB Bootloader) */
    const uint8_t *tag_p = NULL;
    size_t taglen = 0;
    if (dst == HMU_DST_OS && p[0] == 0x04 && plen >= 3 && p[1] == 0x02) {
        tag_p  = p + 2; taglen = plen - 2;
    } else if (dst == HMU_DST_OS && p[0] == 0x00 && plen >= 2) {
        tag_p  = p + 1; taglen = plen - 1;
    } else if (dst == HMU_DST_COMMON && p[0] == 0x00 && plen >= 2) {
        tag_p  = p + 1; taglen = plen - 1;
    } else if (dst == HMU_DST_COMMON && p[0] == 0x05 && plen >= 3 && p[1] == 0x01) {
        tag_p  = p + 2; taglen = plen - 2;
    } else {
        return;
    }
    bs->bl_dst = dst;
    bs->event_len = 0;
    if (p[0] == 0x00) {
        int n = hmu_frame_encode(dst, cnt, p, plen, bs->event, sizeof(bs->event));
        if (n > 0) bs->event_len = (size_t)n;
    }

    if (taglen >= sizeof(bs->app_tag)) taglen = sizeof(bs->app_tag) - 1;
    memcpy(bs->app_tag, tag_p, taglen);
    bs->app_tag[taglen] = 0;

    /* Klassifikation primär per bekanntem Tag, dann per Suffix.
     * Suffix-Match deckt HmIP-RFUSB ab (HMIP_TRX_Bl / HMIP_TRX_App). */
    if (strcmp(bs->app_tag, "DualCoPro_App") == 0) bs->got = BOOT_APP;
    else if (strcmp(bs->app_tag, "Co_CPU_App") == 0) bs->got = BOOT_APP;
    else if (strcmp(bs->app_tag, "Co_CPU_BL")  == 0) bs->got = BOOT_BL;
    else {
        size_t tlen = strlen(bs->app_tag);
        if (tlen >= 4 && strcmp(bs->app_tag + tlen - 4, "_App") == 0)
            bs->got = BOOT_APP;
        else if (tlen >= 3 && (strcmp(bs->app_tag + tlen - 3, "_Bl") == 0
                            || strcmp(bs->app_tag + tlen - 3, "_BL") == 0))
            bs->got = BOOT_BL;
        else
            /* To another question with the same counter, from before.  Go on
             * with the next one instead of waiting. */
            bs->got = p[0] == 0x05 && dst == bs->asked_dst && cnt == bs->asked_cnt
                    ? BOOT_OTHER : BOOT_NONE;
    }
}

/* Returns 0 if the module has said what it is running. */
static int boot_wait_frame(int fd, hmu_decoder_t *dec, struct boot_state *bs,
                           int timeout_ms)
{
    struct timeval deadline, now, tv;
    mono_timeval(&deadline);
    deadline.tv_sec  +=  timeout_ms / 1000;
    deadline.tv_usec += (timeout_ms % 1000) * 1000;
    if (deadline.tv_usec >= 1000000) { deadline.tv_sec++; deadline.tv_usec -= 1000000; }

    bs->got = BOOT_NONE;
    bs->app_tag[0] = 0;
    bs->event_len = 0;
    uint8_t buf[256];

    while (bs->got == BOOT_NONE) {
        if (boot_stopped(bs)) return -1;
        mono_timeval(&now);
        long remaining_us = (deadline.tv_sec - now.tv_sec) * 1000000L
                          + (deadline.tv_usec - now.tv_usec);
        if (remaining_us <= 0) return -1;
        tv.tv_sec  = remaining_us / 1000000;
        tv.tv_usec = remaining_us % 1000000;

        fd_set rfds; FD_ZERO(&rfds); FD_SET(fd, &rfds);
        int r = select(fd + 1, &rfds, NULL, NULL, &tv);
        if (r < 0) { if (errno == EINTR) continue; return -1; }
        if (r == 0) return -1;

        ssize_t n = read(fd, buf, sizeof(buf));
        if (n <= 0) {
            /* n == 0 is EOF and leaves errno alone — do not spin on it */
            if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
            return -1;
        }
        hmu_decoder_feed(dec, buf, (size_t)n);
    }
    return bs->got == BOOT_OTHER ? -1 : 0;
}

/* Reads until nothing has come for 100 ms.  dec (or NULL) still sees it. */
static void boot_drain(int fd, int drain_ms, hmu_decoder_t *dec)
{
    struct timeval tv = { .tv_sec = drain_ms / 1000, .tv_usec = (drain_ms % 1000) * 1000 };
    uint8_t buf[256];
    for (;;) {
        fd_set rfds; FD_ZERO(&rfds); FD_SET(fd, &rfds);
        int r = select(fd + 1, &rfds, NULL, NULL, &tv);
        if (r <= 0) return;
        ssize_t n = read(fd, buf, sizeof(buf));
        if (n <= 0) return;
        if (dec) hmu_decoder_feed(dec, buf, (size_t)n);
        tv.tv_sec = 0; tv.tv_usec = 100 * 1000;
    }
}

static int boot_send(int fd, struct boot_state *bs, uint8_t dst, uint8_t cnt, uint8_t cmd)
{
    uint8_t enc[HMU_MAX_FRAME_ESC];
    int n = hmu_frame_encode(dst, cnt, &cmd, 1, enc, sizeof(enc));
    if (n < 0) return -1;
    bs->asked_dst = dst;
    bs->asked_cnt = cnt;
    return io_write_all(fd, enc, (size_t)n, 2000);
}

static int boot_send_get_app(int fd, struct boot_state *bs, uint8_t cnt)
{
    return boot_send(fd, bs, HMU_DST_OS, cnt, 0x00);
}

static int boot_send_common_identify(int fd, struct boot_state *bs, uint8_t cnt)
{
    return boot_send(fd, bs, HMU_DST_COMMON, cnt, 0x01);
}

static int boot_send_change_app(int fd, struct boot_state *bs, uint8_t cnt, uint8_t dst)
{
    /* Wire-Format dst=0xfe (COMMON) für die HMIP_TRX-Bootloader-Familie,
     * dst=0x00 (OS) für die Co_CPU-Bootloader-Familie.  Payload identisch
     * [0x03].  Beleg:
     * - HmIP-RFUSB:
     *   "fd 00 03 fe 02 03 18 12" = dst=0xfe cnt=2 cmd=0x03
     * - HM-MOD-RPI-PCB:
     *   "fd 00 03 00 01 03 9e 09" = dst=0x00 cnt=1 cmd=0x03 */
    return boot_send(fd, bs, dst, cnt, 0x03);
}

/* Timing-Werte mit Headroom für entfernte UART-Pfade (cp210x mit USB-
 * latency timer, TCP-Wrapper über LAN/WLAN). 600ms war für /dev/raw-uart
 * (hb_rf_usb_2 bulk-IN) ausreichend, hat aber bei /dev/ttyUSB0 Antwort-
 * Frames im RE-Test nach ~700-900ms verloren. */
#define BOOT_MAX_PROBES        6   /* 3× COMMON_IDENTIFY + 3× OS_GET_APP */
#define BOOT_PROBE_TIMEOUT_MS  1500
#define BOOT_START_COMMANDS    3   /* 2× CHANGE_APP, COMMON_IDENTIFY */
_Static_assert(BOOT_MAX_PROBES + BOOT_START_COMMANDS <= RADIO_START_COUNTERS, "too many");

/* The module is in its bootloader: make it start its application.  Returns 0 if
 * it has said what it is running after that; it can be the bootloader again. */
static int boot_start(int fd, hmu_decoder_t *dec, struct boot_state *bs, uint8_t *cnt)
{
    /* Layer wählen je nach welchem dst den BL-Tag geliefert hat:
     *   OS-Layer-Reply  → Co_CPU_BL:   OS-CHANGE_APP
     *   COMMON-Reply    → HMIP_TRX_Bl: COMMON-CHANGE_APP
     * Default-Fallback (kein bl_dst gesetzt) = COMMON, weil ältere
     * bmcd-Versionen das immer so machten. */
    uint8_t change_dst = (bs->bl_dst == HMU_DST_OS) ? HMU_DST_OS : HMU_DST_COMMON;
    const char *layer  = (change_dst == HMU_DST_OS) ? "OS" : "COMMON";
    fprintf(stderr, "RADIO[dualcopro]: TX %s-CHANGE_APP cnt=%d (BL via dst=0x%02x)\n",
            layer, *cnt, bs->bl_dst);
    if (boot_send_change_app(fd, bs, (*cnt)++, change_dst) < 0) {
        fprintf(stderr, "RADIO[dualcopro]: CHANGE_APP TX failed\n");
        return -1;
    }
    int rc = boot_wait_frame(fd, dec, bs, BOOT_PROBE_TIMEOUT_MS);
    /* Not a hello, but the late answer to a question from before.  There may be
     * one to each of them. */
    for (int i = 0; i < BOOT_MAX_PROBES && rc == 0 && bs->got == BOOT_BL && !bs->event_len; ++i)
        rc = boot_wait_frame(fd, dec, bs, BOOT_PROBE_TIMEOUT_MS);
    if (rc == 0) return 0;

    /* Erste Variante stumm — anderen Layer als Fallback probieren.
     * Kein Modul der Welt kennt beide gleichzeitig, also die Stille
     * der einen Variante ist erwartbar wenn wir am Tag falsch lagen. */
    uint8_t alt_dst = (change_dst == HMU_DST_OS) ? HMU_DST_COMMON : HMU_DST_OS;
    const char *alt_layer = (alt_dst == HMU_DST_OS) ? "OS" : "COMMON";
    fprintf(stderr, "RADIO[dualcopro]: keine Antwort — Fallback TX %s-CHANGE_APP cnt=%d\n",
            alt_layer, *cnt);
    if (boot_send_change_app(fd, bs, (*cnt)++, alt_dst) < 0) {
        fprintf(stderr, "RADIO[dualcopro]: CHANGE_APP fallback TX failed\n");
        return -1;
    }
    /* It may have been started all the same, then it refuses this one. */
    if (boot_wait_frame(fd, dec, bs, BOOT_PROBE_TIMEOUT_MS) < 0
        && (boot_send_common_identify(fd, bs, (*cnt)++) < 0
            || boot_wait_frame(fd, dec, bs, BOOT_PROBE_TIMEOUT_MS) < 0)) {
        fprintf(stderr, "RADIO[dualcopro]: keine Push-Bestätigung\n");
        return -1;
    }
    return 0;
}

int radio_dualcopro_boot_to_app(int fd, char *app_tag_out, size_t app_tag_cap)
{
    return radio_dualcopro_start_app(fd, RADIO_START_SETTLE_MS, HMU_DST_COMMON,
                                     app_tag_out, app_tag_cap, NULL, NULL);
}

int radio_dualcopro_start_app(int fd, int settle_ms, uint8_t ask_first,
                              char *app_tag_out, size_t app_tag_cap,
                              radio_start_event_t *ev,
                              const atomic_int *stop)
{
    struct boot_state bs = { .stop = stop };
    hmu_decoder_t dec;
    hmu_decoder_init(&dec, boot_on_frame, &bs);
    if (ev) memset(ev, 0, sizeof(*ev));

    if (settle_ms > 0) {
        /* What it says meanwhile can be left over from before the connection, so
         * it is asked all the same.  But the bootloader of the HM-MOD-RPI-PCB
         * does not answer the usual first question, and waiting for that would
         * cost 1.5 s after every reset of the USB adapter. */
        boot_drain(fd, settle_ms, &dec);
        if (bs.got == BOOT_BL) ask_first = bs.bl_dst;
        bs.refused_os = 0;
    }

    /* Take turns: COMMON_IDENTIFY is understood by every application and by the
     * bootloader of the HmIP-RFUSB, OS_GET_APP by the one of the
     * HM-MOD-RPI-PCB, which says nothing to the other question. */
    int probe = 0;
    uint8_t cnt = 0;
    while (probe < BOOT_MAX_PROBES) {
        if (boot_stopped(&bs)) return -1;
        bool common = (probe % 2 == 0) == (ask_first != HMU_DST_OS);
        const char *probe_name = common ? "COMMON_IDENTIFY" : "GET_APP";
        int tx_rc = common ? boot_send_common_identify(fd, &bs, cnt)
                           : boot_send_get_app(fd, &bs, cnt);
        fprintf(stderr, "RADIO[dualcopro]: TX %s cnt=%d (probe %d)\n",
                probe_name, cnt, probe + 1);
        if (tx_rc < 0) {
            fprintf(stderr, "RADIO[dualcopro]: TX failed: %s\n", strerror(errno));
            return -1;
        }
        if (boot_wait_frame(fd, &dec, &bs, BOOT_PROBE_TIMEOUT_MS) == 0) break;
        if (bs.refused_os == BOOT_MAX_PROBES / 2) { /* and no answer on the other layer */
            bs.got = BOOT_APP;
            snprintf(bs.app_tag, sizeof(bs.app_tag), "DualCoPro_App (DUAL_ERR)");
            break;
        }
        probe++;
        cnt++;
    }
    if (probe >= BOOT_MAX_PROBES) {
        fprintf(stderr, "RADIO[dualcopro]: Modul stumm nach %d Versuchen\n",
                BOOT_MAX_PROBES);
        return -1;
    }
    fprintf(stderr, "RADIO[dualcopro]: Modul ist in '%s'\n", bs.app_tag);
    if (ev) memcpy(ev->found, bs.app_tag, sizeof(ev->found));
    cnt++;

    if (bs.got != BOOT_BL && bs.got != BOOT_APP) {
        fprintf(stderr, "RADIO[dualcopro]: unerwarteter App-Tag, abort\n");
        return -1;
    }
    /* It may be reset once more meanwhile: the bootloader says hello again and has
     * not seen our command.  So as often as there are counters left. */
    while (bs.got == BOOT_BL && cnt + BOOT_START_COMMANDS <= RADIO_START_COUNTERS) {
        if (ev) ev->started = 1;
        if (boot_start(fd, &dec, &bs, &cnt) < 0) return -1;
        fprintf(stderr, "RADIO[dualcopro]: Push-Bestätigung: '%s'\n", bs.app_tag);
        if (bs.got != BOOT_APP) continue;
        if (ev) {
            ev->len = bs.event_len;
            memcpy(ev->frame, bs.event, bs.event_len);
        }
        struct boot_state now = bs;
        boot_drain(fd, 100, &dec);
        if (bs.got == BOOT_BL)
            fprintf(stderr, "RADIO[dualcopro]: module was reset again\n");
        else
            bs = now;           /* the rest does not matter */
    }

    if (app_tag_out && app_tag_cap > 0) {
        snprintf(app_tag_out, app_tag_cap, "%s", bs.app_tag);
    }
    return bs.got == BOOT_APP ? 0 : -1;
}

int radio_dualcopro_is_bootloader_event(uint8_t dst, const uint8_t *p, size_t plen)
{
    static const struct { uint8_t dst; const char *tag; } bl[] = {
        { HMU_DST_OS,     "Co_CPU_BL"   },
        { HMU_DST_COMMON, "HMIP_TRX_Bl" },
    };
    for (size_t i = 0; i < sizeof(bl) / sizeof(bl[0]); ++i) {
        size_t tl = strlen(bl[i].tag);
        if (dst == bl[i].dst && plen == tl + 1 && p[0] == 0x00
            && memcmp(p + 1, bl[i].tag, tl) == 0) return 1;
    }
    return 0;
}

int radio_dualcopro_is_application_event(uint8_t dst, const uint8_t *p, size_t plen)
{
    return (dst == HMU_DST_OS || dst == HMU_DST_COMMON)
        && plen > 5 && plen < 32 && p[0] == 0x00
        && memcmp(p + plen - 4, "_App", 4) == 0;
}

/* ───── radio_ops_t-Implementierung (vtable hooks) ──────────────────── */

static radio_boot_result_t dualcopro_boot(struct backend *be)
{
    if (!be || !be->transport) return RADIO_BOOT_FAILED;
    char tag[32];
    int rc = radio_dualcopro_boot_to_app(be->transport->fd, tag, sizeof(tag));
    if (rc < 0) return RADIO_BOOT_FAILED;
    const char *hint = radio_dualcopro_tag_incompatible_hint(tag);
    if (hint) fprintf(stderr, "RADIO[dualcopro]: ERROR — %s\n", hint);
    /* App-Tag direkt in info ablegen falls Boot ohne identify aufgerufen */
    snprintf(be->info.app_tag, sizeof(be->info.app_tag), "%s", tag);
    be->info.caps_actual = caps_from_app_tag(tag);
    return RADIO_BOOT_OK;
}

static int dualcopro_identify(struct backend *be, radio_info_t *info)
{
    if (!be || !info) { errno = EINVAL; return -1; }
    /* boot() hat caps_actual und app_tag schon gesetzt — wir kopieren in
     * lokale info-struct, plus name aus IOCGDEVINFO falls verfügbar. */
    *info = be->info;

    hw_radio_info_t hw;
    if (hw_identify(be->transport->fd, be->transport->target, &hw) == 0 && hw.devinfo[0]) {
        snprintf(info->name, sizeof(info->name), "%s", hw_kind_name(hw.kind));
    } else {
        snprintf(info->name, sizeof(info->name), "dualcopro-generic");
    }
    return 0;
}

static int dualcopro_hw_reset(struct backend *be)
{
    if (!be || !be->transport) { errno = EINVAL; return -1; }
    return hw_reset_radio(be->transport->fd);
}

static void dualcopro_on_frame(struct backend *be,
                               const uint8_t *raw, size_t raw_len)
{
    /* Phase 3 wird das vollständige Routing aus concentrator.c
     * on_uart_frame() hierhin migrieren. */
    (void)be; (void)raw; (void)raw_len;
}

const radio_ops_t radio_dualcopro = {
    .name             = "dualcopro",
    .caps_advertised  = RADIO_CAP_DUALCOPRO
                      | RADIO_CAP_BIDCOS_RX | RADIO_CAP_BIDCOS_TX
                      | RADIO_CAP_HMIP_RX   | RADIO_CAP_HMIP_TX,
    .boot                  = dualcopro_boot,
    .identify              = dualcopro_identify,
    .hw_reset              = dualcopro_hw_reset,
    .on_frame_from_module  = dualcopro_on_frame,
};

radio_caps_t radio_dualcopro_caps_from_tag(const char *tag);
radio_caps_t radio_dualcopro_caps_from_tag(const char *tag)
{
    return caps_from_app_tag(tag);
}
