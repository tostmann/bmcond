// SPDX-License-Identifier: GPL-2.0-or-later
/* radio_dualcopro.h — Public API der DualCoPro-radio-Implementierung
 *
 * Boot/Identify-Logik die früher in concentrator.c module_boot_to_app() lebte.
 * Wird von concentrator.c aufgerufen (Phase 2-Migration v0.3.0-alpha)
 * und zugleich vom radio_dualcopro_ops.boot()-vtable-Hook (Phase 3).
 *
 * Lizenz: GPL-2.0-or-later
 */

#ifndef CUL32HM_RADIO_DUALCOPRO_H
#define CUL32HM_RADIO_DUALCOPRO_H

#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>

/* Bringt das Modul am gegebenen fd in DualCoPro_App / Co_CPU_App Mode.
 *
 * Sequenz:
 *   1. Drain Boot-Banner (~600ms)
 *   2. COMMON_IDENTIFY-Probe (mit Fallback auf OS_GET_APP)
 *   3. Klassifiziere App-Tag: BOOT_APP / BOOT_BL / BOOT_NONE
 *   4. Falls BL: CHANGE_APP via dst=COMMON, warte auf COMMON-Push
 *   5. Drain Rest
 *
 * Falls app_tag_out != NULL: schreibt den erkannten App-Tag (z.B.
 * "DualCoPro_App", "HMIP_TRX_App") nach dort, max app_tag_cap-1 Bytes
 * + NUL.
 *
 * Returns: 0 = Modul ist im App-Mode, -1 = Boot fehlgeschlagen. */
int radio_dualcopro_boot_to_app(int fd, char *app_tag_out, size_t app_tag_cap);

/* A command with the same counter as the one before it to the same destination
 * is a repetition for the module, whatever is in it.  It does not execute it.
 * HMU_DST_COMMON and HMU_DST_APP send the previous answer again, HMU_DST_HMIP
 * says "OK" without any data; HMU_DST_LLMAC does not look at the counter.  It
 * keeps the counters until its application starts again.
 *
 * Until it has answered a command, it refuses the next ones to the same destination
 * as "busy" (status 0x02), and their counters do not count.  Other destinations are
 * not affected.  Most answers take 5 to 250 ms, but a telegram of HomeMatic IP to
 * several devices can take 5 s.
 *
 * Measured with an HM-MOD-RPI-PCB, DualCoPro_App 2.8.6. */

/* What radio_dualcopro_start_app() had to do.  `started` is 1 if the module
 * was in its bootloader and got the start command, even if it did not obey.  If
 * it did, `frame` holds the message with which the module announces its
 * application (cmd 0x00 + tag), encoded exactly as it was received; len = 0 if
 * that message was missed. */
#define RADIO_START_EVENT_MAX  80
typedef struct {
    int     started;
    uint8_t frame[RADIO_START_EVENT_MAX];
    size_t  len;
    char    found[32];   /* tag of the first answer, also on failure; "" = none */
} radio_start_event_t;

/* radio_dualcopro_start_app() uses the counters below this for its commands. */
#define RADIO_START_COUNTERS   9

/* Time a module needs after a reset until its bootloader has said hello. */
#define RADIO_START_SETTLE_MS  800

/* Same as radio_dualcopro_boot_to_app(), for a module that somebody else is
 * already talking to:
 *   settle_ms  how long to discard input before the first probe, 0 = not at all
 *   ask_first  destination of the first probe, HMU_DST_COMMON unless the module
 *              has just reported on HMU_DST_OS.  The other one follows.
 *   ev         returns the start message so that it can be passed on (may be
 *              NULL).  HMIPServer sets the module up again when it sees that
 *              message; if it is swallowed, it keeps talking to a module that
 *              has forgotten its keys and addresses.
 *   stop       give up as soon as this becomes non-zero (may be NULL).  Probing
 *              a mute module takes 9 s, longer than anybody waits for a daemon
 *              to end. */
int radio_dualcopro_start_app(int fd, int settle_ms, uint8_t ask_first,
                              char *app_tag_out, size_t app_tag_cap,
                              radio_start_event_t *ev,
                              const atomic_int *stop);

/* 1 if this is the message a module sends when its bootloader has started, i.e.
 * when the module was reset.  Nothing but a start command gets it out again. */
int radio_dualcopro_is_bootloader_event(uint8_t dst, const uint8_t *payload,
                                        size_t plen);

/* 1 if this is the message a module sends when its application has started.  If
 * nobody has asked for it, the module was reset and left its bootloader without
 * our help. */
int radio_dualcopro_is_application_event(uint8_t dst, const uint8_t *payload,
                                         size_t plen);

/* 1 wenn der Tag eine DualCoPro-Application meldet ("DualCoPro_App", auch
 * die DUAL_ERR-Pseudo-Variante aus boot_to_app).  Nur diese Firmware
 * akzeptiert multimacd im Shim-Pfad; bei "HMIP_TRX_App" (reine HmIP-FW) und
 * "Co_CPU_App" (reine BidCoS-Legacy-FW) beendet sich multimacd mit der
 * Aufforderung, DualCoPro-Firmware zu installieren. */
int radio_dualcopro_tag_is_dualcopro_app(const char *tag);

/* 1 for an application that knows BidCoS only: Co_CPU_App, the original
 * firmware of the HM-MOD-RPI-PCB.  HMIPServer gets no answer from it. */
int radio_dualcopro_tag_is_bidcos_only(const char *tag);

/* Klartext-Hinweis für Application-Tags, die multimacd ablehnt — NULL wenn
 * der Tag unkritisch ist (DualCoPro_App, Bootloader-Tags, leer). */
const char *radio_dualcopro_tag_incompatible_hint(const char *tag);

#endif
