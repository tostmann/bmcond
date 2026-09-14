// SPDX-License-Identifier: GPL-2.0-or-later
/* eq3_image.c — Reader für eq-3 .eq3 Files
 *
 * Spec: docs/copro_update_protocol_re_2026-05-08.md
 *
 * Lizenz: GPL-2.0-or-later
 */

#include "eq3_image.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

/* ───── Hex-Helpers ───────────────────────────────────────────────────── */

static int hex_nybble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* CRC16 Poly 0x8005, Init 0xFFFF, MSB-first — Frame-CRC in .eq3-Files. */
static uint16_t eq3_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x8005)
                                 : (uint16_t)(crc << 1);
    }
    return crc;
}

/* Decodes ASCII-hex-line into bytes. Skipped: blanks inside the line.
 * Nach dem ersten Zeilenumbruch darf nur noch Whitespace folgen — eine
 * zweite Zeile würde sonst still abgeschnitten und als Teil-Image
 * geflasht.
 * Returns: malloc'd byte-array of length *out_len, or NULL+errno. */
static uint8_t *hex_decode(const char *line, size_t *out_len)
{
    size_t cap = 4096;
    uint8_t *buf = malloc(cap);
    if (!buf) { errno = ENOMEM; return NULL; }
    size_t n = 0;
    int high = -1;
    int line_ended = 0;
    for (const char *p = line; *p; ++p) {
        if (*p == '\n' || *p == '\r') { line_ended = 1; continue; }
        if (isspace((unsigned char)*p)) continue;
        if (line_ended) {
            fprintf(stderr, "eq3_image_load: hex data after a line break — "
                            "not a single-line .eq3 file\n");
            free(buf); errno = EINVAL; return NULL;
        }
        int v = hex_nybble(*p);
        if (v < 0) {
            free(buf); errno = EINVAL; return NULL;
        }
        if (high < 0) {
            high = v;
        } else {
            if (n >= cap) {
                cap *= 2;
                uint8_t *nb = realloc(buf, cap);
                if (!nb) { free(buf); errno = ENOMEM; return NULL; }
                buf = nb;
            }
            buf[n++] = (uint8_t)((high << 4) | v);
            high = -1;
        }
    }
    if (high >= 0) { free(buf); errno = EINVAL; return NULL; }  /* odd nybble count */
    *out_len = n;
    return buf;
}

/* ───── Filename-Version-Regex ────────────────────────────────────────── */

/* Sucht (\d+\.\d+\.\d+) am Ende von basename(path) (.eq3 abgeschnitten).
 * Z.B. "dualcopro_update_blhmip-4.4.22.eq3" → 4.4.22.
 * Returns 0 ok, -1 sonst. */
static int parse_version_from_filename(const char *path, uint8_t out[3])
{
    const char *base = strrchr(path, '/');
    base = base ? base + 1 : path;
    char buf[256];
    snprintf(buf, sizeof(buf), "%s", base);

    /* Strip .eq3 if present. */
    size_t blen = strlen(buf);
    if (blen >= 4 && strcmp(buf + blen - 4, ".eq3") == 0) {
        buf[blen - 4] = 0;
        blen -= 4;
    }

    /* Backwards-scan: look for last `\d+\.\d+\.\d+`. Brute-force. */
    for (size_t i = 0; i + 4 < blen; ++i) {
        unsigned a, b, c;
        char tail;
        /* `%n` würde stehen, aber portabler: scanf-prefix-Match. */
        if (sscanf(buf + i, "%u.%u.%u%c", &a, &b, &c, &tail) >= 3) {
            /* Validiere: nach den Zahlen darf nichts (oder nur space) folgen.
             * sscanf-mit-%c erfordert minimum 4 Tokens; wenn nur 3 →
             * Ende des Strings. */
            if (a < 256 && b < 256 && c < 256) {
                /* Akzeptiere nur wenn die Match-Position auch wirklich
                 * bis zum String-Ende geht.  Sonst kann `1.2.3foo` matchen.
                 * Schnell-test: re-print + compare. */
                char tmp[64];
                snprintf(tmp, sizeof(tmp), "%u.%u.%u", a, b, c);
                size_t tlen = strlen(tmp);
                if (i + tlen == blen) {
                    out[0] = (uint8_t)a;
                    out[1] = (uint8_t)b;
                    out[2] = (uint8_t)c;
                    return 0;
                }
            }
        }
    }
    return -1;
}

/* ───── Public API ───────────────────────────────────────────────────── */

int eq3_image_load(const char *path, eq3_image_t *out)
{
    if (!path || !out) { errno = EINVAL; return -1; }
    memset(out, 0, sizeof(*out));

    /* 1. File slurp */
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    struct stat st;
    if (stat(path, &st) < 0) { fclose(f); return -1; }
    if (st.st_size <= 0) {
        fclose(f); errno = EINVAL; return -1;
    }
    if (st.st_size > 4 * 1024 * 1024) {
        fclose(f); errno = EFBIG; return -1;
    }
    char *line = malloc((size_t)st.st_size + 2);
    if (!line) { fclose(f); errno = ENOMEM; return -1; }
    size_t got = fread(line, 1, (size_t)st.st_size, f);
    fclose(f);
    line[got] = 0;

    /* 2. Decode hex → bytes (1 line, rest ignored) */
    size_t bytes_len = 0;
    uint8_t *bytes = hex_decode(line, &bytes_len);
    free(line);
    if (!bytes) return -1;
    if (bytes_len < 5) {
        free(bytes); errno = EINVAL; return -1;
    }

    /* 3. Frame split (siehe eq3_image.h):
     *   [LEN_BE:2][payload: LEN-2][CRC16_BE:2] ... lückenlos bis Datei-Ende
     *
     * stride = LEN + 2.  Ans Bootloader-cmd 0x05 geht nur die Payload; im
     * Wire-Frame kommt die HMU-CRC neu dazu (hmu_frame_encode).
     *
     * Jeder Frame muss vollständig im File liegen und seine CRC stimmen.
     * Abgeschnittene oder beschädigte Images werden abgelehnt, bevor
     * irgendein Byte ans Modul geht. */
    uint16_t chunk_size = ((uint16_t)bytes[0] << 8) | bytes[1];
    if (chunk_size < 5 || chunk_size > bytes_len) {
        fprintf(stderr,
            "eq3_image_load: invalid chunk-size %u (file %zu bytes)\n",
            (unsigned)chunk_size, bytes_len);
        free(bytes); errno = EINVAL; return -1;
    }
    size_t cap_frames = (bytes_len / (size_t)chunk_size) + 2;
    eq3_frame_t *frames = calloc(cap_frames, sizeof(*frames));
    if (!frames) { free(bytes); errno = ENOMEM; return -1; }
    size_t n_frames = 0;

    size_t pos = 0;
    while (pos < bytes_len) {
        if (bytes_len - pos < 2) {
            fprintf(stderr,
                "eq3_image_load: %zu stray byte(s) at end of file (pos %zu)\n",
                bytes_len - pos, pos);
            for (size_t i = 0; i < n_frames; ++i) free(frames[i].bytes);
            free(frames); free(bytes); errno = EINVAL; return -1;
        }
        uint16_t this_len = ((uint16_t)bytes[pos] << 8) | bytes[pos + 1];
        if (this_len < 5) {
            fprintf(stderr, "eq3_image_load: tiny chunk-len %u at pos %zu\n",
                    (unsigned)this_len, pos);
            for (size_t i = 0; i < n_frames; ++i) free(frames[i].bytes);
            free(frames); free(bytes); errno = EINVAL; return -1;
        }
        size_t this_total = (size_t)this_len + 2;  /* LEN-Feld + LEN Bytes */
        if (this_total > bytes_len - pos) {
            fprintf(stderr,
                "eq3_image_load: frame %zu truncated (LEN %u, only %zu bytes left)\n",
                n_frames, (unsigned)this_len, bytes_len - pos - 2);
            for (size_t i = 0; i < n_frames; ++i) free(frames[i].bytes);
            free(frames); free(bytes); errno = EINVAL; return -1;
        }
        size_t payload_len = (size_t)this_len - 2;
        const uint8_t *payload = bytes + pos + 2;
        uint16_t crc_file = ((uint16_t)payload[payload_len] << 8)
                          | payload[payload_len + 1];
        uint16_t crc_calc = eq3_crc16(payload, payload_len);
        if (crc_file != crc_calc) {
            fprintf(stderr,
                "eq3_image_load: frame %zu CRC mismatch (file 0x%04X, calc 0x%04X) "
                "— corrupt or not a coprocessor image\n",
                n_frames, (unsigned)crc_file, (unsigned)crc_calc);
            for (size_t i = 0; i < n_frames; ++i) free(frames[i].bytes);
            free(frames); free(bytes); errno = EBADMSG; return -1;
        }

        /* Bounds guard: cap_frames is sized from the FIRST chunk's LEN, but
         * this loop advances per each chunk's OWN LEN.  A malformed/hostile
         * .eq3 (large first LEN → small cap_frames, then a run of minimal
         * chunks) would otherwise write past frames[] = heap overflow,
         * reachable via the unauthenticated POST /api/firmware/flash path.
         * A well-formed image (all chunks == chunk_size except a shorter
         * last one) always stays below cap_frames, so hitting this means the
         * file's chunk lengths are inconsistent with its declared chunk_size
         * — reject it. */
        if (n_frames >= cap_frames) {
            fprintf(stderr,
                "eq3_image_load: frame count exceeds expected cap %zu "
                "(chunk_size=%u) — file malformed/inconsistent at pos %zu\n",
                cap_frames, (unsigned)chunk_size, pos);
            for (size_t i = 0; i < n_frames; ++i) free(frames[i].bytes);
            free(frames); free(bytes); errno = EINVAL; return -1;
        }

        eq3_frame_t *fr = &frames[n_frames++];
        fr->bytes = malloc(payload_len);
        if (!fr->bytes) {
            for (size_t i = 0; i + 1 < n_frames; ++i) free(frames[i].bytes);
            free(frames); free(bytes);
            errno = ENOMEM; return -1;
        }
        memcpy(fr->bytes, payload, payload_len);
        fr->len = payload_len;
        pos += this_total;
    }
    free(bytes);
    if (n_frames == 0) {
        free(frames); errno = EINVAL; return -1;
    }
    out->chunk_size = chunk_size;

    /* 4. Filename-Version-Regex */
    snprintf(out->path, sizeof(out->path), "%s", path);
    if (parse_version_from_filename(path, out->expected_version) == 0) {
        out->version_known = 1;
    }

    out->frames   = frames;
    out->n_frames = n_frames;
    return 0;
}

void eq3_image_free(eq3_image_t *img)
{
    if (!img) return;
    if (img->frames) {
        for (size_t i = 0; i < img->n_frames; ++i) {
            free(img->frames[i].bytes);
        }
        free(img->frames);
    }
    memset(img, 0, sizeof(*img));
}

const char *eq3_ftyp_name(uint8_t ftyp)
{
    switch (ftyp & ~(uint8_t)EQ3_FTYP_BC_FLAG) {
    case EQ3_FTYP_UPDATE:              return "UPDATE";
    case EQ3_FTYP_UPDATE_PART:         return "UPDATE_PART";
    case EQ3_FTYP_RESPONSE:            return "RESPONSE";
    case EQ3_FTYP_INFO:                return "INFO";
    case EQ3_FTYP_UPDATE_INIT:         return "UPDATE_INIT";
    case EQ3_FTYP_UPDATE_END:          return "UPDATE_END";
    case EQ3_FTYP_SET_UART_SPEED_HIGH: return "SET_UART_SPEED_HIGH";
    default:                           return "UNKNOWN";
    }
}
