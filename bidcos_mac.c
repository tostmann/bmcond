// SPDX-License-Identifier: GPL-2.0-or-later
/* bidcos_mac.c — see bidcos_mac.h
 *
 * Two things go on side by side, and neither depends on how the other one ends:
 *
 *   - the telegrams rfd wants to have sent, one after the other, each of them
 *     repeated until the device has answered: struct order, struct progress;
 *   - the replies a device expects within a tenth of a second, in the middle of
 *     all that: struct planned.
 *
 * Every command to the module is remembered together with what it was for, so
 * that its answer is never taken for that to another one.
 *
 * Whatever happens ends in run().  It does all that can be done now and notes
 * when it has to be called again.
 */

#include "bidcos_mac.h"

#include "aes128.h"
#include "bidcos_key.h"

#include <stdlib.h>
#include <string.h>

/* ─── telegrams ──────────────────────────────────────────────────────── */

/* As the module and rfd pass them on: without the length in front and the
 * checksum behind. */
enum { COUNTER = 0, FLAGS = 1, TYPE = 2, SENDER = 3, RECEIVER = 6, PAYLOAD = 9 };

#define TELEGRAM_MIN        PAYLOAD
#define TELEGRAM_MAX        255     /* on the air the length is one byte */
#define ORDER_MAX           65      /* the longest one rfd sends */

struct telegram {
    size_t  len;
    uint8_t b[TELEGRAM_MAX];
};

#define F_WAKE_UP           0x01    /* stay awake, there is something for you */
#define F_LISTENING         0x02    /* I am awake for a moment: is there? */
#define F_BROADCAST         0x04
#define F_BURST             0x10    /* sent with a preamble of 360 ms */
#define F_BIDI              0x20    /* an answer is expected */
#define F_REPEATED          0x40    /* has come through a repeater */
#define F_REPEATABLE        0x80

enum {
    T_INFO       = 0x00,            /* what kind of device I am */
    T_ACK        = 0x02,            /* first byte 00, 01: yes; 04: sign it; 80 …: no */
    T_SIGNATURE  = 0x03,
    T_KEY        = 0x04,            /* a new key */
    T_STATUS     = 0x10,
    T_COMMAND    = 0x11,            /* first byte CA: get ready for new firmware */
    T_WAKE_UP    = 0x12,
    T_CALL       = 0x13,
    T_TIME       = 0x3f,
    T_EVENT_40   = 0x40,            /* a button, a sensor */
    T_EVENT_41   = 0x41,
    T_EVENT_42   = 0x42,
    T_UPDATE     = 0xca,            /* a piece of new firmware for a device */
    T_UPDATE_CTL = 0xcb,
};
#define ACK_YES             0x00
#define ACK_SIGN_IT         0x04
#define ACK_NO              0x80    /* and above */

/* ─── the module and rfd ─────────────────────────────────────────────── */

#define DST_SYSTEM          0x00
#define DST_BIDCOS          0x01
#define DST_LLMAC           0x03

/* Commands to the module, destination LLMAC */
#define M_GET_TIME          0x02
#define M_SEND_AND_LISTEN   0x03    /* stay on that data rate afterwards */
#define M_LISTEN_NORMALLY   0x04
#define M_RECEIVED          0x05    /* not a command, comes from the module */
#define M_SEND              0x06
#define M_GET_SERIAL        0x07
#define M_GET_ADDRESS       0x08

#define AT_ONCE             0x8000  /* else: at that time of the module's clock */
#define CLOCK_MASK          0x7fff  /* which has 15 bits, unit 1 ms */

#define OPT_FAST            0x01    /* 100 kbit/s */
#define OPT_BURST           0x10
#define OPT_NO_CHECK        0x80    /* do not wait for a free channel */

/* What the module makes of a command */
#define SILENT              (-1)    /* it has not answered at all */
#define DONE                0x01
#define BUSY                0x02
#define INVALID             0x03
#define CHANNEL_BUSY        0x04
#define ABORTED             0x05
#define WRONG_RATE          0x06
#define TRANSCEIVER_BUSY    0x07
#define NO_DUTY_CYCLE       0x08

/* What rfd is told about its command */
#define R_ERROR             0x00
#define R_OK                0x01
#define R_SENT              0x02    /* to the system: here is what you want */
#define R_ANSWERED          0x03
#define R_NO_ANSWER         0x04
#define R_NO_DUTY_CYCLE     0x05
#define R_CHANNEL_BUSY      0x06
#define R_DATA              0x07
#define R_BUSY              0x08
#define R_INVALID           0x0b
#define R_SIGNED            0x0c
#define R_NOT_SIGNED        0x0d

/* What rfd is told about a telegram it has not asked for */
#define E_PLAIN             0x00
#define E_NO_SIGNATURE      0x01    /* and none was necessary */
#define E_RIGHT             0x02
#define E_WRONG             0x03    /* or missing */
#define E_AWAKE             0x10    /* the device listens now */
#define E_NONE              (-1)    /* rfd is not told */

#define NO_KEY              0xff
#define UNKNOWN_KEY         0xfe

/* ─── numbers ────────────────────────────────────────────────────────── */

/* From the beginning of a telegram to the beginning of the reply: then the
 * device listens. */
#define REPLY_MS            125
#define REPLY_REPEATED_MS   80      /* the repeater has used up the rest */
#define CALL_MS             90
#define REPLY_LATE_MS       130     /* one that late has still been heard */
#define REPLY_REPEAT        3       /* so often if the module refuses it */

#define WAIT_MS             250     /* for a device, after our transmission */
#define WAIT_AGAIN_MS       350     /* for one whose last answer has come late */
#define WAIT_UPDATE_MS      1500    /* after a piece of firmware at 100 kbit/s */
#define ATTEMPTS            4       /* or more, see may_go_on() */
#define ROUND               4       /* bursts in one round of a triple burst */
#define ROUNDS              3
#define BURST_STEP_MS       350
#define BURST_REFUSED_MAX   3
#define REFUSED_MAX         35      /* in a row */
#define REFUSED_AT_ONCE     2
#define REFUSED_MS          16

#define BURST_MS            360
#define SILENCE_MS          1000    /* no answer from the module so long after the
                                     * last moment at which one could come */
#define LISTEN_NORMALLY_MS  250
#define AWAY_MS             2900    /* so long rfd's telegrams wait for the module */
#define ORDER_MS            3500    /* rfd waits 4 s for the result, */
#define TRIPLE_ORDER_MS     11000   /* and 12 s for that of a triple burst */
#define LAST_MS             2900    /* later than that no additional attempt begins */
#define SIGNATURE_LATEST_MS 300     /* so long before that our signature is given up: rfd
                                     * would not hear any more what has become of it */

#define CHALLENGE_MS        250     /* then the next one may be sent */
#define SAME_CHALLENGE_MS   3000
#define SIGN_MS             2000    /* from the module's "done" */
#define EXCHANGE_MS         5000    /* at the very most */
#define SIGNED_MS           5000    /* so long lost acknowledgements are replaced */

#define TIME_FIRST_MS       2000    /* plus up to 10 s */
#define TIME_FIRST_SPREAD   10000
#define TIME_EVERY_MS       (6 * 3600 * 1000u)
#define TIME_EVERY_SPREAD   300000
#define TIME_LATER_MS       500
#define YEAR_2000           946684800u
#define ZONE_MAX            48      /* half hours */

#define PEERS               1024
#define ORDERS              6       /* one in progress, five that wait */
#define NEVER               UINT64_MAX

/* ─── state ──────────────────────────────────────────────────────────── */

/* What the module can be busy with for us, at most one of each kind. */
enum kind { K_QUESTION, K_ORDER, K_SIGNATURE, K_REPLY, K_TIME, K_LISTEN, KINDS };

struct command {
    int      id;                /* -1 = none, or it has been answered */
    uint64_t until;             /* later than that no answer will come */
};

struct key {
    uint8_t number;             /* 0 = the factory key */
    uint8_t bytes[16];
};
enum { KEY_FACTORY, KEY_CURRENT, KEY_PREVIOUS, KEY_TEMPORARY, KEYS };

/* A telegram from the air. */
struct received {
    struct telegram tel;
    uint16_t end;               /* by the module's clock */
    uint8_t  rssi;              /* -dBm */
    bool     to_us;
    bool     to_sign;           /* the device has to be asked for a signature */
    bool     woken;             /* the device has been sent a wake-up frame before */
    bool     asks;              /* whether there is something for it */
};

/* A device has to sign a telegram before rfd gets it. */
struct exchange {
    bool     open;              /* we have asked for the signature */
    bool     accepted;          /* and it was right */
    struct received r;          /* what has to be signed */
    struct key key;
    uint8_t  challenge[6];
    uint64_t first;             /* when the challenge was given for the first time */
    uint64_t until;             /* later than that a signature is wrong */
    int      id;                /* of the last challenge, -1 = the module has sent it */
    uint32_t order;             /* of rfd, to which r is the answer, 0 = none */
};

struct peer {
    uint32_t address;
    bool     active;            /* false: rfd has removed it */
    uint8_t  key;               /* number */
    uint64_t sign;              /* channels whose telegrams have to be signed */
    bool     sleeps;            /* there is something for it, but it has to be woken up */
    bool     lazy;              /* … with a call */
    bool     wake_first;        /* the first wake-up frame has not been sent yet */
    bool     wake_sent;         /* a wake-up frame has been, and no answer has come yet */
    bool     wake_later;        /* its last telegram called for a challenge instead */
    bool     absent;            /* additional attempts were of no use, and it is still silent */
    bool     by_burst;          /* rfd has sent it something with a burst */
    struct exchange exchange;
};

/* A telegram that has to begin at a certain moment, because the device listens
 * only then. */
struct planned {
    bool     wanted;            /* there is one */
    struct telegram tel;
    uint16_t start;             /* that moment, by the module's clock */
    uint64_t due;               /* and by ours */
    int      refused;
    bool     held;              /* until the module has finished something else */
};

/* A telegram from rfd. */
struct order {
    uint8_t  cnt;               /* of the command; the result carries it too */
    uint64_t accepted;          /* when it came */
    uint8_t  mode;
    uint16_t delay;
    struct telegram tel;
};
#define TRIPLE_BURST        3   /* mode: for devices that listen very rarely */

/* How far the first one of them has got. */
struct progress {
    enum {
        IDLE,                   /* there is none */
        WAITING,                /* to be sent, not before `at` */
        SENDING,                /* the module's turn */
        LISTENING,              /* the device's turn, until `at` */
        SIGNING,                /* the device wants a signature, the module's turn */
        PUT_OFF,                /* the module had no time for it: again, not before `at` */
        SIGNED,                 /* the device's turn, until `at` */
        CHECKING,               /* the device has to sign its answer, until `at` */
    } state;
    uint64_t at;
    uint64_t give_up;           /* rfd does not wait any longer */
    uint32_t serial;            /* tells the orders apart */
    int      sent;              /* how often */
    int      signatures;        /* how often our signature was */
    bool     longer;            /* the device has had its time and gets the same once more */
    bool     usual;             /* there are only the usual attempts */
    bool     silent;            /* nothing has come from the device, and nothing is known
                                 * that has kept the module from hearing it */
    int      refused;           /* since it was sent last: the telegram, or our signature */
    int      status;            /* the last refusal */
    bool     fast;              /* sent at 100 kbit/s, and the module still listens there */
    int      key;               /* number of the key the device has asked for, -1 = none */
    uint8_t  proof[8];          /* what the device has to answer to our signature */
    bool     round;             /* the first burst of a round has been sent … */
    uint16_t round_start;       /* at that time by the module's clock */
    uint64_t round_at;          /* and by ours */
};

struct bidcos_mac {
    const struct bidcos_mac_ops *ops;
    void    *ctx;
    uint64_t due;               /* next time for run() */

    struct command cmd[KINDS];

    /* the module */
    bool     up;                /* commands can be sent */
    bool     away;              /* down, or it has not told everything yet */
    uint64_t away_until;        /* so long rfd's telegrams wait, 0 = never there yet */
    bool     ready;             /* it has told everything at least once */
    size_t   question;          /* what it is being asked */
    int      errors;
    uint64_t ask_at;
    uint8_t  boot[3], app[3];
    uint32_t module_address;
    char     serial[11];
    uint8_t  duty_cycle;

    /* rfd, and what it has told us.  It does so only once, so all of this has
     * to survive a reset of the module. */
    bool     rfd;               /* is there */
    uint8_t  events;
    uint32_t own;               /* our address, 0 = not known yet */
    bool     fast;
    bool     channel_check;
    struct key keys[KEYS];
    struct peer peers[PEERS];   /* by address */
    size_t   n_peers;
    bool     time_known;
    uint32_t unix_time;         /* at time_at */
    uint64_t time_at;
    int8_t   zone;              /* half hours */
    uint64_t broadcast_at;

    struct order orders[ORDERS];
    size_t   n_orders;
    struct progress tx;         /* of orders[0] */
    struct planned signature;   /* belongs to it as well */

    /* rfd has this answer, but the module was just sending the same telegram once more, so the
     * device will answer again.  Until then the next one waits: the device may not hear it yet,
     * and rfd would take the second answer for the one to it. */
    struct {
        struct telegram answer;
        uint64_t until;
    } again;

    struct planned reply;
    uint64_t signing_until;     /* a device is about to send its signature */
    uint32_t signing;
};

/* ─── small things ───────────────────────────────────────────────────── */

__attribute__((format(printf, 3, 4)))
static void note(struct bidcos_mac *m, int level, const char *fmt, ...)
{
    if (!m->ops->log) return;
    va_list ap;
    va_start(ap, fmt);
    m->ops->log(m->ctx, level, fmt, ap);
    va_end(ap);
}

/* 0 … n - 1 */
static uint32_t random_below(struct bidcos_mac *m, uint32_t n)
{
    uint8_t r[4];
    m->ops->random(m->ctx, r, sizeof(r));
    return ((uint32_t)r[0] << 24 | (uint32_t)r[1] << 16 | (uint32_t)r[2] << 8 | r[3]) % n;
}

/* Has the time come?  If not, run() has to be called again then. */
static bool due(struct bidcos_mac *m, uint64_t now, uint64_t at)
{
    if (now >= at) return true;
    if (at < m->due) m->due = at;
    return false;
}

static uint32_t get_address(const uint8_t *p)
{
    return (uint32_t)p[0] << 16 | (uint32_t)p[1] << 8 | p[2];
}

static void put_address(uint8_t *p, uint32_t a)
{
    p[0] = (uint8_t)(a >> 16);
    p[1] = (uint8_t)(a >> 8);
    p[2] = (uint8_t)a;
}

static uint32_t sender(const struct telegram *t)   { return get_address(t->b + SENDER); }
static uint32_t receiver(const struct telegram *t) { return get_address(t->b + RECEIVER); }

/* Byte i of the payload, 0 if it is missing. */
static uint8_t payload(const struct telegram *t, size_t i)
{
    return PAYLOAD + i < t->len ? t->b[PAYLOAD + i] : 0;
}

static bool is_challenge(const struct telegram *t)
{
    return t->b[TYPE] == T_ACK && payload(t, 0) == ACK_SIGN_IT;
}

static struct telegram telegram(uint8_t counter, unsigned flags, uint8_t type,
                                uint32_t from, uint32_t to)
{
    struct telegram t = { .len = PAYLOAD, .b = { counter, (uint8_t)flags, type } };
    put_address(t.b + SENDER, from);
    put_address(t.b + RECEIVER, to);
    return t;
}

static void append(struct telegram *t, const uint8_t *p, size_t n)
{
    if (n > TELEGRAM_MAX - t->len) return;
    memcpy(t->b + t->len, p, n);
    t->len += n;
}

/* On the air a telegram has 11 bytes more, each of them takes 0.8 ms. */
static uint32_t air_ms(size_t len)
{
    return (uint32_t)((len + 11) * 8 / 10);
}

/* The same with the preamble that wakes up the receiver. */
static uint32_t duration(const struct telegram *t)
{
    return air_ms(t->len) + (t->b[FLAGS] & F_BURST ? BURST_MS : 0);
}

/* ─── to rfd ─────────────────────────────────────────────────────────── */

static void answer(struct bidcos_mac *m, uint8_t dst, uint8_t cnt, uint8_t status,
                   const uint8_t *data, size_t n)
{
    uint8_t p[2 + 2 + TELEGRAM_MAX] = { 0x04, status };
    if (!m->rfd || n > sizeof(p) - 2) return;
    if (n) memcpy(p + 2, data, n);
    m->ops->to_rfd(m->ctx, dst, cnt, p, 2 + n);
}

static void event(struct bidcos_mac *m, uint8_t dst, const uint8_t *p, size_t n)
{
    if (m->rfd) m->ops->to_rfd(m->ctx, dst, m->events++, p, n);
}

/* With any other name rfd would set everything up again and send nothing for
 * many seconds.  It need not, because all it has told us is kept here. */
static const uint8_t program[] = "Co_CPU_App";
#define PROGRAM_LEN (sizeof(program) - 1)

static void tell_program(struct bidcos_mac *m)
{
    uint8_t p[1 + PROGRAM_LEN] = { 0x00 };
    memcpy(p + 1, program, PROGRAM_LEN);
    event(m, DST_SYSTEM, p, sizeof(p));
}

static void tell_telegram(struct bidcos_mac *m, int flags, uint8_t key, const struct received *r)
{
    uint8_t p[4 + TELEGRAM_MAX] = { 0x05, (uint8_t)flags, key, r->rssi };
    memcpy(p + 4, r->tel.b, r->tel.len);
    event(m, DST_BIDCOS, p, 4 + r->tel.len);
}

/* ─── to the module ──────────────────────────────────────────────────── */

/* The module has a command of this kind and has not answered yet. */
static bool pending(const struct bidcos_mac *m, enum kind k)
{
    return m->cmd[k].id >= 0;
}

static bool transmitting(const struct bidcos_mac *m)
{
    return pending(m, K_ORDER) || pending(m, K_SIGNATURE) || pending(m, K_REPLY) || pending(m, K_TIME);
}

/* Our signature goes before everything else, the device is waiting for it.  But if
 * the module has no time for it that can last for seconds, and the others go on. */
static bool signature_first(const struct bidcos_mac *m)
{
    return (m->signature.wanted || pending(m, K_SIGNATURE)) && m->tx.refused <= REFUSED_AT_ONCE;
}

/* While the module has a reply or our signature, or is going to get it once more,
 * it gets no other reply: what would become of the first one is not known, and the
 * device will repeat its telegram.  Only our signature does not wait. */
static bool replying(const struct bidcos_mac *m)
{
    return m->reply.wanted || signature_first(m);
}

static bool give(struct bidcos_mac *m, enum kind k, uint64_t until, const uint8_t *p, size_t n)
{
    int id = m->ops->to_module(m->ctx, DST_LLMAC, p, n);
    m->cmd[k] = (struct command){ .id = id < 0 ? -1 : id, .until = until };
    return id >= 0;
}

/* when: the start, or with M_SEND_AND_LISTEN how long to listen.  A caller that
 * plans ahead has to add that time to the limit for the answer. */
static bool transmit(struct bidcos_mac *m, uint64_t now, enum kind k, uint8_t cmd,
                     uint16_t when, uint8_t options, const struct telegram *t)
{
    uint8_t p[4 + TELEGRAM_MAX] = { cmd, (uint8_t)(when >> 8), (uint8_t)when, options };
    memcpy(p + 4, t->b, t->len);
    return give(m, k, now + duration(t) + SILENCE_MS, p, 4 + t->len);
}

/* ─── keys and signatures ────────────────────────────────────────────── */

/* Number 0 is the factory key.  rfd does not know it and sends anything. */
static void set_key(struct bidcos_mac *m, int slot, uint8_t number, const uint8_t bytes[16])
{
    struct key *k = &m->keys[slot];
    k->number = number & 0x7f;
    memcpy(k->bytes, k->number ? bytes : bidcos_factory_key, sizeof(k->bytes));
}

static const struct key *find_key(const struct bidcos_mac *m, uint8_t number)
{
    int slot = KEY_FACTORY;
    while (slot < KEY_TEMPORARY && m->keys[slot].number != number) ++slot;
    return &m->keys[slot];
}

/* The number as rfd is told if the key did not fit. */
static uint8_t known_key(const struct bidcos_mac *m, uint8_t number)
{
    return find_key(m, number) == &m->keys[KEY_TEMPORARY] ? UNKNOWN_KEY : number;
}

/* Both sides sign with a key that is good for one telegram only. */
static void session_key(const struct key *k, const uint8_t challenge[6], uint8_t s[16])
{
    memcpy(s, k->bytes, 16);
    for (int i = 0; i < 6; ++i) s[i] ^= challenge[i];
}

/* n bytes of the telegram, zeros where it is too short. */
static void piece(const struct telegram *t, size_t from, uint8_t *out, size_t n)
{
    for (size_t i = 0; i < n; ++i) out[i] = from + i < t->len ? t->b[from + i] : 0;
}

/* The first 10 bytes of a telegram go into the first round, the next 16 into
 * the second one.  What comes behind them is not protected. */
static void mix_rest(uint8_t block[16], const struct telegram *t)
{
    uint8_t rest[16];
    piece(t, 10, rest, sizeof(rest));
    for (int i = 0; i < 16; ++i) block[i] ^= rest[i];
}

/* proof: the device shows with it that it has the key as well. */
static void make_signature(struct bidcos_mac *m, const uint8_t s[16], const struct telegram *t,
                           uint8_t out[16], uint8_t proof[8])
{
    uint8_t block[16];
    m->ops->random(m->ctx, block, 6);
    piece(t, 0, block + 6, 10);
    aes128_encrypt(s, block, block);
    memcpy(proof, block, 8);
    mix_rest(block, t);
    aes128_encrypt(s, block, out);
}

/* The other way round.  proof is ours this time. */
static bool check_signature(const uint8_t s[16], const struct telegram *t,
                            const struct telegram *signature, uint8_t proof[4])
{
    uint8_t block[16], plain[16], want[10];
    piece(signature, PAYLOAD, block, sizeof(block));
    aes128_decrypt(s, block, block);
    mix_rest(block, t);
    memcpy(proof, block, 4);
    aes128_decrypt(s, block, plain);
    piece(t, 0, want, sizeof(want));
    want[FLAGS] &= (uint8_t)~F_REPEATED;        /* that was not the device */
    return memcmp(plain + 6, want, sizeof(want)) == 0;
}

/* rfd does not send the new key, only which half of it is to be sent, and with
 * which key: 01, then 2 * number + half. */
static void insert_key(struct bidcos_mac *m, struct telegram *t)
{
    if (t->b[TYPE] != T_KEY || payload(t, 0) != 0x01) return;
    uint8_t which = payload(t, 1), half = which & 1;
    const struct key *new_key = &m->keys[KEY_CURRENT];
    uint8_t block[16] = { 0x01, (uint8_t)(new_key->number << 1 | half) };
    memcpy(block + 2, new_key->bytes + 8 * half, 8);
    m->ops->random(m->ctx, block + 10, 2);
    memcpy(block + 12, (const uint8_t[]){ 0x7e, 0x29, 0x6f, 0xa5 }, 4);
    aes128_encrypt(find_key(m, which >> 1)->bytes, block, block);
    t->len = PAYLOAD;
    append(t, block, sizeof(block));
}

/* ─── peers ──────────────────────────────────────────────────────────── */

/* Where the peer is, or where it would have to be. */
static size_t peer_index(const struct bidcos_mac *m, uint32_t addr)
{
    size_t i = 0;
    while (i < m->n_peers && m->peers[i].address < addr) ++i;
    return i;
}

static struct peer *find_peer(struct bidcos_mac *m, uint32_t addr)
{
    size_t i = peer_index(m, addr);
    struct peer *p = &m->peers[i];
    return i < m->n_peers && p->address == addr && p->active ? p : NULL;
}

/* A peer that has been removed keeps its entry: when rfd adds it again, it has
 * to be told which channels are to be signed.  Only when there is no room any
 * more such an entry has to go. */
static bool forget_removed_peer(struct bidcos_mac *m)
{
    for (size_t i = 0; i < m->n_peers; ++i) {
        if (m->peers[i].active) continue;
        memmove(&m->peers[i], &m->peers[i + 1], (--m->n_peers - i) * sizeof(m->peers[0]));
        return true;
    }
    return false;
}

static struct peer *add_peer(struct bidcos_mac *m, uint32_t addr)
{
    size_t i = peer_index(m, addr);
    if (i == m->n_peers || m->peers[i].address != addr) {
        if (m->n_peers == PEERS) {
            if (!forget_removed_peer(m)) return NULL;
            i = peer_index(m, addr);
        }
        memmove(&m->peers[i + 1], &m->peers[i], (m->n_peers++ - i) * sizeof(m->peers[0]));
        m->peers[i] = (struct peer){ .address = addr };
    }
    m->peers[i].active = true;
    return &m->peers[i];
}

static size_t count_peers(const struct bidcos_mac *m)
{
    size_t n = 0;
    for (size_t i = 0; i < m->n_peers; ++i) n += m->peers[i].active;
    return n;
}

static bool must_sign(const struct peer *p, const struct telegram *t)
{
    uint8_t first = payload(t, 0);
    uint8_t channel = (t->b[TYPE] == T_STATUS ? payload(t, 1) : first) & 0x3f;
    bool marked = p->sign >> channel & 1;

    if (!p->sign) return false;
    switch (t->b[TYPE]) {
    case T_EVENT_40:
    case T_EVENT_41:
    case T_EVENT_42: return marked;
    case T_STATUS:   return first != 0x06 || channel == 0 || marked;    /* 06: of one channel */
    default:         return false;
    }
}

/* ─── telegrams that have to begin on time ───────────────────────────── */

static void planned_over(struct bidcos_mac *m, uint64_t now, enum kind k, bool sent);

static struct planned *planned(struct bidcos_mac *m, enum kind k)
{
    return k == K_REPLY ? &m->reply : &m->signature;
}

static void try_planned(struct bidcos_mac *m, uint64_t now, enum kind k, uint16_t start)
{
    struct planned *p = planned(m, k);
    p->held = false;
    /* Always without a look at the channel: the device waits, and it is its turn
     * to be answered. */
    if (!transmit(m, now, k, M_SEND, start, OPT_NO_CHECK, &p->tel)) {
        planned_over(m, now, k, false);
        return;
    }
    if (p->due > now) m->cmd[k].until += p->due - now;

    struct peer *asked = is_challenge(&p->tel) ? find_peer(m, receiver(&p->tel)) : NULL;
    if (!asked) return;
    asked->exchange.id = m->cmd[k].id;
    m->cmd[k].until = now + CHALLENGE_MS;       /* or it gets none if it has to repeat itself */
}

/* t has to begin so many ms after the beginning of r. */
static void plan(struct bidcos_mac *m, uint64_t now, enum kind k, const struct received *r,
                 const struct telegram *t, uint32_t after)
{
    struct planned *p = planned(m, k);
    uint32_t takes = air_ms(r->tel.len);
    *p = (struct planned){
        .wanted = true, .tel = *t, .due = (now > takes ? now - takes : 0) + after,
        .start = (uint16_t)((r->end - takes + after) & CLOCK_MASK),
    };
    try_planned(m, now, k, p->start);
}

static uint32_t reply_after(const struct telegram *t)
{
    return t->b[FLAGS] & F_REPEATED ? REPLY_REPEATED_MS : REPLY_MS;
}

static void planned_refused(struct bidcos_mac *m, uint64_t now, enum kind k)
{
    struct planned *p = planned(m, k);
    if (k == K_SIGNATURE) m->tx.usual = true;   /* the reason is one that does not pass */
    if (++p->refused > REPLY_REPEAT) planned_over(m, now, k, false);
    else if (transmitting(m)) p->held = true;   /* that is why; there is no point before */
    else try_planned(m, now, k, AT_ONCE);
}

static bool step_planned(struct bidcos_mac *m, uint64_t now, enum kind k)
{
    struct planned *p = planned(m, k);
    if (!p->wanted || !p->held) return false;
    if (due(m, now, p->due + REPLY_LATE_MS)) planned_over(m, now, k, false);
    else if (!transmitting(m)) try_planned(m, now, k, p->start);
    else return false;
    return true;
}

/* ─── rfd's telegrams ────────────────────────────────────────────────── */

static bool expects_answer(const struct order *o)
{
    return o->tel.b[FLAGS] & F_BIDI;
}

/* The one and only answer to an order.  After that nothing is left of it, so it
 * cannot be sent once more by mistake. */
static void finish(struct bidcos_mac *m, uint8_t status, const uint8_t *data, size_t n)
{
    answer(m, DST_BIDCOS, m->orders[0].cnt, status, data, n);
    memmove(m->orders, m->orders + 1, --m->n_orders * sizeof(m->orders[0]));
    memset(&m->orders[m->n_orders], 0, sizeof(m->orders[0]));
    m->tx.state = IDLE;
    m->signature.wanted = false;
}

/* r: the device's answer, len: how much of it rfd gets. */
static void finish_answered(struct bidcos_mac *m, uint8_t status, uint8_t key,
                            const struct received *r, size_t len)
{
    /* Here the signal strength is a signed number, in events it is not. */
    uint8_t p[2 + TELEGRAM_MAX] = { key, (uint8_t)-r->rssi };
    memcpy(p + 2, r->tel.b, len);
    finish(m, status, p, 2 + len);
}

static void finish_refused(struct bidcos_mac *m)
{
    static const uint8_t reasons[] = {
        [BUSY]             = R_BUSY,
        [INVALID]          = R_INVALID,
        [CHANNEL_BUSY]     = R_CHANNEL_BUSY,
        [ABORTED]          = R_CHANNEL_BUSY,
        [WRONG_RATE]       = R_CHANNEL_BUSY,
        [TRANSCEIVER_BUSY] = R_CHANNEL_BUSY,
        [NO_DUTY_CYCLE]    = R_NO_DUTY_CYCLE,
    };
    int status = m->tx.status;
    finish(m, status < (int)sizeof(reasons) ? reasons[status] : R_ERROR, NULL, 0);
}

/* The device has not answered, or not as somebody who has the key. */
static void finish_failed(struct bidcos_mac *m)
{
    /* Otherwise every telegram to a device without power would take as long as this one. */
    struct peer *p = find_peer(m, receiver(&m->orders[0].tel));
    if (p && m->tx.silent && m->tx.sent > ATTEMPTS && m->tx.state != SENDING
        && m->orders[0].mode != TRIPLE_BURST) p->absent = true;
    if (m->tx.key < 0) {
        finish(m, R_NO_ANSWER, NULL, 0);
    } else {
        uint8_t key = known_key(m, (uint8_t)m->tx.key);
        finish(m, R_NOT_SIGNED, &key, 1);
    }
}

/* The module listens at 100 kbit/s for a while, but nothing more will come. */
static void listen_normally(struct bidcos_mac *m, uint64_t now)
{
    static const uint8_t cmd = M_LISTEN_NORMALLY;
    if (m->tx.fast) give(m, K_LISTEN, now + LISTEN_NORMALLY_MS, &cmd, 1);
    m->tx.fast = false;
}

static int attempts(const struct bidcos_mac *m)
{
    const struct order *o = &m->orders[0];
    uint8_t type = o->tel.b[TYPE];
    if (o->mode == TRIPLE_BURST) return ROUNDS * ROUND + 1;
    /* Whether a piece of firmware has to be sent again is up to rfd. */
    if (m->tx.fast && (type == T_UPDATE || type == T_UPDATE_CTL)) return 1;
    return ATTEMPTS;
}

/* It has been sent as often as usual and is to be sent once more.  If that does not work,
 * the result is the one of the attempts before. */
static bool additional(const struct bidcos_mac *m)
{
    return m->tx.sent >= attempts(m) && m->tx.state < LISTENING;
}

/* May an additional attempt begin at that time?  Another radio system can occupy the
 * frequency for a second or two, and the module sometimes misses several answers in a row.
 * The usual attempts take one second, but rfd waits for four.
 * It is of no use if the device is not there, or if it has asked for our signature each time
 * and has not accepted it, or if the module will never send that.  Nor if the device has fallen
 * asleep again and only a burst wakes it: rfd tries that by itself, but not before it has our
 * result.  Bursts take all the time as it is, a new key is not sent more often than the devices
 * are used to, and what belongs to an update is up to rfd. */
static bool may_go_on(struct bidcos_mac *m, uint64_t at)
{
    const struct order *o = &m->orders[0];
    const struct peer *p = find_peer(m, receiver(&o->tel));
    return p && !p->absent && !p->by_burst && m->tx.signatures < m->tx.sent && !m->tx.usual && !m->fast
        && o->mode != TRIPLE_BURST && !(o->tel.b[FLAGS] & F_BURST) && o->tel.b[TYPE] != T_KEY
        && !due(m, at, o->accepted + LAST_MS);
}

static void attempt_failed(struct bidcos_mac *m, uint64_t now)
{
    m->tx.state = WAITING;
    m->tx.at = now;
    m->tx.refused = 0;
}

static void wait_over(struct bidcos_mac *m, uint64_t now)
{
    struct progress *x = &m->tx;
    if (x->sent < attempts(m) || x->longer) {
        attempt_failed(m, now);
    } else if (may_go_on(m, x->at + WAIT_MS)) {
        x->longer = true;
        x->at += WAIT_MS;
    } else {
        finish_failed(m);
    }
}

/* All bursts of a round but the first one begin at fixed distances from it. */
static bool within_round(const struct bidcos_mac *m)
{
    return m->orders[0].mode == TRIPLE_BURST && m->tx.round && m->tx.sent % ROUND;
}

static uint16_t next_burst(const struct bidcos_mac *m, uint64_t now, uint64_t *ahead)
{
    const struct progress *x = &m->tx;
    uint32_t step = m->orders[0].tel.b[FLAGS] & F_REPEATABLE ? 2 * BURST_STEP_MS : BURST_STEP_MS;
    uint64_t after = (now - x->round_at + step / 2) / step * step;
    *ahead = x->round_at + after > now ? x->round_at + after - now : 0;
    return (uint16_t)((x->round_start + after) & CLOCK_MASK);
}

static void refused_for_good(struct bidcos_mac *m, uint64_t now)
{
    note(m, 1, "the module refuses to send, status %02x", m->tx.status);
    finish_refused(m);
    listen_normally(m, now);
}

/* When to try it again. */
static uint64_t after_refusal(const struct progress *x, uint64_t now)
{
    return now + (x->refused <= REFUSED_AT_ONCE ? 0 : REFUSED_MS);
}

static void order_refused(struct bidcos_mac *m, uint64_t now, int status)
{
    struct progress *x = &m->tx;
    x->status = status == SILENT ? BUSY : status;
    x->silent = false;
    x->refused++;
    if (within_round(m) && x->refused >= BURST_REFUSED_MAX) {
        x->sent++;                  /* the next one has its own moment */
        x->refused = 0;
        x->state = LISTENING;
        x->at = now + WAIT_MS;
        return;
    }
    if (x->refused >= REFUSED_MAX && !additional(m)) {
        refused_for_good(m, now);
        return;
    }
    x->state = WAITING;
    x->at = after_refusal(x, now);
}

/* A module that is busy with HomeMatic IP hardly ever says so.  It answers with a plain
 * error if the telegram was planned for that time, and with "wrong rate" if not.  That
 * passes, like all other reasons except these two. */
static bool passes(int status)
{
    return status != INVALID && status != NO_DUTY_CYCLE;
}

/* There is no need to begin again with the whole telegram, because a device still
 * accepts a signature that comes seconds late.  Nor would it help if the module is
 * busy at regular intervals: the next signature would be due at the same place. */
static void put_signature_off(struct bidcos_mac *m, uint64_t now, int status)
{
    struct progress *x = &m->tx;
    x->status = status;
    x->refused++;
    x->state = PUT_OFF;
    x->at = after_refusal(x, now);
}

static void send_order(struct bidcos_mac *m, uint64_t now)
{
    struct progress *x = &m->tx;
    const struct telegram *t = &m->orders[0].tel;
    uint8_t cmd = M_SEND, options = 0;
    uint16_t when = AT_ONCE;
    uint64_t ahead = 0;

    if (!m->channel_check) options |= OPT_NO_CHECK;
    if (t->b[FLAGS] & F_BURST) options |= OPT_BURST;
    if (m->fast) options |= OPT_FAST;
    x->fast = m->fast && expects_answer(&m->orders[0]);
    if (x->fast) {
        cmd = M_SEND_AND_LISTEN;    /* 2 s or 0.75 s */
        when = AT_ONCE | (t->b[TYPE] == T_UPDATE ? 2000 : 750);
    } else if (!within_round(m)) {
        x->round = false;
        x->round_at = now;
    } else if (!x->refused) {
        when = next_burst(m, now, &ahead);
    }
    x->state = SENDING;
    if (transmit(m, now, K_ORDER, cmd, when, options, t)) m->cmd[K_ORDER].until += ahead;
    else order_refused(m, now, BUSY);
}

/* p: the module's answer, with the time at which it has begun to send. */
static void order_sent(struct bidcos_mac *m, uint64_t now, const uint8_t *p, size_t n)
{
    struct progress *x = &m->tx;
    if (!x->round && n >= 4) {
        /* It answers when it has finished.  If the way to it is slow it may have
         * begun long after it was told to. */
        uint32_t took = duration(&m->orders[0].tel);
        x->round = true;
        x->round_start = (uint16_t)((p[2] << 8 | p[3]) & CLOCK_MASK);
        if (now > x->round_at + took) x->round_at = now - took;
    }
    x->sent++;
    x->refused = 0;
    x->longer = false;
    if (x->fast) x->usual = true;
    if (!expects_answer(&m->orders[0])) {
        finish(m, R_SENT, NULL, 0);
        return;
    }
    x->state = LISTENING;
    x->at = now + (x->fast && m->orders[0].tel.b[TYPE] == T_UPDATE ? WAIT_UPDATE_MS : WAIT_MS);
}

static void start_order(struct bidcos_mac *m, uint64_t now)
{
    struct order *o = &m->orders[0];
    uint32_t serial = m->tx.serial + 1;
    uint64_t at = now + o->delay;
    m->tx = (struct progress){
        .state = WAITING, .at = at, .serial = serial ? serial : 1, .status = BUSY, .key = -1, .silent = true,
        .give_up = at + (o->mode == TRIPLE_BURST ? TRIPLE_ORDER_MS : ORDER_MS),
    };
    insert_key(m, &o->tel);
    struct peer *p = find_peer(m, receiver(&o->tel));
    if (p) p->wake_sent = false;
}

static bool step_order(struct bidcos_mac *m, uint64_t now)
{
    struct progress *x = &m->tx;
    if (!m->n_orders) return false;
    if (x->state == WAITING && additional(m) && !may_go_on(m, now)) {
        finish_failed(m);
        return true;
    }
    if (m->away && due(m, now, m->away_until)) {
        finish(m, R_BUSY, NULL, 0);     /* the module may never come back */
        return true;
    }
    if (x->state == IDLE) {
        start_order(m, now);
        return true;
    }
    if (x->state == PUT_OFF && due(m, now, x->give_up - SIGNATURE_LATEST_MS)) {
        refused_for_good(m, now);
        return true;
    }
    if (due(m, now, x->give_up)) {
        if (m->away) finish(m, R_BUSY, NULL, 0);
        else if (!x->sent || (x->refused && !additional(m))) finish_refused(m);
        else finish_failed(m);
        return true;
    }
    switch (x->state) {
    case WAITING:
    case PUT_OFF:
        /* Not into a reply, nor into the signature of a device. */
        if (m->away || !due(m, now, x->at) || transmitting(m) || m->reply.wanted ||
            pending(m, K_LISTEN) || !due(m, now, m->again.until) ||
            !(signature_first(m) || due(m, now, m->signing_until)))
            return false;
        if (x->state == WAITING) {
            send_order(m, now);
        } else {
            x->state = SIGNING;
            try_planned(m, now, K_SIGNATURE, AT_ONCE);
        }
        return true;
    case LISTENING:
    case SIGNED:
    case CHECKING:
        if (!due(m, now, x->at)) return false;
        wait_over(m, now);
        return true;
    default:
        return false;
    }
}

/* ─── the device answers ─────────────────────────────────────────────── */

static bool is_answer(const struct bidcos_mac *m, const struct received *r)
{
    const struct telegram *t = &m->orders[0].tel;
    return m->tx.state != IDLE && r->to_us && sender(&r->tel) == receiver(t)
        && r->tel.b[COUNTER] == t->b[COUNTER];
}

/* The device does not do what rfd wants before we have signed it. */
static void sign_order(struct bidcos_mac *m, uint64_t now, const struct received *r)
{
    const struct telegram *t = &m->orders[0].tel;
    uint8_t challenge[6], s[16], signature[16];

    piece(&r->tel, PAYLOAD + 1, challenge, sizeof(challenge));
    m->tx.key = payload(&r->tel, 7) >> 1;
    session_key(find_key(m, (uint8_t)m->tx.key), challenge, s);
    make_signature(m, s, t, signature, m->tx.proof);

    struct telegram a = telegram(t->b[COUNTER], t->b[FLAGS] & ~(F_BURST | F_BROADCAST), T_SIGNATURE,
                                 sender(t), receiver(t));
    append(&a, signature, sizeof(signature));
    m->tx.state = SIGNING;
    plan(m, now, K_SIGNATURE, r, &a, reply_after(&r->tel));
}

/* The last 4 bytes show that the answer is from somebody who has the key. */
static void check_proof(struct bidcos_mac *m, uint64_t now, const struct received *r)
{
    const struct telegram *t = &r->tel;
    const uint8_t *want = m->tx.proof + (payload(t, 0) < ACK_NO ? 0 : 4);
    uint8_t key = (uint8_t)m->tx.key;
    if (t->len >= PAYLOAD + 4 && memcmp(t->b + t->len - 4, want, 4) == 0) {
        finish_answered(m, R_SIGNED, key, r, t->len - 4);
    } else {
        note(m, 1, "%06x has not accepted our signature with key %d", (unsigned)sender(t), key);
        finish_failed(m);
    }
    listen_normally(m, now);
}

static bool same_telegram(const struct telegram *a, const struct telegram *b)
{
    return a->len == b->len && a->b[COUNTER] == b->b[COUNTER]
        && !((a->b[FLAGS] ^ b->b[FLAGS]) & ~F_REPEATED)
        && memcmp(a->b + TYPE, b->b + TYPE, a->len - TYPE) == 0;
}

/* Is it the second answer?  rfd knows that already.  But it gets the parts of a list, which
 * all have the same counter. */
static bool answered_again(struct bidcos_mac *m, uint64_t now, const struct received *r)
{
    const struct telegram *t = &m->again.answer;
    if (now >= m->again.until || !r->to_us || sender(&r->tel) != sender(t)
        || r->tel.b[COUNTER] != t->b[COUNTER])
        return false;
    if (!pending(m, K_ORDER)) m->again.until = 0;
    return r->tel.b[TYPE] == T_ACK || same_telegram(&r->tel, t);
}

/* Has the telegram to do with the order in progress? */
enum relation {
    UNRELATED,                      /* or too late: rfd gets it as an event */
    RELATED,                        /* and rfd has been told, or will be */
    SUPERFLUOUS,                    /* and nothing has to be done */
};

static enum relation relate(struct bidcos_mac *m, uint64_t now, const struct received *r,
                            const struct peer *p)
{
    uint8_t type = r->tel.b[TYPE];
    if (answered_again(m, now, r)) return RELATED;
    if (!is_answer(m, r) || (type == T_SIGNATURE && p && p->sign)) return UNRELATED;

    switch (m->tx.state) {
    case WAITING:
    case SENDING:
        /* Late, but it is the answer.  rfd would take it for that even as an event, and all
         * further attempts would only be in the way of what it sends next. */
        if (!m->tx.sent || m->tx.fast || is_challenge(&r->tel) || r->to_sign) return UNRELATED;
        if (m->tx.state == SENDING) {
            m->again.answer = r->tel;
            m->again.until = m->cmd[K_ORDER].until;
        }
        if (m->tx.key < 0) finish_answered(m, R_ANSWERED, 0x00, r, r->tel.len);
        else check_proof(m, now, r);
        return RELATED;
    case LISTENING:
        if (is_challenge(&r->tel)) {
            sign_order(m, now, r);
        } else if (r->to_sign) {
            /* If it cannot be asked now, it will answer the next attempt. */
            if (replying(m)) return SUPERFLUOUS;
            m->tx.state = CHECKING;
            m->tx.at = now + CHALLENGE_MS;
        } else {
            finish_answered(m, R_ANSWERED, 0x00, r, r->tel.len);
            listen_normally(m, now);
        }
        return RELATED;
    case SIGNED:
        /* So late a challenge is not the reaction to our signature any more. */
        if (m->tx.longer && is_challenge(&r->tel)) sign_order(m, now, r);
        else check_proof(m, now, r);
        return RELATED;
    case SIGNING:                   /* the challenge once more, through a repeater */
    case PUT_OFF:
        return type == T_ACK ? SUPERFLUOUS : UNRELATED;
    case CHECKING:                  /* its answer once more, instead of the signature */
        return r->tel.b[FLAGS] & F_BIDI ? SUPERFLUOUS : UNRELATED;
    default:
        return UNRELATED;
    }
}

/* ─── replies to a device ────────────────────────────────────────────── */

static void planned_over(struct bidcos_mac *m, uint64_t now, enum kind k, bool sent)
{
    struct planned *p = planned(m, k);
    p->wanted = false;
    if (k == K_SIGNATURE && m->tx.state == SIGNING) {
        if (!sent) {
            attempt_failed(m, now);
            return;
        }
        m->tx.state = SIGNED;
        m->tx.at = now + WAIT_MS;
        m->tx.refused = 0;
        m->tx.longer = false;
        m->tx.signatures++;
    }
    /* Without a challenge the device will not sign its answer. */
    if (k == K_REPLY && !sent && m->tx.state == CHECKING && is_challenge(&p->tel)
        && receiver(&p->tel) == receiver(&m->orders[0].tel))
        m->tx.at = now;
}

static struct telegram acknowledgement(const struct telegram *t, uint8_t type, const struct peer *p)
{
    unsigned flags = (t->b[FLAGS] & (F_REPEATABLE | F_WAKE_UP)) | (p->sleeps ? F_WAKE_UP : 0);
    return telegram(t->b[COUNTER], flags, type, receiver(t), sender(t));
}

/* For rfd, after such a reply. */
static int awake(const struct bidcos_mac *m, const struct peer *p)
{
    return p->sleeps && m->reply.wanted ? E_AWAKE : 0;
}

static void time_of_day(const struct bidcos_mac *m, uint64_t now, uint8_t out[6])
{
    memset(out, 0, 6);
    out[0] = 0x06;                              /* not known */
    if (!m->time_known || m->zone > ZONE_MAX) return;
    uint32_t t = m->unix_time - YEAR_2000 + (uint32_t)((now - m->time_at) / 1000);
    out[0] = 0x02;
    out[1] = (uint8_t)m->zone & 0x3f;
    for (int i = 0; i < 4; ++i) out[2 + i] = (uint8_t)(t >> (24 - 8 * i));
}

/* The device wants to know that its telegram has arrived, or what time it is. */
static int acknowledge(struct bidcos_mac *m, uint64_t now, const struct received *r, const struct peer *p)
{
    bool time = r->tel.b[TYPE] == T_TIME;
    uint8_t content[6] = { ACK_YES };
    struct telegram t = acknowledgement(&r->tel, time ? T_TIME : T_ACK, p);
    if (time) time_of_day(m, now, content);
    append(&t, content, time ? 6 : 1);
    plan(m, now, K_REPLY, r, &t, reply_after(&r->tel));
    return E_NO_SIGNATURE | awake(m, p);
}

/* A device that only listens for a moment after its own telegrams must be told
 * to stay awake if rfd has something for it. */
static void wake_up(struct bidcos_mac *m, uint64_t now, const struct received *r, struct peer *p)
{
    uint8_t flags = r->tel.b[FLAGS];
    if (r->asks && p->sleeps && !p->lazy) {
        bool first = p->wake_first;
        p->wake_first = false;
        /* Four times out of five, and not into the reply that somebody else
         * is going to send. */
        if (!first && (random_below(m, 256) >= 205 || (!r->to_us && flags & F_BIDI))) return;
        if (replying(m) || !m->own) return;
        struct telegram t = telegram((uint8_t)random_below(m, 128), F_BIDI | F_WAKE_UP | (flags & F_REPEATABLE),
                                     T_WAKE_UP, m->own, p->address);
        plan(m, now, K_REPLY, r, &t, reply_after(&r->tel));
        p->wake_sent = m->reply.wanted;
    } else if (p->lazy && !replying(m) && m->own) {
        struct telegram t = telegram((uint8_t)random_below(m, 128), 0x00, T_CALL, m->own, p->address);
        plan(m, now, K_REPLY, r, &t, CALL_MS);
    }
}

/* ─── a device has to sign ───────────────────────────────────────────── */

static void challenge(struct bidcos_mac *m, uint64_t now, const struct received *r, struct peer *p)
{
    struct exchange *x = &p->exchange;

    /* If the module or the way to it is slow, the device repeats its telegram and
     * gets a second challenge before the first one has been sent.  With the same
     * one it does not matter which of them it answers. */
    bool again = x->open && !x->accepted && now - x->first <= SAME_CHALLENGE_MS
              && same_telegram(&x->r.tel, &r->tel);
    if (!again) {
        *x = (struct exchange){ .open = true, .key = *find_key(m, p->key), .first = now, .id = -1 };
        m->ops->random(m->ctx, x->challenge, sizeof(x->challenge));
    }
    x->r = *r;
    x->until = x->first + EXCHANGE_MS;
    if (m->tx.state == CHECKING && is_answer(m, r)) x->order = m->tx.serial;

    struct telegram t = telegram(r->tel.b[COUNTER], F_REPEATABLE | F_BIDI | (p->sleeps ? F_WAKE_UP : 0),
                                 T_ACK, receiver(&r->tel), p->address);
    append(&t, (const uint8_t[]){ ACK_SIGN_IT }, 1);
    append(&t, x->challenge, sizeof(x->challenge));
    append(&t, (const uint8_t[]){ (uint8_t)(x->key.number << 1) }, 1);
    plan(m, now, K_REPLY, r, &t, reply_after(&r->tel));
}

/* The module has sent something: perhaps a challenge, and much later than it
 * should have. */
static void challenge_sent(struct bidcos_mac *m, uint64_t now, int id)
{
    for (size_t i = 0; i < m->n_peers; ++i) {
        struct exchange *x = &m->peers[i].exchange;
        if (!x->open || x->id != id || now > x->until) continue;
        x->id = -1;
        if (!x->accepted && now + SIGN_MS < x->until) x->until = now + SIGN_MS;
        m->signing = m->peers[i].address;
        m->signing_until = now + WAIT_MS;
        if (m->tx.state == CHECKING && x->order == m->tx.serial) m->tx.at = now + WAIT_MS;
    }
}

static void tell_result(struct bidcos_mac *m, uint64_t now, const struct peer *p, bool right)
{
    const struct exchange *x = &p->exchange;
    uint8_t key = right ? x->key.number : known_key(m, x->key.number);
    if (m->tx.state == IDLE || x->order != m->tx.serial) {
        tell_telegram(m, (right ? E_RIGHT : E_WRONG) | awake(m, p), key, &x->r);
        return;
    }
    if (right) finish_answered(m, R_SIGNED, key, &x->r, x->r.tel.len);
    else finish(m, R_NOT_SIGNED, &key, 1);
    listen_normally(m, now);
}

static void on_signature(struct bidcos_mac *m, uint64_t now, const struct received *r, struct peer *p)
{
    struct exchange *x = &p->exchange;
    uint8_t s[16], proof[4];

    if (m->signing == p->address) m->signing_until = 0;
    if (!x->open) return;                       /* we have not asked for it */
    session_key(&x->key, x->challenge, s);
    bool right = check_signature(s, &x->r.tel, &r->tel, proof) && now <= x->until;
    if (!right && x->accepted) return;

    /* It gets an acknowledgement in any case; zeros tell it that something was
     * wrong. */
    if (!right) memset(proof, 0, sizeof(proof));
    struct telegram t = acknowledgement(&x->r.tel, T_ACK, p);
    append(&t, (const uint8_t[]){ ACK_YES }, 1);
    append(&t, proof, sizeof(proof));
    plan(m, now, K_REPLY, r, &t, reply_after(&x->r.tel));

    if (x->accepted) return;                    /* only that has been lost before */
    if (!right) note(m, 1, "the signature of %06x is wrong", (unsigned)p->address);
    x->accepted = right;
    x->open = right;                            /* one try for each challenge */
    x->until = now + SIGNED_MS;
    tell_result(m, now, p, right);
}

/* ─── received telegrams ─────────────────────────────────────────────── */

/* What the telegram of a peer calls for.  Returns the flags for rfd. */
static int respond(struct bidcos_mac *m, uint64_t now, const struct received *r, struct peer *p)
{
    uint8_t type = r->tel.b[TYPE];
    bool asks_us = r->to_us && r->tel.b[FLAGS] & F_BIDI;
    bool busy = replying(m);

    if (type == T_ACK) return r->to_us && r->woken ? E_NO_SIGNATURE | E_AWAKE : E_PLAIN;
    if (asks_us && type == T_SIGNATURE && p->sign) {
        if (busy) return E_NO_SIGNATURE;
        on_signature(m, now, r, p);
        return E_NONE;                          /* it has been told what was signed */
    }
    if (r->to_sign) {
        if (busy) return E_WRONG;
        challenge(m, now, r, p);
        return E_NONE;                          /* until it has been signed */
    }
    if (asks_us || (r->to_us && type == T_INFO))
        return busy ? E_NO_SIGNATURE : acknowledge(m, now, r, p);
    wake_up(m, now, r, p);
    return E_PLAIN;
}

static void on_telegram(struct bidcos_mac *m, uint64_t now, struct received *r)
{
    struct peer *p = find_peer(m, sender(&r->tel));
    r->to_us = m->own && receiver(&r->tel) == m->own;
    if (m->n_orders && receiver(&m->orders[0].tel) == sender(&r->tel)) m->tx.silent = false;
    if (p) {
        r->to_sign = r->to_us && r->tel.b[FLAGS] & F_BIDI && must_sign(p, &r->tel);
        r->woken = p->wake_sent;
        r->asks = r->tel.b[FLAGS] & F_LISTENING || p->wake_later;
        p->wake_sent = false;
        if (r->tel.b[TYPE] != T_ACK) p->wake_later = r->to_sign;
        p->absent = false;
    }

    enum relation rel = relate(m, now, r, p);
    if (rel == SUPERFLUOUS) return;
    int flags = p ? respond(m, now, r, p) : E_PLAIN;
    if (rel == UNRELATED && flags != E_NONE) tell_telegram(m, flags, NO_KEY, r);
}

/* ─── the time ───────────────────────────────────────────────────────── */

static void set_time(struct bidcos_mac *m, uint64_t now, uint32_t unix_time, int8_t zone)
{
    m->time_known = true;
    m->unix_time = unix_time;
    m->zone = zone;
    m->time_at = now;
    m->broadcast_at = now + TIME_FIRST_MS + random_below(m, TIME_FIRST_SPREAD + 1);
}

/* For all devices that have a clock. */
static bool step_time(struct bidcos_mac *m, uint64_t now)
{
    if (!m->time_known || !due(m, now, m->broadcast_at)) return false;
    /* It is not urgent, and with its burst it would be in the way for long. */
    m->broadcast_at = now + TIME_LATER_MS;
    if (m->away || !m->own || transmitting(m) || m->reply.wanted || m->n_orders ||
        pending(m, K_LISTEN) || now < m->signing_until)
        return true;
    struct telegram t = telegram((uint8_t)random_below(m, 255), F_REPEATABLE | F_BURST | F_BROADCAST, T_TIME,
                                 m->own, 0);
    uint8_t content[6];
    time_of_day(m, now, content);
    append(&t, content, sizeof(content));
    if (transmit(m, now, K_TIME, M_SEND, AT_ONCE, OPT_BURST | (m->channel_check ? 0 : OPT_NO_CHECK), &t))
        m->broadcast_at = now + TIME_EVERY_MS + random_below(m, TIME_EVERY_SPREAD + 1);
    return true;
}

/* ─── commands of rfd ────────────────────────────────────────────────── */

/* A number of up to 4 bytes.  If some are missing, the others count as a
 * shorter number. */
static uint32_t number(const uint8_t *p, size_t n, size_t at, size_t size)
{
    uint32_t v = 0;
    for (size_t i = at; i < at + size && i < n; ++i) v = v << 8 | p[i];
    return v;
}

/* rfd sends that with a burst, which says nothing about the device. */
static bool begins_update(const struct telegram *t)
{
    return t->b[TYPE] == T_COMMAND && payload(t, 0) == T_UPDATE;
}

static void on_send(struct bidcos_mac *m, uint64_t now, uint8_t cnt, const uint8_t *p, size_t n)
{
    size_t len = n > 3 ? n - 3 : 0;
    if (len < TELEGRAM_MIN || len > ORDER_MAX) {
        answer(m, DST_BIDCOS, cnt, R_INVALID, NULL, 0);
        return;
    }
    if (m->n_orders == ORDERS) {
        answer(m, DST_BIDCOS, cnt, R_BUSY, NULL, 0);
        return;
    }
    struct order *o = &m->orders[m->n_orders++];
    o->cnt = cnt;
    o->accepted = now;
    o->delay = (uint16_t)number(p, n, 0, 2);
    o->mode = p[2];
    o->tel.len = len;
    memcpy(o->tel.b, p + 3, len);
    struct peer *q = find_peer(m, receiver(&o->tel));
    if (q && o->tel.b[FLAGS] & F_BURST && !begins_update(&o->tel)) q->by_burst = true;
}

static void on_key(struct bidcos_mac *m, int slot, const uint8_t *p, size_t n)
{
    uint8_t bytes[16] = { 0 };
    if (n) memcpy(bytes, p, n < 16 ? n : 16);
    set_key(m, slot, (uint8_t)number(p, n, 16, 1), bytes);
}

static void put_mask(uint8_t out[8], uint64_t mask)
{
    for (int i = 0; i < 8; ++i) out[i] = (uint8_t)(mask >> (56 - 8 * i));
}

static void on_add_peer(struct bidcos_mac *m, uint8_t cnt, const uint8_t *p, size_t n)
{
    struct peer *q = add_peer(m, number(p, n, 0, 3));
    if (!q) {
        note(m, 0, "no room for more than %d devices", PEERS);
        answer(m, DST_BIDCOS, cnt, R_INVALID, NULL, 0);
        return;
    }
    bool sleeps = number(p, n, 4, 1);
    q->wake_first = sleeps && !q->sleeps;
    q->wake_sent = q->wake_later = false;
    q->sleeps = sleeps;
    q->key = number(p, n, 3, 1) & 0x7f;
    q->lazy = number(p, n, 5, 1);

    /* rfd wants to have it inverted here: 1 = the channel is not signed.  And it
     * would leave the signature off if the length was not exactly this one. */
    size_t count = count_peers(m);
    uint8_t a[12] = { 0x00, 0x01, (uint8_t)(count >> 8), (uint8_t)count };
    put_mask(a + 4, ~q->sign);
    answer(m, DST_BIDCOS, cnt, R_DATA, a, sizeof(a));
}

static void on_remove_peer(struct bidcos_mac *m, uint8_t cnt, const uint8_t *p, size_t n)
{
    struct peer *q = find_peer(m, number(p, n, 0, 3));
    if (q) *q = (struct peer){ .address = q->address, .sign = q->sign };
    size_t count = count_peers(m);
    const uint8_t a[4] = { 0x00, 0x01, (uint8_t)(count >> 8), (uint8_t)count };
    answer(m, DST_BIDCOS, cnt, R_DATA, a, sizeof(a));
}

static void on_list_peers(struct bidcos_mac *m, uint8_t cnt)
{
    enum { HEAD = 2, PER_FRAME = 5, SIZE = 12 };
    /* number of the frame, how many there are, peers */
    uint8_t a[HEAD + PER_FRAME * SIZE] = { 0, (uint8_t)((count_peers(m) + PER_FRAME - 1) / PER_FRAME) };
    size_t len = HEAD;
    for (size_t i = 0; i < m->n_peers; ++i) {
        const struct peer *q = &m->peers[i];
        if (!q->active) continue;
        put_address(a + len, q->address);
        put_mask(a + len + 3, q->sign);
        a[len + 11] = q->key;
        len += SIZE;
        if (len < sizeof(a)) continue;
        answer(m, DST_BIDCOS, cnt, R_DATA, a, len);
        a[0]++;
        len = HEAD;
    }
    if (len > HEAD) answer(m, DST_BIDCOS, cnt, R_DATA, a, len);
}

static void on_sign_channels(struct bidcos_mac *m, uint8_t cnt, bool on, const uint8_t *p, size_t n)
{
    if (n < 3) {
        answer(m, DST_BIDCOS, cnt, R_INVALID, NULL, 0);
        return;
    }
    struct peer *q = find_peer(m, get_address(p));
    for (size_t i = 3; q && i < n; ++i) {
        if (p[i] > 63) continue;
        if (on) q->sign |= 1ull << p[i];
        else q->sign &= ~(1ull << p[i]);
    }
    answer(m, DST_BIDCOS, cnt, R_OK, NULL, 0);
}

static void on_peer_key(struct bidcos_mac *m, const uint8_t *p, size_t n)
{
    struct peer *q = find_peer(m, number(p, n, 0, 3));
    if (q) q->key = number(p, n, 3, 1) & 0x7f;
}

static void answer_address(struct bidcos_mac *m, uint8_t cnt, uint32_t a)
{
    uint8_t p[5] = { 0x00, 0x01 };
    put_address(p + 2, a);
    answer(m, DST_BIDCOS, cnt, R_DATA, p, sizeof(p));
}

static bool version_known(const struct bidcos_mac *m)
{
    return m->app[0] || m->app[1] || m->app[2];
}

/* p, n: what follows the command byte. */
static void on_bidcos_command(struct bidcos_mac *m, uint64_t now, uint8_t cnt, uint8_t cmd,
                              const uint8_t *p, size_t n)
{
    switch (cmd) {
    case 0x00: m->own = number(p, n, 0, 3); break;
    case 0x01: answer_address(m, cnt, m->own); return;
    case 0x02: on_send(m, now, cnt, p, n); return;
    case 0x03: on_key(m, KEY_CURRENT, p, n); break;
    case 0x06: on_add_peer(m, cnt, p, n); return;
    case 0x07: on_remove_peer(m, cnt, p, n); return;
    case 0x08: on_list_peers(m, cnt); return;
    case 0x09: on_sign_channels(m, cnt, true, p, n); return;
    case 0x0a: on_sign_channels(m, cnt, false, p, n); return;
    case 0x0b: on_key(m, KEY_TEMPORARY, p, n); break;
    case 0x0c: on_peer_key(m, p, n); break;
    case 0x0f: on_key(m, KEY_PREVIOUS, p, n); break;
    case 0x10: if (version_known(m)) answer_address(m, cnt, m->module_address); return;
    default:   return;
    }
    answer(m, DST_BIDCOS, cnt, R_OK, NULL, 0);
}

static void answer_versions(struct bidcos_mac *m, uint8_t cnt)
{
    uint8_t p[6];
    if (!version_known(m)) return;
    memcpy(p, m->boot, 3);
    memcpy(p + 3, m->app, 3);
    answer(m, DST_SYSTEM, cnt, R_SENT, p, sizeof(p));
}

static void answer_serial(struct bidcos_mac *m, uint8_t cnt)
{
    if (version_known(m)) answer(m, DST_SYSTEM, cnt, R_SENT, (const uint8_t *)m->serial, strlen(m->serial));
}

static void on_system_command(struct bidcos_mac *m, uint64_t now, uint8_t cnt, uint8_t cmd,
                              const uint8_t *p, size_t n)
{
    switch (cmd) {
    case 0x00: answer(m, DST_SYSTEM, cnt, R_SENT, program, PROGRAM_LEN); return;
    case 0x02: answer_versions(m, cnt); return;
    case 0x03: answer(m, DST_SYSTEM, cnt, R_OK, NULL, 0); tell_program(m); return;
    case 0x06: m->fast = false; break;
    case 0x07: m->fast = true; break;
    case 0x08: answer(m, DST_SYSTEM, cnt, R_SENT, &m->duty_cycle, 1); return;
    case 0x09: break;                           /* nothing to be done */
    case 0x0a: m->channel_check = number(p, n, 0, 1); break;
    case 0x0b: answer_serial(m, cnt); return;
    case 0x0e: set_time(m, now, number(p, n, 0, 4), (int8_t)number(p, n, 4, 1)); break;
    default:   return;
    }
    answer(m, DST_SYSTEM, cnt, R_OK, NULL, 0);
}

/* ─── the module comes and goes ──────────────────────────────────────── */

/* Its address and its serial number, because rfd may want to know them.  The
 * time itself is of no use, only that it answers. */
static const uint8_t questions[] = { M_GET_ADDRESS, M_GET_SERIAL, M_GET_TIME };
#define QUESTIONS   sizeof(questions)
#define ERRORS_MAX  3

static bool step_questions(struct bidcos_mac *m, uint64_t now)
{
    if (!m->up || m->question == QUESTIONS || pending(m, K_QUESTION) || !due(m, now, m->ask_at)) return false;
    m->ask_at = now + SILENCE_MS;
    give(m, K_QUESTION, m->ask_at, &questions[m->question], 1);
    return true;
}

static void on_module_told(struct bidcos_mac *m, uint64_t now, int status, const uint8_t *p, size_t n)
{
    uint8_t asked = questions[m->question];
    bool told = status == DONE && n > 2;
    if (status == SILENT) return;               /* it will be asked again */
    m->ask_at = now;
    if (!told && asked != M_GET_TIME) {
        if (++m->errors < ERRORS_MAX) return;
        note(m, 0, "the module does not tell its %s", asked == M_GET_SERIAL ? "serial number" : "address");
    }
    if (asked == M_GET_ADDRESS) m->module_address = told ? number(p, n, 2, 3) : 0;
    if (asked == M_GET_SERIAL) {
        const size_t max = sizeof(m->serial) - 1;
        memset(m->serial, 0, sizeof(m->serial));
        if (told) memcpy(m->serial, p + 2, n - 2 < max ? n - 2 : max);
    }
    m->errors = 0;
    if (++m->question < QUESTIONS) return;
    m->away = false;
    m->ready = true;
    note(m, 1, "the module is ready");
    tell_program(m);
}

/* No command will be answered any more, no telegram will come. */
static void interrupted(struct bidcos_mac *m, uint64_t now)
{
    if (!m->away) m->away_until = now + AWAY_MS;
    m->away = true;
    for (int k = 0; k < KINDS; ++k) m->cmd[k].id = -1;
    for (size_t i = 0; i < m->n_peers; ++i) m->peers[i].exchange.id = -1;
    m->reply.wanted = m->signature.wanted = false;
    m->signing_until = m->again.until = 0;
    m->tx.round = false;                        /* its clock has started again */
    m->tx.silent = false;
    if (m->tx.state == SENDING) m->tx.state = WAITING;
    else if (m->tx.state > SENDING) attempt_failed(m, now);
}

static void on_answer(struct bidcos_mac *m, uint64_t now, enum kind k, int status,
                      const uint8_t *p, size_t n)
{
    m->cmd[k].id = -1;
    switch (k) {
    case K_QUESTION:
        on_module_told(m, now, status, p, n);
        break;
    case K_ORDER:
        if (m->tx.state != SENDING) {           /* the one it was for is gone */
            if (now < m->again.until) m->again.until = status == DONE ? now + WAIT_AGAIN_MS : 0;
            break;
        }
        if (status == DONE) order_sent(m, now, p, n);
        else order_refused(m, now, status);
        break;
    case K_SIGNATURE:
    case K_REPLY:
        if (!planned(m, k)->wanted) break;
        if (status == DONE || status == SILENT) planned_over(m, now, k, status == DONE);
        else if (k == K_SIGNATURE && passes(status)) put_signature_off(m, now, status);
        else planned_refused(m, now, k);
        break;
    default:
        break;
    }
}

/* ─── what has to be done now ────────────────────────────────────────── */

/* Returns true if it has done something, so that there may be more to do. */
static bool step(struct bidcos_mac *m, uint64_t now)
{
    for (int k = 0; k < KINDS; ++k) {
        if (!pending(m, k) || !due(m, now, m->cmd[k].until)) continue;
        on_answer(m, now, k, SILENT, NULL, 0);
        return true;
    }
    return step_questions(m, now) || step_planned(m, now, K_SIGNATURE) || step_planned(m, now, K_REPLY)
        || step_order(m, now) || step_time(m, now);
}

static void run(struct bidcos_mac *m, uint64_t now)
{
    do m->due = NEVER;
    while (step(m, now));
}

/* ─── interface ──────────────────────────────────────────────────────── */

struct bidcos_mac *bidcos_mac_new(const struct bidcos_mac_ops *ops, void *ctx)
{
    static const uint8_t none[16];
    struct bidcos_mac *m = calloc(1, sizeof(*m));
    if (!m) return NULL;
    m->ops = ops;
    m->ctx = ctx;
    m->due = NEVER;
    m->away = true;
    m->channel_check = true;
    for (int k = 0; k < KINDS; ++k) m->cmd[k].id = -1;
    for (int i = 0; i < KEYS; ++i) set_key(m, i, 0, none);
    return m;
}

void bidcos_mac_free(struct bidcos_mac *m)
{
    free(m);
}

void bidcos_mac_module_up(struct bidcos_mac *m, uint64_t now, const uint8_t boot[3], const uint8_t app[3])
{
    interrupted(m, now);
    m->away_until = now + AWAY_MS;              /* it is back, only its answers are missing */
    m->up = true;
    memcpy(m->boot, boot, 3);
    memcpy(m->app, app, 3);
    m->question = 0;
    m->errors = 0;
    m->ask_at = now;
    run(m, now);
}

bool bidcos_mac_ready(const struct bidcos_mac *m)
{
    return m->ready;
}

void bidcos_mac_module_down(struct bidcos_mac *m, uint64_t now)
{
    if (!m->up) return;
    note(m, 1, "the module is gone");
    interrupted(m, now);
    m->up = false;
    run(m, now);
}

void bidcos_mac_module_answer(struct bidcos_mac *m, uint64_t now, int id, const uint8_t *p, size_t n)
{
    int status = n >= 2 && p[0] == 0x01 ? p[1] : R_ERROR;
    if (id < 0) return;
    if (status == DONE) challenge_sent(m, now, id);
    for (int k = 0; k < KINDS; ++k) {
        if (m->cmd[k].id != id) continue;
        on_answer(m, now, k, status, p, n);
        break;
    }
    run(m, now);
}

void bidcos_mac_module_event(struct bidcos_mac *m, uint64_t now, uint8_t dst, const uint8_t *p, size_t n)
{
    /* 05, time of the end, options, signal strength, telegram */
    if (dst != DST_LLMAC || n < 5 + TELEGRAM_MIN || n > 5 + TELEGRAM_MAX || p[0] != M_RECEIVED) return;
    struct received r = { .end = (uint16_t)((p[1] << 8 | p[2]) & CLOCK_MASK), .rssi = p[4] };
    r.tel.len = n - 5;
    memcpy(r.tel.b, p + 5, n - 5);

    /* A challenge must not keep the next one from being sent any longer. */
    if (pending(m, K_REPLY) && now >= m->cmd[K_REPLY].until) on_answer(m, now, K_REPLY, SILENT, NULL, 0);
    on_telegram(m, now, &r);
    run(m, now);
}

void bidcos_mac_duty_cycle(struct bidcos_mac *m, uint64_t now, uint8_t value)
{
    static const uint8_t steps[] = { 80, 130, 160, 180, 190, 196, 198, 200 };
    uint8_t old = m->duty_cycle;
    bool crossed = false;
    for (size_t i = 0; i < sizeof(steps); ++i) crossed |= (old < steps[i]) != (value < steps[i]);
    m->duty_cycle = value;
    if (crossed) event(m, DST_SYSTEM, (const uint8_t[]){ 0x05, value }, 2);
    run(m, now);
}

/* What rfd has ordered is dropped: the next one that opens the port would take
 * the results for its own. */
static void rfd_gone(struct bidcos_mac *m)
{
    m->rfd = false;
    while (m->n_orders) finish(m, R_ERROR, NULL, 0);
}

void bidcos_mac_rfd_opened(struct bidcos_mac *m, uint64_t now)
{
    rfd_gone(m);                                /* that is, the one before */
    m->rfd = true;
    m->events = 0;
    tell_program(m);
    run(m, now);
}

/* The devices are served as before. */
void bidcos_mac_rfd_closed(struct bidcos_mac *m, uint64_t now)
{
    rfd_gone(m);
    run(m, now);
}

void bidcos_mac_rfd_frame(struct bidcos_mac *m, uint64_t now, uint8_t dst, uint8_t cnt,
                          const uint8_t *p, size_t n)
{
    if (!m->rfd || !n) return;
    if (dst == DST_SYSTEM) on_system_command(m, now, cnt, p[0], p + 1, n - 1);
    if (dst == DST_BIDCOS) on_bidcos_command(m, now, cnt, p[0], p + 1, n - 1);
    run(m, now);
}

uint64_t bidcos_mac_deadline(const struct bidcos_mac *m)
{
    return m->due;
}

void bidcos_mac_tick(struct bidcos_mac *m, uint64_t now)
{
    run(m, now);
}
