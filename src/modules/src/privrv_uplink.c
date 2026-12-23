#include "privrv_uplink.h"

#include <string.h>

#include "blake3.h"

static const char LABEL_MASK[] = "privrv/v1/mask";
static const char LABEL_MAC_KEY[] = "privrv/v1/mac-key";
static const char LABEL_MAC_PAD[] = "privrv/v1/mac-pad";
static const char LABEL_CLOSE[] = "privrv/v1/close-token";
static const char LABEL_BLIND[] = "privrv/v1/blind";
static const char LABEL_TAG_BLIND[] = "privrv/v1/tag-blind";
static const char LABEL_TAG_KEY[] = "privrv/v1/tag-key-e";
static const char LABEL_STREAM_TAG[] = "privrv/v1/stream-tag";
static const char LABEL_CHI[] = "privrv/v1/chi";
static const char LABEL_ANCHOR_WEIGHT[] = "privrv/v1/anchor-weight";
static const char LABEL_ANCHOR_PAD[] = "privrv/v1/anchor-pad";
static const char LABEL_ANCHOR_BLIND[] = "privrv/v1/anchor-blind";
static const char LABEL_CLOSE_COMMIT[] = "privrv/v1/close-commit";
static const char CONTEXT_DIGEST[] = "privrv/v1/stream-digest";

/* One hasher for every call, since a blake3_hasher takes about 1.9 KB and a task stack on the
 * drone is small. The encoder is therefore not reentrant. */
static blake3_hasher H;

static void wipe(void *p, size_t n) {
    volatile uint8_t *q = (volatile uint8_t *)p;
    while (n--) *q++ = 0;
}

static void put_u16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *p, uint32_t v) {
    for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}

static void put_u64(uint8_t *p, uint64_t v) {
    for (int i = 0; i < 8; i++) p[i] = (uint8_t)(v >> (8 * i));
}

static uint64_t get_u64(const uint8_t *p) {
    uint64_t v = 0;
    for (int i = 7; i >= 0; i--) v = (v << 8) | p[i];
    return v;
}

/* Keyed BLAKE3 with the label prefixed by its length, as privrv's kdf::keyed. */
static void keyed(blake3_hasher *h, const uint8_t key[32], const char *label) {
    uint8_t len[4];
    size_t n = strlen(label);
    blake3_hasher_init_keyed(h, key);
    put_u32(len, (uint32_t)n);
    blake3_hasher_update(h, len, 4);
    blake3_hasher_update(h, label, n);
}

/* 128 pseudorandom bits bound to (label, a, b), as privrv's kdf::block. */
static prv_u128 block(const uint8_t seed[32], const char *label, uint64_t a, uint64_t b) {
    uint8_t in[16], out[16];
    prv_u128 r;
    keyed(&H, seed, label);
    put_u64(in, a);
    put_u64(in + 8, b);
    blake3_hasher_update(&H, in, 16);
    blake3_hasher_finalize(&H, out, 16);
    r.lo = get_u64(out);
    r.hi = get_u64(out + 8);
    return r;
}

/* 32 byte KDF output bound to (label, timeframe). */
static void derive32(const uint8_t key[32], const char *label, uint64_t tf, uint8_t out[32]) {
    uint8_t in[8];
    keyed(&H, key, label);
    put_u64(in, tf);
    blake3_hasher_update(&H, in, 8);
    blake3_hasher_finalize(&H, out, 32);
}

/* w_e from bytes 16e..16e+16 of the XOF keyed by chi_Tf, as privrv's anchor::coefficients. */
static prv_u128 weight(const uint8_t *b) {
    prv_u128 w;
    w.lo = get_u64(b);
    w.hi = get_u64(b + 8);
    return w;
}

/* Full 128 bit product of two 64 bit words, from 32 bit halves. */
static void mul64(uint64_t a, uint64_t b, uint64_t *hi, uint64_t *lo) {
    uint64_t a0 = (uint32_t)a, a1 = a >> 32, b0 = (uint32_t)b, b1 = b >> 32;
    uint64_t p00 = a0 * b0, p01 = a0 * b1, p10 = a1 * b0, p11 = a1 * b1;
    uint64_t mid = (p00 >> 32) + (uint32_t)p01 + (uint32_t)p10;
    *lo = (mid << 32) | (uint32_t)p00;
    *hi = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
}

/* acc += x mod 2^128. */
static void add128(prv_u128 *acc, prv_u128 x) {
    acc->lo += x.lo;
    acc->hi += x.hi + (acc->lo < x.lo);
}

/* acc += k * x mod 2^128, for a 128 bit key and a 64 bit ciphertext. */
static void mac_add(prv_u128 *acc, prv_u128 k, uint64_t x) {
    uint64_t hi, lo;
    mul64(k.lo, x, &hi, &lo);
    hi += k.hi * x;
    acc->lo += lo;
    acc->hi += hi + (acc->lo < lo);
}

int32_t prv_clamp(int32_t v, int32_t lo, int32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

int prv_init(prv_device *d, const uint8_t seed[PRV_SEED_BYTES], const uint8_t seed_e[PRV_SEED_BYTES],
             uint16_t device, uint16_t channels, uint32_t timeframe_len) {
    if (channels == 0 || channels > PRV_MAX_CHANNELS || timeframe_len == 0 || timeframe_len > PRV_MAX_TIMEFRAME) {
        return -1;
    }
    memset(d, 0, sizeof(*d));
    memcpy(d->seed, seed, PRV_SEED_BYTES);
    memcpy(d->seed_e, seed_e, PRV_SEED_BYTES);
    d->device = device;
    d->channels = channels;
    d->timeframe_len = timeframe_len;
    for (uint16_t c = 0; c < channels; c++) d->mac_keys[c] = block(seed, LABEL_MAC_KEY, c, 0);
    return 0;
}

void prv_wipe(prv_device *d) {
    wipe(d, sizeof(*d));
    wipe(&H, sizeof(H));
}

uint64_t prv_mask(const prv_device *d, uint64_t round, uint16_t channel) {
    return block(d->seed, LABEL_MASK, round, channel).lo;
}

prv_u128 prv_mac_pad(const prv_device *d, uint64_t round) {
    return block(d->seed, LABEL_MAC_PAD, round, 0);
}

uint64_t prv_blind(const prv_device *d, uint64_t round, uint16_t channel) {
    return block(d->seed_e, LABEL_BLIND, round, channel).lo;
}

prv_u128 prv_tag_blind(const prv_device *d, uint64_t round) {
    return block(d->seed_e, LABEL_TAG_BLIND, round, 0);
}

prv_u128 prv_anchor_pad(const prv_device *d, uint64_t timeframe) {
    return block(d->seed, LABEL_ANCHOR_PAD, timeframe, 0);
}

prv_u128 prv_anchor_blind(const prv_device *d, uint64_t timeframe) {
    return block(d->seed_e, LABEL_ANCHOR_BLIND, timeframe, 0);
}

prv_u128 prv_anchor_weight(const prv_device *d, uint64_t slot) {
    uint8_t b[16];
    keyed(&H, d->chi_seed, LABEL_ANCHOR_WEIGHT);
    blake3_hasher_finalize_seek(&H, 16 * slot, b, 16);
    return weight(b);
}

/* Weight of slot e, from the cached block of four weights. One compression per four slots. */
static prv_u128 anchor_weight(prv_device *d, uint64_t e) {
    if (d->weight_block != e / 4) {
        d->weight_block = e / 4;
        keyed(&H, d->chi_seed, LABEL_ANCHOR_WEIGHT);
        blake3_hasher_finalize_seek(&H, 64 * d->weight_block, d->weights, 64);
    }
    return weight(d->weights + 16 * (e % 4));
}

/* Digest over the body of the open timeframe, the closure token and the anchor. */
static void stream_digest(const prv_device *d, uint64_t tf, const uint8_t close[32], prv_u128 anchor,
                          uint8_t out[32]) {
    uint8_t hdr[18], a[16];
    uint64_t body = (uint64_t)d->body_rounds * PRV_BODY_LEN((uint64_t)d->channels);
    blake3_hasher_init_derive_key(&H, CONTEXT_DIGEST);
    put_u16(hdr, d->device);
    put_u64(hdr + 2, tf);
    put_u64(hdr + 10, body + 32 + 16);
    put_u64(a, anchor.lo);
    put_u64(a + 8, anchor.hi);
    blake3_hasher_update(&H, hdr, 18);
    blake3_hasher_update(&H, d->body, (size_t)body);
    blake3_hasher_update(&H, close, 32);
    blake3_hasher_update(&H, a, 16);
    blake3_hasher_finalize(&H, out, 32);
}

/* Ends the open timeframe and wipes its challenge seed, anchor and weights. The hasher keeps no
 * state derived from the seed, since every round re-keys it after the last weight. */
static void close_timeframe(prv_device *d) {
    d->open = 0;
    d->body_rounds = 0;
    wipe(&d->anchor, sizeof(d->anchor));
    wipe(d->chi_seed, sizeof(d->chi_seed));
    wipe(d->weights, sizeof(d->weights));
}

size_t prv_encode(prv_device *d, uint64_t round, uint32_t ts_ms, const int32_t *values, uint8_t *packet,
                  size_t cap, prv_stream_tag *st, int *closes) {
    size_t n = PRV_PACKET_LEN(d->channels);
    uint64_t tf = round / d->timeframe_len;
    uint64_t slot = (round % d->timeframe_len) * d->channels;
    size_t rec = PRV_BODY_LEN((size_t)d->channels);
    prv_u128 tag;
    *closes = 0;
    if (cap < n || (d->encoded && round <= d->last_round)) return 0;
    tag = prv_mac_pad(d, round);

    put_u16(packet, d->device);
    put_u64(packet + 2, round);
    put_u32(packet + 10, ts_ms);
    put_u16(packet + 14, d->channels);

    /* A packet of a new timeframe starts a new digest body and a new anchor, as privrv's Device
     * does, and abandons a timeframe that never closed. */
    if (!d->open || d->timeframe != tf) {
        if (d->open) close_timeframe(d);
        d->open = 1;
        d->timeframe = tf;
        derive32(d->seed_e, LABEL_CHI, tf, d->chi_seed);
        d->weight_block = UINT64_MAX;
    }
    uint8_t *body = NULL;
    if (d->body_rounds < d->timeframe_len) {
        body = d->body + (size_t)d->body_rounds * rec;
        put_u64(body, round);
        d->body_rounds++;
    }

    /* The digest covers ct and sigma, the radio carries them blinded under seedE, and the anchor
     * absorbs the masks. */
    for (uint16_t c = 0; c < d->channels; c++) {
        uint64_t k = prv_mask(d, round, c);
        uint64_t ct = (uint64_t)(int64_t)values[c] + k;
        put_u64(packet + 16 + 8 * (size_t)c, ct + prv_blind(d, round, c));
        if (body) put_u64(body + 8 + 8 * (size_t)c, ct);
        mac_add(&tag, d->mac_keys[c], ct);
        mac_add(&d->anchor, anchor_weight(d, slot + c), k);
    }
    if (body) {
        put_u64(body + 8 + 8 * (size_t)d->channels, tag.lo);
        put_u64(body + 16 + 8 * (size_t)d->channels, tag.hi);
    }
    add128(&tag, prv_tag_blind(d, round));
    put_u64(packet + 16 + 8 * (size_t)d->channels, tag.lo);
    put_u64(packet + 24 + 8 * (size_t)d->channels, tag.hi);
    d->last_round = round;
    d->encoded = 1;

    if ((round + 1) % d->timeframe_len == 0) {
        uint8_t digest[32], key[32];
        st->anchor = d->anchor;
        add128(&st->anchor, prv_anchor_pad(d, tf));
        add128(&st->anchor, prv_anchor_blind(d, tf));
        derive32(d->seed, LABEL_CLOSE, tf, key);
        keyed(&H, key, LABEL_CLOSE_COMMIT);
        blake3_hasher_update(&H, d->chi_seed, 32);
        blake3_hasher_finalize(&H, st->close, 32);
        stream_digest(d, tf, st->close, st->anchor, digest);
        derive32(d->seed_e, LABEL_TAG_KEY, tf, key);
        keyed(&H, key, LABEL_STREAM_TAG);
        blake3_hasher_update(&H, digest, 32);
        blake3_hasher_finalize(&H, st->tag, 32);
        wipe(key, sizeof(key));
        st->device = d->device;
        st->timeframe = tf;
        close_timeframe(d);
        *closes = 1;
    }
    return n;
}

void prv_stream_tag_bytes(const prv_stream_tag *st, uint8_t out[PRV_STREAM_TAG_LEN]) {
    put_u16(out, st->device);
    put_u64(out + 2, st->timeframe);
    memcpy(out + 10, st->close, 32);
    put_u64(out + 42, st->anchor.lo);
    put_u64(out + 50, st->anchor.hi);
    memcpy(out + 58, st->tag, 32);
}

size_t prv_frame(uint8_t type, uint32_t counter, const uint8_t *record, size_t len, size_t i,
                 uint8_t frame[PRV_FRAME_LEN]) {
    size_t off = i * PRV_FRAME_PAYLOAD;
    size_t n = len - off < PRV_FRAME_PAYLOAD ? len - off : PRV_FRAME_PAYLOAD;
    frame[0] = (uint8_t)((type << 7) | ((i & 3) << 5) | (counter & 31));
    memcpy(frame + 1, record + off, n);
    return n + 1;
}
