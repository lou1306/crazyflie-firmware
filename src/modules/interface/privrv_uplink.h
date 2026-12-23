/*
 * privrv uplink encoder for the Crazyflie.
 *
 * Implements the device side of the privrv prototype bit for bit, for the ring Z_{2^128}. The drone
 * holds two seeds, `seed` shared with the decryptor and `seedE` shared with the evaluator:
 *
 *   mask    k_{t,c}  = low 64 bits of KDF(seed, "mask", t, c)
 *   share   ct_{t,c} = m_{t,c} + k_{t,c} mod 2^64
 *   MAC     sigma_t  = beta_t + sum_c Delta_c * ct_{t,c} mod 2^128
 *           Delta_c  = KDF(seed, "mac-key", c, 0), beta_t = KDF(seed, "mac-pad", t, 0)
 *   blind   ct^_{t,c} = ct_{t,c} + low 64 bits of KDF(seedE, "blind", t, c) mod 2^64
 *           sigma~_t  = sigma_t + KDF(seedE, "tag-blind", t, 0) mod 2^128
 *
 * The radio carries ct^ and sigma~ only, so a decryptor that listens cannot remove the mask. Over
 * a timeframe Tf of `timeframe_len` rounds the drone accumulates the anchor of its masks, with slot
 * e = (t mod timeframe_len) * C + c:
 *
 *   chi_Tf    = KDF(seedE, "chi", Tf), a 32 byte challenge seed
 *   w_e       = bytes 16e..16e+16 of the BLAKE3 XOF keyed by chi_Tf over the label "anchor-weight"
 *   A_Tf      = sum_e w_e * k_e + KDF(seed, "anchor-pad", Tf, 0) + KDF(seedE, "anchor-blind", Tf, 0)
 *
 * mod 2^128. At the end of the timeframe it adds the closure token c = H(KDF(seed, "close-token",
 * Tf), chi_Tf) under the label "close-commit", the anchor A_Tf and the stream tag H(K_Tf, digest)
 * with K_Tf = KDF(seedE, "tag-key-e", Tf), where the digest covers the unblinded ct and sigma, c
 * and A_Tf. It then wipes chi_Tf, which the decryptor must not learn before the evaluator reveals
 * it. KDF is keyed BLAKE3 with the 32 byte seed as key and a length prefixed label, see privrv's
 * src/kdf.rs. The output is the privrv wire format, so the ground station forwards it unchanged.
 * Rounds must increase, so no mask is used twice.
 *
 * No heap, no 128 bit integer type, so it compiles for 32 bit microcontrollers. Test vectors from
 * privrv are in test/, `make -C test` runs them on the host.
 */
#ifndef PRIVRV_UPLINK_H
#define PRIVRV_UPLINK_H

#include <stddef.h>
#include <stdint.h>

#ifndef PRV_MAX_CHANNELS
#define PRV_MAX_CHANNELS 8
#endif
#ifndef PRV_MAX_TIMEFRAME
#define PRV_MAX_TIMEFRAME 16
#endif

#define PRV_SEED_BYTES 32
/* device u16 | round u64 | ts_ms u32 | C u16 | C x ct u64 | tag u128 */
#define PRV_PACKET_LEN(channels) (2 + 8 + 4 + 2 + 8 * (channels) + 16)
/* device u16 | timeframe u64 | close [32] | anchor u128 | tag [32] */
#define PRV_STREAM_TAG_LEN (2 + 8 + 32 + 16 + 32)
/* round u64 | C x ct u64 | sigma u128, one round of the body of a stream digest */
#define PRV_BODY_LEN(channels) (8 + 8 * (channels) + 16)
/* Datagram kinds of the privrv UDP uplink, prepended by the ground station. */
#define PRV_KIND_PACKET 1
#define PRV_KIND_STREAM_TAG 2

typedef struct {
    uint64_t lo;
    uint64_t hi;
} prv_u128;

typedef struct {
    uint16_t device;
    uint64_t timeframe;
    uint8_t close[32];
    prv_u128 anchor;
    uint8_t tag[32];
} prv_stream_tag;

typedef struct {
    uint8_t seed[PRV_SEED_BYTES];
    uint8_t seed_e[PRV_SEED_BYTES];
    uint16_t device;
    uint16_t channels;
    uint32_t timeframe_len;
    prv_u128 mac_keys[PRV_MAX_CHANNELS];
    /* The last encoded round, if `encoded`. */
    uint64_t last_round;
    int encoded;
    /* The open timeframe, if `open`, with the unblinded shares and slot tags of its rounds, the
     * body of its stream digest. */
    uint64_t timeframe;
    int open;
    uint32_t body_rounds;
    uint8_t body[PRV_MAX_TIMEFRAME * PRV_BODY_LEN(PRV_MAX_CHANNELS)];
    /* Anchor of the open timeframe: sum_e w_e * k_e so far, the challenge seed chi_Tf, and the
     * weights of four slots, one 64 byte block of the XOF, with the index of that block. */
    prv_u128 anchor;
    uint8_t chi_seed[32];
    uint8_t weights[64];
    uint64_t weight_block;
} prv_device;

/* Returns 0, or -1 if channels or timeframe_len exceed the compile time bounds. */
int prv_init(prv_device *d, const uint8_t seed[PRV_SEED_BYTES], const uint8_t seed_e[PRV_SEED_BYTES],
             uint16_t device, uint16_t channels, uint32_t timeframe_len);

/* Wipes the seeds, the keys and the state of the open timeframe. */
void prv_wipe(prv_device *d);

uint64_t prv_mask(const prv_device *d, uint64_t round, uint16_t channel);
prv_u128 prv_mac_pad(const prv_device *d, uint64_t round);
uint64_t prv_blind(const prv_device *d, uint64_t round, uint16_t channel);
prv_u128 prv_tag_blind(const prv_device *d, uint64_t round);
prv_u128 prv_anchor_pad(const prv_device *d, uint64_t timeframe);
prv_u128 prv_anchor_blind(const prv_device *d, uint64_t timeframe);
/* Weight w_e of slot e of the open timeframe, read from the XOF without the encoder's cache. */
prv_u128 prv_anchor_weight(const prv_device *d, uint64_t slot);

/*
 * Encodes one round of `d->channels` values, already in the fixed point units and ranges of the
 * schema. Writes the PRV_PACKET_LEN(channels) bytes of the blinded packet to `packet` and returns
 * that length, or 0 if `cap` is too small or the round is not after the last encoded one. A round of
 * a new timeframe abandons an open timeframe that never closed. If the round closes a timeframe,
 * fills `st` and sets `*closes` to 1.
 */
size_t prv_encode(prv_device *d, uint64_t round, uint32_t ts_ms, const int32_t *values, uint8_t *packet,
                  size_t cap, prv_stream_tag *st, int *closes);

/* Writes the PRV_STREAM_TAG_LEN byte wire encoding of a stream tag. */
void prv_stream_tag_bytes(const prv_stream_tag *st, uint8_t out[PRV_STREAM_TAG_LEN]);

/* Clamps a value to a closed range, for mapping sensor readings into the schema. */
int32_t prv_clamp(int32_t v, int32_t lo, int32_t hi);

/*
 * Radio framing for the Crazyflie app channel, whose packets carry at most PRV_FRAME_LEN bytes.
 * A frame starts with one header byte, `type << 7 | fragment << 5 | (counter & 31)`, followed by at
 * most PRV_FRAME_LEN - 1 bytes of a record, so a record spans at most four frames. The ground station knows the device, the channel count
 * and the epoch, so a round record drops the packet header of privrv:
 *
 *   round record       counter u16 | C x ct^ u64 | sigma~ u128    (type 0)
 *   stream tag record  epoch u32 | counter u32 | close [32] | anchor u128 | tag [32]   (type 1)
 *
 * The counter of a round record is the low 16 bits of the round counter. The stream tag record
 * carries the epoch and the full counter of the round that closed the timeframe, from which the
 * ground station extends the 16 bit counters and rebuilds the privrv packets.
 */
#define PRV_FRAME_LEN 30
#define PRV_FRAME_PAYLOAD (PRV_FRAME_LEN - 1)
#define PRV_TYPE_ROUND 0
#define PRV_TYPE_STREAM_TAG 1
#define PRV_ROUND_RECORD_LEN(channels) (2 + 8 * (channels) + 16)
#define PRV_TAG_RECORD_LEN (4 + 4 + 32 + 16 + 32)
#define PRV_FRAMES(len) (((len) + PRV_FRAME_PAYLOAD - 1) / PRV_FRAME_PAYLOAD)

/* Frame i of a record into `frame`, returns the frame length. */
size_t prv_frame(uint8_t type, uint32_t counter, const uint8_t *record, size_t len, size_t i,
                 uint8_t frame[PRV_FRAME_LEN]);

#endif
