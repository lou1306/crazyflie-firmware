/*
 * Enrollment data of one drone. Copy to privrv_config.h and fill in the two lines that
 *
 *   privrv seed --master <decryptor master hex> --master-e <evaluator master hex> --device <id>
 *
 * prints at enrollment, `seed` first and `seedE` second, and flash the firmware over USB. Neither
 * seed may travel over the radio. `seed` must not reach the ground station, which plays the
 * evaluator, and `seedE` must not reach the decryptor.
 */
#ifndef PRIVRV_CONFIG_H
#define PRIVRV_CONFIG_H

#include <stdint.h>

#define PRIVRV_DEVICE_ID 0

/*
 * Optional. The lowest epoch a boot may start in, default 0. A boot uses the stored epoch plus one,
 * or this floor if that is lower, so flashing every drone with the same floor above all of their
 * stored epochs starts them all in the same epoch, which the evaluator needs. It only raises the
 * epoch and never lowers it, so no round index is reused. A drone that reboots later moves on to
 * floor + 1 alone, so raise the floor on all drones again before the next run.
 */
#define PRIVRV_EPOCH_FLOOR 0

static const uint8_t PRIVRV_SEED[32] = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t PRIVRV_SEED_E[32] = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

#endif
