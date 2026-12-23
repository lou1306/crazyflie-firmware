# privrv changes to the Crazyflie firmware

This branch is Bitcraze's release `2026.04` (`992fe7c2`) plus the changes below. It holds the source
of the firmware flown on our five Crazyflies on 24 November 2026. Only the per-drone
`privrv_config.h`, which contains secret keys, is left out.

## What the firmware does differently

Every 100 ms the drone samples its estimated pose, masks and authenticates it, and sends it to the
ground station over the app channel. The ground station can monitor properties of the flight without
the radio link exposing the pose. State estimation, control and the existing logs and parameters are
unchanged.

## Changes

| Part | Files | Change |
| --- | --- | --- |
| Uplink encoder | `src/modules/src/privrv_uplink.c`, `src/modules/interface/privrv_uplink.h` | New. Device side of the privrv protocol: masking, a MAC per round, an anchor and stream tag per timeframe, and framing for the app channel. No heap and no 128-bit integers. |
| Uplink task | `src/modules/src/stabilizer.c` | New low-priority task `PRV`. Sends pitch, yaw, x, y and z (centidegrees and mm) as one round of 2 frames, plus a stream tag of 4 frames every 8 rounds. |
| Epochs | `src/modules/src/stabilizer.c` | Each boot starts a new epoch, counted in persistent storage (`prvEpoch`), so a mask is never used twice. `PRIVRV_EPOCH_FLOOR` sets a lowest epoch, so that all drones can start in the same one. |
| Keys | `src/modules/interface/privrv_config.example.h`, `.gitignore` | Template for the device id, epoch floor and two seeds. `privrv_config.h*` is git-ignored. |
| BLAKE3 | `src/lib/blake3/` | Upstream C code, portable backend only. Used for key derivation, hashing and tags. |
| Build files | `Makefile`, `src/lib/Kbuild`, `src/modules/src/Kbuild` | Build the new files, with BLAKE3's SIMD backends off. |

Some leftovers of an earlier hash prototype are kept because they were in the tree we built from. The
uplink does not use them: the STM32 HASH and RNG drivers, the digest helpers in `stabilizer.h`, the
`nanosha256` and OpenSSL include paths, a comment in `src/Kbuild`, and turning on the RNG clock in
`stabilizerInit`.

## Building

1. Run `git submodule update --init`.
2. Copy `src/modules/interface/privrv_config.example.h` to `privrv_config.h` in the same directory, and
   fill in the drone's id, epoch floor and seeds. We flew with floor 400.
3. Run `make cf2_defconfig`, then `make -j8`. The result is `build/cf2.bin`.

Each drone needs its own build. After switching to another drone's config, delete
`build/src/modules/src/stabilizer.o` first: if the new config file is older than that object, `make`
does not recompile it and the previous drone's keys stay in the binary.

We built with the Arm GNU Toolchain 15.3.rel2.

