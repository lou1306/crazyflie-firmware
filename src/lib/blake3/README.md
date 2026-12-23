# BLAKE3, portable C

Unmodified files from the official BLAKE3 C implementation, version 1.8.7 (the `c/` directory of
the `blake3` crate on crates.io). Only the portable backend is included, which is what a
Cortex-M4 runs. Build with

```
-DBLAKE3_NO_SSE2 -DBLAKE3_NO_SSE41 -DBLAKE3_NO_AVX2 -DBLAKE3_NO_AVX512 -DBLAKE3_USE_NEON=0
```

Licensed under CC0 1.0, Apache 2.0, or Apache 2.0 with LLVM exceptions, see the LICENSE files.
