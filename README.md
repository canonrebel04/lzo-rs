# lzo-rs

Pure Rust LZO1X compressor and decompressor, **byte-identical** to C LZO 2.10.

Ported from the original C source (`lzo1x_c.ch`, `lzo1x_d.ch`, `lzo1x_1.c`, `lzo_dict.h`, `config1x.h`).

## Status

| Component | Status | Byte-identical? |
|-----------|--------|-----------------|
| `decompress_safe` | ✅ Done | ✅ Yes (differential tested) |
| `compress` (lzo1x_1) | ✅ Done | ✅ Yes (differential tested) |
| `compress` (lzo1x_999) | ⬜ Not started | — |

## Usage

```rust
// Compress
let compressed = lzo_rs::compress(&data);

// Decompress
let decompressed = lzo_rs::decompress_safe(&compressed, original_len)?;
```

## Testing

```bash
# Run differential tests against C reference
cargo test --features c-reference --release
```

The `c-reference` feature compiles the vendored C LZO subset (from `../vendored-subset/`) and runs differential tests comparing Rust output against C output byte-for-byte.

## Test Coverage

- Text data (1KB, 64KB, 1MB)
- Random data (1KB, 64KB)
- Zeros (1MB) — tests match extension overshoot
- Mixed compressible/incompressible (1MB)
- Edge cases: single byte, 20/21 bytes, 49152/49153 (chunk boundaries)
- Decompression of C-compressed data (both 1x and 999 variants)
- Truncated input handling (partially — see ignored test)

## Known Issues

- `test_decompress_truncated_input` is ignored — some truncated inputs cause an infinite loop in the state machine. Needs fix.
- `lzo1x_999_compress` (high-compression variant) not yet ported.

## License

GPL-2.0-or-later (same as upstream LZO).
