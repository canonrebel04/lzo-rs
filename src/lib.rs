//! lzo-rs — Pure Rust LZO1X compressor and decompressor.
//!
//! Byte-identical to C LZO 2.10. Ported from the original C source.
//! GPL-2.0-or-later (same as upstream LZO).

pub mod compress;
pub mod compress_999;
pub mod decompress;

pub use compress::compress;
pub use compress_999::compress_999;
pub use decompress::{decompress_safe, decompress_safe_into};
