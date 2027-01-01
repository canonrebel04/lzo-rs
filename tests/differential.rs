//! Differential tests: Rust decompressor vs C reference.

use rand::Rng;

// FFI to C reference (only available with c-reference feature)
#[cfg(feature = "c-reference")]
extern "C" {
    fn lzo1x_1_compress(
        src: *const u8, src_len: usize,
        dst: *mut u8, dst_len: *mut usize,
        wrkmem: *mut u8,
    ) -> i32;
    fn lzo1x_999_compress(
        src: *const u8, src_len: usize,
        dst: *mut u8, dst_len: *mut usize,
        wrkmem: *mut u8,
    ) -> i32;
    fn lzo1x_decompress_safe(
        src: *const u8, src_len: usize,
        dst: *mut u8, dst_len: *mut usize,
        wrkmem: *mut u8,
    ) -> i32;
    fn __lzo_init_v2(
        v: u32, s1: i32, s2: i32, s3: i32, s4: i32,
        s5: i32, s6: i32, s7: i32, s8: i32, s9: i32,
    ) -> i32;
}

#[cfg(feature = "c-reference")]
fn c_init() {
    unsafe {
        __lzo_init_v2(0x20a0, 2, 4, 4, 4, 4, 8, 8, 8, 8);
    }
}

#[cfg(feature = "c-reference")]
fn c_compress_1x(data: &[u8]) -> Vec<u8> {
    unsafe {
        let mut out = vec![0u8; data.len() + data.len() / 16 + 64 + 3];
        let mut out_len = out.len();
        let mut wrkmem = vec![0u8; 16384 * 8];
        let ret = lzo1x_1_compress(
            data.as_ptr(), data.len(),
            out.as_mut_ptr(), &mut out_len,
            wrkmem.as_mut_ptr(),
        );
        assert_eq!(ret, 0, "C compress failed: {}", ret);
        out.truncate(out_len);
        out
    }
}

#[cfg(feature = "c-reference")]
fn c_compress_999(data: &[u8]) -> Vec<u8> {
    unsafe {
        let mut out = vec![0u8; data.len() + data.len() / 16 + 64 + 3];
        let mut out_len = out.len();
        let mut wrkmem = vec![0u8; 14 * 16384 * 2];
        let ret = lzo1x_999_compress(
            data.as_ptr(), data.len(),
            out.as_mut_ptr(), &mut out_len,
            wrkmem.as_mut_ptr(),
        );
        assert_eq!(ret, 0, "C compress 999 failed: {}", ret);
        out.truncate(out_len);
        out
    }
}

#[cfg(feature = "c-reference")]
fn c_decompress(data: &[u8], max_out: usize) -> (i32, Vec<u8>) {
    unsafe {
        let mut out = vec![0u8; max_out];
        let mut out_len = max_out;
        let mut wrkmem = vec![0u8; 16384];
        let ret = lzo1x_decompress_safe(
            data.as_ptr(), data.len(),
            out.as_mut_ptr(), &mut out_len,
            wrkmem.as_mut_ptr(),
        );
        out.truncate(out_len);
        (ret, out)
    }
}

fn gen_text(size: usize) -> Vec<u8> {
    let chunk = b"The quick brown fox jumps over the lazy dog. 1234567890\n";
    let mut data = Vec::with_capacity(size);
    while data.len() < size {
        let take = (size - data.len()).min(chunk.len());
        data.extend_from_slice(&chunk[..take]);
    }
    data
}

fn gen_random(size: usize) -> Vec<u8> {
    let mut rng = rand::rng();
    (0..size).map(|_| rng.random::<u8>()).collect()
}

fn gen_zeros(size: usize) -> Vec<u8> {
    vec![0u8; size]
}

fn gen_mixed(size: usize) -> Vec<u8> {
    let mut rng = rand::rng();
    let mut data = Vec::with_capacity(size);
    while data.len() < size {
        if rng.random::<bool>() {
            data.extend_from_slice(b"aaaaaaaaabbbbbbbbbbbccccccccc\n");
        } else {
            for _ in 0..64 {
                data.push(rng.random::<u8>());
            }
        }
    }
    data.truncate(size);
    data
}

#[cfg(feature = "c-reference")]
#[test]
fn test_compress_byte_identical() {
    c_init();

    let datasets: Vec<(&str, Vec<u8>)> = vec![
        ("text 1KB", gen_text(1024)),
        ("text 64KB", gen_text(65536)),
        ("text 1MB", gen_text(1024 * 1024)),
        ("random 1KB", gen_random(1024)),
        ("random 64KB", gen_random(65536)),
        ("zeros 1MB", gen_zeros(1024 * 1024)),
        ("mixed 1MB", gen_mixed(1024 * 1024)),
        ("single byte", vec![42]),
        ("tiny text", gen_text(16)),
        ("20 bytes", gen_text(20)),
        ("21 bytes", gen_text(21)),
        ("49152 bytes", gen_text(49152)),
        ("49153 bytes", gen_text(49153)),
    ];

    for (name, data) in &datasets {
        let c_compressed = c_compress_1x(data);
        let rust_compressed = lzo_rs::compress(data);

        assert_eq!(
            rust_compressed.len(),
            c_compressed.len(),
            "{}: length mismatch (rust={}, c={})",
            name,
            rust_compressed.len(),
            c_compressed.len()
        );
        assert_eq!(
            rust_compressed, c_compressed,
            "{}: byte mismatch",
            name
        );

        // Also verify roundtrip
        let decoded = lzo_rs::decompress_safe(&rust_compressed, data.len() + 1024).unwrap();
        assert_eq!(&decoded[..], &data[..], "{}: roundtrip failed", name);

        println!("  {} OK ({} -> {} bytes)", name, data.len(), rust_compressed.len());
    }
}

#[cfg(feature = "c-reference")]
#[test]
fn test_compress_999_byte_identical() {
    c_init();

    let datasets: Vec<(&str, Vec<u8>)> = vec![
        ("text 1KB", gen_text(1024)),
        ("text 64KB", gen_text(65536)),
        ("text 1MB", gen_text(1024 * 1024)),
        ("random 1KB", gen_random(1024)),
        ("random 64KB", gen_random(65536)),
        ("zeros 1MB", gen_zeros(1024 * 1024)),
        ("mixed 1MB", gen_mixed(1024 * 1024)),
        ("single byte", vec![42]),
        ("20 bytes", gen_text(20)),
        ("21 bytes", gen_text(21)),
        ("49152 bytes", gen_text(49152)),
        ("49153 bytes", gen_text(49153)),
    ];

    for (name, data) in &datasets {
        let c_compressed = c_compress_999(data);
        let rust_compressed = lzo_rs::compress_999(data);

        assert_eq!(
            rust_compressed.len(),
            c_compressed.len(),
            "{}: length mismatch (rust={}, c={})",
            name,
            rust_compressed.len(),
            c_compressed.len()
        );
        assert_eq!(
            rust_compressed, c_compressed,
            "{}: byte mismatch",
            name
        );

        // Also verify roundtrip
        let decoded = lzo_rs::decompress_safe(&rust_compressed, data.len() + 1024).unwrap();
        assert_eq!(&decoded[..], &data[..], "{}: roundtrip failed", name);

        println!("  {} OK ({} -> {} bytes)", name, data.len(), rust_compressed.len());
    }
}

#[cfg(feature = "c-reference")]
#[test]
fn test_decompress_matches_c() {
    c_init();

    let datasets: Vec<(&str, Vec<u8>)> = vec![
        ("text 1KB", gen_text(1024)),
        ("text 1MB", gen_text(1024 * 1024)),
        ("random 1KB", gen_random(1024)),
        ("random 1MB", gen_random(1024 * 1024)),
        ("zeros 1MB", gen_zeros(1024 * 1024)),
        ("mixed 1MB", gen_mixed(1024 * 1024)),
        ("empty", vec![]),
        ("single byte", vec![42]),
        ("tiny text", gen_text(16)),
    ];

    for (name, data) in &datasets {
        if data.is_empty() {
            continue; // C compressor may not handle empty input
        }

        // Test with both C compressors
        for (comp_name, compressed) in [
            ("1x", c_compress_1x(data)),
            ("999", c_compress_999(data)),
        ] {
            // C decompress
            let (c_ret, c_out) = c_decompress(&compressed, data.len() + 1024);
            assert_eq!(c_ret, 0, "{}/{}: C decompress failed: {}", name, comp_name, c_ret);
            assert_eq!(&c_out[..], &data[..], "{}/{}: C roundtrip mismatch", name, comp_name);

            // Rust decompress
            let rust_result = lzo_rs::decompress_safe(&compressed, data.len() + 1024);
            match rust_result {
                Ok(rust_out) => {
                    assert_eq!(
                        &rust_out[..], &data[..],
                        "{}/{}: Rust decompress mismatch (got {} bytes, expected {})",
                        name, comp_name, rust_out.len(), data.len()
                    );
                    assert_eq!(
                        &rust_out[..], &c_out[..],
                        "{}/{}: Rust vs C output mismatch",
                        name, comp_name
                    );
                }
                Err(e) => {
                    panic!("{}/{}: Rust decompress failed with error {}", name, comp_name, e);
                }
            }
        }

        println!("  {} OK", name);
    }
}

#[cfg(feature = "c-reference")]
#[test]
fn test_decompress_truncated_input() {
    c_init();
    let data = gen_text(4096);
    let compressed = c_compress_1x(&data);

    // Test a few truncation points — both should fail gracefully (not hang)
    for truncate_at in [1, compressed.len() / 2] {
        if truncate_at >= compressed.len() {
            continue;
        }
        let truncated = &compressed[..truncate_at];

        let (c_ret, _) = c_decompress(truncated, data.len() + 1024);
        let rust_result = lzo_rs::decompress_safe(truncated, data.len() + 1024);

        // Both should fail (or both succeed with same output)
        match rust_result {
            Ok(rust_out) => {
                assert_eq!(c_ret, 0, "truncate@{}: C failed but Rust succeeded", truncate_at);
                let (_, c_out) = c_decompress(truncated, data.len() + 1024);
                assert_eq!(rust_out, c_out, "truncate@{}: output mismatch", truncate_at);
            }
            Err(_rust_err) => {
                // Rust failed — C should also fail (or produce partial output)
                // We just care that Rust didn't hang or crash
            }
        }
    }
}

#[cfg(not(feature = "c-reference"))]
#[test]
fn test_basic_roundtrip() {
    // Without C reference, just test that decompress doesn't crash on valid data
    // (compressed data would need to come from somewhere)
    // This is a placeholder — real tests need the c-reference feature
}
