fn main() {
    // Compile the vendored C LZO subset for differential testing.
    // Only built when the "c-reference" feature is enabled (for tests).
    if std::env::var("CARGO_FEATURE_C_REFERENCE").is_ok() {
        let base = "../vendored-subset";
        println!("cargo:rerun-if-changed={}/src", base);
        println!("cargo:rerun-if-changed={}/include", base);

        let mut lzo = cc::Build::new();
        lzo.cpp(false)
            .files([
                format!("{}/src/lzo_init.c", base),
                format!("{}/src/lzo_crc.c", base),
                format!("{}/src/lzo_ptr.c", base),
                format!("{}/src/lzo_str.c", base),
                format!("{}/src/lzo_util.c", base),
                format!("{}/src/lzo1x_1.c", base),
                format!("{}/src/lzo1x_9x.c", base),
                format!("{}/src/lzo1x_d1.c", base),
                format!("{}/src/lzo1x_d2.c", base),
            ])
            .include(format!("{}/src", base))
            .include(format!("{}/include", base))
            .warnings(false)
            .extra_warnings(false)
            .flag_if_supported("-O2");
        lzo.compile("lzo_c_reference");
    }
}
