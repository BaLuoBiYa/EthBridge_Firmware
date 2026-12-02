use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR not set"));
    let standalone = env::var_os("CARGO_FEATURE_STANDALONE").is_some();

    let memory_x = if standalone {
        "\
MEMORY
{
    FLASH : ORIGIN = 0x08000000, LENGTH = 1024K /* BANK_1 + BANK_2 (standalone) */
    RAM   : ORIGIN = 0x20000000, LENGTH =  640K /* SRAM1 + SRAM2 + SRAM3 */
}
"
    } else {
        "\
MEMORY
{
    FLASH : ORIGIN = 0x08006400, LENGTH = 487K /* Active Bank App Slot (+0x06400) */
    RAM   : ORIGIN = 0x20000000, LENGTH = 640K /* SRAM1 + SRAM2 + SRAM3 */
}
"
    };

    fs::write(out_dir.join("memory.x"), memory_x).expect("failed to write memory.x");

    println!("cargo:rustc-link-search={}", out_dir.display());
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    println!("cargo:rerun-if-changed=build.rs");
}
