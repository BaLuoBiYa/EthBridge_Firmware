use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR not set"));
    let memory_x = "\
MEMORY
{
    FLASH : ORIGIN = 0x08000000, LENGTH = 16K /* Active Bank Bootloader (Sector 0..=1) */
    RAM   : ORIGIN = 0x20000000, LENGTH = 64K /* Bootloader SRAM */
}
";
    fs::write(out_dir.join("memory.x"), memory_x).expect("failed to write memory.x");

    println!("cargo:rustc-link-search={}", out_dir.display());
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    if env::var_os("CARGO_FEATURE_DEFMT").is_some() {
        println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    }
    println!("cargo:rerun-if-changed=build.rs");
}
