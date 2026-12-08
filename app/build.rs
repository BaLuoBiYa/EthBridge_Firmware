use std::{
    env, fs,
    path::{Path, PathBuf},
    process::Command,
};

fn emit_git_hash() {
    let git_dir = Path::new("../.git");
    let head_path = git_dir.join("HEAD");
    if head_path.exists() {
        println!("cargo:rerun-if-changed={}", head_path.display());
        if let Ok(head) = fs::read_to_string(&head_path)
            && let Some(rel_ref) = head.trim().strip_prefix("ref: ")
        {
            let ref_path = git_dir.join(rel_ref);
            if ref_path.exists() {
                println!("cargo:rerun-if-changed={}", ref_path.display());
            }
            let packed = git_dir.join("packed-refs");
            if packed.exists() {
                println!("cargo:rerun-if-changed={}", packed.display());
            }
        }
    }

    let hash = Command::new("git")
        .args(["rev-parse", "--short=8", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_owned())
        .filter(|s| s.len() == 8 && s.bytes().all(|b| b.is_ascii_hexdigit()))
        .unwrap_or_default();

    println!("cargo:rustc-env=FW_GIT_HASH={hash}");
}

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
    emit_git_hash();

    println!("cargo:rustc-link-search={}", out_dir.display());
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    println!("cargo:rerun-if-changed=build.rs");
}
