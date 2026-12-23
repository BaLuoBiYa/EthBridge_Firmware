use std::{
    env, fs,
    path::{Path, PathBuf},
    process::Command,
};

fn emit_version_file(out_dir: &Path) {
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

    let git_hash = Command::new("git")
        .args(["rev-parse", "--short=8", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .and_then(|s| u32::from_str_radix(s.trim(), 16).ok())
        .unwrap_or(0);

    let major: u8 = env::var("CARGO_PKG_VERSION_MAJOR").unwrap().parse().unwrap();
    let minor: u8 = env::var("CARGO_PKG_VERSION_MINOR").unwrap().parse().unwrap();
    let patch: u16 = env::var("CARGO_PKG_VERSION_PATCH").unwrap().parse().unwrap();

    let code = format!(
        "const FW_MAJOR: u8 = {major};\nconst FW_MINOR: u8 = {minor};\nconst FW_PATCH: u16 = {patch};\nconst GIT_HASH: u32 = {git_hash:#010x};\n"
    );
    fs::write(out_dir.join("version.rs"), code).expect("failed to write version.rs");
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
    emit_version_file(&out_dir);

    println!("cargo:rustc-link-search={}", out_dir.display());
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=Cargo.toml");
}
