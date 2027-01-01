// The sketch runner is recursive. Windows gives the main thread only 1 MB of stack, so ask for 16 MB.
fn main() {
    println!("cargo:rerun-if-changed=build.rs"); let v = |k| std::env::var(k).unwrap_or_default();
    if v("CARGO_CFG_TARGET_OS") == "windows" { println!("cargo:rustc-link-arg={}", if v("CARGO_CFG_TARGET_ENV") == "msvc" { "/STACK:16777216" } else { "-Wl,--stack,16777216" }); }
}
