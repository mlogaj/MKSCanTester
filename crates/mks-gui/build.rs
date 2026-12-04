//! Build script of the GUI:
//!
//! * `MKS_GIT_HASH` – short git commit hash shown in the About window (`git rev-parse
//!   --short HEAD`; `MKS_GIT_HASH` from the environment wins, empty if git is unavailable).
//! * Windows targets: embeds `assets/icon.ico` and version information into the
//!   executable (`winresource`). A missing resource compiler only produces a warning.

use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=assets/icon.ico");
    println!("cargo:rerun-if-env-changed=MKS_GIT_HASH");
    println!("cargo:rustc-env=MKS_GIT_HASH={}", git_hash());
    windows_resources();
}

/// Short commit hash, or an empty string.
fn git_hash() -> String {
    if let Ok(hash) = std::env::var("MKS_GIT_HASH") {
        return hash.trim().to_owned();
    }
    // Rebuild when HEAD moves (checkout, commit). Paths come from git so this also works
    // in worktrees, where `.git` is a file.
    for path in ["HEAD", "packed-refs"] {
        if let Some(p) = git(&["rev-parse", "--git-path", path]) {
            println!("cargo:rerun-if-changed={p}");
        }
    }
    if let Some(head_ref) = git(&["symbolic-ref", "-q", "HEAD"])
        && let Some(p) = git(&["rev-parse", "--git-path", &head_ref])
    {
        println!("cargo:rerun-if-changed={p}");
    }
    git(&["rev-parse", "--short", "HEAD"]).unwrap_or_default()
}

/// Runs git and returns its trimmed output if it succeeded.
fn git(args: &[&str]) -> Option<String> {
    let out = Command::new("git").args(args).output().ok()?;
    if !out.status.success() {
        return None;
    }
    let s = String::from_utf8(out.stdout).ok()?.trim().to_owned();
    (!s.is_empty()).then_some(s)
}

/// Embeds the icon and version info when building for Windows on Windows.
#[cfg(windows)]
fn windows_resources() {
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        return;
    }
    if !std::path::Path::new("assets/icon.ico").exists() {
        println!("cargo:warning=assets/icon.ico missing; executable icon not embedded");
        return;
    }
    let mut res = winresource::WindowsResource::new();
    res.set_icon("assets/icon.ico")
        .set("ProductName", "MKS CAN Tester")
        .set(
            "FileDescription",
            "MKS CAN Tester – test tool for MKS SERVO57D CAN motors",
        )
        .set("LegalCopyright", "MIT License");
    if let Err(e) = res.compile() {
        println!("cargo:warning=could not embed the Windows icon: {e}");
    }
}

/// Non-Windows build hosts cannot compile Windows resources.
#[cfg(not(windows))]
fn windows_resources() {}
