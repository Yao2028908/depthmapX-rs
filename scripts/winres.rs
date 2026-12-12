//! Link the icon and the version block into a Windows executable.
//!
//! Windows reads both from the PE resource section, so they have to be compiled
//! and linked in rather than loaded at run time. The compiler is `windres` on
//! the GNU toolchain and `rc.exe` from the Windows SDK on MSVC. Neither is a
//! prerequisite of the project: when the compiler cannot be found the build
//! carries on without the resources and prints a warning, because a missing
//! icon should never stop a build.

use std::path::{Path, PathBuf};
use std::process::Command;

/// Compile `rc_name`, which sits next to the crate's `build.rs`, and link the
/// result into every binary of that crate. Does nothing for a non Windows
/// target, including the Linux cross builds that start on a Windows host.
pub fn embed(rc_name: &str) {
    if std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default() != "windows" {
        return;
    }

    let manifest = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let rc = manifest.join(rc_name);
    let icon = manifest.join("..").join("..").join("assets").join("icon.ico");
    println!("cargo:rerun-if-changed={}", rc.display());
    println!("cargo:rerun-if-changed={}", icon.display());

    let out = PathBuf::from(std::env::var("OUT_DIR").expect("OUT_DIR")).join("winres");
    if let Err(error) = std::fs::create_dir_all(&out) {
        println!("cargo:warning=cannot create {}: {error}", out.display());
        return;
    }

    let env = std::env::var("CARGO_CFG_TARGET_ENV").unwrap_or_default();
    let arch = std::env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    let compiled = if env == "msvc" {
        msvc(&manifest, &rc, &out, &arch)
    } else {
        gnu(&manifest, &rc, &out, &arch)
    };

    match compiled {
        Ok(artifact) => println!("cargo:rustc-link-arg={}", artifact.display()),
        Err(reason) => println!("cargo:warning={rc_name}: no resources linked in, {reason}"),
    }
}

/// `rc.exe` writes a .res file, and link.exe takes that file directly.
fn msvc(manifest: &Path, rc: &Path, out: &Path, arch: &str) -> Result<PathBuf, String> {
    let tool = std::env::var_os("RC")
        .map(PathBuf::from)
        .or_else(|| lookup("rc.exe"))
        .or_else(|| kickstart_rc(arch))
        .ok_or("rc.exe was not found; install the Windows SDK or set RC to its path")?;

    let target = out.join("winres.res");
    let output = Command::new(&tool)
        .current_dir(manifest)
        .arg("/nologo")
        .arg("/fo")
        .arg(&target)
        .arg(rc)
        .output()
        .map_err(|e| format!("cannot run {}: {e}", tool.display()))?;
    if !output.status.success() {
        return Err(format!(
            "{} failed on {}: {}",
            tool.display(),
            rc.display(),
            describe(&output)
        ));
    }
    Ok(target)
}

/// `windres` writes a COFF object, and the GNU linker takes that.
fn gnu(manifest: &Path, rc: &Path, out: &Path, arch: &str) -> Result<PathBuf, String> {
    let prefixed = format!("{}-windres.exe", triple(arch));
    let tool = std::env::var_os("WINDRES")
        .map(PathBuf::from)
        .or_else(|| lookup("windres.exe"))
        .or_else(|| lookup(&prefixed))
        .ok_or("windres was not found; put the MinGW bin directory on PATH or set WINDRES")?;

    let target = out.join("winres.o");
    let mut command = Command::new(&tool);
    command
        .current_dir(manifest)
        .arg("-i")
        .arg(rc)
        .arg("-o")
        .arg(&target)
        .arg("-O")
        .arg("coff");
    // windres defaults to a 32 bit object, which a 64 bit link rejects
    if let Some(format) = coff_format(arch) {
        command.arg("-F").arg(format);
    }
    let output = command
        .output()
        .map_err(|e| format!("cannot run {}: {e}", tool.display()))?;
    if !output.status.success() {
        return Err(format!(
            "{} failed on {}: {}",
            tool.display(),
            rc.display(),
            describe(&output)
        ));
    }
    Ok(target)
}

fn describe(output: &std::process::Output) -> String {
    let text = String::from_utf8_lossy(&output.stderr);
    let text = text.trim();
    if text.is_empty() {
        format!("exit status {}", output.status)
    } else {
        text.lines().take(4).collect::<Vec<_>>().join(" | ")
    }
}

fn lookup(exe: &str) -> Option<PathBuf> {
    let path = std::env::var_os("PATH")?;
    std::env::split_paths(&path)
        .map(|dir| dir.join(exe))
        .find(|candidate| candidate.is_file())
}

fn triple(arch: &str) -> &'static str {
    match arch {
        "x86" => "i686-w64-mingw32",
        "aarch64" => "aarch64-w64-mingw32",
        _ => "x86_64-w64-mingw32",
    }
}

fn coff_format(arch: &str) -> Option<&'static str> {
    match arch {
        "x86_64" => Some("pe-x86-64"),
        "x86" => Some("pe-i386"),
        "aarch64" => Some("pe-aarch64"),
        _ => None,
    }
}

/// The SDK keeps one rc.exe per architecture under `bin/<version>/<arch>`, and
/// none of them is on PATH during a plain cargo build.
fn kickstart_rc(arch: &str) -> Option<PathBuf> {
    let bits = match arch {
        "x86" => "x86",
        "aarch64" => "arm64",
        _ => "x64",
    };
    let mut newest: Option<(String, PathBuf)> = None;
    for key in ["ProgramFiles(x86)", "ProgramFiles"] {
        let Some(base) = std::env::var_os(key) else { continue };
        let bin = PathBuf::from(base).join("Windows Kits").join("10").join("bin");
        let Ok(entries) = std::fs::read_dir(&bin) else { continue };
        for entry in entries.flatten() {
            let candidate = entry.path().join(bits).join("rc.exe");
            if !candidate.is_file() {
                continue;
            }
            let version = entry.file_name().to_string_lossy().into_owned();
            if newest.as_ref().is_none_or(|(seen, _)| version > *seen) {
                newest = Some((version, candidate));
            }
        }
    }
    newest.map(|(_, path)| path)
}
