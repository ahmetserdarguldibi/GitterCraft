//! Run from the GitterCraft root. Only copy Kraftburg's headless library sources.
use std::{env, fs, io, path::Path};

const PACKAGES: [&str; 6] = ["gear-geometry", "gear-core", "gear-cad", "gear-analysis", "gear-synth", "gear-bridge"];

fn update(path: &Path, bytes: &[u8], check: bool) -> io::Result<()> {
    if fs::read(path).is_ok_and(|old| old == bytes) {
        return Ok(());
    }
    if check {
        return Err(io::Error::other(format!("Kraftburg differs at {}", path.display())));
    }
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir)?;
    }
    fs::write(path, bytes)
}

fn copy_tree(src: &Path, dest: &Path, check: bool) -> io::Result<()> {
    for entry in fs::read_dir(src)? {
        let entry = entry?;
        let out = dest.join(entry.file_name());
        let kind = entry.file_type()?;
        if kind.is_dir() {
            copy_tree(&entry.path(), &out, check)?;
        } else if kind.is_file() {
            update(&out, &fs::read(entry.path())?, check)?;
        } else {
            return Err(io::Error::other("Unexpected link in Kraftburg sources"));
        }
    }
    for entry in fs::read_dir(dest)? {
        let entry = entry?;
        if !src.join(entry.file_name()).exists() {
            return Err(io::Error::other(format!("Review obsolete file {}", entry.path().display())));
        }
    }
    Ok(())
}

fn main() -> io::Result<()> {
    let mut args = env::args_os().skip(1);
    let root = args.next().ok_or_else(|| io::Error::other("sync-kraftburg <Kraftburg directory> [--check]"))?;
    let check = match args.next() {
        None => false,
        Some(arg) if arg == "--check" => true,
        _ => return Err(io::Error::other("Expected --check")),
    };
    let src = Path::new(&root);
    let dest = Path::new("vendor/kraftburg");
    if !Path::new("crates/engine/src/cmd/kraftburg.rs").is_file() || !src.join("crates/gear-bridge/src/lib.rs").is_file() {
        return Err(io::Error::other("Run from GitterCraft and supply the Kraftburg workspace"));
    }
    let mut manifest = String::new();
    for line in fs::read_to_string(src.join("Cargo.toml"))?.lines() {
        let key = line.split_once('=').map_or("", |(k, _)| k.trim());
        if line.starts_with("[workspace")
            || matches!(key, "version" | "edition" | "members" | "resolver" | "serde" | "serde_json" | "thiserror" | "base64")
            || PACKAGES.contains(&key)
        {
            manifest.push_str(line);
            manifest.push('\n');
        }
    }
    update(&dest.join("Cargo.toml"), manifest.as_bytes(), check)?;
    for name in PACKAGES {
        let from = src.join("crates").join(name);
        let to = dest.join("crates").join(name);
        update(&to.join("Cargo.toml"), &fs::read(from.join("Cargo.toml"))?, check)?;
        copy_tree(&from.join("src"), &to.join("src"), check)?;
    }
    println!("All six Kraftburg libraries match.");
    Ok(())
}
