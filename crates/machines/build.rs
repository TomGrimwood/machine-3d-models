//! The specs inside the program (`machines::specs`), so it converts mods with
//! no checkout beside it, and a number that moves when any of what it builds
//! by does, so a newer program converts again.

use std::collections::hash_map::DefaultHasher;
use std::fmt::Write as _;
use std::hash::{Hash, Hasher};
use std::path::{Path, PathBuf};
use std::{env, fs};

fn files(dir: &Path, ext: &str, out: &mut Vec<PathBuf>) {
    println!("cargo::rerun-if-changed={}", dir.display());
    for path in fs::read_dir(dir).expect("a source folder").flatten().map(|e| e.path()) {
        if path.is_dir() {
            files(&path, ext, out);
        } else if path.extension().is_some_and(|x| x == ext) {
            out.push(path);
        }
    }
    out.sort();
}

fn main() {
    let root = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("cargo sets it")).join("../..");
    let root = root.canonicalize().expect("the checkout");
    let mut specs = Vec::new();
    files(&root.join("machines"), "toml", &mut specs);
    specs.extend(["tools.toml", "packs.toml"].map(|f| root.join(f)));
    let mut text = String::from("pub const FILES: &[(&str, &str)] = &[\n");
    for path in &specs {
        let name = path.strip_prefix(&root).expect("in the checkout").to_string_lossy().replace('\\', "/");
        writeln!(text, "    ({name:?}, include_str!({:?})),", path.display().to_string()).expect("a string");
    }
    let mut read = specs;
    files(&root.join("crates/machines/src"), "rs", &mut read);
    read.push(root.join("Cargo.lock"));
    let mut recipe = DefaultHasher::new();
    for path in &read {
        println!("cargo::rerun-if-changed={}", path.display());
        fs::read(path).unwrap_or_default().hash(&mut recipe);
    }
    writeln!(text, "];\npub const RECIPE: &str = \"{:016x}\";", recipe.finish()).expect("a string");
    fs::write(PathBuf::from(env::var("OUT_DIR").expect("cargo sets it")).join("specs.rs"), text).expect("write the specs");
}
