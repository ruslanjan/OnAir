// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Helpers of the plugin tests: plugin folders in the temporary folder, small plugins
//! written in WebAssembly text, and the build of the example plugin.
#![allow(dead_code)]

use onair_core::Complex32;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU32, Ordering};

/// A new empty folder in the temporary folder; removed when dropped.
pub struct TempDir(pub PathBuf);

impl TempDir {
    pub fn new(what: &str) -> TempDir {
        static N: AtomicU32 = AtomicU32::new(0);
        let n = N.fetch_add(1, Ordering::Relaxed);
        let p = std::env::temp_dir().join(format!(
            "onair-plugin-test-{}-{what}-{n}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&p);
        std::fs::create_dir_all(&p).unwrap();
        TempDir(p)
    }

    /// Makes the plugin folder `name` with this manifest and, when given, this WebAssembly file.
    pub fn plugin(&self, name: &str, manifest: &str, wasm: Option<&[u8]>) -> PathBuf {
        let d = self.0.join(name);
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("plugin.toml"), manifest).unwrap();
        if let Some(w) = wasm {
            std::fs::write(d.join("p.wasm"), w).unwrap();
        }
        d
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// A manifest with one mode `id` (48 kHz) and the WebAssembly file `p.wasm`.
pub fn mode_manifest(id: &str) -> String {
    format!(
        "abi = 1\nid = \"{id}\"\nwasm = \"p.wasm\"\n[[mode]]\nid = \"{id}\"\nsample_rate = 48000\n"
    )
}

/// A manifest with one codec `id` and the WebAssembly file `p.wasm`.
pub fn codec_manifest(id: &str) -> String {
    format!("abi = 1\nid = \"{id}\"\nwasm = \"p.wasm\"\n[[codec]]\nid = \"{id}\"\n")
}

/// The imports that the test plugins use.
pub const IMPORTS: &str = r#"
  (import "onair" "status" (func $status (param i32 i32 i32 f32)))
  (import "onair" "decode_begin" (func $decode_begin (param i32 i32)))
  (import "onair" "decode_end" (func $decode_end))
  (import "onair" "text" (func $text (param i32 i32 i32 i32)))
  (import "onair" "codec_open" (func $codec_open (param i32 i32) (result i32)))
  (import "onair" "codec_decode" (func $codec_decode (param i32 i32 i32 i32 i32) (result i32)))
"#;

/// A WebAssembly plugin from text: the memory, `onair_abi` (1), `onair_alloc` (takes memory
/// upward from address 4096) and `onair_mode_open` (returns 0) are there; `body` adds the rest.
pub fn wat_plugin(body: &str) -> Vec<u8> {
    wat_module(&format!(
        r#"{IMPORTS}
  (memory (export "memory") 2)
  (global $top (mut i32) (i32.const 4096))
  (func (export "onair_abi") (result i32) (i32.const 1))
  (func (export "onair_alloc") (param $n i32) (result i32) (local $p i32)
    (local.set $p (global.get $top))
    (global.set $top (i32.add (global.get $top) (local.get $n)))
    (local.get $p))
  (func (export "onair_mode_open") (param i32 f64) (result i32) (i32.const 0))
  {body}"#
    ))
}

/// A WebAssembly module from the text of its content.
pub fn wat_module(content: &str) -> Vec<u8> {
    wat::parse_str(format!("(module {content})")).expect("the test module is valid")
}

/// True when this Rust can build for WebAssembly.
fn wasm_target_installed() -> bool {
    let out = Command::new("rustc")
        .args([
            "--print",
            "target-libdir",
            "--target",
            "wasm32-unknown-unknown",
        ])
        .output();
    out.is_ok_and(|o| {
        o.status.success() && Path::new(String::from_utf8_lossy(&o.stdout).trim()).is_dir()
    })
}

/// The folder of the example plugin with its built WebAssembly file, or None when the
/// WebAssembly target of Rust is not installed (`rustup target add wasm32-unknown-unknown`).
/// With `ONAIR_REQUIRE_WASM=1` (set on CI) a missing target is an error, not a skipped test.
pub fn example_plugin() -> Option<&'static Path> {
    static DIR: OnceLock<Option<PathBuf>> = OnceLock::new();
    DIR.get_or_init(|| rust_plugin("example-tone", "example_tone"))
        .as_deref()
}

/// The folder of the DMR example plugin, built as [`example_plugin`].
pub fn dmr_plugin() -> Option<&'static Path> {
    static DIR: OnceLock<Option<PathBuf>> = OnceLock::new();
    DIR.get_or_init(|| rust_plugin("example-dmr", "example_dmr"))
        .as_deref()
}

/// Builds the plugin `onair-rs/plugins/<source>` and makes its plugin folder `<id>`.
fn rust_plugin(source: &str, id: &str) -> Option<PathBuf> {
    if !wasm_target_installed() {
        assert!(
            std::env::var_os("ONAIR_REQUIRE_WASM").is_none(),
            "the wasm32-unknown-unknown target is not installed"
        );
        eprintln!(
            "note: no wasm32-unknown-unknown target; the tests of the example plugins do not run"
        );
        return None;
    }
    let src = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../plugins")
        .join(source);
    let target = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/plugins");
    let st = Command::new(env!("CARGO"))
        .args([
            "build",
            "--release",
            "--target",
            "wasm32-unknown-unknown",
            "--manifest-path",
        ])
        .arg(src.join("Cargo.toml"))
        .arg("--target-dir")
        .arg(&target)
        // the settings of the test run are not those of the plugin build
        .env_remove("RUSTFLAGS")
        .env_remove("CARGO_ENCODED_RUSTFLAGS")
        .status()
        .expect("cargo runs");
    assert!(st.success(), "the plugin {source} did not build");
    let dir = std::env::temp_dir()
        .join(format!("onair-plugin-{source}-{}", std::process::id()))
        .join(id);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::copy(src.join("plugin.toml"), dir.join("plugin.toml")).unwrap();
    let wasm = format!("{id}.wasm");
    std::fs::copy(
        target.join("wasm32-unknown-unknown/release").join(&wasm),
        dir.join(&wasm),
    )
    .unwrap();
    Some(dir)
}

/// Deterministic noise, about uniform in -1 to 1.
pub struct Rng(pub u64);

impl Rng {
    pub fn next(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 40) as f32 / (1u64 << 23) as f32) - 1.0
    }
}

/// `seconds` of noise at 48 kHz with a burst of a carrier at `hz` (amplitude 1) for 60 ms in each 200 ms.
/// `noise` is the amplitude of the noise.
pub fn bursts(seconds: f64, hz: f64, noise: f32) -> Vec<Complex32> {
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    (0..(seconds * 48_000.0) as usize)
        .map(|i| {
            let t = i as f64 / 48_000.0;
            let n = Complex32::new(rng.next() * noise, rng.next() * noise);
            let in_burst = (t % 0.2) >= 0.1 && (t % 0.2) < 0.16;
            if in_burst {
                let ph = std::f64::consts::TAU * hz * t;
                n + Complex32::new(ph.cos() as f32, ph.sin() as f32)
            } else {
                n
            }
        })
        .collect()
}

/// The folder of the C example plugin, built with clang, or None when clang cannot build
/// WebAssembly on this machine (it needs the linker `wasm-ld`).
pub fn c_example_plugin() -> Option<PathBuf> {
    // Built once for the test program. The tests run at the same time (one for each runtime): two builds
    // into the same folder failed on Windows, where a file that one writes cannot be opened by the other.
    static BUILT: OnceLock<Option<PathBuf>> = OnceLock::new();
    BUILT.get_or_init(build_c_example_plugin).clone()
}

fn build_c_example_plugin() -> Option<PathBuf> {
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../plugins/example-c");
    let dir = std::env::temp_dir()
        .join(format!("onair-plugin-example-c-{}", std::process::id()))
        .join("example_c");
    std::fs::create_dir_all(&dir).unwrap();
    let built = Command::new("clang")
        .args([
            "--target=wasm32",
            "-O2",
            "-nostdlib",
            "-Wall",
            "-Werror",
            "-Wl,--no-entry",
            "-Wl,--export-dynamic",
            "-I",
        ])
        .arg(src.join("../sdk/c"))
        .arg("-o")
        .arg(dir.join("example_c.wasm"))
        .arg(src.join("example_c.c"))
        .output();
    if !built.is_ok_and(|o| o.status.success()) {
        eprintln!(
            "note: clang cannot build WebAssembly here; the test of the C example does not run"
        );
        return None;
    }
    std::fs::copy(src.join("plugin.toml"), dir.join("plugin.toml")).unwrap();
    Some(dir)
}

/// Makes two tests from each named function: one on the JIT runtime (when this build has
/// it) and one on the interpreter.
#[macro_export]
macro_rules! on_each_runtime {
    ($($name:ident)*) => {
        $(
            mod $name {
                use onair_plugin::Runtime;

                #[test]
                fn jit() {
                    if Runtime::available().contains(&Runtime::Jit) {
                        Runtime::set_for_thread(Some(Runtime::Jit));
                        super::$name();
                    }
                }

                #[test]
                fn interpreter() {
                    Runtime::set_for_thread(Some(Runtime::Interpreter));
                    super::$name();
                }
            }
        )*
    };
}
