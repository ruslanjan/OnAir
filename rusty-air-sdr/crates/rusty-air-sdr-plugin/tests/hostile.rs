// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Plugins that misbehave: the host stops them and the program continues. The plugins
//! are small WebAssembly modules written as text in the test.

mod common;

use common::{TempDir, codec_manifest, mode_manifest, wat_plugin};
use rusty_air_sdr_core::codec::{SpeechCodecs, SpeechDecoder};
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use rusty_air_sdr_plugin::{Plugin, WasmReceiver};
use std::sync::Arc;

fn receiver(body: &str) -> (TempDir, WasmReceiver) {
    let t = TempDir::new("mode");
    let dir = t.plugin("bad", &mode_manifest("bad"), Some(&wat_plugin(body)));
    let rx = Plugin::load(&dir)
        .expect("the plugin loads")
        .receiver(0)
        .unwrap();
    (t, rx)
}

fn feed(rx: &mut WasmReceiver, samples: usize) -> RxOutput {
    let mut out = RxOutput::default();
    rx.process(&vec![Complex32::new(0.5, 0.0); samples], &mut out);
    out
}

fn a_loop_without_an_end_is_stopped() {
    let (_t, mut rx) =
        receiver(r#"(func (export "rusty_air_sdr_mode_process") (param i32 i32) (loop $l (br $l)))"#);
    assert_eq!(rx.error(), "");
    let out = feed(&mut rx, 16);
    assert!(out.decodes.is_empty());
    assert!(
        rx.error().contains("too much processor time"),
        "{}",
        rx.error()
    );
    assert!(rx.status().text.starts_with("plugin stopped:"));
    // the stopped plugin gets no more samples, and the calls of the receiver are safe
    feed(&mut rx, 100_000);
    assert!(rx.set_param("x", "1").is_err());
    rx.set_tuning(100e6, 0.0);
    let _ = rx.flush();
    // a reset starts a new instance
    rx.reset();
    assert_eq!(rx.error(), "");
    feed(&mut rx, 16);
    assert!(!rx.error().is_empty());
}

fn a_trap_stops_only_the_plugin() {
    let (_t, mut rx) =
        receiver(r#"(func (export "rusty_air_sdr_mode_process") (param i32 i32) (unreachable))"#);
    feed(&mut rx, 16);
    assert!(rx.error().contains("trap"), "{}", rx.error());
    // a read outside the memory
    let (_t, mut rx) = receiver(
        r#"(func (export "rusty_air_sdr_mode_process") (param i32 i32) (drop (i32.load (i32.const 0x7ffffff0))))"#,
    );
    feed(&mut rx, 16);
    assert!(rx.error().contains("trap"), "{}", rx.error());
    // a call stack without an end
    let (_t, mut rx) = receiver(
        r#"(func $f (export "rusty_air_sdr_mode_process") (param i32 i32) (call $f (i32.const 0) (i32.const 0)))"#,
    );
    feed(&mut rx, 16);
    assert!(!rx.error().is_empty());
}

fn a_bad_pointer_to_the_host_stops_the_plugin() {
    let (_t, mut rx) = receiver(
        r#"(func (export "rusty_air_sdr_mode_process") (param i32 i32)
             (call $decode_begin (i32.const 0x7ffffff0) (i32.const 64)) (call $decode_end))"#,
    );
    let out = feed(&mut rx, 16);
    assert!(out.decodes.is_empty());
    assert!(rx.error().contains("outside its memory"), "{}", rx.error());
    // a length that wraps around
    let (_t, mut rx) = receiver(
        r#"(func (export "rusty_air_sdr_mode_process") (param i32 i32) (call $text (i32.const 0) (i32.const 0) (i32.const 16) (i32.const -1)))"#,
    );
    feed(&mut rx, 16);
    assert!(rx.error().contains("outside its memory"), "{}", rx.error());
}

fn memory_and_output_have_limits() {
    // each call asks for 16 MiB more; the manifest permits 32 MiB. The plugin sees -1 and reports it.
    let (_t, mut rx) = receiver(
        r#"(data (i32.const 16) "full")
           (func (export "rusty_air_sdr_mode_process") (param i32 i32)
             (if (i32.eq (memory.grow (i32.const 256)) (i32.const -1))
               (then (call $status (i32.const 16) (i32.const 4) (i32.const 0) (f32.const 0)))))"#,
    );
    for _ in 0..4 {
        feed(&mut rx, 16);
    }
    assert_eq!(rx.error(), "");
    assert_eq!(rx.status().text, "full");
    // 100 000 decodes in one call: 256 are kept
    let (_t, mut rx) = receiver(
        r#"(data (i32.const 16) "x\01y")
           (func (export "rusty_air_sdr_mode_process") (param i32 i32) (local $i i32)
             (loop $l
               (call $decode_begin (i32.const 16) (i32.const 3)) (call $decode_end)
               (local.set $i (i32.add (local.get $i) (i32.const 1)))
               (br_if $l (i32.lt_u (local.get $i) (i32.const 100000)))))"#,
    );
    let out = feed(&mut rx, 4096);
    assert_eq!(rx.error(), "");
    assert_eq!(out.decodes.len(), 256);
    assert_eq!(
        out.decodes[0].summary, "x y",
        "control characters become spaces"
    );
    assert_eq!(rx.status().decodes, 256);
}

fn files_that_are_not_plugins_are_refused() {
    let t = TempDir::new("refuse");
    let ok = wat_plugin(r#"(func (export "rusty_air_sdr_mode_process") (param i32 i32))"#);
    let load = |name: &str, manifest: &str, wasm: Option<&[u8]>| -> String {
        Plugin::load(&t.plugin(name, manifest, wasm))
            .err()
            .unwrap_or_default()
    };
    assert_eq!(load("good", &mode_manifest("good"), Some(&ok)), "");
    // a plugin made for OnAir SDR: the module `onair` and the `onair_*` exports
    let legacy = common::wat_module(
        &format!("{}{}", common::IMPORTS, r#"
  (memory (export "memory") 2)
  (func (export "rusty_air_sdr_abi") (result i32) (i32.const 1))
  (func (export "rusty_air_sdr_alloc") (param i32) (result i32) (i32.const 4096))
  (func (export "rusty_air_sdr_mode_open") (param i32 f64) (result i32) (i32.const 0))
  (func (export "rusty_air_sdr_mode_process") (param i32 i32))"#)
        .replace("rusty_air_sdr", "onair"),
    );
    assert_eq!(load("legacy", &mode_manifest("legacy"), Some(&legacy)), "");
    assert!(load("a", &mode_manifest("a"), Some(b"not wasm")).contains("not valid"));
    assert!(load("b", &mode_manifest("b"), None).contains("p.wasm"));
    assert!(load("c", "abi = 2\nid = \"c\"\n", None).contains("abi = 2"));
    assert!(load("d", "abi = 1\nid = \"Bad Id\"\n", None).contains("id:"));
    assert!(load("e", "abi = 1\nid = \"e\"\nwasm = \"../x.wasm\"\n", None).contains("not a path"));
    assert!(load("f", "this is not TOML", None).contains("plugin.toml"));
    let no_process = wat_plugin("");
    assert!(load("g", &mode_manifest("g"), Some(&no_process)).contains("rusty_air_sdr_mode_process"));
    let wrong_abi = common::wat_module(
        r#"(memory (export "memory") 1) (func (export "rusty_air_sdr_abi") (result i32) (i32.const 7))
           (func (export "rusty_air_sdr_alloc") (param i32) (result i32) (i32.const 0))"#,
    );
    assert!(load("h", &mode_manifest("h"), Some(&wrong_abi)).contains("version 7"));
    let unknown_import = common::wat_module(r#"(import "env" "system" (func (param i32)))"#);
    assert!(load("i", &mode_manifest("i"), Some(&unknown_import)).contains("did not start"));
    let start_loops = common::wat_module(r#"(func $s (loop $l (br $l))) (start $s)"#);
    assert!(load("j", &mode_manifest("j"), Some(&start_loops)).contains("processor time"));
    let group = "abi = 1\nid = \"k\"\nwasm = \"p.wasm\"\n[[mode]]\nid = \"k\"\nsample_rate = 48000\ngroup = \"No such group\"\n";
    assert!(load("k", group, Some(&ok)).contains("group"));
    let sig = "abi = 1\nid = \"l\"\n[[signature]]\nname = \"x\"\nmodulation = \"magic\"\n";
    assert!(load("l", sig, None).contains("modulation"));
    // a plugin with signatures only needs no code
    let sig =
        "abi = 1\nid = \"m\"\n[[signature]]\nname = \"x\"\nmodulation = \"fsk2\"\nrates = [1200]\n";
    assert_eq!(load("m", sig, None), "");
}

fn a_codec_that_fails_gives_silence() {
    let t = TempDir::new("codec");
    let body = r#"(func (export "rusty_air_sdr_codec_open") (param i32) (result i32) (i32.const 0))
        (func (export "rusty_air_sdr_codec_decode") (param $in i32) (param $n i32) (param $out i32) (param $max i32) (result i32)
          (if (i32.eq (i32.load8_u (local.get $in)) (i32.const 1)) (then (unreachable)))
          (i32.store16 (local.get $out) (i32.const 1234))
          (i32.const 1000000))"#;
    let p = Plugin::load(&t.plugin("c", &codec_manifest("c"), Some(&wat_plugin(body)))).unwrap();
    let mut d = p.decoder(0).unwrap();
    // the plugin says one million samples: the host believes at most 16 000
    let pcm = d.decode(&[0]);
    assert_eq!((pcm.len(), pcm[0]), (16_000, 1234));
    // the plugin traps: this frame and all later frames are empty
    assert!(d.decode(&[1]).is_empty());
    assert!(d.decode(&[0]).is_empty());
    // a new decoder works again
    assert_eq!(p.decoder(0).unwrap().decode(&[0])[0], 1234);
}

/// A codec of the program for the test: each coded byte gives the sample 0x4100 + byte.
struct Fake;
impl SpeechDecoder for Fake {
    fn sample_rate(&self) -> u32 {
        8000
    }
    fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        coded.iter().map(|b| 0x4100 + i16::from(*b)).collect()
    }
}
impl SpeechCodecs for Fake {
    fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>> {
        (id == "fake").then(|| Box::new(Fake) as Box<dyn SpeechDecoder>)
    }
    fn available(&self, id: &str) -> bool {
        id == "fake"
    }
}

fn a_mode_can_use_a_codec_of_the_program() {
    let _codecs = rusty_air_sdr_core::codec::install_local(Arc::new(Fake));
    // The plugin opens the codec "fake", decodes the two bytes "BC" to address 64 and
    // reports the PCM bytes as text (little-endian 0x4142 0x4143 is "BACA").
    let (_t, mut rx) = receiver(
        r#"(data (i32.const 16) "fake") (data (i32.const 32) "BC") (data (i32.const 48) "none")
           (func (export "rusty_air_sdr_mode_process") (param i32 i32) (local $h i32) (local $n i32)
             (local.set $h (call $codec_open (i32.const 16) (i32.const 4)))
             (local.set $n (call $codec_decode (local.get $h) (i32.const 32) (i32.const 2) (i32.const 64) (i32.const 8)))
             (call $text (i32.const 0) (i32.const 0) (i32.const 64) (i32.shl (local.get $n) (i32.const 1)))
             (if (i32.eqz (call $codec_open (i32.const 48) (i32.const 4)))
               (then (call $text (i32.const 0) (i32.const 0) (i32.const 48) (i32.const 4)))))"#,
    );
    let out = feed(&mut rx, 16);
    assert_eq!(rx.error(), "");
    let text: Vec<&str> = out.text.iter().map(|t| t.text.as_str()).collect();
    assert_eq!(text, ["BACA", "none"]);
    assert_eq!(out.text[0].channel, "plugin");
}

fn the_first_folder_wins_and_the_rest_is_reported() {
    let (a, b) = (TempDir::new("first"), TempDir::new("second"));
    let ok = wat_plugin(r#"(func (export "rusty_air_sdr_mode_process") (param i32 i32))"#);
    a.plugin("one", &mode_manifest("one"), Some(&ok));
    b.plugin("one-copy", &mode_manifest("one"), Some(&ok));
    b.plugin("two", &mode_manifest("two"), Some(&ok));
    // another plugin id with a mode id that is taken
    b.plugin(
        "z-three",
        &mode_manifest("two").replace("id = \"two\"\nwasm", "id = \"three\"\nwasm"),
        Some(&ok),
    );
    b.plugin("broken", "abi = 1\n", None);
    std::fs::create_dir_all(b.0.join("not-a-plugin")).unwrap();
    let dirs = [&a, &b]
        .map(|d| rusty_air_sdr_plugin::PluginDir {
            path: d.0.clone(),
            source: "test",
        })
        .to_vec();
    let set = rusty_air_sdr_plugin::PluginSet::load(dirs);
    let ids: Vec<&str> = set.plugins.iter().map(|p| p.manifest.id.as_str()).collect();
    assert_eq!(ids, ["one", "two"]);
    assert!(set.plugins[0].dir.starts_with(&a.0));
    let why: Vec<&str> = set.rejected.iter().map(|r| r.why.as_str()).collect();
    assert_eq!(why.len(), 3, "{why:?}");
    assert!(
        why[0].contains("id:")
            && why[1].contains("found before")
            && why[2].contains("another plugin has the mode id"),
        "{why:?}"
    );
    let text = rusty_air_sdr_plugin::report(&set);
    assert!(
        text.contains("not used:") && text.contains("modes: two"),
        "{text}"
    );
}

on_each_runtime!(
    a_loop_without_an_end_is_stopped
    a_trap_stops_only_the_plugin
    a_bad_pointer_to_the_host_stops_the_plugin
    memory_and_output_have_limits
    files_that_are_not_plugins_are_refused
    a_codec_that_fails_gives_silence
    a_mode_can_use_a_codec_of_the_program
    the_first_folder_wins_and_the_rest_is_reported
);
