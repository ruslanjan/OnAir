// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The codec helper process. A plug-in is native code that RustyAirSDR did not
//! build: it can crash, abort or never return, and Rust cannot catch that
//! inside its own process. So the plug-in is loaded and called only here,
//! in a small process of its own, one for each plug-in file. RustyAirSDR talks to
//! it over its standard input and output (`wire`) and watches it (`guard`):
//! when the helper dies or does not answer, only that codec stops.
//!
//! The helper is the program itself, started again with [`HOST_ARG`] and
//! the path of the plug-in: `onair` and `rusty-air-sdr-cli` call
//! [`serve_if_requested`] first thing in `main`. The small program
//! `rusty-air-sdr-codec-host` of this crate does the same and nothing else.
//!
//! All calls into the plug-in are made on the one thread of this process,
//! one after the other. That is the threading contract of the plug-in
//! interface in this port: a plug-in never sees two calls at the same time
//! and never sees a call from another thread than the one that loaded it.

use crate::plugin::{OpenError, Plugin, PluginDecoder};
use crate::wire::{self, Hello};
use std::collections::HashMap;
use std::io::{BufReader, Write};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};

/// The first argument of a program that must run as the helper; the second
/// is the path of the plug-in file.
pub const HOST_ARG: &str = "--rusty-air-sdr-codec-host";

/// The most decoders one helper keeps open (each call of a mode has one).
const MAX_DECODERS: usize = 256;

static SELF_HOST: AtomicBool = AtomicBool::new(false);

/// True when this program called [`serve_if_requested`]: it can be started
/// again as the helper.
pub(crate) fn self_host() -> bool {
    SELF_HOST.load(Ordering::Relaxed)
}

/// Call this first in `main`. When the program was started as a codec
/// helper it serves the plug-in and exits; else it returns at once and
/// notes that this program can be its own helper.
pub fn serve_if_requested() {
    let mut args = std::env::args_os().skip(1);
    if args.next().is_some_and(|a| a == HOST_ARG) {
        let code = match args.next() {
            Some(p) => serve(Path::new(&p)),
            None => 2,
        };
        std::process::exit(code);
    }
    SELF_HOST.store(true, Ordering::Relaxed);
}

/// Loads the plug-in, says hello and answers requests until the input
/// closes. Returns the exit code.
pub fn serve(path: &Path) -> i32 {
    let stdin = std::io::stdin();
    let mut input = BufReader::new(stdin.lock());
    let mut out = std::io::stdout().lock();
    crate::limits::apply();
    let plugin = match Plugin::load(path) {
        Ok(p) => p,
        Err(e) => {
            let (kind, value, text) = match e {
                OpenError::WrongAbi(v) => (wire::HELLO_WRONG_ABI, v, String::new()),
                OpenError::Load(s) => (wire::HELLO_LOAD_ERROR, 0, s),
            };
            let _ = wire::write_hello(&mut out, &Hello { kind, value, text });
            return 1;
        }
    };
    let ready = Hello {
        kind: wire::HELLO_READY,
        value: plugin.sample_rate() as i32,
        text: String::new(),
    };
    if wire::write_hello(&mut out, &ready).is_err() {
        return 1;
    }
    let mut decoders: HashMap<u32, PluginDecoder> = HashMap::new();
    let mut next = 1u32;
    loop {
        let (op, handle, data) = match wire::read_request(&mut input) {
            Ok(Some(r)) => r,
            Ok(None) => return 0, // RustyAirSDR closed the pipe
            Err(_) => return 1,
        };
        let reply = match op {
            wire::OP_OPEN if decoders.len() < MAX_DECODERS => match Plugin::open(&plugin) {
                Some(d) => {
                    while decoders.contains_key(&next) || next == 0 {
                        next = next.wrapping_add(1);
                    }
                    decoders.insert(next, d);
                    wire::write_reply(&mut out, wire::OK, &next.to_le_bytes())
                }
                None => wire::write_reply(&mut out, wire::FAIL, &[]),
            },
            wire::OP_DECODE => match decoders.get_mut(&handle) {
                Some(d) => {
                    let pcm = d.decode(&data);
                    let bytes: Vec<u8> = pcm.iter().flat_map(|s| s.to_le_bytes()).collect();
                    wire::write_reply(&mut out, wire::OK, &bytes)
                }
                None => wire::write_reply(&mut out, wire::FAIL, &[]),
            },
            wire::OP_CLOSE => {
                decoders.remove(&handle);
                wire::write_reply(&mut out, wire::OK, &[])
            }
            _ => wire::write_reply(&mut out, wire::FAIL, &[]),
        };
        if reply.and_then(|()| out.flush()).is_err() {
            return 1;
        }
    }
}
