// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// A call heard.
#[derive(Clone, Debug)]
pub struct AleEvent {
    /// Seconds of input since the start (its first word).
    pub time: f64,
    pub dial_hz: f64,
    pub from: String,
    pub to: String,
    /// "Sounding", "Individual", "Net", "Group", "AllCall", "AnyCall", "Response", "Ack", "Net response".
    pub typ: String,
    pub tis: bool,
    pub amd: String,
    pub cmd: String,
    pub ber: f32,
    pub snr_db: f32,
    pub cfo_hz: f32,
    pub words: usize,
}

#[derive(Clone, Debug)]
pub(super) struct Station {
    pub(super) address: String,
    pub(super) last: f64,
    pub(super) dial: f64,
    pub(super) count: u32,
    pub(super) snr: f32,
    pub(super) ber: f32,
    pub(super) typ: String,
}

pub struct AleReceiver {
    pub(super) usb: UsbFront,
    pub(super) aud: Vec<f32>,
    pub(super) ring: Vec<f32>,
    pub(super) na: i64,
    pub(super) hsym: Vec<u8>,
    pub(super) hq: Vec<f32>,
    pub(super) hbest: Vec<f32>,
    pub(super) hother: Vec<f32>,
    pub(super) nh: i64,
    pub(super) afc: f64,
    pub(super) tw_afc: f64,
    pub(super) twc: Vec<[f32; SPS]>,
    pub(super) tws: Vec<[f32; SPS]>,
    pub(super) fft: FftC,
    pub(super) sp_pow: Vec<f32>,
    pub(super) sp_next: i64,
    pub(super) sp_blocks: i64,
    pub(super) sp_last_word: i64,
    pub(super) sp_cand: f64,
    pub(super) locked: bool,
    pub(super) acq: bool,
    pub(super) acq_end: i64,
    pub(super) next: i64,
    pub(super) best_h: i64,
    pub(super) best: Word,
    pub(super) best_m: f32,
    pub(super) misses: u32,
    pub(super) asm: Assembler,
    pub(super) tx_time: f64,
    pub(super) tx_vote: u32,
    pub(super) tx_words: usize,
    pub(super) tx_snr: f64,
    pub(super) events: Vec<AleEvent>,
    pub(super) stations: Vec<Station>,
    pub(super) learned_nets: Vec<String>,
    pub(super) nets: Vec<String>,
    pub(super) dial_hz: f64,
    pub(super) words_ok: u64,
    pub(super) words_missed: u64,
    pub(super) last_snr: f32,
    pub(super) level: f32,
    pub(super) calls: u64,
    // per process() call
    pub(super) pending_words: String,
    pub(super) pending_events: Vec<AleEvent>,
    pub(super) stations_changed: bool,
}

impl Default for AleReceiver {
    fn default() -> Self {
        Self::new()
    }
}
