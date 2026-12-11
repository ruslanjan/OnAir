// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MAC television receiver (port of `mac_rx.cpp`): D2-MAC/packet and
//! D-MAC/packet over FM.
//!
//! FM discriminator, the linear de-emphasis, a polyphase interpolator onto
//! the 20.25 MHz line grid locked by a timing loop on the duobinary
//! transitions. Acquisition: the line sync words (W1 / W2 alternate line by
//! line) averaged over 48 lines for every position of the line, for both
//! burst formats; frame sync from the 96-bit sequence of line 625. Per line:
//! clamp, the burst, the colour difference (349 samples, 3:1) and the
//! luminance (697 samples, 3:2) into a 576-line picture, line 624
//! references for the levels, line 625 for the SDF (aspect, scrambling,
//! channel id). Packets: energy dispersal removed, de-interleaved, Golay
//! header, the service identification (channel and network name, the sound
//! address, conditional access), companded 32 kHz sound. EuroCrypt is
//! detected, never descrambled.
use super::proto::*;
use crate::util::{Iir1, kaiser, picture, power_db, sanitize, sinc};
use rusty_air_sdr_core::{AudioBlock, Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::AudioResampler;
use std::collections::BTreeMap;
use std::f64::consts::PI;

const TAPS: usize = 16;
const PHASES: usize = 256;
const ACQ_LINES: usize = 48;
const TIMING_SLOPE: f64 = 1.2;
const PACKETS_PER_FRAME: usize = 82;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Search,
    Track,
}

#[derive(Clone, Debug, Default)]
pub struct MacInfo {
    pub tracking: bool,
    pub framed: bool,
    pub variant: Option<Variant>,
    pub channel_name: String,
    pub network_name: String,
    pub country: String,
    pub sat_channel: i32,
    pub sdf: Option<Sdf>,
    pub ca_system: String,
    pub sound_address: Option<u16>,
    pub sound_scrambled: bool,
    pub packets: u64,
    pub packets_corrected: u64,
    pub sound_packets: u64,
    pub sound_errors: u64,
    pub ecm_packets: u64,
    pub fsw_found: u64,
    pub frames: u64,
    pub snr_db: f32,
    pub sync_quality: f32,
    pub inverted: bool,
}

pub struct MacRx {
    id: ModeId,
    fs: f64,
    prev: Complex32,
    deem: Iir1,
    invert: bool,
    hz_scale: f32,
    buf: Vec<f32>,
    base: i64,
    ptab: Vec<f32>,
    mode: Mode,
    variant: Variant,
    o: f64,
    step: f64,
    step_nom: f64,
    scan_from: i64,
    line_no: Option<usize>,
    fsw_mismatch: u32,
    gain: f32,
    clamp_off: f32,
    eye_err: f64,
    eye_n: u32,
    lsw_ok_win: u32,
    lsw_win: u32,
    lsw_bad_run: u32,
    last_fsw_line: i64,
    line_counter: i64,
    black: f32,
    white: f32,
    calib: bool,
    luma: Vec<f32>,
    chroma: Vec<f32>,
    have_line: Vec<bool>,
    pk: [Vec<u8>; 2],
    pk_fill: [usize; 2],
    pk_count: [usize; 2],
    si: SiAssembler,
    sound_addr: Option<u16>,
    ecm_addr: Option<u16>,
    sound_from_si: bool,
    sound_cand: BTreeMap<u16, u32>,
    last_sound_ci: Option<u8>,
    j17: Iir1,
    aud: Vec<f32>,
    rs: AudioResampler,
    accm: bool,
    vconf_wide: Option<bool>,
    ca_byte: Option<u8>,
    pub info: MacInfo,
    frame_n: u64,
    level_db: f32,
    decodes: u64,
    pending: Vec<Decode>,
    images: Vec<rusty_air_sdr_core::ImageOut>,
    scratch: Vec<Complex32>,
    tbl_t: f64,
    t: f64,
}

impl MacRx {
    fn run(&mut self) {
        for _ in 0..4000 {
            match self.mode {
                Mode::Search => {
                    if !self.acquire() {
                        return;
                    }
                }
                Mode::Track => {
                    let end = self.o
                        + ((self.variant.line625_bits() * 2 + 16) as f64) * self.step
                        + TAPS as f64;
                    if end >= self.total() as f64 {
                        return;
                    }
                    self.decode_line();
                    self.trim(self.o as i64 - 2 * LINE_SAMPLES as i64);
                }
            }
        }
    }

    fn trim(&mut self, keep_from: i64) {
        let drop = keep_from - self.base - 2 * TAPS as i64;
        if drop > 1 << 20 {
            let d = (drop as usize).min(self.buf.len());
            self.buf.drain(..d);
            self.base += d as i64;
        }
    }

    fn update_info(&mut self) {
        self.info.tracking = self.mode == Mode::Track;
        self.info.framed = self.info.tracking
            && self.line_no.is_some()
            && self.line_counter - self.last_fsw_line < 2 * LINES as i64;
        self.info.variant = self.info.tracking.then_some(self.variant);
        if self.lsw_win > 200 {
            self.info.sync_quality = self.lsw_ok_win as f32 / self.lsw_win as f32;
            self.lsw_win = 0;
            self.lsw_ok_win = 0;
        }
        if self.eye_n > 20_000 {
            let s = (self.eye_err / self.eye_n as f64).sqrt();
            self.info.snr_db = (20.0 * (1.0 / s.max(1e-4)).log10()) as f32;
            self.eye_err = 0.0;
            self.eye_n = 0;
        }
        self.info.sound_address = self.sound_addr;
        let scr = self.info.sdf.is_some_and(|s| s.scrambled()) || self.accm;
        self.info.ca_system = if self.accm {
            self.ca_byte
                .map_or("conditional access", ca_system_name)
                .to_owned()
        } else if scr {
            "conditional access".to_owned()
        } else {
            String::new()
        };
    }
}

impl Receiver for MacRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut scratch = std::mem::take(&mut self.scratch);
        let x: &[Complex32] = if sanitize(iq, &mut scratch) {
            &scratch
        } else {
            iq
        };
        let lv = power_db(x);
        self.level_db += 0.1 * (lv - self.level_db);
        self.t += x.len() as f64 / self.fs;
        for &z in x {
            let d = z * self.prev.conj();
            self.prev = z;
            let mut f = if d.norm_sqr() > 0.0 {
                d.im.atan2(d.re) * self.hz_scale
            } else {
                0.0
            };
            if self.invert {
                f = -f;
            }
            self.buf.push(self.deem.run(f) + 0.5);
        }
        self.scratch = scratch;
        self.run();
        // bounded: when nothing is found the buffer is dropped from the front
        if self.mode == Mode::Search && self.buf.len() > 4 << 20 {
            let d = self.buf.len() - (2 << 20);
            self.buf.drain(..d);
            self.base += d as i64;
        }
        self.update_info();
        out.decodes.append(&mut self.pending);
        out.images.append(&mut self.images);
        if !self.aud.is_empty() {
            let mut o = Vec::new();
            self.rs.process(&self.aud, &mut o);
            self.aud.clear();
            if !o.is_empty() {
                out.audio = Some(AudioBlock {
                    rate: 48_000,
                    channels: 1,
                    samples: o.iter().map(|v| v.clamp(-1.0, 1.0)).collect(),
                });
            }
        }
        if self.t - self.tbl_t > 1.0 {
            self.tbl_t = self.t;
            let i = &self.info;
            let mut rows = vec![
                vec![
                    "System".into(),
                    i.variant
                        .map_or("-".into(), |v| format!("{}/packet", v.name())),
                ],
                vec!["Frame sync".into(), i.framed.to_string()],
                vec!["Data eye SNR".into(), format!("{:.1} dB", i.snr_db)],
                vec!["Channel".into(), i.channel_name.clone()],
                vec!["Network".into(), i.network_name.clone()],
                vec!["Country".into(), i.country.clone()],
                vec![
                    "Packets".into(),
                    format!("{} ({} corrected)", i.packets, i.packets_corrected),
                ],
                vec![
                    "Sound".into(),
                    match i.sound_address {
                        None => "-".into(),
                        Some(a) if i.sound_scrambled => {
                            format!("address {a}, scrambled (not played)")
                        }
                        Some(a) => format!(
                            "address {a}, companded 14/10, 32 kHz ({} errors)",
                            i.sound_errors
                        ),
                    },
                ],
                vec!["Conditional access".into(), i.ca_system.clone()],
            ];
            if let Some(s) = i.sdf {
                rows.push(vec![
                    "Aspect".into(),
                    if s.wide() { "16:9" } else { "4:3" }.into(),
                ]);
                rows.push(vec!["Scrambling".into(), s.vsam_text()]);
            }
            out.tables.push(TableOut {
                key: "mac".into(),
                title: "MAC".into(),
                columns: vec!["Item".into(), "Value".into()],
                rows,
            });
        }
    }

    fn status(&self) -> RxStatus {
        let i = &self.info;
        let text = if !i.tracking {
            "searching for the line sync".to_owned()
        } else {
            let mut t = format!("{}/packet", self.variant.name());
            if !i.channel_name.is_empty() {
                t.push_str(&format!(", \"{}\"", i.channel_name));
            }
            if !i.ca_system.is_empty() {
                t.push_str(&format!(", {}", i.ca_system));
            }
            t
        };
        RxStatus {
            locked: i.framed,
            level_db: self.level_db,
            snr_db: i.tracking.then_some(i.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        *self = MacRx::new(self.id, self.fs);
    }
}

mod acquire;
mod decode_line;
