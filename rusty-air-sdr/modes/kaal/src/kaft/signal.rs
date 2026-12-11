// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAFT test signal, after `core/src/kaft/kaft_synth.cpp` and `kaft_txgen.cpp`: callsign ONAIR, session 4242, the 200 kHz width, profile P2,
//! the demo text file sent in one pass (OPEN, START, data bursts of up to 16 frames, FINISH) with 20 ms of silence around each burst and 0.5 s
//! between passes. The 4 samples per symbol waveform is interpolated to 3.2 Msps.

use super::ID;
use super::frame::{self, FRAMES_PER_BURST, FrameHeader, FrameSpec, FrameType, SPS, WIDTHS};
use super::rx::INPUT_RATE;
use super::session::{self, FinishMsg, OpenMsg};
use num_complex::Complex32;
use rusty_air_sdr_core::{Generator, ModeId};
use rusty_air_sdr_dsp::Fir;
use rusty_air_sdr_dsp::fir::lowpass_taps;

pub const DEMO_NAME: &str = "rusty-air-sdr-kaft-demo.txt";
pub const DEMO_TEXT: &str = "RustyAirSDR KAFT demo file.\nA file sent one-way in frames of LDPC blocks, each with its own CRC-32.\n";
const GAP_S: f64 = 0.02;
const PASS_GAP_S: f64 = 0.5;
const OPEN_EVERY: usize = 8;
const LEVEL: f32 = 0.35;

/// A 4 sps waveform of width `w` to INPUT_RATE.
pub fn to_input_rate(w4: &[Complex32], w: usize) -> Vec<Complex32> {
    let up = (INPUT_RATE / (SPS as f64 * WIDTHS[w.min(2)].sym_rate))
        .round()
        .max(1.0) as usize;
    if up == 1 {
        return w4.to_vec();
    }
    let l = up as f32;
    let taps: Vec<f32> = lowpass_taps(0.5 / l, 0.4 / l)
        .iter()
        .map(|t| t * l)
        .collect();
    let pad = taps.len();
    let mut fir: Fir<Complex32> = Fir::new(taps);
    let mut stuffed = vec![Complex32::new(0.0, 0.0); w4.len() * up + pad];
    for (i, v) in w4.iter().enumerate() {
        stuffed[i * up] = *v;
    }
    let mut out = Vec::new();
    fir.process(&stuffed, &mut out);
    out.drain(..(pad / 2).min(out.len()));
    out
}

/// One transmission: the whole sequence of one pass, at INPUT_RATE.
pub struct Sender {
    pub name: String,
    pub data: Vec<u8>,
    pub call: String,
    pub profile: usize,
    pub width: usize,
    pub session: u16,
    ctrl_no: u16,
    burst_no: u16,
}

impl Sender {
    pub fn new(
        name: &str,
        data: &[u8],
        call: &str,
        profile: usize,
        width: usize,
        session: u16,
    ) -> Self {
        Sender {
            name: name.into(),
            data: data.to_vec(),
            call: call.into(),
            profile: profile.min(frame::PROFILES.len() - 1),
            width: width.min(2),
            session,
            ctrl_no: 0,
            burst_no: 0,
        }
    }

    pub fn demo() -> Self {
        Sender::new(DEMO_NAME, DEMO_TEXT.as_bytes(), "ONAIR", 2, 2, 4242)
    }

    fn emit(&self, w4: &[Complex32], out: &mut Vec<Complex32>) {
        let gap = (GAP_S * INPUT_RATE) as usize;
        out.extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), gap));
        out.extend(to_input_rate(w4, self.width).iter().map(|v| v * LEVEL));
        out.extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), gap));
    }

    fn ctrl(&mut self, msg: &[u8], out: &mut Vec<Complex32>) {
        let fs = session::frame_for_ctrl(msg, self.session, self.ctrl_no, self.width, &self.call);
        self.ctrl_no = self.ctrl_no.wrapping_add(1);
        self.emit(&frame::build_burst(&[fs]), out);
    }

    fn open_start(&mut self, out: &mut Vec<Complex32>) {
        let hash = session::hash_bytes(0, &self.data);
        let o = OpenMsg {
            session: self.session,
            call_tx: self.call.clone(),
            call_rx: "CQ".into(),
            width: self.width as u8,
            file_name: self.name.clone(),
            payload_size: self.data.len() as u64,
            orig_size: self.data.len() as u64,
            hash,
            start_profile: self.profile as u8,
            block_size: frame::data_bytes_per_block(self.profile) as u16,
            ..OpenMsg::default()
        };
        self.ctrl(&session::encode_open(&o), out);
        self.ctrl(
            &session::encode_start(self.session, self.profile as u8),
            out,
        );
    }

    /// One pass (OPEN and START again every 8 bursts) followed by the pass gap.
    pub fn pass(&mut self) -> Vec<Complex32> {
        let mut out = Vec::new();
        self.open_start(&mut out);
        let cap = frame::data_bytes_per_block(self.profile).max(1);
        let nb = frame::max_blocks_per_frame(self.profile, self.width).max(1);
        let mut offset = 0usize;
        let mut bursts = 0usize;
        while offset < self.data.len() {
            if bursts > 0 && bursts.is_multiple_of(OPEN_EVERY) {
                self.open_start(&mut out);
            }
            let mut frames = Vec::new();
            for f in 0..FRAMES_PER_BURST {
                if offset >= self.data.len() {
                    break;
                }
                let mut fs = FrameSpec {
                    header: FrameHeader {
                        width: self.width,
                        profile: self.profile,
                        kind: FrameType::Data,
                        session: self.session,
                        frame_no: ((self.burst_no & 0x0FFF) << 4) | f as u16,
                        frame_in_burst: f,
                        callsign: self.call.clone(),
                        ..FrameHeader::default()
                    },
                    blocks: Vec::new(),
                };
                for _ in 0..nb {
                    if offset >= self.data.len() {
                        break;
                    }
                    let take = cap.min(self.data.len() - offset);
                    fs.blocks.push(frame::pack_data_block(
                        offset as u32,
                        &self.data[offset..offset + take],
                    ));
                    offset += take;
                }
                frames.push(fs);
            }
            if let Some(l) = frames.last_mut() {
                l.header.last_in_burst = true;
            }
            self.burst_no = (self.burst_no + 1) & 0x0FFF;
            self.emit(&frame::build_burst(&frames), &mut out);
            bursts += 1;
        }
        let hash = session::hash_bytes(0, &self.data);
        let f = FinishMsg {
            session: self.session,
            payload_size: self.data.len() as u64,
            hash_code: 0,
            hash,
            orig_hash: hash,
        };
        self.ctrl(&session::encode_finish(&f), &mut out);
        out.extend(std::iter::repeat_n(
            Complex32::new(0.0, 0.0),
            (PASS_GAP_S * INPUT_RATE) as usize,
        ));
        out
    }
}

pub struct KaftGen {
    tx: Sender,
    cur: Vec<Complex32>,
    pos: usize,
}

impl Default for KaftGen {
    fn default() -> Self {
        Self::new()
    }
}

impl KaftGen {
    pub fn new() -> Self {
        KaftGen {
            tx: Sender::demo(),
            cur: Vec::new(),
            pos: 0,
        }
    }
}

impl Generator for KaftGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.pos >= self.cur.len() {
                self.cur = self.tx.pass();
                self.pos = 0;
                if self.cur.is_empty() {
                    out[i..].fill(Complex32::new(0.0, 0.0));
                    return;
                }
                continue;
            }
            let k = (out.len() - i).min(self.cur.len() - self.pos);
            out[i..i + k].copy_from_slice(&self.cur[self.pos..self.pos + k]);
            i += k;
            self.pos += k;
        }
    }
}
