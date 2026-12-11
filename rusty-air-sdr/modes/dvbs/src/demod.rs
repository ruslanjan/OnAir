// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DVB-S / DVB-S2 demodulator (port of `DvbsReceiver` in `core/src/dvbs/dvbs_rx.cpp`, without its threads):
//! complex samples in; the carrier is found in the spectrum (centre, symbol rate from the width and the cyclic line,
//! roll-off), the front end recovers the symbol timing, then DVB-S (fourth-power carrier estimate and the code
//! search) and DVB-S2 (frame hunt) are tried until one locks. Out: transport stream packets, BBFRAMEs and losses
//! through a [`DemodSink`].

use crate::dsp::{Front, FrontConfig};
use crate::s1::rx::{QpskPll, S1Decoder, qpsk_estimate, search};
use crate::s2::phy;
use crate::s2::rx::{DecodedFrame, S2SymbolRx};
use crate::spec::{SpectrumEstimator, SpectrumResult, cyclic_rate};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_tvcore::bbunpack::{BbHeader, BbUnpacker};
use rusty_air_sdr_mode_tvcore::ts::TsSink;

/// Which standard to look for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Standard {
    #[default]
    Auto,
    DvbS,
    DvbS2,
}

/// A decoded DVB-S2 BBFRAME as the library hands it out.
#[derive(Clone, Debug)]
pub struct BbFrame {
    pub header: BbHeader,
    /// The whole BBFRAME: the 10 header bytes, the data field (`header.dfl / 8` bytes) and padding.
    pub bytes: Vec<u8>,
    /// MODCOD of the PLFRAME it came in.
    pub modulation: usize,
    pub rate: usize,
    pub short: bool,
    pub pilots: bool,
}

impl BbFrame {
    /// The data field.
    pub fn data_field(&self) -> &[u8] {
        let end = (10 + self.header.dfl as usize / 8).min(self.bytes.len());
        &self.bytes[10.min(end)..end]
    }
}

/// What the demodulator hands out. Every method has an empty default.
pub trait DemodSink {
    /// A transport stream packet that passed the FEC (DVB-S packets that Reed-Solomon could not repair come with the
    /// transport error indicator set).
    fn ts_packet(&mut self, _p: &[u8; 188]) {}
    /// Data was lost before the next packet.
    fn ts_loss(&mut self) {}
    /// Every good DVB-S2 BBFRAME (transport streams and generic streams), before the TS unpacking.
    fn bbframe(&mut self, _f: &BbFrame) {}
    /// A DVB-S2 frame that LDPC / BCH could not decode.
    fn frame_lost(&mut self) {}
}

/// A sink that keeps everything (tests, simple users).
#[derive(Default, Debug)]
pub struct Collect {
    pub packets: Vec<[u8; 188]>,
    pub losses: usize,
    pub frames: Vec<BbFrame>,
    pub frames_lost: usize,
    /// Keep BBFRAMEs (off by default: they are large).
    pub keep_frames: bool,
}

impl DemodSink for Collect {
    fn ts_packet(&mut self, p: &[u8; 188]) {
        self.packets.push(*p);
    }
    fn ts_loss(&mut self) {
        self.losses += 1;
    }
    fn bbframe(&mut self, f: &BbFrame) {
        if self.keep_frames {
            self.frames.push(f.clone());
        }
    }
    fn frame_lost(&mut self) {
        self.frames_lost += 1;
    }
}

struct TsAdapter<'a>(&'a mut dyn DemodSink);

impl TsSink for TsAdapter<'_> {
    fn push_packet(&mut self, p: &[u8; 188]) {
        self.0.ts_packet(p);
    }
    fn mark_loss(&mut self) {
        self.0.ts_loss();
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Search,
    Hunt,
    S1,
    S2,
}

/// Status of the demodulator.
#[derive(Clone, Debug, Default)]
pub struct DemodStatus {
    /// "searching", "hunting", "DVB-S", "DVB-S2".
    pub state: &'static str,
    pub carrier: Option<SpectrumResult>,
    pub symbol_rate: f64,
    pub roll_off: f64,
    /// Es/N0 estimate, dB.
    pub snr_db: Option<f32>,
    /// Carrier offset from the centre of the input, Hz (spectrum centre plus what the loops follow).
    pub carrier_hz: f64,
    /// "QPSK 3/4", "8PSK 2/3 pilots"...
    pub modcod: String,
    pub vcm: bool,
    pub inverted: bool,
    pub locked: bool,
    pub packets: u64,
    pub packets_bad: u64,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub ldpc_iterations: f32,
    pub isi: Option<u8>,
    pub mis: bool,
    pub ts_gs: Option<u8>,
    pub ro_signalled: Option<u8>,
}

/// Input samples worked on at a time.
pub const BLOCK: usize = 16_384;
const S1_WINDOW: usize = 49_152;
const RAW_KEEP: usize = 1 << 21;
const CYCLIC_N: usize = 1 << 18;

fn snap_roll_off(a: f64) -> f64 {
    [0.35, 0.25, 0.20, 0.15, 0.10, 0.05]
        .into_iter()
        .min_by(|x, y| (x - a).abs().total_cmp(&(y - a).abs()))
        .unwrap_or(0.35)
}

/// The highest symbol rate the receiver takes at an input rate.
pub fn max_symbol_rate(fs: f64) -> f64 {
    fs / (1.3 * 1.35)
}

/// The DVB-S / DVB-S2 demodulator.
pub struct Demod {
    fs: f64,
    standard: Standard,
    manual_rs: Option<f64>,
    roll_hint: Option<f64>,
    pick: Option<f64>,
    isi_sel: Option<u8>,
    pl_code: u32,
    mode: Mode,
    spec: SpectrumEstimator,
    nspec: SpectrumEstimator,
    spec_res: Option<SpectrumResult>,
    raw: Vec<Complex32>,
    front: Option<Front>,
    sym: Vec<Complex32>,
    /// DVB-S2: symbols made by the last block, for the symbol receiver (pipelined with the front end).
    pending: Vec<Complex32>,
    /// Input waiting for a whole internal block.
    inbuf: Vec<Complex32>,
    sym_total: u64,
    timing_narrow: bool,
    recentred: bool,
    rs_used: f64,
    rs_nominal: f64,
    roll_used: f64,
    hunt_buf: Vec<Complex32>,
    since_s1: usize,
    hunt_fails: u32,
    dither: usize,
    pll: QpskPll,
    s1: S1Decoder,
    s1_y: Vec<Complex32>,
    s1_pk: Vec<[u8; 188]>,
    s1_syms: u64,
    s2: S2SymbolRx,
    frames: Vec<DecodedFrame>,
    unpack: BbUnpacker,
    fec_bad_run: u32,
    packets: u64,
    packets_bad: u64,
    isi_seen: Option<u8>,
    mis: bool,
    ts_gs: Option<u8>,
    ro: Option<u8>,
    cells: Vec<Complex32>,
}

impl Demod {
    fn hunt_push(&mut self, sink: &mut dyn DemodSink) {
        let sym = std::mem::take(&mut self.sym);
        // DVB-S2: the frame hunt runs inside the symbol receiver
        if self.standard != Standard::DvbS {
            let hunts = self.s2.stats.hunts;
            let mut fr = std::mem::take(&mut self.frames);
            self.s2.push(&sym, &mut fr);
            if self.s2.tracking() {
                self.mode = Mode::S2;
                if let Some(f) = self.front.as_mut() {
                    f.timer().set_loop(0.001, 0.707);
                }
                self.fec_bad_run = 0;
                self.unpack = BbUnpacker::new();
                self.handle_frames(&mut fr, sink);
                self.frames = fr;
                self.sym = sym;
                return;
            }
            self.frames = fr;
            if self.s2.stats.hunts > hunts {
                self.attempt_failed();
            }
        }
        if self.standard != Standard::DvbS2 && self.mode == Mode::Hunt {
            self.hunt_buf.extend_from_slice(&sym);
            if self.hunt_buf.len() > 2 * S1_WINDOW {
                let d = self.hunt_buf.len() - S1_WINDOW;
                self.hunt_buf.drain(..d);
            }
            self.since_s1 += sym.len();
            if self.hunt_buf.len() >= S1_WINDOW && self.since_s1 >= 65536 && self.sym_total > 20_000
            {
                self.since_s1 = 0;
                if !self.try_dvbs() && self.standard == Standard::DvbS {
                    self.attempt_failed();
                }
            }
        }
        self.sym = sym;
    }

    fn attempt_failed(&mut self) {
        self.hunt_fails += 1;
        if self.hunt_fails < 3 || self.sym_total < 150_000 {
            return;
        }
        // the spectrum gives the rate to a percent or two: try a little either side, then measure again
        const D: [f64; 6] = [0.012, -0.012, 0.024, -0.024, 0.036, -0.036];
        self.hunt_fails = 0;
        if self.manual_rs.is_some() && self.dither >= 2 || self.dither >= D.len() {
            log::info!(
                "DVB-S/S2: no frames at {:.3} Msym/s, measuring the spectrum again",
                self.rs_nominal / 1e6
            );
            self.back_to_search();
            return;
        }
        let f = D[self.dither];
        self.dither += 1;
        self.configure_front(self.rs_nominal * (1.0 + f));
    }

    fn try_dvbs(&mut self) -> bool {
        let w = &self.hunt_buf[self.hunt_buf.len() - S1_WINDOW..];
        let e = qpsk_estimate(&w[..16384]);
        if !e.ok {
            return false;
        }
        let mut p = QpskPll::default();
        p.start(e.freq, e.phase, 0.02);
        let mut yy = vec![Complex32::new(0.0, 0.0); S1_WINDOW];
        p.process(&w[..16384], &mut yy[..16384]);
        p.set_bandwidth(0.005);
        p.process(&w[16384..], &mut yy[16384..]);
        let h = search(&yy[16384..], None);
        if !h.ok {
            return false;
        }
        log::info!(
            "DVB-S: QPSK {}{}",
            crate::s1::RATE_NAMES[h.rate],
            if h.variant & 2 != 0 {
                ", spectrum inverted"
            } else {
                ""
            }
        );
        self.pll = p;
        self.s1.start(h, 0);
        // the symbols of the window after the search start go to the decoder at once
        self.s1.push(&yy[16384..]);
        self.s1_syms = 0;
        self.mode = Mode::S1;
        self.s2.reset();
        self.hunt_buf.clear();
        true
    }

    fn s1_push(&mut self, sink: &mut dyn DemodSink) {
        let sym = std::mem::take(&mut self.sym);
        self.s1_y.resize(sym.len(), Complex32::new(0.0, 0.0));
        self.pll.process(&sym, &mut self.s1_y);
        if self.cells.len() < 1024 {
            self.cells.resize(1024, Complex32::new(0.0, 0.0));
        }
        for (i, v) in self.s1_y.iter().step_by(4).enumerate().take(256) {
            let k = (self.s1_syms as usize / 4 + i) % 1024;
            self.cells[k] = *v;
        }
        self.s1_syms += sym.len() as u64;
        self.s1.push(&self.s1_y);
        self.s1_deliver(sink);
        if !self.s1.started() {
            log::info!("DVB-S: sync lost");
            sink.ts_loss();
            self.mode = Mode::Hunt;
            self.hunt_buf.clear();
        } else if !self.s1.synced() && self.s1_syms > 600_000 {
            self.s1.reset();
            self.mode = Mode::Hunt;
            self.hunt_buf.clear();
        }
        self.sym = sym;
    }

    fn s1_deliver(&mut self, sink: &mut dyn DemodSink) {
        self.s1_pk.clear();
        self.s1.take_packets(&mut self.s1_pk);
        for p in &self.s1_pk {
            self.packets += 1;
            if p[1] & 0x80 != 0 {
                self.packets_bad += 1;
            }
            sink.ts_packet(p);
        }
    }

    fn s2_push(&mut self, sink: &mut dyn DemodSink) {
        // the symbols wait for the next block (see run_front)
        std::mem::swap(&mut self.pending, &mut self.sym);
        self.sym.clear();
        if !self.s2.tracking() || self.fec_bad_run > 200 {
            sink.ts_loss();
            self.s2.reset();
            self.pending.clear();
            self.mode = Mode::Hunt;
            self.hunt_fails = 0;
            if let Some(f) = self.front.as_mut() {
                f.timer().set_loop(0.004, 0.707);
            }
        }
    }

    fn handle_frames(&mut self, fr: &mut Vec<DecodedFrame>, sink: &mut dyn DemodSink) {
        for f in fr.drain(..) {
            let Some(bytes) = f.bbframe else {
                self.fec_bad_run += 1;
                sink.frame_lost();
                self.unpack.lost(&mut TsAdapter(sink));
                continue;
            };
            self.fec_bad_run = 0;
            let Some(h) = BbHeader::parse(&bytes) else {
                continue;
            };
            if !h.crc_ok {
                self.unpack.lost(&mut TsAdapter(sink));
                continue;
            }
            self.mis = h.sis_mis == 0;
            if self.mis {
                match self.isi_seen {
                    None => self.isi_seen = Some(h.isi),
                    Some(i) if i != h.isi => {
                        // other streams still go out as BBFRAMEs
                        sink.bbframe(&BbFrame {
                            header: h,
                            bytes,
                            modulation: f.dims.modulation,
                            rate: f.dims.rate,
                            short: f.dims.short,
                            pilots: f.pilots,
                        });
                        continue;
                    }
                    _ => {}
                }
            }
            self.ts_gs = Some(h.ts_gs);
            self.ro = Some(h.ro);
            let frame = BbFrame {
                header: h,
                bytes,
                modulation: f.dims.modulation,
                rate: f.dims.rate,
                short: f.dims.short,
                pilots: f.pilots,
            };
            sink.bbframe(&frame);
            if h.ts_gs == 3 {
                let before = self.unpack.stats().packets;
                self.unpack.push(&frame.bytes, &mut TsAdapter(sink));
                self.packets += self.unpack.stats().packets - before;
            }
        }
    }
}

mod status;
