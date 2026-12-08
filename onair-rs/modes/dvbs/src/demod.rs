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
use onair_core::Complex32;
use onair_mode_tvcore::bbunpack::{BbHeader, BbUnpacker};
use onair_mode_tvcore::ts::TsSink;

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
    /// A demodulator for complex input at `fs` samples per second. The carrier should be near the centre.
    pub fn new(fs: f64) -> Self {
        let fs = if fs.is_finite() && fs > 1000.0 {
            fs
        } else {
            1e6
        };
        Demod {
            fs,
            standard: Standard::Auto,
            manual_rs: None,
            roll_hint: None,
            pick: None,
            isi_sel: None,
            pl_code: 0,
            mode: Mode::Search,
            spec: SpectrumEstimator::new(fs, 4096),
            nspec: SpectrumEstimator::new(fs, 32768),
            spec_res: None,
            raw: Vec::new(),
            front: None,
            sym: Vec::new(),
            pending: Vec::new(),
            inbuf: Vec::new(),
            sym_total: 0,
            timing_narrow: false,
            recentred: false,
            rs_used: 0.0,
            rs_nominal: 0.0,
            roll_used: 0.35,
            hunt_buf: Vec::new(),
            since_s1: 0,
            hunt_fails: 0,
            dither: 0,
            pll: QpskPll::default(),
            s1: S1Decoder::new(),
            s1_y: Vec::new(),
            s1_pk: Vec::new(),
            s1_syms: 0,
            s2: S2SymbolRx::new(0),
            frames: Vec::new(),
            unpack: BbUnpacker::new(),
            fec_bad_run: 0,
            packets: 0,
            packets_bad: 0,
            isi_seen: None,
            mis: false,
            ts_gs: None,
            ro: None,
            cells: Vec::new(),
        }
    }

    pub fn sample_rate(&self) -> f64 {
        self.fs
    }

    /// Forget the signal (after a retune).
    pub fn reset(&mut self) {
        let (fs, st, rs, ro, pick, isi, pl) = (
            self.fs,
            self.standard,
            self.manual_rs,
            self.roll_hint,
            self.pick,
            self.isi_sel,
            self.pl_code,
        );
        *self = Demod::new(fs);
        self.standard = st;
        self.manual_rs = rs;
        self.roll_hint = ro;
        self.pick = pick;
        self.isi_sel = isi;
        self.pl_code = pl;
        self.s2.set_pl_code(pl);
    }

    /// The symbol rate in Hz, `None` = find it from the spectrum.
    pub fn set_symbol_rate(&mut self, rs: Option<f64>) {
        self.manual_rs = rs.filter(|v| v.is_finite() && *v >= 1e3);
        self.reset();
    }
    pub fn set_standard(&mut self, s: Standard) {
        self.standard = s;
        self.reset();
    }
    /// The roll-off, `None` = from the spectrum.
    pub fn set_roll_off(&mut self, r: Option<f64>) {
        self.roll_hint = r.filter(|v| *v > 0.01 && *v < 0.6);
        self.reset();
    }
    /// Work on the carrier nearest this offset (Hz) instead of the one nearest the centre.
    pub fn select_carrier(&mut self, hz: Option<f64>) {
        self.pick = hz.filter(|v| v.is_finite());
        self.reset();
    }
    /// DVB-S2 multiple input streams: the stream to decode, `None` the first one seen.
    pub fn set_isi(&mut self, isi: Option<u8>) {
        self.isi_sel = isi;
        self.isi_seen = isi;
        self.unpack = BbUnpacker::new();
    }
    /// DVB-S2 physical layer scrambling code (0 for broadcast).
    pub fn set_pl_code(&mut self, n: u32) {
        self.pl_code = n;
        self.reset();
    }

    /// Recent symbols after carrier recovery (for a constellation display).
    pub fn cells(&self) -> &[Complex32] {
        match self.mode {
            Mode::S2 => self.s2.tracker().map_or(&[][..], |t| t.cells()),
            Mode::S1 => &self.cells,
            _ => &[],
        }
    }

    pub fn status(&self) -> DemodStatus {
        let mut s = DemodStatus {
            state: match self.mode {
                Mode::Search => "searching",
                Mode::Hunt => "hunting",
                Mode::S1 => "DVB-S",
                Mode::S2 => "DVB-S2",
            },
            carrier: self.spec_res,
            symbol_rate: self
                .front
                .as_ref()
                .map_or(self.rs_used, |f| f.symbol_rate_now()),
            roll_off: self.roll_used,
            packets: self.packets,
            packets_bad: self.packets_bad,
            isi: self.isi_seen,
            mis: self.mis,
            ts_gs: self.ts_gs,
            ro_signalled: self.ro,
            ..Default::default()
        };
        let centre = self.front.as_ref().map_or(0.0, |f| f.config().center_hz);
        s.carrier_hz = centre;
        match self.mode {
            Mode::S1 => {
                s.snr_db = Some(self.pll.snr_db());
                s.carrier_hz = centre + self.pll.freq() * s.symbol_rate;
                let h = self.s1.hypothesis();
                s.modcod = format!("QPSK {}", crate::s1::RATE_NAMES[h.rate.min(4)]);
                s.inverted = h.variant & 2 != 0;
                s.locked = self.s1.synced();
            }
            Mode::S2 => {
                let st = self.s2.stats;
                s.frames_ok = st.fec_ok;
                s.frames_bad = st.fec_bad;
                s.ldpc_iterations = st.ldpc_iter_avg;
                if let Some(t) = self.s2.tracker() {
                    s.snr_db = Some(t.snr_db());
                    let inv = if t.inverted() { -1.0 } else { 1.0 };
                    s.carrier_hz = centre
                        + inv * st.track.omega / (2.0 * std::f64::consts::PI) * s.symbol_rate;
                    s.inverted = t.inverted();
                    s.vcm = t.vcm;
                    if let Some(c) = t.code() {
                        let (mc, sh, pil) = phy::pls_split(c);
                        s.modcod = match phy::modcod_split(mc)
                            .and_then(|(m, r)| phy::Dims::new(m, r, sh))
                        {
                            Some(d) => format!("{}{}", d.name(), if pil { " pilots" } else { "" }),
                            None => "dummy frames".into(),
                        };
                    }
                }
                s.locked = st.fec_ok > 0 && self.fec_bad_run < 10;
            }
            _ => {}
        }
        s
    }

    /// Feeds samples at the input rate. They are worked on in internal blocks of [`BLOCK`] samples, so the output does
    /// not depend on how the input is cut.
    pub fn process(&mut self, iq: &[Complex32], sink: &mut dyn DemodSink) {
        for v in iq {
            self.inbuf.push(
                if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e9 && v.im.abs() < 1e9 {
                    *v
                } else {
                    Complex32::new(0.0, 0.0)
                },
            );
            if self.inbuf.len() >= BLOCK {
                let x = std::mem::take(&mut self.inbuf);
                self.block(&x, sink);
                self.inbuf = x;
                self.inbuf.clear();
            }
        }
    }

    fn block(&mut self, x: &[Complex32], sink: &mut dyn DemodSink) {
        if self.mode == Mode::Search {
            self.spec.push(x);
            self.nspec.push(x);
            self.raw.extend_from_slice(x);
            if self.raw.len() > 2 * RAW_KEEP {
                let d = self.raw.len() - RAW_KEEP;
                self.raw.drain(..d);
            }
            self.do_search();
        } else {
            self.run_front(x, sink);
        }
    }

    /// Decode what is waiting (the end of a recording).
    pub fn flush(&mut self, sink: &mut dyn DemodSink) {
        if !self.inbuf.is_empty() {
            let x = std::mem::take(&mut self.inbuf);
            self.block(&x, sink);
        }
        if self.mode == Mode::S2 && !self.pending.is_empty() {
            let p = std::mem::take(&mut self.pending);
            let mut fr = std::mem::take(&mut self.frames);
            self.s2.push(&p, &mut fr);
            self.handle_frames(&mut fr, sink);
            self.frames = fr;
        }
        match self.mode {
            Mode::S1 => {
                self.s1.flush();
                self.s1_deliver(sink);
            }
            Mode::S2 => {
                let mut fr = std::mem::take(&mut self.frames);
                self.s2.flush(&mut fr);
                self.handle_frames(&mut fr, sink);
                self.frames = fr;
            }
            _ => {}
        }
    }

    fn min_auto_rate(&self, fft: usize) -> f64 {
        (self.fs / fft as f64 * 24.0).max(10e3)
    }

    fn do_search(&mut self) {
        if self.spec.segments() < 48 {
            return;
        }
        let r = self.spec.analyse(self.pick);
        let carrier = r.valid && r.zscore >= 8.0 && r.fit_rms < 2.5;
        let mut rs = self.manual_rs.unwrap_or(r.rate_hz);
        if self.manual_rs.is_none() && carrier {
            let mut rc = cyclic_rate(&self.raw, self.fs, r.center_hz, rs, CYCLIC_N, 12.0, 0.6);
            if rc <= 0.0 {
                rc = cyclic_rate(&self.raw, self.fs, r.center_hz, rs, CYCLIC_N, 20.0, 0.4);
            }
            if rc > 0.0 {
                rs = rc;
            }
        }
        let max = max_symbol_rate(self.fs) * 1.02;
        let ok_rate = rs <= max && (self.manual_rs.is_some() || rs >= self.min_auto_rate(4096));
        if !carrier || !ok_rate {
            if self.search_narrow() {
                return;
            }
            self.spec.reset();
            return;
        }
        self.start_front(r, rs);
    }

    fn search_narrow(&mut self) -> bool {
        if self.nspec.segments() < 24 {
            return false;
        }
        let r = self.nspec.analyse(self.pick);
        self.nspec.reset();
        if !(r.valid && r.zscore >= 8.0 && r.fit_rms < 2.5) {
            return false;
        }
        let mut rs = self.manual_rs.unwrap_or(r.rate_hz);
        if self.manual_rs.is_none() {
            // averaged down to about 5.4 samples per symbol around the carrier, then the cyclic line
            let d = (self.fs / (4.0 * 1.35 * rs)).floor() as usize;
            let rc = if d >= 2 {
                let w = -2.0 * std::f64::consts::PI * r.center_hz / self.fs;
                let st = Complex32::from_polar(1.0, w as f32);
                let mut ph = Complex32::new(1.0, 0.0);
                let y: Vec<Complex32> = self
                    .raw
                    .chunks_exact(d)
                    .enumerate()
                    .map(|(j, c)| {
                        let mut acc = Complex32::new(0.0, 0.0);
                        for &v in c {
                            acc += v * ph;
                            ph *= st;
                        }
                        if j & 255 == 255 {
                            ph /= ph.norm();
                        }
                        acc
                    })
                    .collect();
                let n = if y.len() >= 4096 {
                    1usize << (usize::BITS - 1 - y.len().leading_zeros())
                } else {
                    0
                };
                if n >= 4096 {
                    cyclic_rate(&y, self.fs / d as f64, 0.0, rs, n, 8.0, 0.6)
                } else {
                    0.0
                }
            } else {
                cyclic_rate(&self.raw, self.fs, r.center_hz, rs, CYCLIC_N, 12.0, 0.6)
            };
            if rc > 0.0 {
                rs = rc;
            }
        }
        if (self.manual_rs.is_none() && rs < 10e3) || rs > max_symbol_rate(self.fs) * 1.02 {
            return false;
        }
        self.start_front(r, rs);
        true
    }

    fn start_front(&mut self, r: SpectrumResult, rs: f64) {
        let roll = match self.roll_hint {
            Some(v) => v,
            None if r.roll_off > 0.0 && r.snr_db > 15.0 => snap_roll_off(r.roll_off),
            None => 0.35,
        };
        log::info!(
            "DVB-S/S2: carrier {:.3} Msym/s, {:+.0} kHz from the centre",
            rs / 1e6,
            r.center_hz / 1e3
        );
        self.spec_res = Some(r);
        self.rs_nominal = rs;
        self.roll_used = roll;
        self.hunt_fails = 0;
        self.dither = 0;
        self.configure_front(rs);
        self.raw = Vec::new();
    }

    fn configure_front(&mut self, rs: f64) {
        self.pending.clear();
        let centre = self.spec_res.map_or(0.0, |r| r.center_hz);
        let mut f = Front::new(FrontConfig {
            fs: self.fs,
            symbol_rate: rs,
            center_hz: centre,
            roll_off: self.roll_used,
        });
        f.timer().set_loop(0.02, 0.707);
        self.front = Some(f);
        self.rs_used = rs;
        self.sym_total = 0;
        self.timing_narrow = false;
        self.recentred = false;
        self.hunt_buf.clear();
        self.since_s1 = 0;
        self.s2.reset();
        self.mode = Mode::Hunt;
    }

    fn back_to_search(&mut self) {
        self.pending.clear();
        self.mode = Mode::Search;
        self.front = None;
        self.spec.reset();
        self.nspec.reset();
        self.raw.clear();
        self.hunt_buf.clear();
        self.s2.reset();
    }

    fn run_front(&mut self, x: &[Complex32], sink: &mut dyn DemodSink) {
        let Some(front) = self.front.as_mut() else {
            self.mode = Mode::Search;
            return;
        };
        self.sym.clear();
        if self.mode == Mode::S2 {
            // the front end on this block while the symbol receiver works on the last one
            let pending = std::mem::take(&mut self.pending);
            let mut fr = std::mem::take(&mut self.frames);
            let (sym, s2) = (&mut self.sym, &mut self.s2);
            rayon::join(|| front.process(x, sym), || s2.push(&pending, &mut fr));
            self.pending = pending;
            self.pending.clear();
            self.handle_frames(&mut fr, sink);
            self.frames = fr;
        } else {
            front.process(x, &mut self.sym);
        }
        let Some(front) = self.front.as_mut() else {
            return;
        };
        if self.sym.is_empty() {
            return;
        }
        self.sym_total += self.sym.len() as u64;
        if !self.timing_narrow && self.sym_total > 40_000 {
            if self.mode != Mode::S2 {
                front.timer().set_loop(0.004, 0.707);
            }
            self.timing_narrow = true;
        }
        if !self.recentred && self.sym_total > 200_000 {
            front.recentre();
            self.recentred = true;
        }
        match self.mode {
            Mode::Hunt => self.hunt_push(sink),
            Mode::S1 => self.s1_push(sink),
            Mode::S2 => self.s2_push(sink),
            Mode::Search => {}
        }
    }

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
