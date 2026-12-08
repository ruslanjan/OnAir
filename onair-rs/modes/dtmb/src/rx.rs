// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DTMB demodulator: matched filter and resampling to the symbol rate, frame search from the PN headers, tracking (timing,
//! carrier offset, channel from the headers), header leakage removal and equalisation of the body (multi-carrier or single
//! carrier), system information, then the channel decoder. Transport packets come out as [`TsEvent`]s.

use crate::chain::{ChainStats, FecChain};
use crate::defs::*;
use crate::demod::{BodyEqualizer, HeaderEstimator, SingleCarrierEqualizer, Taps, si_scores};
use crate::fft::Fft;
use crate::front::{HISTORY, SrrcResampler};
use crate::map::decision_error;
use crate::sync::{ACQ_BLOCK, AcqResult, Acquirer};
use onair_core::Complex32;

type C64 = num_complex::Complex<f64>;

const PEAK_NOISE_RATIO: f32 = 25.0; // a header counts when its strongest tap stands this far above the estimation noise
const MAX_SILENT_FRAMES: u32 = 3200;
const LOST_FRAMES: u32 = 12;
const MAX_LOST: usize = 200; // frames a relock after lost samples looks across
const FLUSH_FRAMES: u32 = 16; // frames between decoding runs of the channel decoder

/// What comes out of the demodulator.
pub enum TsEvent {
    /// Good packets (a multiple of 188 bytes).
    Packets(Vec<u8>),
    /// A codeword failed or frames were erased.
    Loss,
}

/// System information of one hypothesis of the carrier mode, accumulated over frames.
#[derive(Default)]
struct SiTracker {
    acc: [f32; 22],
    count: u32,
    cand: i32,
    run: u32,
    score: f32,
}

impl SiTracker {
    fn reset(&mut self) {
        *self = SiTracker {
            cand: -1,
            ..Default::default()
        };
    }

    /// The index (3 .. 24) once it has led clearly in three frames in a row.
    fn update(&mut self, si: &[Complex32], sivar: &[f32]) -> Option<usize> {
        let w: Vec<f32> = sivar.iter().map(|&v| 1.0 / v.max(1e-12)).collect();
        let sc = si_scores(si, &w);
        for i in 0..22 {
            self.acc[i] = 0.7 * self.acc[i] + 0.3 * sc[i];
        }
        self.count = (self.count + 1).min(30);
        let (mut best, mut second) = (0usize, 1usize);
        if self.acc[1] > self.acc[0] {
            std::mem::swap(&mut best, &mut second);
        }
        for i in 2..22 {
            if self.acc[i] > self.acc[best] {
                second = best;
                best = i;
            } else if self.acc[i] > self.acc[second] {
                second = i;
            }
        }
        let norm = (1.0 - 0.7f32.powi(self.count as i32)).max(0.3);
        self.score = self.acc[best] / norm;
        let margin = (self.acc[best] - self.acc[second]) / norm;
        if self.score > 0.45 && margin > 0.35 {
            if best as i32 == self.cand {
                self.run = (self.run + 1).min(40);
            } else {
                self.cand = best as i32;
                self.run = 1;
            }
        } else {
            self.run = 0;
        }
        (self.run >= 3).then_some(best + 3)
    }
}

/// The gain of the body against the header: the median of the last 15 frames.
#[derive(Default)]
struct GainState {
    hist: [f32; 15],
    count: usize,
}

impl GainState {
    fn update(&mut self, g: f64) -> f64 {
        self.hist[self.count % 15] = g as f32;
        self.count += 1;
        let n = self.count.min(15);
        let mut t = self.hist[..n].to_vec();
        t.sort_by(|a, b| a.total_cmp(b));
        t[n / 2] as f64
    }
}

#[derive(Default)]
struct Body {
    si: Vec<Complex32>,
    data: Vec<Complex32>,
    sivar: Vec<f32>,
    dvar: Vec<f32>,
    gain: GainState,
    tracker: SiTracker,
}

/// A snapshot for the display.
#[derive(Clone, Debug, Default)]
pub struct Telemetry {
    /// 0 searching, 1 frames tracked, 2 transport stream flowing.
    pub state: u8,
    pub header: Option<Header>,
    pub rotates: bool,
    /// 3780 or 1 once the system information is known.
    pub carriers: usize,
    pub profile: Option<Profile>,
    pub si_index: usize,
    pub si_score: f32,
    pub cfo_hz: f64,
    pub snr_pn_db: f32,
    pub mer_db: f32,
    pub clock_ppm: f64,
    pub echo_span_us: f32,
    pub peak_offset_us: f32,
    pub frames: u64,
    pub frame_loss_pct: f32,
    pub net_mbps: f32,
    pub stats: ChainStats,
    pub ts_lock: bool,
    pub mirrored: bool,
}

pub struct DtmbCore {
    in_rate: f64,
    rate_ok: bool,
    pub sym_rate: f64,
    front: SrrcResampler,
    tmp: Vec<Complex32>,
    buf: Vec<Complex32>,
    base: i64,
    cfo_hz: f64,
    derot_phase: f64,
    acq: Acquirer,
    hyp: usize,
    since_attempt: i64,
    block: Vec<Complex32>,
    state: u8,
    hdr: Header,
    rotates: bool,
    s: i64,
    fnum: i64,
    est: HeaderEstimator,
    est_wide: HeaderEstimator,
    raw_a: Taps,
    raw_b: Taps,
    clean_a: Taps,
    clean_b: Taps,
    raw_w: Taps,
    clean_w: Taps,
    have_a: bool,
    have_wide: bool,
    eq: BodyEqualizer,
    eq1: SingleCarrierEqualizer,
    bins: Vec<Complex32>,
    var: Vec<f32>,
    sym1: Vec<Complex32>,
    var1: Vec<f32>,
    body: [Body; 2],
    carriers: usize,
    si_lost: u32,
    frames: u64,
    lost_run: u32,
    silent_run: u32,
    loss_avg: f64,
    snr_pn: f64,
    mer_avg: f64,
    frame_err: f64,
    snr_init: bool,
    time_jump_run: u32,
    pending_jump: i64,
    takeover_run: u32,
    echo_span_us: f32,
    peak_off_us: f32,
    window_pre: usize,
    window_post: usize,
    wide_max_pre: usize,
    wide_post: usize,
    since_wide: u32,
    si_index: usize,
    si_ok: bool,
    profile: Profile,
    chain: Option<FecChain>,
    since_flush: u32,
    last_good_at: i64,
    stats_keep: ChainStats,
    relocks: u64,
    mirror: bool,
    flips: u32,
    flip_req: bool,
    /// Equalised data cells of the last frame (every second one).
    pub cells: Vec<Complex32>,
    /// Channel impulse response in dB below the strongest tap, one value per symbol, from lag `cir_first`.
    pub cir: Vec<f32>,
    pub cir_first: i32,
    /// Events for the log.
    pub log: Vec<String>,
    /// Transport stream out.
    pub events: Vec<TsEvent>,
}

impl DtmbCore {
    pub fn new() -> DtmbCore {
        let mut c = DtmbCore {
            in_rate: 0.0,
            rate_ok: false,
            sym_rate: SYMBOL_RATE,
            front: SrrcResampler::default(),
            tmp: Vec::new(),
            buf: Vec::new(),
            base: 0,
            cfo_hz: 0.0,
            derot_phase: 0.0,
            acq: Acquirer::new(),
            hyp: 0,
            since_attempt: 1 << 30,
            block: vec![Complex32::new(0.0, 0.0); ACQ_BLOCK],
            state: 0,
            hdr: Header::Pn945,
            rotates: true,
            s: 0,
            fnum: 0,
            est: HeaderEstimator::new(Header::Pn945),
            est_wide: HeaderEstimator::new(Header::Pn945),
            raw_a: Taps::default(),
            raw_b: Taps::default(),
            clean_a: Taps::default(),
            clean_b: Taps::default(),
            raw_w: Taps::default(),
            clean_w: Taps::default(),
            have_a: false,
            have_wide: false,
            eq: BodyEqualizer::default(),
            eq1: SingleCarrierEqualizer::default(),
            bins: vec![Complex32::new(0.0, 0.0); BODY],
            var: vec![0.0; BODY],
            sym1: vec![Complex32::new(0.0, 0.0); BODY],
            var1: vec![0.0; BODY],
            body: Default::default(),
            carriers: 3780,
            si_lost: 0,
            frames: 0,
            lost_run: 0,
            silent_run: 0,
            loss_avg: 0.0,
            snr_pn: 0.0,
            mer_avg: 0.0,
            frame_err: 0.0,
            snr_init: false,
            time_jump_run: 0,
            pending_jump: 0,
            takeover_run: 0,
            echo_span_us: 0.0,
            peak_off_us: 0.0,
            window_pre: 16,
            window_post: 100,
            wide_max_pre: 64,
            wide_post: 128,
            since_wide: 0,
            si_index: 0,
            si_ok: false,
            profile: Profile::default(),
            chain: None,
            since_flush: 0,
            last_good_at: i64::MIN / 2,
            stats_keep: ChainStats::default(),
            relocks: 0,
            mirror: false,
            flips: 0,
            flip_req: false,
            cells: Vec::new(),
            cir: Vec::new(),
            cir_first: 0,
            log: Vec::new(),
            events: Vec::new(),
        };
        for b in c.body.iter_mut() {
            b.si = vec![Complex32::new(0.0, 0.0); SI_SYMBOLS];
            b.sivar = vec![1.0; SI_SYMBOLS];
            b.data = vec![Complex32::new(0.0, 0.0); DATA_SYMBOLS];
            b.dvar = vec![1.0; DATA_SYMBOLS];
            b.tracker.reset();
        }
        c
    }

    /// Sets the input rate and the channel width (8 or 6 MHz). False when the rate is too low.
    pub fn configure(&mut self, in_rate: f64, bw_mhz: f64) -> bool {
        self.in_rate = in_rate;
        self.sym_rate = symbol_rate_for(bw_mhz);
        self.acq.sym_rate = self.sym_rate;
        self.rate_ok = self.front.configure(in_rate, self.sym_rate);
        self.mirror = false;
        self.flips = 0;
        self.flip_req = false;
        self.do_reset();
        self.rate_ok
    }

    pub fn ready(&self) -> bool {
        self.rate_ok
    }

    fn reset_si(&mut self) {
        self.si_ok = false;
        self.si_index = 0;
        self.carriers = 3780;
        self.si_lost = 0;
        for b in self.body.iter_mut() {
            b.tracker.reset();
            b.gain = GainState::default();
        }
    }

    /// Forget the signal (after a retune).
    pub fn do_reset(&mut self) {
        self.front.reset();
        self.buf.clear();
        self.base = 0;
        self.cfo_hz = 0.0;
        self.derot_phase = 0.0;
        self.hyp = 0;
        self.since_attempt = 1 << 30;
        self.state = 0;
        self.have_a = false;
        self.have_wide = false;
        self.frames = 0;
        self.lost_run = 0;
        self.silent_run = 0;
        self.loss_avg = 0.0;
        self.snr_init = false;
        self.time_jump_run = 0;
        self.reset_si();
        self.chain = None;
        self.stats_keep = ChainStats::default();
        self.last_good_at = i64::MIN / 2;
        self.cells.clear();
        self.cir.clear();
    }

    fn produced(&self) -> i64 {
        self.base + self.buf.len() as i64
    }

    fn at(&self, i: i64) -> &[Complex32] {
        let k = (i - self.base).clamp(0, self.buf.len() as i64) as usize;
        &self.buf[k..]
    }

    fn pull_more(&mut self, want: usize) -> usize {
        self.tmp.clear();
        let n = self.front.pull(&mut self.tmp, want);
        if n == 0 {
            return 0;
        }
        let dph = -2.0 * std::f64::consts::PI * self.cfo_hz / self.sym_rate;
        let step = Complex32::new(dph.cos() as f32, dph.sin() as f32);
        let mut rot = Complex32::new(self.derot_phase.cos() as f32, self.derot_phase.sin() as f32);
        self.buf.reserve(n);
        for (i, &v) in self.tmp.iter().enumerate() {
            self.buf.push(v * rot);
            rot *= step;
            if i & 1023 == 1023 {
                rot /= rot.norm();
            }
        }
        self.derot_phase = (self.derot_phase + dph * n as f64) % (2.0 * std::f64::consts::PI);
        n
    }

    fn ensure(&mut self, up_to: i64) -> bool {
        while self.produced() < up_to {
            let want = (up_to - self.produced()) as usize;
            if self.pull_more(want) == 0 {
                return false;
            }
        }
        true
    }

    fn drop_before(&mut self, idx: i64) {
        if idx - self.base > 8192 {
            let d = ((idx - self.base) as usize).min(self.buf.len());
            self.buf.drain(..d);
            self.base += d as i64;
        }
    }

    /// Feeds radio samples (at the configured rate).
    pub fn feed(&mut self, x: &[Complex32]) {
        if !self.rate_ok || x.is_empty() {
            return;
        }
        if self.mirror {
            let c: Vec<Complex32> = x.iter().map(|v| v.conj()).collect();
            self.front.push(&c);
        } else {
            self.front.push(x);
        }
        self.run();
        self.check_flip();
    }

    fn check_flip(&mut self) {
        // The system information survives a mirrored spectrum, the data does not: decoded but nothing comes out of the LDPC
        // after a good many codewords, try the other orientation.
        if let Some(c) = &self.chain
            && self.si_ok
        {
            let st = c.stats();
            if st.cw_ok > 0 {
                self.flips = 0;
            } else if st.cw_bad + st.cw_skipped >= if self.relocks > 0 { 2000 } else { 60 }
                && self.flips < 4
                && self.snr_pn >= 10.0
            {
                self.flip_req = true;
            }
        }
        if self.flip_req {
            self.flip_req = false;
            self.mirror = !self.mirror;
            self.flips += 1;
            self.log.push(if self.mirror {
                "trying I and Q swapped".into()
            } else {
                "trying I and Q as they come".into()
            });
            let (m, f) = (self.mirror, self.flips);
            self.do_reset();
            self.mirror = m;
            self.flips = f;
        }
    }

    fn run(&mut self) {
        loop {
            if self.flip_req {
                return;
            }
            if self.state == 0 {
                self.search();
                if self.state == 0 {
                    return;
                }
            } else if !self.process_frame() {
                return;
            }
        }
    }

    // ------------------------------------------------------------------ search
    fn search(&mut self) {
        loop {
            // attempts at fixed symbol positions, whatever the size of the input blocks
            let want = if self.buf.len() < ACQ_BLOCK {
                ACQ_BLOCK - self.buf.len()
            } else {
                (262144 - self.since_attempt).clamp(1, 65536) as usize
            };
            let got = self.pull_more(want);
            if got == 0 {
                break;
            }
            self.since_attempt += got as i64;
            if self.buf.len() > ACQ_BLOCK + 131072 {
                self.drop_before(self.produced() - ACQ_BLOCK as i64 - 16384);
            }
            if self.buf.len() >= ACQ_BLOCK && self.since_attempt >= 262144 {
                self.since_attempt = 0;
                if self.attempt() {
                    return;
                }
            }
        }
    }

    fn derotate(block: &mut [Complex32], hz: f64, sym_rate: f64) {
        let dph = -2.0 * std::f64::consts::PI * hz / sym_rate;
        let step = Complex32::new(dph.cos() as f32, dph.sin() as f32);
        let mut rot = Complex32::new(1.0, 0.0);
        for (i, v) in block.iter_mut().enumerate() {
            *v *= rot;
            rot *= step;
            if i & 1023 == 1023 {
                rot /= rot.norm();
            }
        }
    }

    fn attempt(&mut self) -> bool {
        // the correlation with the core tolerates about +-5 kHz: offsets 8 kHz apart, out to +-40 kHz
        const HYPS: [f64; 11] = [
            0.0, 8000.0, -8000.0, 16000.0, -16000.0, 24000.0, -24000.0, 32000.0, -32000.0, 40000.0,
            -40000.0,
        ];
        let h = HYPS[self.hyp];
        self.hyp = (self.hyp + 1) % HYPS.len();
        let first = self.produced() - ACQ_BLOCK as i64;
        let mut block = std::mem::take(&mut self.block);
        block.copy_from_slice(&self.at(first)[..ACQ_BLOCK]);
        Self::derotate(&mut block, h, self.sym_rate);
        let mut found = None;
        if let Some(r) = self.acq.run(&block, 0.20) {
            let mut extra = r.cfo_hz;
            if extra.abs() > 1000.0 {
                Self::derotate(&mut block, extra, self.sym_rate);
                if let Some(r2) = self.acq.run(&block, 0.20) {
                    extra += r2.cfo_hz;
                    found = Some((r2, extra));
                }
            } else {
                found = Some((r, extra));
            }
        }
        self.block = block;
        match found {
            Some((r, extra)) => {
                let cfo = self.cfo_hz + h + extra;
                self.start_track(&r, first + r.start as i64, cfo);
                true
            }
            None => false,
        }
    }

    fn start_track(&mut self, r: &AcqResult, start: i64, new_cfo: f64) {
        self.hdr = r.header;
        self.rotates = r.rotates;
        self.s = start;
        self.fnum = r.frame as i64;
        {
            let n0 = self.base.max(self.s - 256);
            let dph = -2.0 * std::f64::consts::PI * (new_cfo - self.cfo_hz) / self.sym_rate;
            let k0 = (n0 - self.base) as usize;
            Self::derotate_phase(&mut self.buf[k0..], dph);
            let n = self.produced() - n0;
            self.derot_phase = (self.derot_phase + dph * n as f64) % (2.0 * std::f64::consts::PI);
            self.cfo_hz = new_cfo;
        }
        self.est = HeaderEstimator::new(self.hdr);
        self.est_wide = HeaderEstimator::new(self.hdr);
        let hi = self.hdr.info();
        if hi.cyclic() {
            self.wide_max_pre = hi.prefix - 2;
            self.wide_post = hi.suffix - 2;
        } else {
            self.wide_max_pre = 110;
            self.wide_post = 118;
        }
        self.est_wide.set_window(self.wide_max_pre, self.wide_post);
        let pn945 = self.hdr == Header::Pn945;
        self.window_pre = self.wide_max_pre.min(if pn945 { 40 } else { 24 });
        self.window_post = self.wide_post.min(if pn945 { 160 } else { 100 });
        self.est.set_window(self.window_pre, self.window_post);
        self.since_wide = 1 << 20;
        self.have_a = false;
        self.have_wide = false;
        self.state = 1;
        self.lost_run = 0;
        self.loss_avg = 0.0;
        self.frames = 0;
        self.snr_init = false;
        self.time_jump_run = 0;
        self.takeover_run = 0;
        self.front.set_spacing(0.0);
        self.reset_si();
        self.chain = None;
        self.log.push(format!(
            "{} frames found ({}), carrier offset {:.0} Hz",
            hi.name,
            if self.rotates {
                "PN phase rotating"
            } else {
                "PN phase fixed"
            },
            self.cfo_hz
        ));
        self.drop_before(self.s - 2048);
    }

    fn derotate_phase(x: &mut [Complex32], dph: f64) {
        let step = Complex32::new(dph.cos() as f32, dph.sin() as f32);
        let mut rot = Complex32::new(1.0, 0.0);
        for (i, v) in x.iter_mut().enumerate() {
            *v *= rot;
            rot *= step;
            if i & 1023 == 1023 {
                rot /= rot.norm();
            }
        }
    }

    fn lose_lock(&mut self, why: &str) {
        self.log.push(format!("frame lock lost: {why}"));
        self.state = 0;
        self.have_a = false;
        self.reset_si();
        if self.chain.is_some() {
            self.events.push(TsEvent::Loss);
        }
        self.chain = None;
        self.since_attempt = 1 << 30;
        self.base = self.produced();
        self.buf.clear();
        self.front.set_spacing(0.0);
    }

    // ------------------------------------------------------------------ one signal frame
    fn phase_of(&self, f: i64) -> usize {
        if self.rotates {
            pn_phase(
                self.hdr,
                f.rem_euclid(self.hdr.info().frames_per_super as i64) as usize,
            )
        } else {
            0
        }
    }

    fn estimate_at(&mut self, s: i64, phase: usize, which_b: bool) {
        let k = (s - self.base).max(0) as usize;
        let (raw, clean) = if which_b {
            (&mut self.raw_b, &mut self.clean_b)
        } else {
            (&mut self.raw_a, &mut self.clean_a)
        };
        self.est.estimate(&self.buf[k..], phase, raw);
        *clean = raw.clone();
        clean.clean(raw.tap_var, 12.0);
    }

    fn adapt_window(&mut self, s: i64, phase: usize) {
        let k = (s - self.base).max(0) as usize;
        self.est_wide
            .estimate(&self.buf[k..], phase, &mut self.raw_w);
        self.clean_w = self.raw_w.clone();
        self.clean_w.clean(self.raw_w.tap_var, 12.0);
        self.have_wide = true;
        if self.clean_w.peak_power <= PEAK_NOISE_RATIO * self.raw_w.tap_var {
            return;
        }
        let lim = (self.clean_w.peak_power * 1e-4).max(12.0 * self.raw_w.tap_var);
        let (mut first, mut last) = (i32::MAX, i32::MIN);
        for (i, v) in self.clean_w.v.iter().enumerate() {
            if v.norm_sqr() > lim {
                let lag = i as i32 - self.clean_w.pre as i32;
                first = first.min(lag);
                last = last.max(lag);
            }
        }
        if first > last {
            return;
        }
        let pre = ((-first + 8 + 7).max(0) / 8 * 8).clamp(8, self.wide_max_pre as i32) as usize;
        let post = ((last + 24 + 15).max(0) / 16 * 16).clamp(32, self.wide_post as i32) as usize;
        if pre > self.window_pre
            || post > self.window_post
            || self.window_pre >= pre + 8
            || self.window_post >= post + 16
        {
            self.window_pre = pre;
            self.window_post = post;
            self.est.set_window(pre, post);
        }
    }

    /// [pos, pos + n) is a zero-filled gap: after the front end the zeros are a constant of one magnitude.
    fn silent_at(&self, pos: i64, n: usize) -> bool {
        let x = self.at(pos);
        let (mut mn, mut mx) = (f32::MAX, 0f32);
        for v in x.iter().take(n) {
            let m = v.norm_sqr();
            mn = mn.min(m);
            mx = mx.max(m);
            if mx > mn * 1.02 + 1e-12 {
                return false;
            }
        }
        n > 0 && x.len() >= n
    }

    fn relock_span(&self) -> i64 {
        let lh = self.hdr.info().length as i64;
        8 + lh + BODY as i64 + 2 * lh + 512 + self.est.post().max(self.est_wide.post()) as i64
    }

    fn erase_frame(&mut self) {
        if let Some(c) = self.chain.as_mut()
            && self.si_ok
        {
            c.skip_frame();
        }
    }

    /// False when more input is needed.
    fn process_frame(&mut self) -> bool {
        let hi = self.hdr.info();
        let lh = hi.length;
        let lf = (lh + BODY) as i64;
        if !self.ensure(self.s + lf + self.relock_span()) {
            return false;
        }
        let s2 = self.s + lf;
        let ph_a = self.phase_of(self.fnum);
        let ph_b = self.phase_of(self.fnum + 1);
        self.since_wide += 1;
        if self.since_wide >= 32 {
            self.since_wide = 0;
            self.adapt_window(s2, ph_b);
            self.have_a = false;
        }
        if !self.have_a {
            self.estimate_at(self.s, ph_a, false);
            self.have_a = true;
        }
        self.estimate_at(s2, ph_b, true);
        let good_a = self.clean_a.peak_power > PEAK_NOISE_RATIO * self.raw_a.tap_var;
        let good_b = self.clean_b.peak_power > PEAK_NOISE_RATIO * self.raw_b.tap_var;
        self.loss_avg = 0.95 * self.loss_avg + 0.05 * if good_a && good_b { 0.0 } else { 1.0 };
        self.frames += 1;
        if !good_b && self.silent_at(s2, lh) && self.silent_run < MAX_SILENT_FRAMES {
            self.silent_run += 1;
            self.erase_frame();
            self.have_a = false;
            self.s += lf;
            self.fnum += 1;
            return true;
        }
        self.silent_run = 0;
        if !good_b && self.relock(s2) {
            self.lost_run = 0;
            return true;
        }
        if !good_b {
            self.lost_run += 1;
            self.erase_frame();
            if self.lost_run >= LOST_FRAMES {
                self.lose_lock("no PN header");
                return true;
            }
            self.have_a = false;
            self.s += lf;
            self.fnum += 1;
            return true;
        }
        self.lost_run = 0;
        // samples lost inside this frame: the whole channel moved in this header
        if good_a && (self.clean_b.peak_index - self.clean_a.peak_index).abs() >= 4 {
            let sh = self.clean_b.peak_index - self.clean_a.peak_index;
            let (c1, off) = shape_offset(&self.clean_a, &self.clean_b, sh, 4);
            let (c0, _) = shape_offset(&self.clean_a, &self.clean_b, 0, 0);
            if c1 > 0.8 && off.abs() < 1.0 && c0 < 0.5 && self.relock(s2) {
                return true;
            }
        }
        self.timing(lf);
        // ---- the body
        let mut chips_a = [0i8; 945];
        let mut chips_b = [0i8; 945];
        pn_header(self.hdr, ph_a, &mut chips_a);
        pn_header(self.hdr, ph_b, &mut chips_b);
        let ha = if good_a {
            self.clean_a.clone()
        } else {
            self.clean_b.clone()
        };
        let h_amp = (hi.power_ratio / 2.0).sqrt();
        let try_ofdm = !self.si_ok || self.carriers == 3780;
        let try_single = !self.si_ok || self.carriers == 1;
        let body_at = self.s + lh as i64 - ha.pre as i64;
        let k = (body_at - self.base).max(0) as usize;
        if try_ofdm {
            self.eq.run(
                &self.buf[k..],
                &ha,
                &chips_a[..lh],
                &self.clean_b,
                &chips_b[..lh],
                lh,
                h_amp,
                &mut self.bins,
                &mut self.var,
            );
            let bb = body_bins();
            let b = &mut self.body[0];
            for i in 0..SI_SYMBOLS {
                b.si[i] = self.bins[bb.si[i] as usize];
                b.sivar[i] = self.var[bb.si[i] as usize];
            }
            for i in 0..DATA_SYMBOLS {
                b.data[i] = self.bins[bb.data[i] as usize];
                b.dvar[i] = self.var[bb.data[i] as usize];
            }
            normalise(b);
        }
        if try_single {
            self.eq1.run(
                &self.buf[k..],
                &ha,
                &chips_a[..lh],
                &self.clean_b,
                &chips_b[..lh],
                lh,
                h_amp,
                &mut self.sym1,
                &mut self.var1,
            );
            let b = &mut self.body[1];
            b.si.copy_from_slice(&self.sym1[..SI_SYMBOLS]);
            b.sivar.copy_from_slice(&self.var1[..SI_SYMBOLS]);
            b.data.copy_from_slice(&self.sym1[SI_SYMBOLS..]);
            b.dvar.copy_from_slice(&self.var1[SI_SYMBOLS..]);
            normalise(b);
        }
        let act = if self.si_ok && self.carriers == 1 {
            1
        } else {
            0
        };
        // a frame whose decisions are clearly worse than the header noise says gets the larger variance
        if self.si_ok {
            let b = &mut self.body[act];
            self.frame_err = decision_error(self.profile.map, &b.data, 3);
            let vm = b.dvar.iter().map(|&v| v as f64).sum::<f64>() / DATA_SYMBOLS as f64;
            let ratio = self.frame_err / vm.max(1e-9);
            if ratio > 1.5 {
                b.dvar.iter_mut().for_each(|v| *v *= ratio as f32);
            }
        }
        // ---- C/N from the header fit
        {
            let noise = 0.5 * (self.raw_a.noise + self.raw_b.noise) as f64;
            let chan = 0.5 * (self.clean_a.energy + self.clean_b.energy) as f64;
            let cn = if noise > 0.0 {
                10.0 * (chan / noise).max(1e-6).log10()
            } else {
                99.0
            };
            if cn.is_finite() {
                if !self.snr_init {
                    self.snr_pn = cn;
                    self.snr_init = true;
                } else {
                    self.snr_pn += 0.2 * (cn - self.snr_pn);
                }
            }
        }
        self.update_si(try_ofdm, try_single);
        let frames_per_sec = self.sym_rate / lf as f64;
        if !self.si_ok && self.frames >= 200 && self.snr_pn < -15.0 {
            self.lose_lock("signal too weak");
            return true;
        }
        if !self.si_ok && self.snr_pn < 6.0 && self.frames as f64 > 1.5 * frames_per_sec {
            self.lose_lock("no system information");
            return true;
        }
        if !self.si_ok
            && self.snr_pn >= 6.0
            && self.flips < 4
            && self.frames as f64 > 0.4 * frames_per_sec
        {
            self.flip_req = true;
            return false;
        }
        if self.si_ok {
            self.mer_avg += 0.3 * (10.0 * (1.0 / self.frame_err.max(1e-9)).log10() - self.mer_avg);
            if self.chain.is_none() {
                self.chain = Some(FecChain::new(self.profile, self.hdr, self.sym_rate));
                self.since_flush = 0;
            }
            let erase = self.time_jump_run > 0 && self.pending_jump == 0;
            let act_idx = act;
            if let Some(c) = self.chain.as_mut() {
                if erase {
                    c.skip_frame();
                } else {
                    let b = &self.body[act_idx];
                    c.push_frame(&b.data, &b.dvar);
                }
            }
            self.since_flush += 1;
            if self.since_flush >= FLUSH_FRAMES {
                self.since_flush = 0;
                self.flush();
            }
        }
        self.update_cells();
        self.update_cir();
        // ---- carrier offset: the phase of the channel from one header to the next
        if self.clean_a.pre == self.clean_b.pre && self.clean_a.v.len() == self.clean_b.v.len() {
            let mut z = C64::new(0.0, 0.0);
            let (mut ea, mut eb) = (0f64, 0f64);
            for (a, b) in self.clean_a.v.iter().zip(self.clean_b.v.iter()) {
                let (a, b) = (
                    C64::new(a.re as f64, a.im as f64),
                    C64::new(b.re as f64, b.im as f64),
                );
                z += b * a.conj();
                ea += a.norm_sqr();
                eb += b.norm_sqr();
            }
            if z.norm() > 0.0 && z.norm() > 0.7 * (ea * eb).sqrt() {
                let df = z.arg() * self.sym_rate / (2.0 * std::f64::consts::PI * lf as f64);
                self.cfo_hz = (self.cfo_hz + 0.25 * df).clamp(-55000.0, 55000.0);
            }
        }
        // ---- advance
        self.s += lf + self.pending_jump;
        self.fnum += 1;
        if self.pending_jump != 0 {
            self.have_a = false;
        } else {
            std::mem::swap(&mut self.clean_a, &mut self.clean_b);
            std::mem::swap(&mut self.raw_a, &mut self.raw_b);
        }
        self.pending_jump = 0;
        self.drop_before(self.s - 2048);
        true
    }

    /// The frame grid follows its reference path: normally the strongest tap; with two paths of similar strength it sticks to
    /// the one it has, and only a path that has been clearly stronger for a while takes over.
    fn timing(&mut self, lf: i64) {
        let cb = &self.clean_b;
        let lt = cb.v.len();
        let frac = |i: usize| -> f64 {
            if i == 0 || i + 1 >= lt {
                return 0.0;
            }
            let (a, b, c) = (
                cb.v[i - 1].norm() as f64,
                cb.v[i].norm() as f64,
                cb.v[i + 1].norm() as f64,
            );
            let den = a - 2.0 * b + c;
            if den.abs() > 1e-12 {
                (0.5 * (a - c) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            }
        };
        let peak_ref = (cb.peak_index + cb.pre as i32).max(0) as usize;
        let mut r = peak_ref;
        if self.frames > 3 && lt > 0 {
            let (mut lp, mut lpw) = (usize::MAX, 0f32);
            for i in cb.pre.saturating_sub(3)..=(cb.pre + 3).min(lt - 1) {
                let pw = cb.v[i].norm_sqr();
                if pw > lpw {
                    lpw = pw;
                    lp = i;
                }
            }
            if lp != usize::MAX && lpw * 2.0 >= cb.peak_power {
                r = lp;
                self.takeover_run = 0;
            } else if lp != usize::MAX && lpw > 12.0 * self.raw_b.tap_var && {
                self.takeover_run += 1;
                self.takeover_run < 16
            } {
                r = lp;
            } else {
                self.takeover_run = 0;
            }
        }
        let e = (r as f64 - cb.pre as f64)
            + if r == peak_ref {
                cb.peak_frac as f64
            } else {
                frac(r)
            };
        let mut j = 0i64;
        if e.abs() >= 1.5 {
            self.time_jump_run += 1;
            if self.time_jump_run >= 3 || e.abs() < 4.0 {
                j = e.round() as i64;
            }
        } else {
            self.time_jump_run = 0;
        }
        let ef = if e.abs() >= 1.5 && j == 0 {
            0.0
        } else {
            e - j as f64
        };
        self.front.shift(0.20 * ef);
        let sp = self.front.spacing() + 0.015 * ef / lf as f64;
        self.front.set_spacing(sp.clamp(-3e-4, 3e-4));
        self.pending_jump = j;
        self.peak_off_us = (e / (self.sym_rate / 1e6)) as f32;
    }

    /// After lost samples the new grid sits a fraction of a symbol off the old sampling instants: the symbols from shortly
    /// before the new header on are taken again at moved instants.
    fn regrid(&mut self, new_s: i64, frac: f64) {
        if frac.abs() < 0.02 {
            return;
        }
        let t0 = self.base.max(new_s - 512);
        let k = self.produced() - t0;
        if k as f64 * self.front.ratio() + 64.0 > HISTORY as f64 {
            return;
        }
        self.buf.truncate((t0 - self.base) as usize);
        self.front.shift(-(k as f64) + frac);
        let dph = -2.0 * std::f64::consts::PI * self.cfo_hz / self.sym_rate;
        self.derot_phase = (self.derot_phase - dph * k as f64) % (2.0 * std::f64::consts::PI);
    }

    /// Samples lost on the way in: the next header is looked for over the frame before the expected one, under every
    /// super-frame number up to MAX_LOST frames on; the frames lost are erased in the decoder, which stays in step.
    fn relock(&mut self, s2: i64) -> bool {
        let hi = self.hdr.info();
        let lh = hi.length as i64;
        let lf = lh + BODY as i64;
        let lo = if self.lost_run > 0 {
            s2 - lf - 16
        } else {
            s2 - lf + lh
        };
        let hi_pos = s2 + 8;
        if lo - 512 < self.base {
            return false;
        }
        if !self.ensure(s2 + self.relock_span()) {
            return false;
        }
        let n_pos = (hi_pos - lo + 1) as usize;
        let clen = lh as usize;
        let x: Vec<Complex32> = self.at(lo)[..n_pos + clen].to_vec();
        let pw = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / (n_pos + clen) as f64;
        let (mut q_lo, mut q_hi) = (0usize, n_pos - 1);
        if hi.cyclic() {
            let p = hi.core;
            let w = clen - p;
            let cw = |i: usize| C64::new(x[i].re as f64, x[i].im as f64);
            let mut acc = C64::new(0.0, 0.0);
            for t in 0..w {
                acc += cw(t) * cw(t + p).conj();
            }
            let (mut best_c, mut q0) = (-1f64, 0usize);
            for q in 0..n_pos {
                let c = acc.norm_sqr();
                if c > best_c {
                    best_c = c;
                    q0 = q;
                }
                if q + w + p < n_pos + clen {
                    acc += cw(q + w) * cw(q + w + p).conj() - cw(q) * cw(q + p).conj();
                }
            }
            q_lo = q0.saturating_sub(48);
            q_hi = (q0 + 48).min(n_pos - 1);
        }
        let nm = if self.rotates { MAX_LOST } else { 1 };
        let mut m_best = vec![0f64; nm];
        let mut m_pos = vec![0i64; nm];
        let mut best = 0f64;
        let mut chips = [0i8; 945];
        let mut seen = std::collections::HashSet::new();
        for m in 0..nm {
            let ph = self.phase_of(self.fnum + 1 + m as i64);
            if !seen.insert(ph) {
                continue;
            }
            pn_header(self.hdr, ph, &mut chips);
            for q in q_lo..=q_hi {
                let (mut sr, mut si) = (0f32, 0f32);
                for t in 0..clen {
                    sr += x[q + t].re * chips[t] as f32;
                    si += x[q + t].im * chips[t] as f32;
                }
                let c = sr as f64 * sr as f64 + si as f64 * si as f64;
                if c > m_best[m] {
                    m_best[m] = c;
                    m_pos[m] = lo + q as i64;
                }
            }
            best = best.max(m_best[m]);
        }
        if !(best > 30.0 * clen as f64 * pw) {
            return false;
        }
        let mut raw = Taps::default();
        let mut raw2 = Taps::default();
        let (mut best_m, mut new_s, mut new_frac, mut best_off) = (usize::MAX, 0i64, 0f64, 1e9f64);
        for m in 0..nm {
            if m_best[m] < 0.5 * best || m_best[m] == 0.0 {
                continue;
            }
            let k = (m_pos[m] - self.base) as usize;
            let ph = self.phase_of(self.fnum + 1 + m as i64);
            self.est.estimate(&self.buf[k..], ph, &mut raw);
            let mut clean = raw.clone();
            clean.clean(raw.tap_var, 12.0);
            if clean.peak_power <= PEAK_NOISE_RATIO * raw.tap_var {
                continue;
            }
            let s1 = m_pos[m] + clean.peak_index as i64;
            let k2 = s1 + lf - self.base;
            if k2 < 0 || (k2 as usize) + lh as usize + 8 > self.buf.len() {
                continue;
            }
            let ph2 = self.phase_of(self.fnum + 2 + m as i64);
            self.est.estimate(&self.buf[k2 as usize..], ph2, &mut raw2);
            let mut clean2 = raw2.clone();
            clean2.clean(raw2.tap_var, 12.0);
            if clean2.peak_power <= PEAK_NOISE_RATIO * raw2.tap_var {
                continue;
            }
            let (c, off) = shape_offset(&clean, &clean2, -clean.peak_index, 4);
            if c < 0.6 || off.abs() > 0.7 {
                continue;
            }
            if off.abs() < best_off - 0.3 {
                best_off = off.abs();
                best_m = m;
                new_s = s1;
                new_frac = clean.peak_frac as f64;
            }
        }
        if best_m == usize::MAX {
            return false;
        }
        if new_s == s2 && best_m == 0 {
            return false;
        }
        for _ in 0..=best_m {
            self.erase_frame();
        }
        self.events.push(TsEvent::Loss);
        self.log.push(format!(
            "samples lost: frame grid moved by {} symbols, {} frame(s) erased",
            new_s - s2 - best_m as i64 * lf,
            best_m + 1
        ));
        self.relocks += 1;
        self.s = new_s;
        self.fnum += 1 + best_m as i64;
        self.have_a = false;
        self.time_jump_run = 0;
        self.takeover_run = 0;
        self.since_wide = 1 << 20;
        self.regrid(new_s, new_frac);
        self.drop_before(self.s - 2048);
        true
    }

    // ------------------------------------------------------------------ system information
    fn update_si(&mut self, try_ofdm: bool, try_single: bool) {
        let idx0 = if try_ofdm {
            let b = &mut self.body[0];
            b.tracker.update(&b.si, &b.sivar)
        } else {
            None
        };
        let idx1 = if try_single {
            let b = &mut self.body[1];
            b.tracker.update(&b.si, &b.sivar)
        } else {
            None
        };
        let mut k = None;
        if idx0.is_some() {
            k = Some(0);
        }
        if idx1.is_some()
            && (k.is_none() || self.body[1].tracker.score > self.body[0].tracker.score)
        {
            k = Some(1);
        }
        if let Some(k) = k {
            let idx = if k == 0 { idx0 } else { idx1 }.unwrap_or(3);
            let mode = if k == 0 { 3780 } else { 1 };
            let change = !self.si_ok
                || ((self.si_index != idx || self.carriers != mode)
                    && self.body[k].tracker.run >= 40);
            if change && let Some(p) = profile_from_si(idx) {
                self.si_ok = true;
                self.si_index = idx;
                self.profile = p;
                self.carriers = mode;
                self.si_lost = 0;
                self.chain = None;
                self.log.push(format!(
                    "system information: {}, rate {}, interleaver mode {} (index {}), {}",
                    mapping_name(p.map),
                    rate_name(p.rate),
                    if p.mode2 { 2 } else { 1 },
                    idx,
                    if mode == 1 {
                        "single carrier"
                    } else {
                        "multi-carrier"
                    }
                ));
            }
        }
        if self.si_ok {
            let b = &self.body[if self.carriers == 1 { 1 } else { 0 }];
            if b.tracker.score < 0.25 {
                self.si_lost += 1;
            } else {
                self.si_lost = 0;
            }
            if self.si_lost >= 400 {
                self.log.push("system information lost".into());
                self.si_ok = false;
                self.si_lost = 0;
                self.carriers = 3780;
                for b in self.body.iter_mut() {
                    b.tracker.reset();
                }
                self.chain = None;
            }
        }
    }

    // ------------------------------------------------------------------ displays
    fn update_cells(&mut self) {
        let b = &self.body[if self.si_ok && self.carriers == 1 {
            1
        } else {
            0
        }];
        self.cells.clear();
        self.cells.extend(b.data.iter().step_by(2).copied());
    }

    fn update_cir(&mut self) {
        let wide =
            self.have_wide && self.clean_w.peak_power > PEAK_NOISE_RATIO * self.raw_w.tap_var;
        let t = if wide { &self.clean_w } else { &self.clean_b };
        let l = t.v.len();
        let pk = t.peak_power.max(1e-20);
        self.cir.clear();
        self.cir.extend(t.v.iter().take(512).map(|v| {
            let p = v.norm_sqr();
            if p > 0.0 {
                (10.0 * (p / pk).log10()).max(-80.0)
            } else {
                -80.0
            }
        }));
        self.cir_first = -(t.pre as i32);
        let (mut lo, mut hi) = (l, None);
        for (i, v) in t.v.iter().enumerate() {
            if v.norm_sqr() > pk * 1e-3 {
                lo = lo.min(i);
                hi = Some(i);
            }
        }
        self.echo_span_us = match hi {
            Some(h) if h >= lo => (h - lo) as f32 / (self.sym_rate / 1e6) as f32,
            _ => 0.0,
        };
    }

    /// Decodes the codewords waiting in the channel decoder.
    pub fn flush(&mut self) {
        let produced = self.produced();
        let Some(c) = self.chain.as_mut() else { return };
        let mut good = false;
        for r in c.flush() {
            match r {
                Some(p) => {
                    self.events.push(TsEvent::Packets(p));
                    good = true;
                }
                None => self.events.push(TsEvent::Loss),
            }
        }
        if good {
            self.last_good_at = produced;
        }
        self.stats_keep = c.stats();
    }

    pub fn telemetry(&self) -> Telemetry {
        let ts_lock = self.chain.is_some()
            && self.produced() - self.last_good_at < (self.sym_rate * 0.7) as i64;
        Telemetry {
            state: if self.state == 0 {
                0
            } else if ts_lock {
                2
            } else {
                1
            },
            header: (self.state != 0).then_some(self.hdr),
            rotates: self.rotates,
            carriers: if self.si_ok { self.carriers } else { 0 },
            profile: self.si_ok.then_some(self.profile),
            si_index: if self.si_ok { self.si_index } else { 0 },
            si_score: if self.si_ok {
                self.body[if self.carriers == 1 { 1 } else { 0 }]
                    .tracker
                    .score
            } else {
                self.body[0].tracker.score.max(self.body[1].tracker.score)
            },
            cfo_hz: self.cfo_hz,
            snr_pn_db: if self.state == 0 {
                0.0
            } else {
                self.snr_pn as f32
            },
            mer_db: if self.si_ok { self.mer_avg as f32 } else { 0.0 },
            clock_ppm: self.front.spacing() * 1e6,
            echo_span_us: self.echo_span_us,
            peak_offset_us: self.peak_off_us,
            frames: self.frames,
            frame_loss_pct: (100.0 * self.loss_avg) as f32,
            net_mbps: if self.si_ok {
                (net_bitrate(self.hdr, &self.profile, self.sym_rate) / 1e6) as f32
            } else {
                0.0
            },
            stats: self.stats_keep,
            ts_lock,
            mirrored: self.mirror,
        }
    }
}

impl Default for DtmbCore {
    fn default() -> Self {
        Self::new()
    }
}

/// The gain of the body against the header, taken out of the symbols and their variances.
fn normalise(b: &mut Body) {
    let mut p = 0f64;
    let mut nv = 0f64;
    for (d, v) in b.data.iter().zip(b.dvar.iter()) {
        p += d.norm_sqr() as f64;
        nv += v.min(4.0) as f64;
    }
    p /= DATA_SYMBOLS as f64;
    nv /= DATA_SYMBOLS as f64;
    let x = (p - nv).max(0.05).sqrt();
    let g = b.gain.update(if x.is_finite() { x } else { 1.0 });
    let gi = (1.0 / g) as f32;
    let gi2 = gi * gi;
    for (d, v) in b.data.iter_mut().zip(b.dvar.iter_mut()) {
        *d *= gi;
        *v = (*v * gi2).max(1e-6);
    }
    for (d, v) in b.si.iter_mut().zip(b.sivar.iter_mut()) {
        *d *= gi;
        *v = (*v * gi2).max(1e-6);
    }
}

/// Where the channel of b sits against that of a moved by `shift` symbols: the best match (1 = the same shape) of the tap
/// powers (summed over three taps) over offsets of up to r symbols, and that offset to a fraction of a symbol.
fn shape_offset(a: &Taps, b: &Taps, shift: i32, r: i32) -> (f64, f64) {
    let smooth = |t: &Taps| -> Vec<f64> {
        let l = t.v.len() as i64;
        (0..l)
            .map(|k| {
                (-1..=1)
                    .filter(|d| k + d >= 0 && k + d < l)
                    .map(|d| t.v[(k + d) as usize].norm_sqr() as f64)
                    .sum()
            })
            .collect()
    };
    let pa = smooth(a);
    let pb = smooth(b);
    let ea: f64 = pa.iter().map(|x| x * x).sum();
    let eb: f64 = pb.iter().map(|x| x * x).sum();
    let r = r.clamp(0, 4);
    let mut c = [0f64; 9];
    for d in -r..=r {
        let mut num = 0.0;
        for (k, &x) in pa.iter().enumerate() {
            let k2 = k as i64 - a.pre as i64 + b.pre as i64 + shift as i64 + d as i64;
            if k2 >= 0 && (k2 as usize) < pb.len() {
                num += x * pb[k2 as usize];
            }
        }
        c[(d + r) as usize] = num / (ea * eb).max(1e-30).sqrt();
    }
    let mut bi = 0usize;
    for i in 1..=(2 * r) as usize {
        if c[i] > c[bi] {
            bi = i;
        }
    }
    let mut off = bi as f64 - r as f64;
    if bi > 0 && bi < (2 * r) as usize {
        let den = c[bi - 1] - 2.0 * c[bi] + c[bi + 1];
        if den.abs() > 1e-12 {
            off += (0.5 * (c[bi - 1] - c[bi + 1]) / den).clamp(-0.5, 0.5);
        }
    }
    (c[bi], off)
}

/// Measures the occupied width of the input (8 or 6 MHz) from its average spectrum.
pub struct WidthMeter {
    rate: f64,
    fft: Fft,
    buf: Vec<Complex32>,
    pow: Vec<f64>,
    frames: u32,
    voted: u32,
    votes: u32,
    /// The width found (8 or 6), 0 while not measured.
    pub found: u32,
}

const WN: usize = 4096;

impl WidthMeter {
    pub fn new(rate: f64) -> Self {
        WidthMeter {
            rate,
            fft: Fft::new(WN),
            buf: Vec::with_capacity(WN),
            pow: vec![0.0; WN],
            frames: 0,
            voted: 0,
            votes: 0,
            found: 0,
        }
    }

    pub fn reset(&mut self) {
        self.buf.clear();
        self.pow.iter_mut().for_each(|p| *p = 0.0);
        self.frames = 0;
        self.votes = 0;
        self.found = 0;
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if self.rate < 8.5e6 {
            return;
        }
        for &v in x {
            self.buf.push(v);
            if self.buf.len() < WN {
                continue;
            }
            for (k, b) in self.buf.iter_mut().enumerate() {
                *b *=
                    (0.5 - 0.5 * (2.0 * std::f64::consts::PI * k as f64 / WN as f64).cos()) as f32;
            }
            self.fft.forward(&mut self.buf);
            for (p, b) in self.pow.iter_mut().zip(self.buf.iter()) {
                *p += b.norm_sqr() as f64;
            }
            self.buf.clear();
            self.frames += 1;
            if self.frames < 16 {
                continue;
            }
            self.frames = 0;
            let mut s = self.pow.clone();
            s.rotate_left(WN / 2);
            let mut sorted = s.clone();
            sorted.sort_by(|a, b| a.total_cmp(b));
            let fl = sorted[WN / 10].max(1e-30);
            let top = sorted[WN * 9 / 10];
            self.pow.iter_mut().for_each(|p| *p = 0.0);
            if !(top >= fl * 8.0) {
                self.votes = 0;
                continue;
            }
            let thr = (fl * top).sqrt();
            let lo = s.iter().position(|&v| v > thr);
            let hi = s.iter().rposition(|&v| v > thr);
            let (Some(lo), Some(hi)) = (lo, hi) else {
                continue;
            };
            let w_mhz = (hi - lo + 1) as f64 * self.rate / WN as f64 / 1e6;
            let v = if w_mhz > 6.8 { 8 } else { 6 };
            if v == self.voted {
                self.votes += 1;
            } else {
                self.voted = v;
                self.votes = 1;
            }
            if self.votes >= 3 {
                self.found = v;
            }
        }
    }
}
