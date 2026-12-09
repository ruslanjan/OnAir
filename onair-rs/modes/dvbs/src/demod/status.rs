// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn block(&mut self, x: &[Complex32], sink: &mut dyn DemodSink) {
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

    pub(super) fn min_auto_rate(&self, fft: usize) -> f64 {
        (self.fs / fft as f64 * 24.0).max(10e3)
    }

    pub(super) fn do_search(&mut self) {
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

    pub(super) fn search_narrow(&mut self) -> bool {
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

    pub(super) fn start_front(&mut self, r: SpectrumResult, rs: f64) {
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

    pub(super) fn configure_front(&mut self, rs: f64) {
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

    pub(super) fn back_to_search(&mut self) {
        self.pending.clear();
        self.mode = Mode::Search;
        self.front = None;
        self.spec.reset();
        self.nspec.reset();
        self.raw.clear();
        self.hunt_buf.clear();
        self.s2.reset();
    }

    pub(super) fn run_front(&mut self, x: &[Complex32], sink: &mut dyn DemodSink) {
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
}
