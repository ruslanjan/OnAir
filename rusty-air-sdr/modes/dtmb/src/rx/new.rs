// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn reset_si(&mut self) {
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

    pub(super) fn produced(&self) -> i64 {
        self.base + self.buf.len() as i64
    }

    pub(super) fn at(&self, i: i64) -> &[Complex32] {
        let k = (i - self.base).clamp(0, self.buf.len() as i64) as usize;
        &self.buf[k..]
    }

    pub(super) fn pull_more(&mut self, want: usize) -> usize {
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

    pub(super) fn ensure(&mut self, up_to: i64) -> bool {
        while self.produced() < up_to {
            let want = (up_to - self.produced()) as usize;
            if self.pull_more(want) == 0 {
                return false;
            }
        }
        true
    }

    pub(super) fn drop_before(&mut self, idx: i64) {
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

    pub(super) fn check_flip(&mut self) {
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

    pub(super) fn run(&mut self) {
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
    pub(super) fn search(&mut self) {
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

    pub(super) fn derotate(block: &mut [Complex32], hz: f64, sym_rate: f64) {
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

    pub(super) fn attempt(&mut self) -> bool {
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

    pub(super) fn start_track(&mut self, r: &AcqResult, start: i64, new_cfo: f64) {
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

    pub(super) fn derotate_phase(x: &mut [Complex32], dph: f64) {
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

    pub(super) fn lose_lock(&mut self, why: &str) {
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
    pub(super) fn phase_of(&self, f: i64) -> usize {
        if self.rotates {
            pn_phase(
                self.hdr,
                f.rem_euclid(self.hdr.info().frames_per_super as i64) as usize,
            )
        } else {
            0
        }
    }

    pub(super) fn estimate_at(&mut self, s: i64, phase: usize, which_b: bool) {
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
}
