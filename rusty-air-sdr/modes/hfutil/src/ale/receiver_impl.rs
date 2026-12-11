// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl AleReceiver {
    pub fn new() -> Self {
        let mut r = AleReceiver {
            usb: UsbFront::new(),
            aud: Vec::new(),
            ring: vec![0.0; AUDIO_N],
            na: 0,
            hsym: vec![0; HOP_N],
            hq: vec![0.0; HOP_N],
            hbest: vec![0.0; HOP_N],
            hother: vec![0.0; HOP_N],
            nh: 0,
            afc: 0.0,
            tw_afc: 1e9,
            twc: vec![[0.0; SPS]; 8],
            tws: vec![[0.0; SPS]; 8],
            fft: FftC::new(SPEC_N),
            sp_pow: vec![0.0; SPEC_N],
            sp_next: SPEC_N as i64,
            sp_blocks: 0,
            sp_last_word: 0,
            sp_cand: 1e9,
            locked: false,
            acq: false,
            acq_end: 0,
            next: 0,
            best_h: -1,
            best: Word::default(),
            best_m: -1e9,
            misses: 0,
            asm: Assembler::default(),
            tx_time: 0.0,
            tx_vote: 0,
            tx_words: 0,
            tx_snr: 0.0,
            events: Vec::new(),
            stations: Vec::new(),
            learned_nets: Vec::new(),
            nets: Vec::new(),
            dial_hz: 0.0,
            words_ok: 0,
            words_missed: 0,
            last_snr: 0.0,
            level: -200.0,
            calls: 0,
            pending_words: String::new(),
            pending_events: Vec::new(),
            stations_changed: false,
        };
        r.set_twiddles();
        r
    }

    /// Addresses known to be nets: calls to them are net calls at once.
    pub fn set_nets(&mut self, nets: Vec<String>) {
        self.nets = nets;
    }

    pub fn events(&self) -> &[AleEvent] {
        &self.events
    }

    pub(super) fn set_twiddles(&mut self) {
        self.tw_afc = self.afc;
        for k in 0..8 {
            let f = TONE0 + TONE_STEP * k as f64 + self.afc;
            for n in 0..SPS {
                let a = 2.0 * PI * f * n as f64 / FS;
                self.twc[k][n] = a.cos() as f32;
                self.tws[k][n] = a.sin() as f32;
            }
        }
    }

    pub(super) fn time_of(&self, sample: i64) -> f64 {
        sample as f64 / FS
    }

    pub(super) fn measure(&mut self) {
        if (self.afc - self.tw_afc).abs() > 1.0 {
            self.set_twiddles();
        }
        let mut p = [0f32; 8];
        let s0 = self.na - SPS as i64;
        for k in 0..8 {
            let (mut re, mut im) = (0f32, 0f32);
            for n in 0..SPS {
                let v = self.ring[((s0 + n as i64) as usize) & (AUDIO_N - 1)];
                re += v * self.twc[k][n];
                im -= v * self.tws[k][n];
            }
            p[k] = re * re + im * im;
        }
        let mut b = 0;
        let mut tot = 0f32;
        for k in 0..8 {
            tot += p[k];
            if p[k] > p[b] {
                b = k;
            }
        }
        let i = (self.nh as usize) & (HOP_N - 1);
        self.hsym[i] = tribit(b) as u8;
        self.hq[i] = if tot > 0.0 { p[b] / tot } else { 0.0 };
        self.hbest[i] = p[b];
        self.hother[i] = (tot - p[b]) / 7.0;
    }

    pub(super) fn candidate(&self, h: i64) -> (Word, f32) {
        let mut bits = [0u8; 147];
        let mut q = 0f32;
        for s in 0..WORD_SYMBOLS {
            let i = ((h - (WORD_SYMBOLS - 1 - s) as i64 * HPS) as usize) & (HOP_N - 1);
            let tb = self.hsym[i];
            bits[3 * s] = (tb >> 2) & 1;
            bits[3 * s + 1] = (tb >> 1) & 1;
            bits[3 * s + 2] = tb & 1;
            q += self.hq[i];
        }
        let w = decode_bits(&bits);
        let m = q - 1.5 * (w.vote_errs + w.golay_errs) as f32 + if w.stuff_ok { 0.5 } else { 0.0 };
        (w, m)
    }

    /// The tone offset of a word: power at its tones plus d, d = -60 .. 60 Hz.
    pub(super) fn offset_of(&self, h: i64) -> f64 {
        const KD: usize = 13;
        let mut e = [0f64; KD];
        for s in 0..WORD_SYMBOLS {
            let hh = h - (WORD_SYMBOLS - 1 - s) as i64 * HPS;
            let k = tone(self.hsym[(hh as usize) & (HOP_N - 1)] as i32);
            let s0 = HOP as i64 * hh;
            if self.na - s0 > AUDIO_N as i64 - 8 || s0 < 0 {
                return 0.0;
            }
            for (d, ed) in e.iter_mut().enumerate() {
                let f = TONE0 + TONE_STEP * k as f64 + self.afc + 10.0 * (d as f64 - 6.0);
                let w = -2.0 * PI * f / FS;
                let (mut re, mut im) = (0f64, 0f64);
                for n in 0..SPS {
                    let v = self.ring[((s0 + n as i64) as usize) & (AUDIO_N - 1)] as f64;
                    let a = w * n as f64;
                    re += v * a.cos();
                    im += v * a.sin();
                }
                *ed += re * re + im * im;
            }
        }
        let mut b = 0;
        for d in 1..KD {
            if e[d] > e[b] {
                b = d;
            }
        }
        let mut frac = 0.0;
        if b > 0 && b < KD - 1 {
            let den = e[b - 1] - 2.0 * e[b] + e[b + 1];
            if den < 0.0 {
                frac = 0.5 * (e[b - 1] - e[b + 1]) / den;
            }
        }
        10.0 * (b as f64 - 6.0 + frac.clamp(-0.5, 0.5))
    }

    pub(super) fn emit(&mut self, w: &Word, h: i64) {
        let end_sample = SPS as i64 + HOP as i64 * h;
        let time = self.time_of(end_sample) - TW;
        let (mut sb, mut so) = (0f64, 0f64);
        for s in 0..WORD_SYMBOLS as i64 {
            let i = ((h - s * HPS) as usize) & (HOP_N - 1);
            sb += self.hbest[i] as f64;
            so += self.hother[i] as f64;
        }
        let snr = if so > 0.0 {
            ((sb - so) / so).max(1e-3) * BAUD / 3000.0
        } else {
            1e-3
        };
        let snr_db = (10.0 * snr.log10()) as f32;
        let d = self.offset_of(h);
        self.afc = (self.afc + 0.5 * d).clamp(-SEARCH_HZ, SEARCH_HZ);
        self.sp_last_word = self.na;
        if self.asm.is_empty() {
            self.tx_time = time;
            self.tx_vote = 0;
            self.tx_words = 0;
            self.tx_snr = 0.0;
        }
        self.asm.add(w);
        self.tx_vote += w.vote_errs;
        self.tx_words += 1;
        self.tx_snr += snr_db as f64;
        self.words_ok += 1;
        self.last_snr = snr_db;
        if self.pending_words.len() < 4000 {
            self.pending_words.push_str(&format!(
                "{:>8.3} s  {:<4} {}  (vote {}, Golay {})\n",
                time,
                type_name(w.typ),
                printable(&w.text()),
                w.vote_errs,
                w.golay_errs
            ));
        }
    }

    pub(super) fn is_net(&self, a: &str) -> bool {
        self.nets
            .iter()
            .chain(self.learned_nets.iter())
            .any(|n| n == a)
    }

    /// End the transmission in progress (two missed words, or the end of a recording).
    pub fn end_tx(&mut self) {
        self.locked = false;
        self.acq = false;
        self.misses = 0;
        if self.asm.is_empty() {
            return;
        }
        let c = self.asm.finish();
        if c.kind == CallKind::Unknown {
            return;
        }
        let mut to = c.to.join(", ");
        for t in &c.thru {
            if !to.is_empty() {
                to.push_str(", ");
            }
            to.push_str(t);
        }
        let mut e = AleEvent {
            time: self.tx_time,
            dial_hz: self.dial_hz,
            from: c.from.clone(),
            to,
            typ: c.kind.name().to_string(),
            tis: c.conclusion == TIS,
            amd: c.amd.clone(),
            cmd: c.cmds.join("; "),
            ber: if self.tx_words > 0 {
                self.tx_vote as f32 / (147.0 * self.tx_words as f32)
            } else {
                0.0
            },
            snr_db: if self.tx_words > 0 {
                (self.tx_snr / self.tx_words as f64) as f32
            } else {
                0.0
            },
            cfo_hz: self.afc as f32,
            words: self.tx_words,
        };
        if c.kind == CallKind::Individual && c.to.len() == 1 && !c.from.is_empty() {
            let to = c.to[0].clone();
            if self.is_net(&to) {
                e.typ = "Net".into();
            } else {
                let mut learned = None;
                for it in self.events.iter_mut().rev() {
                    if e.time - it.time > 20.0 {
                        break;
                    }
                    if it.from != to {
                        continue; // the called station's last transmission decides
                    }
                    if (it.typ == "Individual" || it.typ == "Net") && it.to == c.from {
                        e.typ = "Response".into();
                    } else if it.typ == "Response" && it.to == c.from {
                        e.typ = "Ack".into();
                    } else if (it.typ == "Individual" || it.typ == "Net")
                        && it.to != c.from
                        && !it.to.contains(',')
                    {
                        // a station other than the one called answers: the call went to a net
                        e.typ = "Net response".into();
                        if it.typ != "Net" {
                            it.typ = "Net".into();
                            learned = Some(it.to.clone());
                        }
                    }
                    break;
                }
                if let Some(n) = learned
                    && !self.is_net(&n)
                    && self.learned_nets.len() < 100
                {
                    self.learned_nets.push(n);
                }
            }
        }
        self.events.push(e.clone());
        if self.events.len() > EVENTS_KEEP {
            self.events.remove(0);
        }
        if !e.from.is_empty() {
            match self.stations.iter_mut().find(|s| s.address == e.from) {
                Some(s) => {
                    s.count += 1;
                    s.last = e.time;
                    s.dial = e.dial_hz;
                    s.snr = e.snr_db;
                    s.ber = e.ber;
                    s.typ = e.typ.clone();
                }
                None => self.stations.push(Station {
                    address: e.from.clone(),
                    last: e.time,
                    dial: e.dial_hz,
                    count: 1,
                    snr: e.snr_db,
                    ber: e.ber,
                    typ: e.typ.clone(),
                }),
            }
            self.stations.sort_by(|a, b| b.last.total_cmp(&a.last));
            self.stations.truncate(STATIONS_KEEP);
            self.stations_changed = true;
        }
        self.calls += 1;
        self.pending_events.push(e);
    }

    pub(super) fn spectrum(&mut self) {
        let s0 = self.na - SPEC_N as i64;
        let mut b: Vec<Complex32> = (0..SPEC_N)
            .map(|n| {
                let w = 0.5 - 0.5 * (2.0 * PI * n as f64 / SPEC_N as f64).cos();
                Complex32::new(
                    self.ring[((s0 + n as i64) as usize) & (AUDIO_N - 1)] * w as f32,
                    0.0,
                )
            })
            .collect();
        self.fft.forward(&mut b);
        let a = if self.sp_blocks < 8 {
            1.0 / (self.sp_blocks + 1) as f32
        } else {
            0.125
        };
        for k in 0..SPEC_N / 2 {
            let p = b[k].norm_sqr();
            if p.is_finite() {
                self.sp_pow[k] += a * (p - self.sp_pow[k]);
            }
        }
        self.sp_blocks += 1;
        if self.locked || self.acq || self.sp_blocks < 4 || self.sp_blocks & 3 != 0 {
            return;
        }
        let bin = FS / SPEC_N as f64;
        let band = |f: f64| {
            let c = (f / bin).round() as i64;
            let mut e = 0.0f64;
            for k in c - 4..=c + 4 {
                if k > 0 && k < SPEC_N as i64 / 2 {
                    e += self.sp_pow[k as usize] as f64;
                }
            }
            e
        };
        let (mut best, mut best_d, mut best_out) = (-1e300, 0.0, 0.0);
        let mut d = -SEARCH_HZ;
        while d <= SEARCH_HZ + 1e-9 {
            let inb: f64 = (0..8).map(|k| band(TONE0 + TONE_STEP * k as f64 + d)).sum();
            let outb = 0.5 * (band(TONE0 - TONE_STEP + d) + band(TONE0 + TONE_STEP * 8.0 + d));
            let sc = inb / 8.0 - outb;
            if sc > best {
                best = sc;
                best_d = d;
                best_out = outb;
            }
            d += bin;
        }
        // only a clear error, seen twice, with no word for 2.5 s
        let cand = best > 0.5 * best_out && (best_d - self.afc).abs() > 60.0;
        let quiet = (self.na - self.sp_last_word) as f64 > 2.5 * FS;
        if cand && quiet && (best_d - self.sp_cand).abs() < 16.0 {
            self.afc = best_d;
            self.sp_cand = 1e9;
        } else {
            self.sp_cand = if cand { best_d } else { 1e9 };
        }
    }

    pub(super) fn step(&mut self) {
        self.measure();
        let h = self.nh;
        self.nh += 1;
        if h < (WORD_SYMBOLS as i64 - 1) * HPS {
            return;
        }
        if !self.locked {
            let (w, m) = self.candidate(h);
            let good = w.ok
                && w.vote_errs <= ACQ_VOTE
                && w.golay_errs <= ACQ_GOLAY
                && w.stuff_ok
                && plausible(&w);
            if good && (!self.acq || m > self.best_m) {
                if !self.acq {
                    self.acq_end = h + HPS;
                }
                self.acq = true;
                self.best = w;
                self.best_m = m;
                self.best_h = h;
            }
            if self.acq && h >= self.acq_end {
                self.acq = false;
                self.locked = true;
                self.misses = 0;
                let (b, bh) = (self.best.clone(), self.best_h);
                self.emit(&b, bh);
                self.next = bh + WORD_HOPS;
                self.best_h = -1;
            }
            return;
        }
        if h >= self.next - TRACK && h <= self.next + TRACK {
            let (w, m) = self.candidate(h);
            if w.ok
                && w.vote_errs <= TRACK_VOTE
                && plausible(&w)
                && (self.best_h < 0 || m > self.best_m)
            {
                self.best = w;
                self.best_m = m;
                self.best_h = h;
            }
        }
        if h == self.next + TRACK {
            if self.best_h >= 0 {
                let (b, bh) = (self.best.clone(), self.best_h);
                self.emit(&b, bh);
                self.next = bh + WORD_HOPS;
                self.misses = 0;
            } else {
                self.words_missed += 1;
                self.next += WORD_HOPS;
                self.misses += 1;
                if self.misses >= 2 {
                    self.end_tx();
                }
            }
            self.best_h = -1;
        }
    }

    pub(super) fn audio(&mut self, x: &[f32]) {
        for &v in x {
            self.ring[(self.na as usize) & (AUDIO_N - 1)] = if v.is_finite() { v } else { 0.0 };
            self.na += 1;
            if self.na >= self.sp_next {
                self.sp_next += SPEC_N as i64 / 2;
                self.spectrum();
            }
            if self.na >= SPS as i64 && (self.na as usize) & (HOP - 1) == 0 {
                self.step();
            }
        }
    }
}
