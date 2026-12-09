// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn tone_dev_for(baud: f64) -> f64 {
    if (baud - 4800.0).abs() < 1.0 || (baud - 2500.0).abs() < 1.0 {
        2400.0
    } else if (baud - 9615.0).abs() < 1.0 || (baud - 9600.0).abs() < 1.0 {
        4800.0
    } else {
        0.0
    }
}

impl Channel {
    pub(super) fn new(lband: bool, freq: f64, t: f64, only: Option<Kind>, tones: bool) -> Channel {
        let (r, cut) = if lband { (1, 85000.0) } else { (2, 10000.0) };
        let fs2 = RATE / r as f64;
        let taps = if lband { 33 } else { 53 };
        let dec_w = FirDecimator::with_taps(r, kaiser_lowpass(taps, cut / RATE, 7.0));
        let dec_n = (!lband)
            .then(|| FirDecimator::with_taps(r, kaiser_lowpass(taps, NARROW_CUT / RATE, 7.0)));
        let mut ch = Channel {
            lband,
            fs2,
            freq,
            freq0: freq,
            mixer: Mixer::new(RATE, -freq),
            dec_w,
            dec_n,
            b_mix: Vec::new(),
            b_w: Vec::new(),
            b_n: Vec::new(),
            prev_y: Complex32::new(1.0, 0.0),
            prev_yn: Complex32::new(1.0, 0.0),
            p_avg: 0.0,
            p_avg_n: 0.0,
            pn: 0.0,
            pn_n: 0.0,
            present: false,
            dc: 0.0,
            dc_cnt: 0.0,
            dcn: 0.0,
            dcn_cnt: 0.0,
            dc_tau: 0.08 * fs2,
            a_p: (1.0 / (0.001 * fs2)) as f32,
            afc_sum: 0.0,
            afc_cnt: 0,
            afc_len: (0.1 * fs2) as usize,
            last_present_t: -1.0,
            decs: Vec::new(),
            chains: Vec::new(),
            chain_narrow: Vec::new(),
            chain_soft: Vec::new(),
            syms: Vec::new(),
            softs: Vec::new(),
            sym_t: Vec::new(),
            locked: None,
            last_fix_t: -1.0,
            created_t: t,
            key: String::new(),
        };
        let kinds: Vec<Kind> = Kind::ALL
            .iter()
            .copied()
            .filter(|&k| only.is_none_or(|o| o == k))
            .filter(|&k| match k {
                Kind::Lms6 => lband,
                Kind::Imet | Kind::Imet54 | Kind::Mrz | Kind::Meisei | Kind::Gth => !lband,
                _ => true,
            })
            .collect();
        for k in kinds {
            let d = k.decoder();
            let baud = d.symbol_rate();
            let mid = d.midpoint();
            let nar = ch.dec_n.is_some() && d.narrow();
            let ci = match (0..ch.chains.len()).find(|&i| {
                (ch.chains[i].baud() - baud).abs() < 1e-6
                    && ch.chains[i].midpoint() == mid
                    && ch.chain_narrow[i] == nar
            }) {
                Some(i) => i,
                None => {
                    let dev = if tones && !mid {
                        tone_dev_for(baud)
                    } else {
                        0.0
                    };
                    ch.chains
                        .push(SymbolChain::new(fs2, baud, d.afsk(), mid, dev));
                    ch.chain_narrow.push(nar);
                    ch.chain_soft.push(false);
                    ch.chains.len() - 1
                }
            };
            if d.wants_soft() {
                ch.chain_soft[ci] = true;
            }
            ch.decs.push(Dec {
                d,
                kind: k,
                chain: ci,
            });
        }
        let n = ch.chains.len();
        ch.syms = vec![Vec::new(); n];
        ch.softs = vec![Vec::new(); n];
        ch.sym_t = vec![0.0; n];
        ch
    }

    pub(super) fn set_noise(&mut self, noise_var: f64) {
        self.pn = noise_var * CHAN_NOISE_BW / RATE;
        self.pn_n = noise_var * NARROW_NOISE_BW / RATE;
    }

    pub(super) fn retune(&mut self, f: f64) {
        self.freq = f;
        self.mixer.set_shift(-f);
    }

    pub(super) fn chain_active(&self, c: usize) -> bool {
        self.decs
            .iter()
            .any(|e| e.chain == c && self.locked.is_none_or(|k| k == e.kind))
    }

    /// Process `x` (at RATE) that starts at stream time `t0`; frames go to `fixes` as (kind, fix, announced Hz).
    pub(super) fn process(&mut self, x: &[Complex32], t0: f64, fixes: &mut Vec<(Kind, Fix, f64)>) {
        self.mixer.process(x, &mut self.b_mix);
        self.dec_w.process(&self.b_mix, &mut self.b_w);
        if let Some(d) = self.dec_n.as_mut() {
            d.process(&self.b_mix, &mut self.b_n);
        }
        let dt2 = 1.0 / self.fs2;
        let scale = (self.fs2 / (2.0 * std::f64::consts::PI)) as f32;
        let have_noise = self.pn > 0.0;
        for i in 0..self.b_w.len() {
            let y = self.b_w[i];
            self.p_avg += (y.norm_sqr() - self.p_avg) * self.a_p;
            let mut yn = y;
            let mut narrow_pres = false;
            if let Some(&v) = self.b_n.get(i).filter(|_| self.dec_n.is_some()) {
                yn = v;
                self.p_avg_n += (yn.norm_sqr() - self.p_avg_n) * self.a_p;
                let k = if self.present { 1.8 } else { 2.6 };
                narrow_pres = f64::from(self.p_avg_n) > k * self.pn_n;
            }
            let k = if self.present { 1.8 } else { 2.6 };
            let pres =
                self.lband || (have_noise && (narrow_pres || f64::from(self.p_avg) > k * self.pn));
            let t_here = t0 + i as f64 * dt2;
            if pres != self.present {
                if !pres {
                    self.flush(t_here, fixes);
                }
                let long_gap =
                    pres && (self.last_present_t < 0.0 || t_here - self.last_present_t > 0.15);
                self.present = pres;
                for c in self.chains.iter_mut() {
                    c.reset();
                }
                if long_gap {
                    for e in self.decs.iter_mut() {
                        e.d.reset();
                    }
                }
                self.dc = 0.0;
                self.dc_cnt = 0.0;
                self.dcn = 0.0;
                self.dcn_cnt = 0.0;
                self.afc_sum = 0.0;
                self.afc_cnt = 0;
            }
            let cp = y * self.prev_y.conj();
            self.prev_y = y;
            let cpn = yn * self.prev_yn.conj();
            self.prev_yn = yn;
            if !self.present {
                continue;
            }
            self.last_present_t = t_here;
            let d = cp.im.atan2(cp.re) * scale;
            if self.dc_cnt < self.dc_tau {
                self.dc_cnt += 1.0;
                self.dc += (d - self.dc) / self.dc_cnt as f32;
            } else {
                self.dc += (d - self.dc) * (1.0 / self.dc_tau) as f32;
            }
            self.afc_sum += f64::from(d);
            self.afc_cnt += 1;
            let mut dn = d;
            if self.dec_n.is_some() {
                dn = cpn.im.atan2(cpn.re) * scale;
                if self.dcn_cnt < self.dc_tau {
                    self.dcn_cnt += 1.0;
                    self.dcn += (dn - self.dcn) / self.dcn_cnt as f32;
                } else {
                    self.dcn += (dn - self.dcn) * (1.0 / self.dc_tau) as f32;
                }
            }
            for c in 0..self.chains.len() {
                if !self.chain_active(c) {
                    continue;
                }
                let before = self.syms[c].len();
                let soft = if self.chain_soft[c] {
                    Some(&mut self.softs[c])
                } else {
                    None
                };
                let ch = &mut self.chains[c];
                if self.chain_narrow[c] {
                    if ch.tone_on() {
                        ch.push_tone(yn, self.dcn);
                    }
                    ch.step(dn, self.dcn, &mut self.syms[c], soft);
                } else {
                    if ch.tone_on() {
                        ch.push_tone(y, self.dc);
                    }
                    ch.step(d, self.dc, &mut self.syms[c], soft);
                }
                if before == 0 && !self.syms[c].is_empty() {
                    self.sym_t[c] = t_here;
                }
            }
            if self.afc_cnt >= self.afc_len {
                let mean = self.afc_sum / self.afc_cnt as f64;
                self.afc_sum = 0.0;
                self.afc_cnt = 0;
                if mean.abs() > 40.0 && mean.is_finite() {
                    let step = (0.7 * mean).clamp(-2000.0, 2000.0);
                    self.retune(self.freq + step);
                    self.dc -= step as f32;
                    self.dcn -= step as f32;
                }
            }
        }
        self.flush(t0 + x.len() as f64 / RATE, fixes);
    }

    pub(super) fn flush(&mut self, t_now: f64, fixes: &mut Vec<(Kind, Fix, f64)>) {
        let mut out = Vec::new();
        for c in 0..self.chains.len() {
            if self.syms[c].is_empty() {
                continue;
            }
            for e in self.decs.iter_mut() {
                if e.chain != c || self.locked.is_some_and(|k| k != e.kind) {
                    continue;
                }
                out.clear();
                let soft = (self.chain_soft[c]
                    && e.d.wants_soft()
                    && self.softs[c].len() == self.syms[c].len())
                .then_some(&self.softs[c][..]);
                e.d.push(&self.syms[c], soft, self.sym_t[c], &mut out);
                for f in out.drain(..) {
                    if f.crc_ok {
                        self.locked = Some(e.kind);
                        self.last_fix_t = t_now;
                    }
                    fixes.push((e.kind, f, e.d.announced_hz()));
                }
            }
            self.syms[c].clear();
            self.softs[c].clear();
        }
        if self.locked.is_some() && self.last_fix_t >= 0.0 && t_now - self.last_fix_t > 20.0 {
            self.locked = None;
        }
    }
}

impl Default for SondeRx {
    fn default() -> Self {
        Self::new()
    }
}
