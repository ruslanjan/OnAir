// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl FskRx {
    pub(super) fn efr_parse(&mut self) {
        loop {
            let s = self
                .efr_bytes
                .iter()
                .position(|&b| b == 0x68)
                .unwrap_or(self.efr_bytes.len());
            self.efr_bytes.drain(..s);
            if self.efr_bytes.len() < 4 {
                return;
            }
            let e = &self.efr_bytes;
            if e[1] != e[2] || e[3] != 0x68 {
                self.efr_bytes.remove(0);
                continue;
            }
            let l = e[1] as usize;
            if !(3..=40).contains(&l) {
                self.efr_bytes.remove(0);
                continue;
            }
            let total = 4 + l + 2;
            if e.len() < total {
                return;
            }
            let sum = e[4..4 + l].iter().fold(0u8, |a, &b| a.wrapping_add(b));
            let ok = sum == e[4 + l] && e[4 + l + 1] == 0x16;
            let data = e[7..4 + l].to_vec();
            let hx = crate::common::hex(&data);
            let m = format!(
                "EFR telegram {}: message {}, address {} / {}, {} data bytes: {}",
                if ok { "ok" } else { "bad checksum" },
                e[4],
                e[5],
                e[6],
                l - 3,
                hx
            );
            let tel = EfrTelegram {
                message: e[4],
                addr1: e[5],
                addr2: e[6],
                data,
            };
            self.efr_bytes.drain(..total);
            if ok {
                self.event(m);
                self.st.good += 1;
                self.st.state = 2;
                self.st.detail = "200 Bd, DIN 19244 frames".into();
                self.ev.text.push_str(&hx);
                self.ev.text.push('\n');
                self.ev.efr.push(tel);
            } else {
                // a telegram with a bad checksum is counted, not shown as a decode
                self.st.bad += 1;
            }
        }
    }

    // ---- MFSK tone pairs ----
    pub(super) fn n_tones(&self) -> usize {
        if self.kind == FskKind::Piccolo6 { 6 } else { 8 }
    }
    pub(super) fn tone_spacing(&self) -> f64 {
        if self.kind == FskKind::Piccolo6 {
            20.0
        } else {
            26.67
        }
    }

    pub(super) fn find_mfsk(&mut self) -> bool {
        const N: usize = 8192;
        if self.y.len() < N {
            return false;
        }
        let p = self.power(N);
        let bin = FS / N as f64;
        let sp = self.tone_spacing();
        let k = self.n_tones();
        let mut sm = vec![0.0; p.len()];
        for i in 1..p.len() - 1 {
            sm[i] = p[i - 1] + p[i] + p[i + 1];
        }
        let idx = |f: f64| (((f / bin) + 0.5) as usize).min(sm.len() - 1);
        let (mut best, mut best_f) = (0.0, 0.0);
        let mut f = 300.0;
        while f < 3000.0 - k as f64 * sp {
            let e: f64 = (0..k).map(|t| sm[idx(f + t as f64 * sp)]).sum();
            if e > best {
                best = e;
                best_f = f;
            }
            f += 1.0;
        }
        let mean = sm.iter().sum::<f64>() / sm.len() as f64;
        if best < 20.0 * mean || best <= 0.0 {
            return false;
        }
        if self.kind == FskKind::Piccolo6 {
            // while it idles only the SYNC tones D and E (0-based 3 and 4) are on the air
            let strong: Vec<usize> = (0..k)
                .filter(|&t| sm[idx(best_f + t as f64 * sp)] > 0.25 * best)
                .collect();
            if strong.len() == 2 && strong[1] == strong[0] + 1 {
                best_f += (strong[0] as f64 - 3.0) * sp;
            }
        }
        self.mf_base = best_f;
        self.have_mfsk = true;
        self.st.centre_hz = best_f + (k as f64 - 1.0) * sp / 2.0;
        self.st.state = self.st.state.max(1);
        true
    }

    pub(super) fn slot_energy(&self, t: f64, ts: f64, e: &mut [f64; 8]) {
        let a = t.max(0.0) as usize;
        let b = ((t + ts) as usize).min(self.y.len());
        for (k, ek) in e.iter_mut().enumerate().take(self.n_tones()) {
            let f = self.mf_base + k as f64 * self.tone_spacing();
            let w = C::new(
                (-2.0 * PI * f / FS).cos() as f32,
                (-2.0 * PI * f / FS).sin() as f32,
            );
            let mut r = C::new(1.0, 0.0);
            let mut s = C::default();
            for i in a..b {
                s += self.y[i] * r;
                r *= w;
            }
            *ek = s.norm_sqr() as f64;
        }
    }

    pub(super) fn mf_timing(&mut self) -> bool {
        let cands: &[f64] = if self.kind == FskKind::Piccolo6 {
            &[50.0]
        } else {
            &[37.5, 50.0, 75.0]
        };
        let (mut best_v, mut best_t, mut best_off) = (0.0f64, 0.0f64, 0.0f64);
        let avail = self.y.len();
        let k = self.n_tones();
        for &ms in cands {
            let ts = ms * 1e-3 * FS;
            let need = (ts * 80.0) as usize;
            if avail < need {
                return false;
            }
            for q in 0..8 {
                let off = ts * q as f64 / 8.0;
                let mut metric = 0.0;
                for s in 0..70 {
                    let t = (avail - need) as f64 + off + s as f64 * ts;
                    let mut e = [0.0; 8];
                    self.slot_energy(t, ts, &mut e);
                    let total: f64 = e[..k].iter().sum();
                    let mx = e[..k].iter().cloned().fold(0.0, f64::max);
                    metric += if total > 0.0 { mx / total } else { 0.0 };
                }
                if metric > best_v * 1.05 || (metric > 0.9 * best_v && ts > best_t) {
                    best_v = best_v.max(metric);
                    best_t = ts;
                    best_off = off;
                }
            }
        }
        if best_v / 70.0 < 0.55 {
            return false;
        }
        self.mf_ts = best_t;
        self.mf_next =
            self.consumed as f64 + avail as f64 - ((best_t * 80.0) as usize) as f64 + best_off;
        self.mf_ready = true;
        self.slot_tones.clear();
        self.slot_pos = 0;
        self.st.detail = format!("{} ms tones", (self.mf_ts / FS * 1e3).round() as i32);
        true
    }

    pub(super) fn slots_mfsk(&mut self) {
        while self.mf_next + self.mf_ts + 2.0 < (self.consumed + self.y.len()) as f64 {
            let rel = self.mf_next - self.consumed as f64;
            if rel < 0.0 {
                self.mf_next += self.mf_ts;
                continue;
            }
            let mut e = [0.0; 8];
            self.slot_energy(rel, self.mf_ts, &mut e);
            let mut bi = 0;
            for i in 1..self.n_tones() {
                if e[i] > e[bi] {
                    bi = i;
                }
            }
            self.slot_tones.push(bi);
            self.mf_next += self.mf_ts;
        }
        self.decode_pairs();
    }

    pub(super) fn is_sync_p(a: usize, b: usize) -> bool {
        (a == 3 && b == 4) || (a == 4 && b == 3)
    }

    pub(super) fn decode_pairs(&mut self) {
        let picc = self.kind == FskKind::Piccolo6;
        if self.pair_phase < 0 {
            if self.slot_tones.len() < 64 {
                return;
            }
            let mut s = [0.0; 2];
            for (ph, sv) in s.iter_mut().enumerate() {
                let (mut v, mut n) = (0i32, 0i32);
                let mut i = ph;
                while i + 1 < self.slot_tones.len() {
                    n += 1;
                    let (a, b) = (self.slot_tones[i], self.slot_tones[i + 1]);
                    if picc {
                        v += if a == 3 && b == 3 {
                            -5
                        } else if Self::is_sync_p(a, b) {
                            1
                        } else {
                            0
                        };
                    } else {
                        v += if b >= 4 { 1 } else { 0 };
                    }
                    i += 2;
                }
                *sv = if n > 0 { v as f64 / n as f64 } else { 0.0 };
            }
            self.pair_phase = if s[0] >= s[1] { 0 } else { 1 };
            self.slot_pos = self.pair_phase as usize;
            self.event(
                if picc {
                    "Piccolo tone pairs found"
                } else {
                    "Coquelet tone pairs found"
                }
                .into(),
            );
        }
        while self.slot_pos + 1 < self.slot_tones.len() {
            let (a, b) = (
                self.slot_tones[self.slot_pos],
                self.slot_tones[self.slot_pos + 1],
            );
            self.slot_pos += 2;
            if picc {
                if Self::is_sync_p(a, b) || (a == 4 && b == 4) || (a == 3 && b == 3) {
                    continue;
                }
                if a == 4 && b == 5 {
                    self.ita.fig = false;
                    continue;
                }
                if a == 5 && b == 5 {
                    self.ita.fig = true;
                    continue;
                }
                let c = PICC[a.min(5)][b.min(5)];
                if !c.is_empty() {
                    let mut s = c.to_string();
                    if self.ita.fig {
                        let c0 = c.as_bytes()[0];
                        if let Some(v) = (1..32).find(|&v| LTR[v] == c0 && FIG[v] != 0) {
                            s = (FIG[v] as char).to_string();
                        }
                    }
                    self.out(&s);
                } else {
                    self.st.bad += 1;
                }
            } else {
                if a == 0 && b == 7 {
                    self.idle_run += 1;
                    continue;
                }
                if self.idle_run > 0 && self.idle_run < 3 {
                    // tones 1 and 8 alternate at idle; a short run is the letter with that code
                    for _ in 0..self.idle_run {
                        let s = self.ita.put(coq_to_ita(bits_from_coq(0, 3)));
                        self.out(&s);
                    }
                }
                self.idle_run = 0;
                if b < 4 {
                    self.st.bad += 1;
                    continue;
                }
                let s = self.ita.put(coq_to_ita(bits_from_coq(a, b - 4)));
                self.out(&s);
            }
        }
        if self.slot_pos > 4096 {
            self.slot_tones.drain(..self.slot_pos);
            self.slot_pos = 0;
        }
    }

    pub(super) fn pump(&mut self) {
        if self.kind.mfsk() {
            if !self.have_mfsk && !self.find_mfsk() {
                self.trim();
                return;
            }
            if !self.mf_ready && !self.mf_timing() {
                self.trim();
                return;
            }
            self.slots_mfsk();
            self.trim();
            return;
        }
        if !self.have_tones && !self.find_fsk_tones() {
            self.trim();
            return;
        }
        if self.baud <= 0.0 {
            if !self.find_baud() {
                if self.y.len() > 96000 {
                    self.have_tones = false;
                    self.refined = false;
                }
                self.trim();
                return;
            }
            if !self.timing() {
                self.baud = 0.0;
                self.trim();
                return;
            }
        }
        self.slice();
        match self.kind {
            FskKind::ArqE | FskKind::ArqN => self.words_arq(),
            FskKind::Autospec | FskKind::Spread => self.words_bauer(),
            FskKind::GTor => self.words_gtor(),
            FskKind::Efr => self.words_efr(),
            _ => {}
        }
        if self.mbits.len() > 20000 {
            let d = self.mbits.len() - 10000;
            self.mbits.drain(..d);
        }
        self.trim();
    }

    pub(super) fn trim(&mut self) {
        if self.y.len() > 200_000 {
            let drop = self.y.len() - 100_000;
            self.y.drain(..drop);
            self.consumed += drop;
        }
    }
}
