// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sync hits, bursts, slots, short LC and expected voice bursts.

use super::*;

impl DmrReceiver {
    pub(super) fn on_hit(&mut self, h: &SyncHit) {
        let sync = if h.positive {
            PAT_VOICE[h.pat]
        } else {
            PAT_DATA[h.pat]
        };
        if sync < 0 {
            return;
        }
        let sign = if h.positive { 1.0 } else { -1.0 };
        let (cal, bad) = fit_sync(&self.ring, h.pos, &self.pats[h.pat], sign);
        if bad > MAX_SYNC_ERR || cal.a.abs() < 100.0 {
            return;
        }
        let start = h.pos - (77 * SPS) as f64;
        if self.recent.iter().any(|&r| (r - start).abs() < 30.0) {
            return;
        }
        if let Some(p) = self
            .pend
            .iter_mut()
            .find(|p| (p.start - start).abs() < 30.0)
        {
            if let Kind::Voice(..) = p.kind {
                // the sync search found the burst a superframe read was waiting for: the sync wins
                p.kind = Kind::Sync(sync);
                p.start = start;
                p.cal = cal;
            }
            return;
        }
        // SNR from the fit residual of the sync
        let mut e2 = 0.0;
        for (j, &p) in self.pats[h.pat].iter().enumerate() {
            let v = cal.level(self.ring.interp(h.pos - (SPS * (23 - j)) as f64));
            let d = v - f32::from(p) * sign;
            e2 += d * d;
        }
        let snr = 10.0 * (9.0 / (e2 / 24.0).max(1e-4)).log10();
        self.snr_db = Some(match self.snr_db {
            Some(s) => s + 0.1 * (snr - s),
            None => snr,
        });
        self.note_fit(cal);
        self.pend.push(Pend {
            ready: (h.pos + (54 * SPS) as f64 + 4.0).max(0.0) as u64,
            start,
            cal,
            kind: Kind::Sync(sync),
        });
    }

    pub(super) fn run_pending(&mut self) {
        let n = self.ring.n;
        while let Some(i) = self.pend.iter().position(|p| p.ready < n) {
            let p = self.pend.swap_remove(i);
            self.handle(p);
        }
    }

    /// The levels of symbols -12 .. 131 of a burst that starts at `start`.
    pub(super) fn levels(&self, start: f64, cal: Cal) -> [f32; 144] {
        let mut z = [0f32; 144];
        for (k, v) in z.iter_mut().enumerate() {
            *v = cal.level(self.ring.interp(start + ((k as f64) - 12.0) * SPS as f64));
        }
        z
    }

    pub(super) fn bits_of(z: &[f32], out: &mut [u8]) {
        for (k, &v) in z.iter().enumerate() {
            let d = symbol_to_dibit(hard_level(v));
            if 2 * k + 1 < out.len() {
                out[2 * k] = (d >> 1) as u8;
                out[2 * k + 1] = (d & 1) as u8;
            }
        }
    }

    pub(super) fn remember(&mut self, start: f64) {
        self.recent.push_back(start);
        while self.recent.len() > 8 {
            self.recent.pop_front();
        }
    }

    pub(super) fn handle(&mut self, p: Pend) {
        let mut p = p;
        if let Kind::Voice(..) = p.kind {
            if self.recent.iter().any(|&r| (r - p.start).abs() < 30.0) {
                return;
            }
            // timing: the offset (whole samples) with the cleanest eye over the payload symbols
            let mut best = (f32::MAX, 0.0);
            for d in -3..=3 {
                let s = p.start + f64::from(d);
                let mut e = 0.0;
                for k in (0..54).chain(78..132) {
                    let v = p.cal.level(self.ring.interp(s + (k * SPS) as f64));
                    let q = v - hard_level(v) as f32;
                    e += q * q;
                }
                if e < best.0 {
                    best = (e, f64::from(d));
                }
            }
            p.start += best.1;
        }
        let z = self.levels(p.start, p.cal);
        let mut bits = [0u8; 264];
        Self::bits_of(&z[12..], &mut bits);
        let mut cbits = [0u8; 24];
        Self::bits_of(&z[..12], &mut cbits);
        match p.kind {
            Kind::Sync(sync) => {
                self.remember(p.start);
                self.sync_burst(sync, p, &z, &bits, &cbits);
            }
            Kind::Voice(s, vpos, misses) => self.expected_voice(s, vpos, misses, p, &bits),
        }
    }

    /// The slot of a base station burst: the CACH in front of it, or the alternation from the last one.
    pub(super) fn bs_slot(&mut self, start: f64, cbits: &[u8; 24]) -> usize {
        let (c, p17) = cach_decode(cbits);
        let slot = match c {
            Some(c) => {
                self.short_lc(c.lcss, p17);
                c.tc as usize
            }
            None => match self.last_bs {
                Some((pos, s)) => {
                    let k = ((start - pos) / SLOT).round() as i64;
                    (s + (k.rem_euclid(2)) as usize) % 2
                }
                None => 0,
            },
        };
        self.last_bs = Some((start, slot));
        slot
    }

    pub(super) fn short_lc(&mut self, lcss: i32, p17: u32) {
        let mut piece = [0u8; 17];
        for (i, o) in piece.iter_mut().enumerate() {
            *o = ((p17 >> i) & 1) as u8;
        }
        let idx = match lcss {
            1 => {
                self.slc_have = 0;
                0
            }
            3 => {
                if self.slc_have & 2 != 0 {
                    2
                } else {
                    1
                }
            }
            2 => 3,
            _ => return,
        };
        if idx > 0 && self.slc_have & (1 << (idx - 1)) == 0 {
            self.slc_have = 0;
            return;
        }
        self.slc[idx] = piece;
        self.slc_have |= 1 << idx;
        if idx == 3 && self.slc_have == 15 {
            let mut lc = 0u32;
            if short_lc_decode(&self.slc, &mut lc) >= 0 {
                let slco = lc >> 24;
                let act = |a: u32| match a {
                    0 => "idle",
                    2 => "group CSBK",
                    3 => "individual CSBK",
                    8 => "group voice",
                    9 => "individual voice",
                    10 => "individual data",
                    11 => "group data",
                    12 => "emergency group voice",
                    13 => "emergency individual voice",
                    _ => "reserved",
                };
                let t = match slco {
                    0 => "short LC: null".to_string(),
                    1 => format!(
                        "short LC: TS1 {}, TS2 {}",
                        act((lc >> 20) & 15),
                        act((lc >> 16) & 15)
                    ),
                    2 => format!("short LC: TSCC system parameters {:06X}", lc & 0xFF_FFFF),
                    3 => format!(
                        "short LC: Connect Plus / Capacity Plus {:06X}",
                        lc & 0xFF_FFFF
                    ),
                    _ => format!("short LC: SLCO {slco}"),
                };
                if t != self.slc_text {
                    self.slc_text = t;
                    self.dirty = true;
                }
            }
            self.slc_have = 0;
        }
    }

    pub(super) fn note_cc(&mut self, cc: i32, family: i32) {
        self.cc = Some(cc);
        self.family = Some(family);
        self.last_good = self.ring.n;
    }

    pub(super) fn sync_burst(
        &mut self,
        sync: i32,
        p: Pend,
        z: &[f32; 144],
        bits: &[u8; 264],
        cbits: &[u8; 24],
    ) {
        let family = match sync {
            0 | 1 => 0,
            2..=4 => 1,
            _ => 2,
        };
        let slot = match family {
            0 => self.bs_slot(p.start, cbits),
            2 => (sync_direct_slot(sync) - 1).clamp(0, 1) as usize,
            _ => 0,
        };
        let voice = PAT_VOICE.contains(&sync);
        if voice {
            self.bursts_ok += 1;
            self.note_voice(slot, 0, None, p.start);
            self.voice_audio(slot, bits);
            self.family = Some(family);
            self.last_good = self.ring.n;
            if let Some(c) = self.cc {
                self.note_cc(c, family);
            }
            self.schedule(slot, 1, 0, p.start + SUPER_STEP, p.cal);
            return;
        }
        let Some((cc, dt, _)) = burst_slot_type(bits) else {
            self.bursts_bad += 1;
            return;
        };
        self.note_cc(cc, family);
        self.data_burst(slot, cc, dt, z, bits);
    }

    pub(super) fn schedule(&mut self, slot: usize, vpos: u8, misses: u8, start: f64, cal: Cal) {
        self.pend.push(Pend {
            ready: (start + (132 * SPS) as f64 + 4.0).max(0.0) as u64,
            start,
            cal,
            kind: Kind::Voice(slot, vpos, misses),
        });
    }

    pub(super) fn expected_voice(
        &mut self,
        slot: usize,
        vpos: u8,
        misses: u8,
        p: Pend,
        bits: &[u8; 264],
    ) {
        let mut centre = [0u8; 48];
        centre.copy_from_slice(&bits[108..156]);
        let (m, d) = match_sync(&centre, 8);
        if vpos == 6 {
            // the next burst A, its sync missed by the search: taken with a looser match
            if m >= 0 && PAT_VOICE.contains(&m) && d <= 8 {
                self.remember(p.start);
                self.bursts_ok += 1;
                self.note_voice(slot, 0, None, p.start);
                self.voice_audio(slot, bits);
                self.schedule(slot, 1, 0, p.start + SUPER_STEP, p.cal);
            }
            return;
        }
        if m >= 0 && d <= MAX_SYNC_ERR as i32 {
            return; // a burst with a sync: the search has it
        }
        let mut emb32 = [0u8; 32];
        match burst_emb(bits, &mut emb32) {
            Some((cc, _pi, lcss, _)) if self.cc.is_none_or(|c| c == cc) => {
                self.remember(p.start);
                self.bursts_ok += 1;
                self.last_good = self.ring.n;
                self.note_voice(slot, vpos, Some((lcss, emb32)), p.start);
                self.voice_audio(slot, bits);
                self.schedule(slot, vpos + 1, 0, p.start + SUPER_STEP, p.cal);
            }
            _ => {
                self.bursts_bad += 1;
                if misses < 1 && self.slots[slot].call.is_some() {
                    self.schedule(slot, vpos + 1, misses + 1, p.start + SUPER_STEP, p.cal);
                }
            }
        }
    }
}
