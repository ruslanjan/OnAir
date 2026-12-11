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
        let start = h.pos - (77 * SPS) as f64;
        let (cal, bad) = fit_sync(&self.ring, h.pos, &self.pats[h.pat], sign);
        if bad > MAX_SYNC_ERR || cal.a.abs() < 100.0 {
            return;
        }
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
        if self.note_sync(bad, snr) {
            return;
        }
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

    /// The soft bits of levels (two per symbol, as `bits_of`): above zero for a 0, below for a 1, the size is how far
    /// the level is from the nearest one of the other kind. The first bit of a symbol is its sign, the second is 1 for
    /// the outer levels.
    pub(super) fn soft_of(z: &[f32], out: &mut [f32]) {
        for (k, &v) in z.iter().enumerate() {
            if 2 * k + 1 < out.len() {
                let near = |a: f32, b: f32| ((v - a) * (v - a)).min((v - b) * (v - b));
                out[2 * k] = near(-1.0, -3.0) - near(1.0, 3.0);
                out[2 * k + 1] = near(3.0, -3.0) - near(1.0, -1.0);
            }
        }
    }

    /// The slot type of a data burst from its soft bits: (colour code, data type, sure). The most likely word of the
    /// code, with up to three wrong bits as the hard decision decoder ("sure"); when that fails on a channel whose
    /// colour code is known, the most likely word with that colour code and up to five wrong bits.
    pub(super) fn slot_type(&self, soft: &[f32; 264]) -> Option<(i32, i32, bool)> {
        let mut w = [0f32; 20];
        w[..10].copy_from_slice(&soft[98..108]);
        w[10..].copy_from_slice(&soft[156..166]);
        if let Some((e, info)) = golay2008_decode_soft(&w, |_| true)
            && e <= 3
        {
            return Some(((info >> 4) as i32, (info & 15) as i32, true));
        }
        let cc = self
            .cc
            .filter(|_| self.ring.n.saturating_sub(self.last_good) < KNOWN_FOR)?;
        let (e, info) = golay2008_decode_soft(&w, |i| (i >> 4) as i32 == cc)?;
        (e <= 5).then_some((cc, (info & 15) as i32, false))
    }

    /// The EMB field of a voice burst from its soft bits, as `burst_emb`: on a channel whose colour code is known, the
    /// most likely of the eight words with that colour code.
    pub(super) fn emb(
        &self,
        bits: &[u8; 264],
        soft: &[f32; 264],
        emb32: &mut [u8; 32],
    ) -> Option<(i32, i32, i32, i32)> {
        let hard = burst_emb(bits, emb32);
        let Some(cc) = self.cc else { return hard };
        let mut w = [0f32; 16];
        w[..8].copy_from_slice(&soft[108..116]);
        w[8..].copy_from_slice(&soft[148..156]);
        let (e, out) = qr1676_decode_soft(&w, |i| (i >> 3) as i32 == cc)?;
        (e <= EMB_SOFT_MAX).then_some((
            (out >> 3) as i32,
            ((out >> 2) & 1) as i32,
            (out & 3) as i32,
            e,
        ))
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
        let mut soft = [0f32; 264];
        Self::soft_of(&z[12..], &mut soft);
        let ok = self.bursts_ok;
        match p.kind {
            Kind::Sync(sync) => {
                self.remember(p.start);
                self.sync_burst(sync, p, &z, &bits, &soft, &cbits);
                if self.bursts_ok > ok {
                    self.follow_carrier(p.cal);
                }
            }
            Kind::Voice(s, vpos, misses) => self.expected_voice(s, vpos, misses, p, &bits, &soft),
        }
    }

    /// Moves the receiver a part of the way to the carrier of a good burst (its offset is in the level fit of the
    /// sync), in small steps: a burst that is in the filters keeps its levels, and two radios that take turns on the
    /// slots are both kept in the channel filter.
    fn follow_carrier(&mut self, cal: Cal) {
        // the levels of a mirrored spectrum are turned over, the oscillator is in front of that
        let sign = if self.inverted { -1.0 } else { 1.0 };
        let off = sign * f64::from(cal.b / self.sym_gain.max(1e-3));
        self.front
            .shift_offset((AFC_SHARE * off).clamp(-AFC_STEP, AFC_STEP));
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
                self.confirm_polarity();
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
        if self.pol_sure {
            self.last_good = self.ring.n;
        }
    }

    pub(super) fn sync_burst(
        &mut self,
        sync: i32,
        p: Pend,
        z: &[f32; 144],
        bits: &[u8; 264],
        soft: &[f32; 264],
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
            // a voice sync has no check of its own: it holds the lock of a channel whose bursts passed checks
            if self.pol_sure {
                self.last_good = self.ring.n;
            }
            if let Some(c) = self.cc {
                self.note_cc(c, family);
            }
            self.schedule(slot, 1, 0, p.start + SUPER_STEP, p.cal);
            return;
        }
        let Some((cc, dt, sure)) = self.slot_type(soft) else {
            self.bursts_bad += 1;
            return;
        };
        if sure {
            self.note_cc(cc, family);
        }
        self.data_burst(slot, cc, dt, z, bits, soft);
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
        soft: &[f32; 264],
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
        let mut efrag = [0f32; 32];
        efrag.copy_from_slice(&soft[116..148]);
        match self.emb(bits, soft, &mut emb32) {
            Some((cc, _pi, lcss, _)) if self.cc.is_none_or(|c| c == cc) => {
                self.remember(p.start);
                self.bursts_ok += 1;
                if self.pol_sure {
                    self.last_good = self.ring.n;
                }
                self.note_voice(slot, vpos, Some((Some(lcss), emb32, efrag)), p.start);
                self.voice_audio(slot, bits);
                self.schedule(slot, vpos + 1, 0, p.start + SUPER_STEP, p.cal);
            }
            _ => {
                self.bursts_bad += 1;
                // a call that is known (its IDs, or embedded signalling that decoded) is held over a fade: the EMB
                // is lost, not the burst, whose place in the superframe is known, and its voice is decoded. A call
                // that is only a voice sync so far may be noise: one burst is waited for, as before.
                let known = self.slots[slot]
                    .call
                    .as_ref()
                    .map(|c| c.ids || c.emb_ok >= 3);
                match known {
                    Some(true) if misses < MAX_VOICE_MISSES => {
                        self.note_voice(slot, vpos, Some((None, emb32, efrag)), p.start);
                        self.voice_audio(slot, bits);
                        self.schedule(slot, vpos + 1, misses + 1, p.start + SUPER_STEP, p.cal);
                    }
                    Some(false) if misses < 1 => {
                        self.schedule(slot, vpos + 1, misses + 1, p.start + SUPER_STEP, p.cal);
                    }
                    _ => {}
                }
            }
        }
    }
}
