// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Digital Selective Calling (ITU-R M.493, operation M.541): 10-bit symbols, DX/RX time diversity, phasing, call
// parsing and builders. Port of core/src/marine/marine_dsc.cpp. The decoder works on bits (100 Bd FSK on MF/HF,
// 1200 Bd AFSK on VHF channel 70), so it is tested without the radio layer.

use super::*;

// ---- decoder

#[derive(Debug, Clone, Copy)]
pub(super) struct Sym {
    pub(super) s: i32,
    pub(super) conf: f32,
}

#[derive(Debug, Clone, Default)]
pub(super) struct Cand {
    pub(super) v: Vec<i32>,
    pub(super) conf: f32,
}

/// Finds DSC calls in a bit stream: the phasing hunt on every bit phase, then the DX / RX slots up to the end of
/// sequence and the check character, with symbol-level repair from the two copies.
#[derive(Debug, Clone)]
pub struct DscDecoder {
    pub(super) invert: bool,
    pub(super) vhf: bool,
    pub(super) reg: u32,
    pub(super) reg_conf: [f32; 10],
    pub(super) bit_count: u64,
    pub(super) hist: [Vec<Sym>; 10],
    pub(super) locked: bool,
    pub(super) lock_phase: usize,
    pub(super) slots: Vec<Sym>,
    pub calls_ok: u64,
    pub calls_bad: u64,
    /// Calls finished since the last take (checked and failed ones).
    pub calls: Vec<DscCall>,
}

impl DscDecoder {
    pub fn new(invert: bool, vhf: bool) -> DscDecoder {
        DscDecoder {
            invert,
            vhf,
            reg: 0,
            reg_conf: [0.0; 10],
            bit_count: 0,
            hist: Default::default(),
            locked: false,
            lock_phase: 0,
            slots: Vec::new(),
            calls_ok: 0,
            calls_bad: 0,
            calls: Vec::new(),
        }
    }

    pub fn reset(&mut self) {
        *self = DscDecoder::new(self.invert, self.vhf);
    }

    pub fn locked(&self) -> bool {
        self.locked
    }

    pub(super) fn abort_lock(&mut self) {
        self.locked = false;
        self.slots.clear();
        for h in self.hist.iter_mut() {
            h.clear();
        }
    }

    /// One received bit; soft > 0 = Y (1) before the inversion, |soft| 0..1 = how sure.
    pub fn push_bit(&mut self, soft: f32) {
        let mut bit = u32::from(soft > 0.0);
        if self.invert {
            bit ^= 1;
        }
        let conf = if soft.is_finite() {
            soft.abs().min(1.0)
        } else {
            0.0
        };
        self.reg = ((self.reg << 1) | bit) & 0x3FF;
        self.reg_conf.copy_within(1.., 0);
        self.reg_conf[9] = conf;
        self.bit_count += 1;
        if self.bit_count < 10 {
            return;
        }
        let ph = (self.bit_count % 10) as usize;
        let s = symbol_decode(self.reg).unwrap_or(-1);
        let cmin = self.reg_conf.iter().copied().fold(1.0f32, f32::min);
        if self.locked {
            if ph != self.lock_phase {
                return;
            }
            self.slots.push(Sym { s, conf: cmin });
            self.try_finish();
            return;
        }
        let h = &mut self.hist[ph];
        h.push(Sym { s, conf: cmin });
        if h.len() > 24 {
            h.remove(0);
        }
        // phasing hunt: three symbols of the phasing sequence in their places (M.493 section 3.3)
        if s < 0 {
            return;
        }
        let n = h.len();
        let (mut best_slot, mut best_count) = (0usize, 0);
        for slot in 0..16.min(n) {
            if phasing_at(slot as i32) != s {
                continue;
            }
            let cnt = (0..=slot)
                .filter(|&j| h[n - 1 - j].s == phasing_at((slot - j) as i32))
                .count();
            if cnt > best_count {
                best_count = cnt;
                best_slot = slot;
            }
        }
        if best_count >= 3 {
            self.locked = true;
            self.lock_phase = ph;
            self.slots = h[n - (best_slot + 1)..].to_vec();
            for hh in self.hist.iter_mut() {
                hh.clear();
            }
            self.try_finish();
        }
    }

    pub(super) fn emit(&mut self, c: DscCall) {
        if self.calls.len() < 64 {
            self.calls.push(c);
        }
    }

    pub(super) fn try_finish(&mut self) {
        let n = self.slots.len();
        if n > 12 + 2 * 140 {
            self.abort_lock();
            return;
        }
        // carrier gone: the last 30 slots hold almost no valid symbol
        if n >= 60 {
            let bad = self.slots[n - 30..].iter().filter(|s| s.s < 0).count();
            if bad >= 24 {
                // a call cut short is reported as a bad call when enough of it arrived
                if n >= 12 + 2 * 8 + 30 {
                    let last_good = n - 30;
                    let mut era = 0;
                    let mut body = vec![self.slots.get(12).map_or(-1, |s| s.s)];
                    let mut i = 2;
                    while 12 + 2 * i < last_good {
                        let d = self.slots[12 + 2 * i].s;
                        let r = self.slots.get(12 + 2 * i + 5).map_or(-1, |s| s.s);
                        let m = if d >= 0 { d } else { r };
                        if m < 0 {
                            era += 1;
                        }
                        body.push(m);
                        i += 1;
                    }
                    let mut c = parse_call(&body, -1, false, era);
                    c.vhf = self.vhf;
                    self.calls_bad += 1;
                    self.emit(c);
                }
                self.abort_lock();
                return;
            }
        }
        if n < 12 + 2 * 3 {
            return;
        }
        let slot = |k: usize| -> i32 { if k < n { self.slots[k].s } else { -1 } };
        // (merged, pending)
        let tok = |i: usize| -> (i32, bool) {
            let dxs = 12 + 2 * i;
            let rxs = dxs + 5;
            let d = slot(dxs);
            let r = slot(rxs);
            (if d >= 0 { d } else { r }, rxs >= n)
        };
        // the end of sequence: the first of 117, 122, 127 among the information symbols after the two format specifiers
        let max_tok = (n - 1 - 12) / 2;
        let mut eos_idx = None;
        for i in 2..=max_tok {
            let (m, pend) = tok(i);
            if pend {
                break;
            }
            if is_eos(m) {
                eos_idx = Some(i);
                break;
            }
        }
        let Some(eos_idx) = eos_idx else { return };
        if tok(eos_idx + 1).1 {
            return; // wait for the retransmission of the ECC
        }
        // merge: per information symbol the candidates (the valid DX copy first, then the RX one); the check
        // character decides: fewest changes to the first choices that make the even parity right
        let cand = |dxs: usize, rxs: usize| -> (Cand, bool) {
            let mut cd = Cand::default();
            if dxs < n && self.slots[dxs].s >= 0 {
                cd.v.push(self.slots[dxs].s);
                cd.conf = self.slots[dxs].conf;
            }
            if rxs < n {
                let r = self.slots[rxs];
                if r.s >= 0 && (cd.v.is_empty() || r.s != cd.v[0]) {
                    cd.v.push(r.s);
                    if cd.v.len() == 1 {
                        cd.conf = r.conf;
                    }
                }
            }
            let ok = !cd.v.is_empty();
            if !ok {
                cd.conf = 0.0;
            }
            (cd, ok)
        };
        let mut cands: Vec<Cand> = Vec::new();
        let mut known: Vec<bool> = Vec::new();
        {
            // the format specifier is sent twice in each place: four copies
            let mut c0 = Cand::default();
            let mut k0 = false;
            for dxs in [12usize, 14] {
                let (t, ok) = cand(dxs, dxs + 5);
                if ok {
                    k0 = true;
                    for v in t.v {
                        if !c0.v.contains(&v) {
                            c0.v.push(v);
                        }
                    }
                    if c0.conf == 0.0 {
                        c0.conf = t.conf;
                    }
                }
            }
            if !k0 {
                c0 = cand(12, 17).0;
            }
            cands.push(c0);
            known.push(k0);
        }
        for i in 2..eos_idx {
            let (cd, ok) = cand(12 + 2 * i, 12 + 2 * i + 5);
            cands.push(cd);
            known.push(ok);
        }
        let ecc_pos = cands.len();
        {
            let (cd, ok) = cand(12 + 2 * (eos_idx + 1), 12 + 2 * (eos_idx + 1) + 5);
            cands.push(cd);
            known.push(ok);
        }
        let eos = tok(eos_idx).0;
        let unk: Vec<usize> = (0..ecc_pos).filter(|&k| !known[k]).collect();
        let erasures = unk.len() as i32;
        let mut ecc_ok = false;
        let mut repaired = 0;
        let mut recovered = false;
        let mut body: Vec<i32> = (0..ecc_pos)
            .map(|k| cands[k].v.first().copied().unwrap_or(-1))
            .collect();
        if !cands[ecc_pos].v.is_empty() {
            let mut done = false;
            if unk.is_empty() {
                // the changes that may be made, the least certain positions first; at most three
                let mut order: Vec<usize> =
                    (0..=ecc_pos).filter(|&k| cands[k].v.len() > 1).collect();
                order.sort_by(|&x, &y| cands[x].conf.total_cmp(&cands[y].conf));
                let mut alts: Vec<(usize, i32)> = Vec::new();
                for &k in &order {
                    for &v in &cands[k].v[1..] {
                        alts.push((k, v));
                    }
                }
                let base_ecc = cands[ecc_pos].v[0];
                let resid0 = ecc(&body, eos) ^ base_ecc;
                // a change at a body position flips the parity by (v0 ^ v); at the check position by the same
                let delta = |(k, v): (usize, i32)| (cands[k].v[0] ^ v) & 127;
                let mut pick: Vec<(usize, i32)> = Vec::new();
                for max_dev in 0..=3usize {
                    if search(&alts, 0, max_dev, resid0, &delta, &mut pick) {
                        done = true;
                        break;
                    }
                }
                if done {
                    for &(k, v) in &pick {
                        if k < ecc_pos {
                            body[k] = v;
                        }
                    }
                    repaired = pick.len() as i32;
                    ecc_ok = true;
                }
            }
            if !done && unk.len() == 1 && known[ecc_pos] {
                // one symbol lost in both copies: the check character gives it back
                let u = unk[0];
                let conflicts = (0..=ecc_pos).any(|k| k != u && cands[k].v.len() > 1);
                if !conflicts {
                    let mut x = eos & 127;
                    for k in 0..ecc_pos {
                        if k != u {
                            x ^= body[k] & 127;
                        }
                    }
                    x ^= cands[ecc_pos].v[0] & 127;
                    body[u] = x;
                    ecc_ok = true;
                    recovered = true;
                    repaired = 1;
                }
            }
        }
        let mut c = parse_call(&body, eos, ecc_ok, if recovered { 0 } else { erasures });
        c.repaired = repaired;
        c.recovered = recovered;
        c.vhf = self.vhf;
        if ecc_ok {
            self.calls_ok += 1;
        } else {
            self.calls_bad += 1;
        }
        self.abort_lock();
        self.emit(c);
    }
}

/// Choose up to `left` alternatives (distinct positions, in order) whose parity changes XOR to `resid`.
pub(super) fn search(
    alts: &[(usize, i32)],
    from: usize,
    left: usize,
    resid: i32,
    delta: &dyn Fn((usize, i32)) -> i32,
    pick: &mut Vec<(usize, i32)>,
) -> bool {
    if resid == 0 && left == 0 {
        return true;
    }
    if left == 0 {
        return false;
    }
    for i in from..alts.len() {
        let a = alts[i];
        if pick.iter().any(|p| p.0 == a.0) {
            continue;
        }
        pick.push(a);
        if search(alts, i + 1, left - 1, resid ^ delta(a), delta, pick) {
            return true;
        }
        pick.pop();
    }
    false
}
