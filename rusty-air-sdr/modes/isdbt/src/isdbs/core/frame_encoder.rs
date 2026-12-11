// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Tmcc {
    pub fn slot_mod(&self, slot: usize) -> u8 {
        let mut first = 0;
        for g in 0..MAX_GROUPS {
            if !is_mod(self.mode[g]) {
                continue;
            }
            if slot >= first && slot < first + self.count[g] {
                return self.mode[g];
            }
            first += self.count[g];
        }
        UNUSED
    }
    pub fn slot_carries(&self, slot: usize) -> bool {
        let mut first = 0;
        for g in 0..MAX_GROUPS {
            let m = self.mode[g];
            if !is_mod(m) {
                continue;
            }
            if slot >= first && slot < first + self.count[g] {
                return (slot - first) % slot_unit(m) < slot_active(m);
            }
            first += self.count[g];
        }
        false
    }
    pub fn slots_of(&self, rel: u8) -> usize {
        (0..SLOTS)
            .filter(|&s| self.slot_ts[s] == rel && self.slot_mod(s) != UNUSED)
            .count()
    }
    pub fn packets_of(&self, rel: u8) -> usize {
        (0..SLOTS)
            .filter(|&s| self.slot_ts[s] == rel && self.slot_carries(s))
            .count()
    }
    pub fn mod_of(&self, rel: u8) -> Option<u8> {
        (0..SLOTS)
            .find(|&s| self.slot_ts[s] == rel && self.slot_mod(s) != UNUSED)
            .map(|s| self.slot_mod(s))
    }
}

pub fn tmcc_unpack(b: &[u8]) -> Option<Tmcc> {
    let mut r = Tmcc::default();
    let mut p = 0;
    r.change = get(b, &mut p, 5) as u8;
    let mut total = 0;
    for g in 0..MAX_GROUPS {
        let w = get(b, &mut p, 4) as u8;
        let c = get(b, &mut p, 6) as usize;
        if w == DUMMY_WORD {
            if c != 0 {
                return None;
            }
            continue;
        }
        if !is_mod(w) || !c.is_multiple_of(slot_unit(w)) {
            return None;
        }
        r.mode[g] = w;
        r.count[g] = c;
        total += c;
    }
    if total > SLOTS {
        return None;
    }
    for s in 0..SLOTS {
        r.slot_ts[s] = get(b, &mut p, 3) as u8;
    }
    for q in 0..MAX_STREAMS {
        r.ts_id[q] = get(b, &mut p, 16) as u16;
    }
    r.ews = get(b, &mut p, 1) != 0;
    r.uplink = get(b, &mut p, 4) as u8;
    r.valid = true;
    Some(r)
}

impl Layout {
    pub fn build(t: &Tmcc) -> Layout {
        let mut l = Layout {
            groups: Vec::new(),
            total_steps: HEADER_BITS,
            group: [None; SLOTS],
            ordinal: [None; SLOTS],
            ok: false,
        };
        let (mut slot, mut step) = (0, HEADER_BITS);
        for g in 0..MAX_GROUPS {
            let m = t.mode[g];
            if !is_mod(m) || t.count[g] == 0 {
                continue;
            }
            let c = t.count[g];
            if slot + c > SLOTS || !c.is_multiple_of(slot_unit(m)) {
                return l;
            }
            let gr = Group {
                modulation: m,
                first_slot: slot,
                count: c,
                step0: step,
                steps: group_steps(m, c),
                sym0: slot * SLOT_SYMS,
            };
            let (u, a) = (slot_unit(m), slot_active(m));
            for q in 0..c {
                l.group[slot + q] = Some(l.groups.len());
                let pos = q % u;
                l.ordinal[slot + q] = (pos < a).then_some((q / u) * a + pos);
            }
            l.groups.push(gr);
            slot += c;
            step += gr.steps;
        }
        l.total_steps = step;
        l.ok = true;
        l
    }
}

impl FrameEncoder {
    /// header (96 bits) and the bytes of each group's packet-carrying slots; writes 39936 symbols.
    pub fn encode(
        &mut self,
        l: &Layout,
        header: &[u8; HEADER_BITS],
        group_bytes: &[Vec<u8>],
        frame: &mut [Complex32],
        burst: &[f32],
    ) {
        let s2 = std::f32::consts::FRAC_1_SQRT_2;
        let mut data = vec![Complex32::new(0.0, 0.0); DATA_SYMS + HEADER_SYMS];
        let mut ns = 0;
        for &h in header.iter() {
            let o = conv_out(self.state, h as u32);
            self.state = conv_next(self.state, h as u32);
            for b in [o >> 1, o & 1] {
                data[ns] = Complex32::new(if b != 0 { -1.0 } else { 1.0 }, 0.0);
                ns += 1;
            }
        }
        for (g, gr) in l.groups.iter().enumerate() {
            let by = &group_bytes[g];
            let nbits = by.len() * 8;
            let bit = |i: usize| ((by[i >> 3] >> (7 - (i & 7))) & 1) as u32;
            ns = HEADER_SYMS + gr.sym0;
            let sym_end = ns + gr.count * SLOT_SYMS;
            if gr.modulation == TC8PSK23 {
                let mut i = 0;
                while i + 1 < nbits && ns < sym_end {
                    let (b1, b0) = (bit(i), bit(i + 1));
                    let o = conv_out(self.state, b0);
                    self.state = conv_next(self.state, b0);
                    data[ns] = psk8_point((b1 << 2) | ((o & 1) << 1) | (o >> 1));
                    ns += 1;
                    i += 2;
                }
            } else {
                let p = punct(gr.modulation);
                let mut ser = Vec::with_capacity(nbits * 2);
                for i in 0..nbits {
                    let o = conv_out(self.state, bit(i));
                    self.state = conv_next(self.state, bit(i));
                    let ph = i % p.k;
                    if p.x[ph] == b'1' {
                        ser.push(o >> 1);
                    }
                    if p.y[ph] == b'1' {
                        ser.push(o & 1);
                    }
                }
                let lv = |b: u32| if b != 0 { -s2 } else { s2 };
                if gr.modulation == BPSK12 {
                    for c in ser {
                        if ns < data.len() {
                            data[ns] = Complex32::new(if c != 0 { -1.0 } else { 1.0 }, 0.0);
                            ns += 1;
                        }
                    }
                } else {
                    for c in ser.chunks_exact(2) {
                        if ns < data.len() {
                            data[ns] = Complex32::new(lv(c[0]), lv(c[1]));
                            ns += 1;
                        }
                    }
                }
            }
        }
        frame[..HEADER_SYMS].copy_from_slice(&data[..HEADER_SYMS]);
        for j in 0..BLOCKS {
            let b = HEADER_SYMS + j * BLOCK_SYMS;
            frame[b..b + BLOCK_DATA].copy_from_slice(
                &data[HEADER_SYMS + j * BLOCK_DATA..HEADER_SYMS + (j + 1) * BLOCK_DATA],
            );
            for i in 0..BURST_SYMS {
                frame[b + BLOCK_DATA + i] =
                    Complex32::new(burst.get(j * BURST_SYMS + i).copied().unwrap_or(1.0), 0.0);
            }
        }
    }
}

/// Max-log Viterbi over the steps of `b`; start / end state when known; `forced[i]` 0 / 1 forces the input of
/// step i. Writes the decided inputs and (when given) the state before each step (n + 1 values). Returns the metric.
pub fn viterbi(
    b: &[Branch],
    start: Option<u32>,
    end: Option<u32>,
    forced: &[i8],
    bits: &mut [u8],
    states: Option<&mut [u8]>,
) -> f32 {
    const NEG: f32 = -1e30;
    let n = b.len().min(bits.len());
    let mut pm = [0f32; 64];
    for (s, p) in pm.iter_mut().enumerate() {
        *p = if start.is_none_or(|st| st as usize == s) {
            0.0
        } else {
            NEG
        };
    }
    let out_a: [u8; 32] = std::array::from_fn(|j| conv_out((j << 1) as u32, 0) as u8);
    thread_local! {
        static DEC: std::cell::RefCell<Vec<[u8; 64]>> = const { std::cell::RefCell::new(Vec::new()) };
    }
    DEC.with(|d| {
        let mut d = d.borrow_mut();
        if d.len() < n {
            d.resize(n, [0u8; 64]);
        }
        viterbi_in(
            b,
            n,
            &mut pm,
            &out_a,
            forced,
            end,
            bits,
            states,
            &mut d[..n],
        )
    })
}

#[allow(clippy::too_many_arguments)]
pub(super) fn viterbi_in(
    b: &[Branch],
    n: usize,
    pm: &mut [f32; 64],
    out_a: &[u8; 32],
    forced: &[i8],
    end: Option<u32>,
    bits: &mut [u8],
    mut states: Option<&mut [u8]>,
    dec: &mut [[u8; 64]],
) -> f32 {
    const NEG: f32 = -1e30;
    let mut acc = 0f64;
    for t in 0..n {
        let m = &b[t].m;
        let mut ba = [0f32; 32];
        let mut bb = [0f32; 32];
        let mut pe = [0f32; 32];
        let mut po = [0f32; 32];
        for j in 0..32 {
            let a = out_a[j] as usize;
            ba[j] = m[a];
            bb[j] = m[a ^ 3];
            pe[j] = pm[2 * j];
            po[j] = pm[2 * j + 1];
        }
        let d = &mut dec[t];
        let (d0, d1) = d.split_at_mut(32);
        let (n0, n1) = pm.split_at_mut(32);
        for j in 0..32 {
            let (c0, c1, c2, c3) = (pe[j] + ba[j], po[j] + bb[j], pe[j] + bb[j], po[j] + ba[j]);
            d0[j] = (c1 > c0) as u8;
            n0[j] = if c1 > c0 { c1 } else { c0 };
            d1[j] = (c3 > c2) as u8;
            n1[j] = if c3 > c2 { c3 } else { c2 };
        }
        match forced.get(t).copied().unwrap_or(-1) {
            0 => n1.fill(NEG),
            1 => n0.fill(NEG),
            _ => {}
        }
        if t % 8 == 7 || t + 1 == n {
            let hi = pm.iter().fold(NEG, |a, &v| if v > a { v } else { a });
            for v in pm.iter_mut() {
                *v = (*v - hi).max(NEG);
            }
            acc += hi as f64;
        }
    }
    let mut s = match end {
        Some(e) => e as usize & 63,
        None => (0..64).fold(0, |a, q| if pm[q] > pm[a] { q } else { a }),
    };
    let metric = (acc + pm[s] as f64) as f32;
    if let Some(st) = states.as_deref_mut()
        && st.len() > n
    {
        st[n] = s as u8;
    }
    for t in (0..n).rev() {
        bits[t] = (s >> 5) as u8;
        s = ((s & 31) << 1) | dec[t][s] as usize;
        if let Some(st) = states.as_deref_mut()
            && st.len() > t
        {
            st[t] = s as u8;
        }
    }
    metric
}

/// Branches of group g from the frame's symbols (carrier removed, unit power).
pub fn group_branches(l: &Layout, g: usize, frame: &[Complex32], out: &mut [Branch]) {
    let gr = l.groups[g];
    let nsym = gr.count * SLOT_SYMS;
    let at = |i: usize| {
        frame
            .get(data_pos(gr.sym0 + i))
            .copied()
            .unwrap_or_default()
    };
    if gr.modulation == TC8PSK23 {
        let p0: [Complex32; 4] =
            std::array::from_fn(|xy| psk8_point((((xy & 1) << 1) | (xy >> 1)) as u32).conj());
        for i in 0..nsym.min(out.len()) {
            let r = at(i);
            for xy in 0..4 {
                out[i].m[xy] = 2.0 * (r * p0[xy]).re.abs();
            }
        }
        return;
    }
    let s2 = std::f32::consts::FRAC_1_SQRT_2;
    let mut ser = Vec::with_capacity(nsym * 2);
    if gr.modulation == BPSK12 {
        for i in 0..nsym {
            ser.push(2.0 * at(i).re);
        }
    } else {
        for i in 0..nsym {
            let r = at(i);
            ser.push(2.0 * s2 * r.re);
            ser.push(2.0 * s2 * r.im);
        }
    }
    let p = punct(gr.modulation);
    let mut k = 0;
    for t in 0..gr.steps.min(out.len()) {
        let ph = t % p.k;
        let (mut x, mut y) = (0.0, 0.0);
        if p.x[ph] == b'1' && k < ser.len() {
            x = ser[k];
            k += 1;
        }
        if p.y[ph] == b'1' && k < ser.len() {
            y = ser[k];
            k += 1;
        }
        out[t] = Branch::xy(x, y);
    }
}

/// The TMCC of a list of streams (sorted most efficient first, stable); the order of the streams as sent.
pub fn tmcc_from_streams(
    input: &[StreamCfg],
    change: u8,
) -> Result<(Tmcc, Vec<usize>), &'static str> {
    if input.is_empty() || input.len() > MAX_STREAMS {
        return Err("1 to 8 streams");
    }
    let mut order: Vec<usize> = (0..input.len()).collect();
    order.sort_by_key(|&i| efficiency_rank(input[i].modulation));
    let mut r = Tmcc {
        change: change & 31,
        ..Tmcc::default()
    };
    let (mut slot, mut groups) = (0usize, 0usize);
    for (i, &oi) in order.iter().enumerate() {
        let c = input[oi];
        if !is_mod(c.modulation) {
            return Err("a stream needs a modulation");
        }
        if c.slots < 1 || !c.slots.is_multiple_of(slot_unit(c.modulation)) {
            return Err("the slots of a stream must be a whole number of units of its modulation");
        }
        if slot + c.slots > SLOTS {
            return Err("more than 48 slots");
        }
        if c.ts_id == 0xFFFF {
            return Err("TS id 0xFFFF marks an unused relative number");
        }
        if groups > 0 && r.mode[groups - 1] == c.modulation {
            r.count[groups - 1] += c.slots;
        } else {
            if groups >= MAX_GROUPS {
                return Err("more than four modulations");
            }
            r.mode[groups] = c.modulation;
            r.count[groups] = c.slots;
            groups += 1;
        }
        for k in 0..c.slots {
            r.slot_ts[slot + k] = i as u8;
        }
        r.ts_id[i] = c.ts_id;
        slot += c.slots;
    }
    if slot != SLOTS {
        return Err("the streams must take all 48 slots");
    }
    r.valid = true;
    Ok((r, order))
}
