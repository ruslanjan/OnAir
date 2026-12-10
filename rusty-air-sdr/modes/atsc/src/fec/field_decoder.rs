// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Viterbi decoding of the twelve encoders side by side. `xt[t * 12 + l]`: the level of encoder l at step t.
/// `dec[(t * 8 + ns) * 12 + l]`: the winning incoming transition. Returns the best end state per lane.
pub(super) fn viterbi_lanes(xt: &[f32], n: usize, dec: &mut [u8]) -> [usize; NUM_ENC] {
    const L: usize = NUM_ENC;
    let mut pm = [[0f32; L]; 8];
    for t in 0..n {
        let xv: &[f32; L] = xt[t * L..t * L + L].try_into().unwrap_or(&[0.0; L]);
        let mut d = [[0f32; L]; 8];
        for (s, ds) in d.iter_mut().enumerate() {
            let lv = (2 * s as i32 - 7) as f32;
            for l in 0..L {
                let v = xv[l] - lv;
                ds[l] = v * v;
            }
        }
        let dp = &mut dec[t * 8 * L..(t + 1) * 8 * L];
        let mut nm = [[0f32; L]; 8];
        let mut mn = [1e30f32; L];
        for ns in 0..8 {
            let p0 = &pm[VIT.from[ns][0] as usize];
            let p1 = &pm[VIT.from[ns][1] as usize];
            let p2 = &pm[VIT.from[ns][2] as usize];
            let p3 = &pm[VIT.from[ns][3] as usize];
            let d0 = &d[VIT.sym[ns][0] as usize];
            let d1 = &d[VIT.sym[ns][1] as usize];
            let d2 = &d[VIT.sym[ns][2] as usize];
            let d3 = &d[VIT.sym[ns][3] as usize];
            for l in 0..L {
                let m0 = p0[l] + d0[l];
                let m1 = p1[l] + d1[l];
                let m2 = p2[l] + d2[l];
                let m3 = p3[l] + d3[l];
                let b01 = m1 < m0;
                let b23 = m3 < m2;
                let a = if b01 { m1 } else { m0 };
                let c = if b23 { m3 } else { m2 };
                let cw = c < a;
                let v = if cw { c } else { a };
                nm[ns][l] = v;
                dp[ns * L + l] = if cw { 2 + b23 as u8 } else { b01 as u8 };
                mn[l] = if v < mn[l] { v } else { mn[l] };
            }
        }
        for s in 0..8 {
            for l in 0..L {
                pm[s][l] = nm[s][l] - mn[l];
            }
        }
    }
    let mut fin = [0usize; L];
    for (l, f) in fin.iter_mut().enumerate() {
        let mut st = 0;
        for s in 1..8 {
            if pm[s][l] < pm[st][l] {
                st = s;
            }
        }
        *f = st;
    }
    fin
}

impl FieldDecoder {
    pub fn new() -> Self {
        FieldDecoder {
            dil: ByteInterleaver::new(true),
            rnd: Randomizer::new(),
            warm: DELAY_SEGS,
            xt: Vec::new(),
            dec: Vec::new(),
        }
    }

    /// The de-interleaver and randomiser state (without the scratch buffers), for a second try of a field.
    pub fn save(&self) -> (ByteInterleaver, Randomizer, usize) {
        (self.dil.clone(), self.rnd.clone(), self.warm)
    }

    pub fn restore(&mut self, s: (ByteInterleaver, Randomizer, usize)) {
        self.dil = s.0;
        self.rnd = s.1;
        self.warm = s.2;
    }

    /// After losing field sync: flush the de-interleaver.
    pub fn reset(&mut self) {
        self.dil.reset();
        self.rnd.reset();
        self.warm = DELAY_SEGS;
    }

    /// `levels`: FIELD_SYMS soft values around -7..+7 (the field sync segment is skipped). Appends up to 312 packets
    /// (188 bytes, 0x47 first) and whether each passed Reed-Solomon to `out`. `symbols_out` (FIELD_SYMS entries,
    /// optional) gets the symbols of the decoded trellis path for the data segments.
    pub fn decode(
        &mut self,
        levels: &[f32],
        out: &mut Vec<([u8; TS_BYTES], bool)>,
        st: &mut FieldStats,
        mut symbols_out: Option<&mut [u8]>,
    ) -> usize {
        if levels.len() < FIELD_SYMS {
            return 0;
        }
        let tm = trellis_map();
        let per = 26 * PER_ENC;
        self.xt.resize(per * NUM_ENC, 0.0);
        self.dec.resize(per * 8 * NUM_ENC, 0);
        for blk in 0..26 {
            let src = &levels[(1 + blk * 12) * SEG_SYMS..];
            for e in 0..NUM_ENC {
                let sp = &tm.sym_pos[e];
                for k in 0..PER_ENC {
                    let v = src[sp[k] as usize];
                    self.xt[(blk * PER_ENC + k) * NUM_ENC + e] = if v.is_finite() {
                        v.clamp(-20.0, 20.0)
                    } else {
                        0.0
                    };
                }
            }
        }
        let mut state = viterbi_lanes(&self.xt, per, &mut self.dec);
        let mut bytes = vec![0u8; DATA_SEGS * SEG_BYTES];
        for t in (0..per).rev() {
            let blk = t / PER_ENC;
            let k = t % PER_ENC;
            let dp = &self.dec[t * 8 * NUM_ENC..(t + 1) * 8 * NUM_ENC];
            for e in 0..NUM_ENC {
                let ns = state[e];
                let j = (dp[ns * NUM_ENC + e] & 3) as usize;
                let dibit = VIT.inp[ns][j];
                if let Some(so) = symbols_out.as_deref_mut()
                    && so.len() >= FIELD_SYMS
                {
                    so[(1 + blk * 12) * SEG_SYMS + tm.sym_pos[e][k] as usize] = VIT.sym[ns][j];
                }
                let sh = tm.shift[e][k];
                let b = &mut bytes[blk * 12 * SEG_BYTES + tm.byte_idx[e][k] as usize];
                *b = (*b & !(3 << sh)) | (dibit << sh);
                state[e] = VIT.from[ns][j] as usize;
            }
        }
        self.dil.sync_commutator();
        let mut de = vec![0u8; bytes.len()];
        self.dil.process(&bytes, &mut de);
        let mut written = 0;
        for j in 0..DATA_SEGS {
            if self.warm > 0 {
                self.warm -= 1;
                continue;
            }
            let mut blk = [0u8; SEG_BYTES];
            blk.copy_from_slice(&de[j * SEG_BYTES..(j + 1) * SEG_BYTES]);
            let r = RS.decode(&mut blk, true);
            st.segments += 1;
            match r {
                0 => st.rs_clean += 1,
                r if r > 0 => {
                    st.rs_corrected += 1;
                    st.bytes_corrected += r as u32;
                }
                _ => st.rs_failed += 1,
            }
            if j == DELAY_SEGS {
                self.rnd.reset(); // the packet that was first in its field
            }
            let mut p = [0u8; TS_BYTES];
            p[0] = 0x47;
            p[1..].copy_from_slice(&blk[..187]);
            self.rnd.apply(&mut p[1..]);
            if r < 0 {
                p[1] |= 0x80;
            }
            out.push((p, r >= 0));
            written += 1;
        }
        written
    }
}
