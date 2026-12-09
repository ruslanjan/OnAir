// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-2 S-VISSR (port of the S-VISSR parts of core/src/fygeo: fygeo_proto.cpp, fygeo_rx.cpp and
// fygeo_gen.cpp; the layout follows SatDump, GPL-3.0, see THIRD_PARTY.md).

use super::*;

pub(super) fn pn_bits(from: usize, n: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(n);
    let mut sh = PN_SEED;
    for i in 0..from + n {
        let b = ((sh >> 14) ^ (sh >> 13)) as u8 & 1;
        sh = sh << 1 | b as u64;
        if i >= from {
            out.push(b);
        }
    }
    out
}

/// The 44356-byte scrambling table.
pub fn pn_bytes() -> &'static [u8] {
    static T: OnceLock<Vec<u8>> = OnceLock::new();
    T.get_or_init(|| {
        let bits = pn_bits(PREAMBLE, FRAME_BITS);
        bits.chunks(8)
            .map(|c| c.iter().fold(0u8, |a, &b| a << 1 | b))
            .collect()
    })
}

/// The preamble bits (ending with the sync window `MARKER`).
pub fn preamble_bits() -> &'static [u8] {
    static T: OnceLock<Vec<u8>> = OnceLock::new();
    T.get_or_init(|| pn_bits(0, PREAMBLE))
}

/// Received frame -> clear frame.
pub fn descramble(f: &mut [u8]) {
    for (i, (v, &t)) in f.iter_mut().zip(pn_bytes()).enumerate() {
        *v = if i & 1 == 1 { 0xFF - (t ^ *v) } else { t ^ *v };
    }
}

/// Clear frame -> what is sent.
pub fn scramble(f: &mut [u8]) {
    for (i, (v, &t)) in f.iter_mut().zip(pn_bytes()).enumerate() {
        *v = if i & 1 == 1 { (0xFF - *v) ^ t } else { t ^ *v };
    }
}

pub fn line_counter(f: &[u8]) -> usize {
    ((f[67] as usize) << 8 | f[68] as usize) & 0x0FFF
}

pub(super) fn bits_at(f: &[u8], bit: usize, n: usize) -> u32 {
    (0..n).fold(0u32, |v, i| {
        let b = bit + i;
        v << 1 | (f[b >> 3] >> (7 - (b & 7)) & 1) as u32
    })
}

pub(super) fn set_bits_at(f: &mut [u8], bit: usize, n: usize, v: u32) {
    for i in 0..n {
        let b = bit + i;
        let m = 0x80u8 >> (b & 7);
        if v >> (n - 1 - i) & 1 != 0 {
            f[b >> 3] |= m;
        } else {
            f[b >> 3] &= !m;
        }
    }
}

impl Default for Line {
    fn default() -> Self {
        Line {
            ir: std::array::from_fn(|_| vec![0; IR_WIDTH]),
            vis: std::array::from_fn(|_| vec![0; VIS_WIDTH]),
        }
    }
}

pub fn unpack(f: &[u8], l: &mut Line) {
    for k in 0..3 {
        let s = &f[(IR_BLOCK_BITS / 8) * (k + 1) + 2..];
        for (d, &v) in l.ir[k].iter_mut().zip(s) {
            *d = 255 - v;
        }
    }
    for i in 0..IR_WIDTH {
        l.ir[3][i] = ((1023 - bits_at(f, IR4_BIT + i * 10, 10)) >> 2) as u8;
    }
    for r in 0..4 {
        let b0 = VIS_BASE + VIS_BLOCK_BITS * r + 24;
        for i in 0..VIS_WIDTH {
            l.vis[r][i] = (bits_at(f, b0 + i * 6, 6) << 2 | 2) as u8;
        }
    }
}

/// A clear frame with this line (spare area zero) and counter.
pub fn pack(f: &mut [u8], counter: usize, l: &Line) {
    f.fill(0);
    f[3] = 1;
    f[67] = (counter >> 8) as u8;
    f[68] = counter as u8;
    f[193] = (counter % 25) as u8;
    for k in 0..3 {
        let o = (IR_BLOCK_BITS / 8) * (k + 1) + 2;
        for (d, &v) in f[o..o + IR_WIDTH].iter_mut().zip(&l.ir[k]) {
            *d = 255 - v;
        }
    }
    for i in 0..IR_WIDTH {
        let v = 1023 - ((l.ir[3][i] as u32) << 2 | 2);
        set_bits_at(f, IR4_BIT + i * 10, 10, v);
    }
    for r in 0..4 {
        let b0 = VIS_BASE + VIS_BLOCK_BITS * r + 24;
        for i in 0..VIS_WIDTH {
            set_bits_at(f, b0 + i * 6, 6, (l.vis[r][i] >> 2) as u32);
        }
    }
}

/// Set bits in the spare area of a clear frame (sent as zero), and the bits there.
pub fn spare_errors(f: &[u8]) -> (u32, u32) {
    let e = f[SPARE].iter().map(|b| b.count_ones()).sum();
    (e, (SPARE.end() - SPARE.start() + 1) as u32 * 8)
}

/// The test scan line `line` (as the C++ test signal).
pub fn test_line(line: usize, l: &mut Line) {
    for k in 0..4 {
        for x in 0..IR_WIDTH {
            let xf = x as f64;
            let v = 128.0
                + 100.0
                    * (xf * 0.004 * (k + 1) as f64 + line as f64 * 0.09 + k as f64).sin()
                    * (xf * 0.0007 + k as f64).cos();
            l.ir[k][x] = (v as i32).clamp(1, 254) as u8;
        }
    }
    for r in 0..4 {
        for x in 0..VIS_WIDTH {
            let v = 120.0 + 100.0 * (x as f64 * 0.001 + ((line * 4 + r) as f64) * 0.02).sin();
            l.vis[r][x] = (v as i32).clamp(0, 255) as u8;
        }
    }
}

impl SvissrGen {
    pub fn new(rate: f64, snr_db: f64, cfo_hz: f64, ppm: f64, seed: u64) -> Self {
        let pulse = PulseTable::new(0.5, 8);
        let amp = 0.2;
        let sigma = if snr_db < 99.0 {
            ((amp * amp / (10f64.powf(snr_db / 10.0) * SYM_RATE)) * rate / 2.0).sqrt() as f32
        } else {
            0.0
        };
        let mut rng = Rng::new(seed);
        let phase = rng.uniform() * 2.0 * PI;
        SvissrGen {
            scale: amp / pulse.energy.sqrt(),
            pulse,
            syms: Default::default(),
            ring: [0.0; 64],
            sym_n: 0,
            out_n: 0,
            step: SYM_RATE * (1.0 + ppm * 1e-6) / rate,
            sigma,
            phase,
            dph: 2.0 * PI * cfo_hz / rate,
            rng,
            level: 1.0,
            first_line: 0,
            lines: 8,
            line: 0,
            frames: 0,
        }
    }

    pub fn set_lines(&mut self, first: usize, lines: usize) {
        self.first_line = first.min(MAX_LINES - 1);
        self.lines = lines.max(1);
        self.line = self.first_line;
    }

    pub(super) fn frame(&mut self) {
        let mut l = Line::default();
        test_line(self.line, &mut l);
        let mut f = vec![0u8; FRAME_BYTES];
        pack(&mut f, self.line, &l);
        scramble(&mut f);
        self.line += 1;
        if self.line >= self.first_line + self.lines || self.line >= MAX_LINES {
            self.line = self.first_line;
        }
        let pre = preamble_bits();
        let bits = pre
            .iter()
            .copied()
            .chain((0..FRAME_BITS).map(|i| f[i >> 3] >> (7 - (i & 7)) & 1));
        for b in bits {
            if b != 0 {
                self.level = -self.level;
            }
            self.syms.push_back(self.level);
        }
        self.frames += 1;
    }
}

impl Generator for SvissrGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let span = self.pulse.span;
        for o in out.iter_mut() {
            let t = self.out_n as f64 * self.step;
            self.out_n += 1;
            let k0 = t.floor() as i64;
            while self.sym_n <= k0 + span + 1 {
                if self.syms.is_empty() {
                    self.frame();
                }
                self.ring[(self.sym_n & 63) as usize] = self.syms.pop_front().unwrap_or(1.0);
                self.sym_n += 1;
            }
            let mut acc = 0f32;
            for k in (k0 - span).max(0)..=k0 + span + 1 {
                acc += self.ring[(k & 63) as usize] * self.pulse.h(t - k as f64);
            }
            let a = acc as f64 * self.scale;
            let (s, c) = self.phase.sin_cos();
            let mut v = Complex32::new((a * c) as f32, (a * s) as f32);
            self.phase = (self.phase + self.dph) % (2.0 * PI);
            if self.sigma > 0.0 {
                v += self.rng.cgauss(self.sigma);
            }
            *o = v;
        }
    }
}

pub fn default_gen() -> Box<dyn Generator> {
    Box::new(SvissrGen::new(RATE, 15.0, 0.0, 0.0, 1))
}

impl Pic {
    pub(super) fn new(w: usize, h: usize) -> Self {
        Pic {
            w,
            h,
            pix: vec![0; w * h],
            rows: 0,
            max_row: None,
            dirty: false,
        }
    }
    pub(super) fn set_row(&mut self, y: usize, d: &[u8]) {
        if y >= self.h {
            return;
        }
        self.pix[y * self.w..(y + 1) * self.w].copy_from_slice(&d[..self.w]);
        self.rows += 1;
        self.max_row = Some(self.max_row.map_or(y, |m| m.max(y)));
        self.dirty = true;
    }
}

impl Default for SvissrReceiver {
    fn default() -> Self {
        Self::new(RATE)
    }
}
