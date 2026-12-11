// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Table 5.13 in MHz as fractions: [bandwidth 8, 7, 6, 5, 1.7][GI 1/4, 1/8, 1/16, 1/32][roll-off].
pub(super) const RATE: [[[(u32, u32); 3]; 4]; 5] = [
    [
        [(34, 5), (32, 5), (29, 5)],
        [(62, 9), (56, 9), (52, 9)],
        [(116, 17), (108, 17), (100, 17)],
        [(224, 33), (208, 33), (64, 11)],
    ],
    [
        [(119, 20), (28, 5), (203, 40)],
        [(217, 36), (49, 9), (91, 18)],
        [(203, 34), (189, 34), (175, 34)],
        [(196, 33), (182, 33), (56, 11)],
    ],
    [
        [(51, 10), (24, 5), (87, 20)],
        [(31, 6), (14, 3), (13, 3)],
        [(87, 17), (81, 17), (75, 17)],
        [(56, 11), (52, 11), (48, 11)],
    ],
    [
        [(17, 4), (4, 1), (29, 8)],
        [(155, 36), (35, 9), (65, 18)],
        [(145, 34), (135, 34), (125, 34)],
        [(140, 33), (130, 33), (40, 11)],
    ],
    [
        [(34, 25), (32, 25), (29, 25)],
        [(62, 45), (56, 45), (52, 45)],
        [(116, 85), (108, 85), (20, 17)],
        [(224, 165), (208, 165), (64, 55)],
    ],
];

/// None when the first CRC fails or the RFU byte is not 0.
pub fn unpack_signalling(b: &[u8]) -> Option<TdmSignalling> {
    if b.len() < SIG_INPUT
        || get_bits(b, 96, 16) != crc16_bits(&b[..96]) as u32
        || get_bits(b, 8, 8) != 0
    {
        return None;
    }
    let mut s = TdmSignalling {
        version: get_bits(b, 0, 8),
        frame_width_cu: get_bits(b, 16, 12) as usize,
        pat: get_bits(b, 28, 4) as usize,
        ti: TiConfig {
            common_multiplier: get_bits(b, 32, 6),
            late_taps: get_bits(b, 38, 6),
            slices: get_bits(b, 44, 6),
            slice_distance: get_bits(b, 50, 8),
            non_late_increment: get_bits(b, 58, 6),
        },
        ..Default::default()
    };
    if get_bits(b, 384, 16) == crc16_bits(&b[112..384]) as u32 {
        s.ll_present = b[112] != 0;
        s.ll_sat_active = b[114] != 0;
        s.next_conf = b[115] != 0;
        s.ll_pat = get_bits(b, 116, 4);
        s.bursts = get_bits(b, 124, 4);
        for i in 0..16 {
            s.burst[i] = get_bits(b, 128 + 16 * i, 16) as u16;
        }
    }
    Some(s)
}

/// Unit mean energy; index = label, the MSB the first bit.
pub fn tdm_constellation(m: u8) -> &'static [Complex32] {
    static C: OnceLock<[Vec<Complex32>; 3]> = OnceLock::new();
    let c = C.get_or_init(|| {
        let s = std::f32::consts::FRAC_1_SQRT_2;
        let qpsk = (0..4)
            .map(|l| Complex32::new((1 - 2 * (l >> 1)) as f32 * s, (1 - 2 * (l & 1)) as f32 * s))
            .collect();
        let psk8 = [45.0, 0.0, 180.0, 225.0, 90.0, 315.0, 135.0, 270.0]
            .iter()
            .map(|&d| polar(1.0, d))
            .collect();
        const P: [(usize, usize, f64); 16] = [
            (0xC, 0, 45.0),
            (0xE, 0, 135.0),
            (0xF, 0, 225.0),
            (0xD, 0, 315.0),
            (0x4, 1, 15.0),
            (0x0, 1, 45.0),
            (0x8, 1, 75.0),
            (0xA, 1, 105.0),
            (0x2, 1, 135.0),
            (0x6, 1, 165.0),
            (0x7, 1, 195.0),
            (0x3, 1, 225.0),
            (0xB, 1, 255.0),
            (0x9, 1, 285.0),
            (0x1, 1, 315.0),
            (0x5, 1, 345.0),
        ];
        let r = [1.0 / 7f64.sqrt(), 3.0 / 7f64.sqrt()];
        let mut apsk = vec![Complex32::new(0.0, 0.0); 16];
        for &(l, ring, d) in &P {
            apsk[l] = polar(r[ring], d);
        }
        [qpsk, psk8, apsk]
    });
    &c[m.min(2) as usize]
}

impl TdmGenerator {
    pub fn new(p: TdmParams, src: PacketSource) -> Self {
        let mut p = p;
        p.modulation = p.modulation.min(2);
        p.pat = p.pat.min(11);
        p.roll = p.roll.min(2);
        p.ofdm_guard = p.ofdm_guard.min(3);
        if bw_index(p.bw_mhz).is_none() {
            p.bw_mhz = 5.0;
        }
        let fw = p.frame_cu_or_table();
        let l = match ti_delays(&p.ti, tdm_data_cu(fw, p.pat).max(3)) {
            Some(l) => l,
            None => {
                p.ti = TiConfig::default();
                ti_delays(&p.ti, tdm_data_cu(fw, p.pat)).unwrap_or_default()
            }
        };
        let mut ti = TimeInterleaver::default();
        ti.configure(&l, false);
        TdmGenerator {
            p,
            src,
            ti,
            frame_bits: Vec::new(),
            pos: 0,
            codewords: 0,
            frames: 0,
            scr: tdm_scrambling(p.gold_n),
        }
    }
    pub fn params(&self) -> &TdmParams {
        &self.p
    }
    pub fn codewords_sent(&self) -> u64 {
        self.codewords
    }

    pub(super) fn build_frame(&mut self) {
        let fw = self.p.frame_cu_or_table();
        self.frame_bits.clear();
        self.frame_bits.resize(fw * CU_BITS, 0);
        self.frame_bits[..SOF_BITS].copy_from_slice(sof_bits());
        let s = TdmSignalling {
            frame_width_cu: fw,
            pat: self.p.pat,
            ti: self.p.ti,
            ..Default::default()
        };
        let sf = encode_signalling(&s);
        self.frame_bits[SOF_BITS..SOF_BITS + SF_BITS].copy_from_slice(&sf);
        let ncw = tdm_codewords(fw, self.p.pat);
        let mut at = HEADER_CU * CU_BITS;
        let mut ef = vec![0u8; TC_INPUT];
        let mut cw = Vec::new();
        let mut data = Vec::with_capacity(ncw * nbil(self.p.pat));
        for c in 0..ncw {
            let mut pk = [[0u8; 188]; PACKETS];
            for p in pk.iter_mut() {
                *p = (self.src)();
            }
            build_eframe(&pk, c as u32, &mut ef);
            encode_codeword(&ef, self.p.pat, &mut cw);
            data.extend_from_slice(&cw);
            self.codewords += 1;
        }
        for (i, iu) in data.chunks_exact(IU_BITS).enumerate() {
            let o = at + i * IU_BITS;
            self.ti.process(iu, &mut self.frame_bits[o..o + IU_BITS]);
        }
        at += data.len();
        if at < self.frame_bits.len() {
            prbs_bits(&mut self.frame_bits[at..]);
        }
        self.pos = 0;
        self.frames += 1;
    }

    /// One PL slot of 2176 scrambled symbols.
    pub fn next_slot(&mut self, out: &mut Vec<Complex32>) {
        let m = tdm_bits_per_symbol(self.p.modulation);
        if self.pos >= self.frame_bits.len() {
            self.build_frame();
        }
        let c = tdm_constellation(self.p.modulation);
        let s = std::f32::consts::FRAC_1_SQRT_2;
        let pilot = Complex32::new(s, s);
        out.clear();
        for i in 0..SLOT_SYMBOLS {
            let v = if tdm_is_pilot(i) {
                pilot
            } else {
                let mut l = 0usize;
                for _ in 0..m {
                    l = (l << 1) | self.frame_bits.get(self.pos).copied().unwrap_or(0) as usize;
                    self.pos += 1;
                }
                c[l]
            };
            out.push(v * self.scr[i]);
        }
    }
}

impl TdmSignal {
    /// `level`: rms of the output; `seed` of the noise.
    pub fn new(
        p: TdmParams,
        src: PacketSource,
        fs: f64,
        snr_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
        level: f64,
        seed: u64,
    ) -> Self {
        let tx = TdmGenerator::new(p, src);
        let p = *tx.params();
        let rsym = p.symbol_rate() * (1.0 + clock_ppm * 1e-6);
        let fs = if fs.is_finite() && fs > 0.0 {
            fs
        } else {
            4.0 * rsym
        };
        let sps = fs / rsym;
        let roll = tdm_roll_off(p.roll);
        let mut taps = vec![0f32; PHASES * SPAN];
        for ph in 0..PHASES {
            for j in 0..SPAN {
                // delay of symbol j of the window from the output instant
                let d = ph as f64 / PHASES as f64 + (SPAN / 2 - 1) as f64 - j as f64;
                taps[ph * SPAN + j] = rrc_at(d, roll) as f32;
            }
        }
        // unit-power symbols through a pulse of unit energy per symbol: unit mean power per sample
        let sigma = if snr_db >= 150.0 {
            0.0
        } else {
            level * (sps / 10f64.powf(snr_db / 10.0) / 2.0).sqrt()
        };
        TdmSignal {
            tx,
            taps,
            syms: VecDeque::new(),
            sym_base: -(SPAN as i64),
            t: 0.0,
            step: rsym / fs,
            slot: Vec::new(),
            ph: 0.0,
            dph: 2.0 * PI * cfo_hz / fs,
            sigma: sigma as f32,
            gain: level as f32,
            noise: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
        }
    }

    pub fn generator(&self) -> &TdmGenerator {
        &self.tx
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let n0 = self.t.floor();
            let frac = self.t - n0;
            let first = n0 as i64 - (SPAN as i64 / 2 - 1);
            // symbols first .. first + SPAN must be there
            while self.sym_base + (self.syms.len() as i64) < first + SPAN as i64 {
                if self.sym_base < 0 && self.syms.is_empty() {
                    self.syms
                        .extend(std::iter::repeat_n(Complex32::new(0.0, 0.0), SPAN));
                    continue;
                }
                self.tx.next_slot(&mut self.slot);
                self.syms.extend(self.slot.iter());
            }
            let drop = (first - self.sym_base).max(0) as usize;
            if drop > 0 {
                self.syms.drain(..drop.min(self.syms.len()));
                self.sym_base += drop as i64;
            }
            let p = ((frac * PHASES as f64) as usize).min(PHASES - 1);
            let h = &self.taps[p * SPAN..(p + 1) * SPAN];
            let mut acc = Complex32::new(0.0, 0.0);
            for (j, &w) in h.iter().enumerate() {
                acc += self.syms[j] * w;
            }
            let mut v =
                acc * self.gain * Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            self.ph += self.dph;
            if self.ph > PI {
                self.ph -= 2.0 * PI;
            } else if self.ph < -PI {
                self.ph += 2.0 * PI;
            }
            if self.sigma > 0.0 {
                v += crate::rx::gauss_pair(&mut self.noise) * self.sigma;
            }
            *o = v;
            self.t += self.step;
            if self.t > 1e6 {
                // keep the precision: move the time origin by whole symbols
                let sh = self.t.floor() - SPAN as f64;
                self.t -= sh;
                self.sym_base -= sh as i64;
            }
        }
    }
}
