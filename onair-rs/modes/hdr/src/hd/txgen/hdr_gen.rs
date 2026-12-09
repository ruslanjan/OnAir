// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn transfer_bits(pdu: &[u8], pci: u32, len: usize) -> Vec<u8> {
    let mut bits = vec![0u8; len];
    pack_transfer(pdu, pci, len, &mut bits);
    scramble(&mut bits);
    bits
}

/// The HD Radio test signal generator.
pub struct HdrGen {
    pub(super) am: bool,
    pub(super) ma3: bool,
    pub(super) mp3: bool,
    pub(super) cfo_hz: f64,
    pub(super) amp_a: f32,
    pub(super) amp: f32,
    pub(super) lv: AmLevels,
    pub(super) sigma: f32,
    pub(super) c: Content,
    pub(super) tx: FmTx,
    pub(super) am_tx: AmTx,
    pub(super) pm: Vec<u8>,
    pub(super) px: Vec<u8>,
    pub(super) pxi: PxInterleaver,
    pub(super) pl: Vec<u8>,
    pub(super) pu: Vec<u8>,
    pub(super) s: Vec<u8>,
    pub(super) t: Vec<u8>,
    pub(super) pids_w: Vec<u8>,
    pub(super) groups: VecDeque<Vec<u8>>,
    pub(super) groups3: VecDeque<Vec<u8>>,
    pub(super) blk: usize,
    pub(super) pend: Vec<C>,
    pub(super) pos: usize,
    pub(super) ph: f64,
    pub(super) aph: f64,
    pub(super) tone: f64,
    pub(super) noise: Noise,
}

impl Default for HdrGen {
    fn default() -> Self {
        Self::new()
    }
}

impl HdrGen {
    pub fn new() -> Self {
        Self::with_config(GenConfig::default())
    }

    pub fn with_config(cfg: GenConfig) -> Self {
        let am = matches!(cfg.waveform, Waveform::AmMa1 | Waveform::AmMa3);
        let ma3 = cfg.waveform == Waveform::AmMa3;
        let mp3 = cfg.waveform == Waveform::FmMp3;
        let rate = RATE_FM;
        let snr = 10f64.powf(cfg.snr_db.clamp(-30.0, 100.0) / 10.0);
        let mut amp_a = 0.25f32;
        let mut amp = 0.0f32;
        let mut lv = AmLevels::default();
        let sigma2 = if !am {
            amp = amp_a * (0.01f32 / (382.0 * 2.0)).sqrt(); // the digital sidebands 20 dB below the analog FM
            let psc = 2.0 * (amp as f64).powi(2);
            psc * rate / ((RATE_FM / FFT_FM as f64) * snr)
        } else {
            let a2 = amp_a * amp_a;
            if ma3 {
                // MA3: the unmodulated carrier and the digital subcarriers nearer to it than in MA1
                lv.pri = (a2 * 10f32.powf(-1.5) / 10.5).sqrt();
                lv.sec = (a2 * 10f32.powf(-2.1) / 10.5).sqrt();
                lv.ter = lv.sec;
                lv.pids = (a2 * 10f32.powf(-2.2) / 2.5).sqrt();
                lv.reference = (a2 * 10f32.powf(-1.1) / 0.25).sqrt();
            } else {
                // dBc per subcarrier: primary -30, secondary -43, tertiary -44, PIDS -37, reference -26
                lv.pri = (a2 * 1e-3 / 10.5).sqrt();
                lv.sec = (a2 * 10f32.powf(-4.3) / 2.5).sqrt();
                lv.ter = (a2 * 10f32.powf(-4.4) / 0.5).sqrt();
                lv.pids = (a2 * 10f32.powf(-3.7) / 2.5).sqrt();
                lv.reference = (a2 * 10f32.powf(-2.6) / 0.25).sqrt();
            }
            let psc = 10.5 * (lv.pri as f64).powi(2);
            psc * rate / ((RATE_FM / 4096.0) * snr)
        };
        amp_a *= 10f32.powf(cfg.host_db.clamp(-60.0, 40.0) as f32 / 20.0);
        let mut pxi = PxInterleaver::default();
        pxi.reset(P3_LEN_MP3);
        HdrGen {
            am,
            ma3,
            mp3,
            cfo_hz: if cfg.cfo_hz.is_finite() {
                cfg.cfo_hz
            } else {
                0.0
            },
            amp_a,
            amp,
            lv,
            sigma: (sigma2 / 2.0).sqrt() as f32,
            c: Content::new(mp3, cfg.alert),
            tx: FmTx::new(),
            am_tx: AmTx::new(),
            pm: Vec::new(),
            px: Vec::new(),
            pxi,
            pl: Vec::new(),
            pu: Vec::new(),
            s: Vec::new(),
            t: Vec::new(),
            pids_w: Vec::new(),
            groups: VecDeque::new(),
            groups3: VecDeque::new(),
            blk: 0,
            pend: Vec::new(),
            pos: 0,
            ph: 0.0,
            aph: 0.0,
            tone: 0.0,
            noise: Noise::new(cfg.seed),
        }
    }

    pub(super) fn produce_block(&mut self) {
        self.pend.clear();
        self.pos = 0;
        let mut base = std::mem::take(&mut self.pend);
        if !self.am {
            if self.blk == 0 {
                self.fm_frame();
            }
            let b = self.blk;
            let px = if self.mp3 {
                Some(&self.px[b * P3_LEN_MP3..(b + 1) * P3_LEN_MP3])
            } else {
                None
            };
            let psmi = if self.mp3 { 3 } else { 1 };
            self.tx.block(
                &self.pm[b * PM_BLOCK..(b + 1) * PM_BLOCK],
                px,
                b,
                psmi,
                self.amp,
                &mut base,
            );
            for v in base.iter_mut() {
                // analog FM, a 1 kHz tone at 50 kHz deviation
                *v += C::new(self.aph.cos() as f32, self.aph.sin() as f32) * self.amp_a;
                self.aph += 2.0 * PI * 50_000.0 * self.tone.sin() / RATE_FM;
                self.tone += 2.0 * PI * 1000.0 / RATE_FM;
                if self.tone > 2.0 * PI {
                    self.tone -= 2.0 * PI;
                }
                if self.aph > PI {
                    self.aph -= 2.0 * PI;
                } else if self.aph < -PI {
                    self.aph += 2.0 * PI;
                }
            }
            self.blk = (self.blk + 1) % 16;
        } else {
            if self.blk == 0 {
                self.am_frame();
            }
            let b = self.blk;
            let e = b * 32 * AM_COLS;
            let n = 32 * AM_COLS;
            self.am_tx.block(
                &self.pl[e..e + n],
                &self.pu[e..e + n],
                &self.s[e..e + n],
                &self.t[e..e + n],
                &self.pids_w[b * 64..b * 64 + 64],
                b,
                &self.lv,
                &mut base,
                self.ma3,
            );
            let m = if self.ma3 { 0.0 } else { 0.3f32 }; // MA3: the carrier without audio
            for v in base.iter_mut() {
                // analog AM, a 1 kHz tone at 30 % modulation
                *v += C::new(self.amp_a * (1.0 + m * self.tone.sin() as f32), 0.0);
                self.tone += 2.0 * PI * 1000.0 / RATE_FM;
                if self.tone > 2.0 * PI {
                    self.tone -= 2.0 * PI;
                }
            }
            self.blk = (self.blk + 1) % 8;
        }
        self.pend = base;
    }

    pub(super) fn fm_frame(&mut self) {
        let pdu = self.c.pdu_fm();
        let bits = transfer_bits(&pdu, PCI_AUDIO_FIXED, P1_LEN_FM);
        let mut kept = Vec::with_capacity(P1_ENC_FM);
        encode_punct(&CODE_FM, &bits, &PUNCT_25, &mut kept);
        self.pm.clear();
        self.pm.resize(16 * PM_BLOCK, 0);
        let pos = fm_p1_pos();
        for (k, &v) in kept.iter().enumerate() {
            if let Some(&p) = pos.get(k) {
                self.pm[p as usize] = v;
            }
        }
        let pp = fm_pids_pos();
        for bc in 0..16 {
            let mut pb = [0u8; 80];
            self.c.pids_l1(&mut pb);
            let mut pe = Vec::with_capacity(200);
            encode_punct(&CODE_FM, &pb, &PUNCT_25, &mut pe);
            for (k, &v) in pe.iter().enumerate() {
                if let Some(&p) = pp.get(k) {
                    self.pm[bc * PM_BLOCK + p as usize] = v;
                }
            }
        }
        if self.mp3 {
            // P3 on the extended partitions: a code word per two blocks, through the convolutional interleaver
            self.px.clear();
            self.px.resize(16 * P3_LEN_MP3, 0);
            for c in 0..8 {
                while self.pxi.wants_frame() {
                    let pdu = self.c.pdu_fm_p3();
                    let b3 = transfer_bits(&pdu, PCI_AUDIO, P3_LEN_MP3);
                    let mut kept = Vec::new();
                    encode_punct(&CODE_FM, &b3, &PUNCT_P3, &mut kept);
                    self.pxi.add_frame(&kept);
                }
                self.pxi
                    .call(&mut self.px[c * 2 * P3_LEN_MP3..(c + 1) * 2 * P3_LEN_MP3]);
            }
        }
    }

    pub(super) fn am_group(&mut self) -> Vec<u8> {
        let mut g = Vec::with_capacity(72_000);
        for _ in 0..8 {
            let pdu = self.c.pdu_am_p1();
            let bits = transfer_bits(&pdu, PCI_AUDIO_FIXED, P1_LEN_AM);
            encode_punct(&CODE_E1, &bits, &PUNCT_E1, &mut g);
        }
        g
    }

    pub(super) fn am_frame(&mut self) {
        let m = am_maps();
        while self.groups.len() < 4 {
            let g = self.am_group();
            self.groups.push_back(g);
        }
        let words = 8 * 32 * AM_COLS;
        for v in [&mut self.pl, &mut self.pu, &mut self.s, &mut self.t] {
            v.clear();
            v.resize(words, 0);
        }
        fn set(m: &mut [u8], b: AmBit, v: u8) {
            if v != 0 {
                m[b.elem as usize] |= 1 << b.bit;
            }
        }
        {
            let gb = &self.groups[0];
            let gm = &self.groups[3];
            for n in 0..18000 {
                let i = (n / 3) * 12;
                set(&mut self.pl, m.bl[n], gb[i + BL_DELAY[n % 3]]);
                set(&mut self.pl, m.ml[n], gm[i + ML_DELAY[n % 3]]);
                set(&mut self.pu, m.bu[n], gb[i + BU_DELAY[n % 3]]);
                set(&mut self.pu, m.mu[n], gm[i + MU_DELAY[n % 3]]);
            }
        }
        if self.ma3 {
            // P3 (MA3): code E1 like P1, on T (lower) and S (upper) as 64-QAM, the M bits three frames ahead of the B bits
            while self.groups3.len() < 4 {
                let pdu = self.c.pdu_am_p3(P3_LEN_MA3);
                let bits = transfer_bits(&pdu, PCI_AUDIO, P3_LEN_MA3);
                let mut g = Vec::new();
                encode_punct(&CODE_E1, &bits, &PUNCT_E1, &mut g);
                self.groups3.push_back(g);
            }
            let hb = &self.groups3[0];
            let hm = &self.groups3[3];
            for n in 0..18000 {
                let i = (n / 3) * 12;
                let ml = m.ml[n];
                let mu = m.mu[n];
                set(
                    &mut self.t,
                    AmBit {
                        elem: ml.elem,
                        bit: ml.bit - 3,
                    },
                    hb[i + BL_DELAY[n % 3]],
                );
                set(&mut self.t, ml, hm[i + ML_DELAY[n % 3]]);
                set(
                    &mut self.s,
                    AmBit {
                        elem: mu.elem,
                        bit: mu.bit - 3,
                    },
                    hb[i + BU_DELAY[n % 3]],
                );
                set(&mut self.s, mu, hm[i + MU_DELAY[n % 3]]);
            }
            self.groups3.pop_front();
        } else {
            let pdu = self.c.pdu_am_p3(P3_LEN_MA1);
            let bits = transfer_bits(&pdu, PCI_AUDIO, P3_LEN_MA1);
            let mut p3 = Vec::new();
            encode_punct(&CODE_E2, &bits, &PUNCT_E2, &mut p3);
            for n in 0..12000 {
                set(&mut self.t, m.el[n], p3[(n / 2) * 6 + EL_DELAY[n % 2]]);
            }
            for n in 0..24000 {
                set(&mut self.s, m.eu[n], p3[(n / 4) * 6 + EU_DELAY[n % 4]]);
            }
        }
        for b in 0..8 {
            for col in 0..AM_COLS {
                for &row in &m.train_row[col] {
                    let e = (b * 32 + row) * AM_COLS + col;
                    self.pl[e] = 0x25;
                    self.pu[e] = 0x25;
                    if self.ma3 {
                        self.s[e] = 0x25;
                        self.t[e] = 0x25;
                    } else {
                        self.s[e] = 0x9;
                        self.t[e] = 0x2;
                    }
                }
            }
        }
        self.pids_w.clear();
        self.pids_w.resize(8 * 64, 0);
        for b in 0..8 {
            let mut pb = [0u8; 80];
            self.c.pids_l1(&mut pb);
            let mut pe = [0u8; 240];
            conv_encode(&CODE_E2, &pb, &mut pe);
            let w = &mut self.pids_w[b * 64..b * 64 + 64];
            for n in 0..120 {
                let (i, j) = (n / 12, n % 12);
                if pe[i * 24 + PIDS_IL_DELAY[j]] != 0 {
                    w[m.pids_row_l[n] * 2] |= 1 << m.pids_bit_l[n];
                }
                if pe[i * 24 + PIDS_IU_DELAY[j]] != 0 {
                    w[m.pids_row_u[n] * 2 + 1] |= 1 << m.pids_bit_u[n];
                }
            }
            for row in [8, 24] {
                w[row * 2] = 0x9;
                w[row * 2 + 1] = 0x9;
            }
        }
        self.groups.pop_front();
    }
}

impl Generator for HdrGen {
    fn mode(&self) -> ModeId {
        super::super::ID
    }

    fn generate(&mut self, out: &mut [C]) {
        let w = 2.0 * PI * self.cfo_hz / RATE_FM;
        let mut done = 0;
        while done < out.len() {
            if self.pos >= self.pend.len() {
                self.produce_block();
                continue;
            }
            let k = (out.len() - done).min(self.pend.len() - self.pos);
            for i in 0..k {
                out[done + i] =
                    self.pend[self.pos + i] * C::new(self.ph.cos() as f32, self.ph.sin() as f32);
                self.ph += w;
                if self.ph > PI {
                    self.ph -= 2.0 * PI;
                } else if self.ph < -PI {
                    self.ph += 2.0 * PI;
                }
            }
            self.noise.add(&mut out[done..done + k], self.sigma);
            done += k;
            self.pos += k;
        }
    }
}
