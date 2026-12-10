// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl MacGen {
    pub fn new(c: MacGenConfig) -> MacGen {
        let mut g = MacGen {
            loop_: Vec::new(),
            bb: Vec::new(),
            loop_rot: Complex64::new(1.0, 0.0),
            pos: 0,
            rot: Complex64::new(1.0, 0.0),
            rng: Prng::new(c.seed),
            sigma: if c.snr_db >= 99.0 {
                0.0
            } else {
                (c.amp * (c.rate / 27e6 / 10f64.powf(c.snr_db / 10.0)).sqrt()
                    / std::f64::consts::SQRT_2) as f32
            },
            tone: Vec::new(),
            tone_at: 0,
            c,
        };
        g.c.loop_frames = g.c.loop_frames.clamp(1, 4);
        g.build_baseband();
        g.build_rf();
        g
    }

    pub(super) fn network_cmds(&self) -> Vec<SiCommand> {
        let mut nwo = vec![0x12, 0x81, 0x91];
        nwo.extend(self.c.country.bytes());
        let acc: u16 = 1 << 12 | 1 << 10 | SOUND_ADDRESS;
        vec![SiCommand {
            ci: CI_NETWORK,
            params: vec![
                SiParam {
                    pi: PI_NWO,
                    field: nwo,
                    group: vec![],
                },
                SiParam {
                    pi: PI_NWNAME,
                    field: self.c.network.bytes().collect(),
                    group: vec![],
                },
                SiParam {
                    pi: PI_LISTX,
                    field: vec![1, 1, (acc >> 8) as u8, acc as u8],
                    group: vec![],
                },
            ],
        }]
    }

    pub(super) fn tv_cmds(&self) -> Vec<SiCommand> {
        let mut sref = vec![0x01];
        sref.extend(self.c.name.bytes());
        let sref = SiParam {
            pi: PI_SREF,
            field: sref,
            group: vec![],
        };
        let vsam = if self.c.scrambled { 0x6 } else { 0x1 };
        let vconf = SiParam {
            pi: PI_VCONF,
            field: vec![(if self.c.wide { 0x30 } else { 0x20 }) | vsam],
            group: vec![],
        };
        let acc: u16 = 1 << 10 | SOUND_ADDRESS;
        let snd = SiParam {
            pi: PI_TVSOUND,
            field: vec![0x09, (acc >> 8) as u8, acc as u8],
            group: vec![],
        };
        let params = if self.c.scrambled {
            let a: u16 = 0x8000 | 1 << 10 | ECM_ADDRESS;
            let accm = SiParam {
                pi: PI_ACCM,
                field: vec![(a >> 8) as u8, a as u8, CA_EUROCRYPT],
                group: vec![],
            };
            vec![
                sref,
                SiParam {
                    pi: PI_PG,
                    field: vec![],
                    group: vec![accm, vconf, snd],
                },
            ]
        } else {
            vec![sref, vconf, snd]
        };
        vec![SiCommand { ci: CI_TV, params }]
    }

    pub(super) fn frame_packets(&mut self, k: usize, ct: &mut Counters) -> [Vec<Packet>; 2] {
        let mut pk: [Vec<Packet>; 2] = [
            vec![Packet::default(); PACKETS_PER_FRAME],
            vec![Packet::default(); PACKETS_PER_FRAME],
        ];
        for s in pk.iter_mut() {
            for p in s.iter_mut() {
                p.ci = ct.dummy & 3;
                ct.dummy = ct.dummy.wrapping_add(1);
                for (i, d) in p.data.iter_mut().enumerate() {
                    *d = (i * 37 + k) as u8;
                }
            }
        }
        let mut prs: u32 = 0x5A5A_1234 ^ k as u32;
        for i in 0..20 {
            let mut x = [0i16; 64];
            for v in x.iter_mut() {
                *v = self.tone[self.tone_at];
                self.tone_at = (self.tone_at + 1) % self.tone.len();
            }
            let p = &mut pk[0][4 * i + 1];
            p.address = SOUND_ADDRESS;
            p.ci = ct.sound & 3;
            ct.sound = ct.sound.wrapping_add(1);
            p.data[0] = PT_BC1;
            p.data[1..].copy_from_slice(&sound_encode(&x, false));
            if self.c.scrambled {
                for d in p.data.iter_mut().skip(1) {
                    prs = prs.wrapping_mul(1_103_515_245).wrapping_add(12345);
                    *d ^= (prs >> 16) as u8;
                }
            }
        }
        let groups = [
            (2usize, si_data_group(0, ct.dg[0], &self.network_cmds())),
            (42usize, si_data_group(1, ct.dg[1], &self.tv_cmds())),
        ];
        ct.dg[0] = ct.dg[0].wrapping_add(1);
        ct.dg[1] = ct.dg[1].wrapping_add(1);
        for (slot, g) in groups {
            for (i, p) in g.into_iter().enumerate() {
                if slot + 4 * i < PACKETS_PER_FRAME {
                    let mut p = p;
                    p.ci = ct.si & 3;
                    ct.si = ct.si.wrapping_add(1);
                    pk[0][slot + 4 * i] = p;
                }
            }
        }
        if self.c.scrambled {
            for slot in [22usize, 62] {
                let p = &mut pk[0][slot];
                p.address = ECM_ADDRESS;
                p.ci = ct.ecm & 3;
                ct.ecm = ct.ecm.wrapping_add(1);
                for d in p.data.iter_mut() {
                    prs = prs.wrapping_mul(1_103_515_245).wrapping_add(12345);
                    *d = (prs >> 16) as u8;
                }
            }
        }
        pk
    }

    pub(super) fn build_baseband(&mut self) {
        let v = self.c.variant;
        let n_frames = self.c.loop_frames;
        let line_n = LINE_SAMPLES;
        let frame_n = line_n * LINES;
        let total = frame_n * n_frames;
        self.bb = vec![0.5; total];
        // the tone, J.17 pre-emphasised (twice round the loop: settled)
        let n_tone = n_frames * 1280;
        let a = 8191.0 * 10f64.powf(self.c.tone_dbfs / 20.0);
        let w1 = 3000.0;
        let w2 = 3000.0 * 75f64.sqrt();
        let mut pre = Iir1::shelf(
            w1 / (2.0 * PI),
            w2 / (2.0 * PI),
            1.0 / 75f64.sqrt(),
            32000.0,
        );
        self.tone = vec![0; n_tone];
        for pass in 0..2 {
            for i in 0..n_tone {
                let x = a * (2.0 * PI * self.c.tone_hz * i as f64 / 32000.0).sin();
                let y = pre.run(x as f32);
                if pass == 1 {
                    self.tone[i] = y.clamp(-8192.0, 8191.0).round() as i16;
                }
            }
        }
        let mut ct = Counters::default();
        let prbs = prbs_frame(v);
        let per = v.line625_bits();
        let w = 768usize;
        let mut cut: u32 = 0x123_4567 ^ self.c.seed as u32;
        let at = |line: usize, s: i64, fb: usize| -> usize {
            let idx = (fb + (line - 1) * line_n) as i64 + s - 1;
            idx.rem_euclid(total as i64) as usize
        };
        let mut line_buf = vec![0.5f32; line_n];
        for k in 0..n_frames {
            let fb = k * frame_n;
            let planes = [
                render_field(self.c.pattern, w, FIELD_ROWS, 0, k as u64),
                render_field(self.c.pattern, w, FIELD_ROWS, 1, k as u64),
            ];
            let pk = self.frame_packets(k, &mut ct);
            let mut sub: [Vec<u8>; 2] = [Vec::new(), Vec::new()];
            for s in 0..v.subframes() {
                sub[s] = vec![0u8; DATA_LINES * SUBFRAME_BITS];
                for (n, p) in pk[s].iter().enumerate() {
                    sub[s][n * PACKET_BITS..(n + 1) * PACKET_BITS].copy_from_slice(&packet_bits(p));
                }
            }
            for l in 1..=LINES {
                line_buf.iter_mut().for_each(|x| *x = 0.5);
                let f1 = (FIELD1_FIRST..=310).contains(&l);
                let f2 = (FIELD2_FIRST..=622).contains(&l);
                if f1 || f2 {
                    let fl = if f1 { 0 } else { 1 };
                    let r = l - if f1 { FIELD1_FIRST } else { FIELD2_FIRST };
                    let rc_ = r + 1;
                    let [py, pu, pv] = &planes[fl];
                    let lerp = |row: &[f32], x: f64| -> f32 {
                        let x0 = (x.floor() as i64).clamp(0, w as i64 - 2) as usize;
                        let a = (x - x0 as f64).clamp(0.0, 1.0) as f32;
                        row[x0] * (1.0 - a) + row[x0 + 1] * a
                    };
                    for j in 0..LUMA_N {
                        let y = if r == 0 {
                            0.0
                        } else {
                            let x = (j as f64 + 0.5) * w as f64 / LUMA_N as f64 - 0.5;
                            lerp(&py[r * w..(r + 1) * w], x).clamp(0.0, 1.0)
                        };
                        line_buf[LUMA_FIRST - 1 + j] = y;
                    }
                    let is_u = chroma_is_u(l);
                    for n in 0..CHROMA_N {
                        let c = if rc_ >= FIELD_ROWS {
                            0.5
                        } else {
                            let lj = 2.0 * n as f64 - 4.0;
                            let x = (lj + 0.5) * w as f64 / LUMA_N as f64 - 0.5;
                            let row = if is_u {
                                &pu[rc_ * w..(rc_ + 1) * w]
                            } else {
                                &pv[rc_ * w..(rc_ + 1) * w]
                            };
                            let e = lerp(row, x);
                            let m = if is_u {
                                U_SCALE * e / 0.493
                            } else {
                                V_SCALE * e / 0.877
                            };
                            0.5 + m.clamp(-0.5, 0.5)
                        };
                        line_buf[CHROMA_FIRST - 1 + n] = c;
                    }
                    let c0 = line_buf[CHROMA_FIRST - 1];
                    let cl = line_buf[CHROMA_FIRST - 1 + CHROMA_N - 1];
                    let y0 = line_buf[LUMA_FIRST - 1];
                    let yl = line_buf[LUMA_FIRST - 1 + LUMA_N - 1];
                    for i in 0..10 {
                        line_buf[225 + i] = 0.5 + (c0 - 0.5) * rc(i, 10);
                    }
                    for i in 0..5 {
                        line_buf[584 + i] = cl + (y0 - cl) * rc(i, 5);
                    }
                    for i in 0..6 {
                        line_buf[1286 + i] = yl + (0.5 - yl) * rc(i, 6);
                    }
                    if self.c.scrambled {
                        cut = cut.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                        let cp = 53 + ((cut >> 8) % 254) as usize;
                        let n = 1286 - 236 + 1;
                        let tmp: Vec<f32> = line_buf[235..235 + n].to_vec();
                        for i in 0..n {
                            line_buf[235 + i] = tmp[(i + cp) % n];
                        }
                    }
                } else if l == 624 {
                    let mut seg = |s0: usize, s1: usize, lv: f32| {
                        for s in s0..=s1 {
                            line_buf[s - 1] = lv;
                        }
                    };
                    seg(210, 372, 0.5);
                    seg(372, 534, 1.0);
                    seg(534, 696, 0.0);
                    let tw = [0.125f32, 0.5, 0.875];
                    for i in 0..3 {
                        line_buf[370 + i] = 0.5 + 0.5 * tw[i];
                        line_buf[532 + i] = 1.0 - tw[i];
                        line_buf[694 + i] = 0.5 * tw[i];
                    }
                }
                if l != 625 {
                    for s in 0..line_n {
                        let i = at(l, s as i64 + 1, fb);
                        self.bb[i] = line_buf[s];
                    }
                }
                // the data burst
                let w1 = ((l & 1) ^ (k & 1)) != 0;
                let nb = if l == 625 { per } else { v.burst_bits() };
                let mut a = vec![1u8; nb + 1];
                for i in 1..=6 {
                    a[i] = lsw_bit(w1, i - 1);
                }
                if l <= DATA_LINES {
                    for s in 0..v.subframes() {
                        for i in 0..SUBFRAME_BITS {
                            let bit = 7 + s * SUBFRAME_BITS + i;
                            a[bit] = sub[s][(l - 1) * SUBFRAME_BITS + i]
                                ^ prbs[(l - 1) * per + (bit - 7)];
                        }
                    }
                } else if l == 624 {
                    let cm0 = nb - 31;
                    for (i, x) in a.iter_mut().enumerate().take(cm0).skip(7) {
                        *x = ((i - 7) & 1) as u8;
                    }
                    for i in cm0..=nb {
                        a[i] = ((CLAMP_MARKER >> (31 - (i - cm0))) & 1) as u8;
                    }
                } else {
                    let inv = k & 1 == 1;
                    for i in 0..96 {
                        a[7 + i] = fsd_bit(i) ^ inv as u8;
                    }
                    if inv {
                        for x in a.iter_mut().take(7).skip(1) {
                            *x ^= 1;
                        }
                    }
                    let sdf = Sdf {
                        chid: self.c.chid,
                        mvscg: 0x1
                            | 0x2
                            | 0x4
                            | (if self.c.wide { 0 } else { 0x8 })
                            | 0x10
                            | ((if self.c.scrambled { 0x6 } else { 0x1 }) << 5),
                        cafcnt: (k >> 8) as u32,
                        ..Default::default()
                    };
                    let kk = (k & 255) as u32;
                    let odd = k & 1 == 1;
                    let mk = |t: i32, a: [u32; 6], links: bool| Rdf {
                        tdmcid: t,
                        fcnt: kk,
                        udf: false,
                        fln1: a[0],
                        lln1: a[1],
                        fln2: a[2],
                        lln2: a[3],
                        fcp: a[4],
                        lcp: a[5],
                        links,
                    };
                    let r3 = mk(0x00, [1023, 1023, 1023, 1023, 2047, 2047], false);
                    let rdf = [
                        mk(0x01, [0, 622, 1023, 1023, 9, 205], odd),
                        mk(0x10, [22, 309, 334, 621, 231, 583], odd),
                        mk(0x11, [22, 309, 334, 621, 585, 1285], odd),
                        r3,
                        r3,
                    ];
                    let sp = line625_encode(&sdf, &rdf, 0x1F);
                    a[103..103 + 546].copy_from_slice(&sp);
                }
                // duobinary: extreme levels = logic 1
                let mut d = vec![0f32; nb + 3];
                let mut b = 0i32;
                for i in 1..=nb {
                    let bn = (if a[i] == 1 { 0 } else { 1 }) ^ b;
                    d[i] = 0.5 * ((2 * bn - 1) + (2 * b - 1)) as f32;
                    b = bn;
                }
                for i in 1..=nb {
                    let idx = at(l, v.bit_sample(i), fb);
                    self.bb[idx] = 0.5 + DATA_AMP * d[i];
                }
                if v.bit_spacing() == 2 {
                    let dd = |j: i64| -> f32 {
                        if j >= 1 && j <= nb as i64 {
                            d[j as usize]
                        } else {
                            0.0
                        }
                    };
                    for i in 0..=nb as i64 {
                        let m =
                            9.0 / 16.0 * (dd(i) + dd(i + 1)) - 1.0 / 16.0 * (dd(i - 1) + dd(i + 2));
                        let idx = at(l, v.bit_sample(i as usize) + 1, fb);
                        self.bb[idx] = 0.5 + DATA_AMP * m;
                    }
                }
            }
        }
    }
}
