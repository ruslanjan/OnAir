// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CDR test signal. Port of `core/src/cdr/cdr_gen.cpp`: multiplex (GY/T 268.2), channel coding, sub-carrier matrix, OFDM with the
//! windowed guard interval, sub-frame allocation (GY/T 268.1), with noise, a carrier offset and (in the hybrid spectrum modes) an
//! analogue FM programme in the middle. The audio units are filler bytes, not DRA+.

use super::ldpc::{N as LDPC_N, ldpc};
use super::mux::*;
use super::phy::*;
use crate::util::Noise;
use onair_core::{Complex32, Generator, ModeId};
use rustfft::FftPlanner;
use std::f64::consts::PI;
use std::sync::Arc;

type C = Complex32;

pub const TEXT: &str = "OnAir CDR test signal. CDR sound uses the DRA+ codec.";
pub const NETWORK: &str = "OnAir CDR";
pub const NETWORK_ID: u64 = 0x100;
pub const FREQ_10HZ: u32 = 10_610_000;
pub const SERVICES: [u16; 3] = [0x1001, 0x1002, 0x1003];

#[derive(Debug, Clone)]
pub struct CdrGenConfig {
    pub tm: i32,
    pub sm: i32,
    pub msd_mod: usize,
    pub sdi_mod: usize,
    /// LDPC rate code: 0 = 1/4, 1 = 1/3, 2 = 1/2, 3 = 3/4.
    pub rate: usize,
    pub alloc: i32,
    pub text_service: bool,
    /// The analogue FM programme of the hybrid spectrum modes.
    pub host: bool,
    /// SNR in the bandwidth of the active carriers; 100 or more: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub seed: u32,
}

impl Default for CdrGenConfig {
    fn default() -> Self {
        CdrGenConfig {
            tm: 1,
            sm: 1,
            msd_mod: QPSK,
            sdi_mod: QPSK,
            rate: 3,
            alloc: 1,
            text_service: true,
            host: true,
            snr_db: 25.0,
            cfo_hz: 0.0,
            seed: 1,
        }
    }
}

/// What the transmitter carries.
#[derive(Debug, Clone, Default)]
pub struct CdrTxPlan {
    pub capacity_bytes: usize,
    pub sdi_bits: usize,
    pub rate_a: i32,
    pub rate_b: i32,
    pub stream_a: AudioStreamDesc,
    pub stream_b: AudioStreamDesc,
    pub smct: Smct,
    pub nit: Nit,
}

/// The baseband transmitter at 816 ksps, one sub-frame (160 ms) at a time.
pub struct CdrTransmitter {
    cfg: CdrGenConfig,
    pub plan: CdrTxPlan,
    lay: Option<Arc<Layout>>,
    fft_s: Arc<dyn rustfft::Fft<f32>>,
    fft_b: Arc<dyn rustfft::Fft<f32>>,
    logical: Vec<Vec<C>>,
    slot: usize,
    frame_no: u32,
    start_time: u32,
    tail: Vec<C>,
    scale: f32,
}

fn filler(n: usize, seed: u32) -> Vec<u8> {
    let mut s = seed.wrapping_mul(2_654_435_761).wrapping_add(0x9E37_79B9);
    if s == 0 {
        s = 1;
    }
    (0..n)
        .map(|_| {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            (s >> 24) as u8
        })
        .collect()
}

impl CdrTransmitter {
    pub fn new(cfg: CdrGenConfig) -> Self {
        let mut planner = FftPlanner::new();
        let lay = if (1..=3).contains(&cfg.alloc)
            && cfg.rate <= 3
            && cfg.msd_mod <= 2
            && cfg.sdi_mod <= 2
        {
            layout_for(cfg.tm, cfg.sm)
        } else {
            None
        };
        let (ns, nb) = lay.as_ref().map_or((64, 64), |l| (l.tp.ns, l.tp.nb));
        let mut t = CdrTransmitter {
            fft_s: planner.plan_fft_inverse(ns),
            fft_b: planner.plan_fft_inverse(nb),
            cfg,
            plan: CdrTxPlan::default(),
            lay,
            logical: Vec::new(),
            slot: 16,
            frame_no: 0,
            start_time: 0,
            tail: Vec::new(),
            scale: 1.0,
        };
        if let Some(l) = t.lay.clone() {
            t.make_plan(&l);
            // mean power of an OFDM symbol with 1/sqrt(Ns): data cells 1, SI cells and pilots 2
            let e: f64 = l
                .kind
                .iter()
                .map(|&k| if k == ELEM_DATA { 1.0 } else { 2.0 })
                .sum::<f64>()
                / (l.sn * l.tp.ns) as f64;
            t.scale = (1.0 / e.sqrt()) as f32;
        }
        t
    }

    pub fn ok(&self) -> bool {
        self.lay.is_some() && self.plan.capacity_bytes > 0
    }

    pub fn layout(&self) -> Option<&Arc<Layout>> {
        self.lay.as_ref()
    }

    fn make_plan(&mut self, l: &Layout) {
        let c = &self.cfg;
        let p = &mut self.plan;
        p.capacity_bytes = l.msd_bits(c.msd_mod, c.rate) / 8;
        p.sdi_bits = l.sdi_bits(c.sdi_mod);
        let avail = (p.capacity_bytes as f64
            - 470.0
            - if c.text_service {
                TEXT.len() as f64 + 20.0
            } else {
                0.0
            })
        .max(100.0);
        p.rate_a = (avail * 0.55 * 8.0 / 0.64 / 100.0) as i32 * 100;
        p.rate_b = (avail * 0.35 * 8.0 / 0.64 / 100.0) as i32 * 100;
        p.stream_a = AudioStreamDesc {
            algo: 0,
            rate100: p.rate_a / 100,
            sample_rate_code: 7,
            channels_code: 2,
            language: "chi".into(),
        };
        p.stream_b = AudioStreamDesc {
            rate100: p.rate_b / 100,
            sample_rate_code: 5,
            channels_code: 1,
            ..p.stream_a.clone()
        };
        let mut services = vec![SERVICES[0], SERVICES[1]];
        if c.text_service {
            services.push(SERVICES[2]);
        }
        p.smct.frames = vec![SmctEntry {
            smf_id: 1,
            hier: false,
            high: false,
            tx_mode: 0xF,
            services,
        }];
        p.nit.country = "CHN".into();
        p.nit.network_id = NETWORK_ID;
        p.nit.freqs = vec![FREQ_10HZ];
        p.nit.name = NETWORK.as_bytes().to_vec();
    }

    fn audio_sub_frame(
        &self,
        st: &AudioStreamDesc,
        rate: i32,
        units: usize,
        ticks: u32,
        id: u32,
    ) -> MuxSubFrame {
        let mut s = MuxSubFrame {
            has_start_time: true,
            start_time: self.start_time,
            has_audio: true,
            has_ext: true,
            streams: vec![st.clone()],
            ..Default::default()
        };
        let total = (rate.max(0) as usize) * 64 / 800; // bytes in 640 ms
        for i in 0..units {
            let n = total / units + usize::from(i < total % units);
            let seed = self
                .cfg
                .seed
                .wrapping_mul(7919)
                .wrapping_add(id.wrapping_mul(104_729))
                .wrapping_add(self.frame_no.wrapping_mul(31))
                .wrapping_add(i as u32);
            s.audio.push(AudioUnit {
                stream: 0,
                rel_time: i as u32 * ticks,
                data: filler(n, seed),
            });
        }
        s
    }

    fn service_frame(&self) -> Vec<u8> {
        let p = &self.plan;
        let mut subs = vec![
            // 1024 samples at 48 kHz = 480 x 1/22500 s; at 32 kHz 720
            sub_frame_bytes(&self.audio_sub_frame(&p.stream_a, p.rate_a, 30, 480, 1)),
            sub_frame_bytes(&self.audio_sub_frame(&p.stream_b, p.rate_b, 20, 720, 2)),
        ];
        if self.cfg.text_service {
            let s = MuxSubFrame {
                has_start_time: true,
                start_time: self.start_time,
                has_data: true,
                data: vec![DataUnit {
                    utype: 160,
                    data: TEXT.as_bytes().to_vec(),
                }],
                ..Default::default()
            };
            subs.push(sub_frame_bytes(&s));
        }
        let h = ServiceFrameHeader {
            smf_id: 1,
            ..Default::default()
        };
        service_frame_bytes(&h, &subs, p.capacity_bytes)
    }

    fn build_logical(&mut self, l: &Layout) -> Vec<C> {
        let mut v = vec![C::new(0.0, 0.0); l.elems()];
        // service description channel: scrambling, 1/4 convolutional code, bit interleaver, mapping
        {
            let ctl =
                control_frame_bytes(&[smct_bytes(&self.plan.smct), nit_bytes(&self.plan.nit)]);
            let t = self.plan.sdi_bits;
            let mut bits: Vec<u8> = (0..t)
                .map(|i| ctl.get(i / 8).map_or(1, |b| (b >> (7 - i % 8)) & 1))
                .collect();
            scramble_bits(&mut bits);
            let mut code = vec![0u8; 4 * (t + 6)];
            conv_encode(&bits, &mut code);
            let r = interleaver(code.len());
            let il: Vec<u8> = (0..code.len()).map(|n| code[r[n]]).collect();
            let mb = mod_bits(self.cfg.sdi_mod);
            for (i, &pos) in l.sdis_pos.iter().enumerate() {
                if let (Some(b), Some(o)) = (il.get(i * mb..(i + 1) * mb), v.get_mut(pos)) {
                    *o = map_bits(b, self.cfg.sdi_mod, 1.0);
                }
            }
        }
        // service data channel: scrambling, LDPC, mapping (the sub-carrier interleaving is in msds_pos)
        {
            let sf = self.service_frame();
            let nbits = self.plan.capacity_bytes * 8;
            let mut bits: Vec<u8> = (0..nbits)
                .map(|i| sf.get(i / 8).map_or(1, |b| (b >> (7 - i % 8)) & 1))
                .collect();
            scramble_bits(&mut bits);
            let code = ldpc(self.cfg.rate);
            let k = code.k();
            let cw = l.codewords_for(self.cfg.msd_mod);
            let mut words = vec![0u8; cw * LDPC_N];
            for c in 0..cw {
                if let Some(b) = bits.get(c * k..(c + 1) * k) {
                    code.encode(b, &mut words[c * LDPC_N..(c + 1) * LDPC_N]);
                }
            }
            let mb = mod_bits(self.cfg.msd_mod);
            for (m, &pos) in l.msds_pos.iter().enumerate() {
                if let (Some(b), Some(o)) = (words.get(m * mb..(m + 1) * mb), v.get_mut(pos)) {
                    *o = map_bits(b, self.cfg.msd_mod, 1.0);
                }
            }
        }
        self.frame_no = self.frame_no.wrapping_add(1);
        self.start_time = self.start_time.wrapping_add(14_400); // 640 ms in 1/22500 s
        v
    }

    fn synth_subframe(&mut self, l: &Layout, f: usize, s: usize, out: &mut Vec<C>) {
        let tp = l.tp;
        let (p, q) = phys_to_logical(self.cfg.alloc, f, s);
        let si = SysInfo {
            nominal: nominal_code(l.spec.nominal_khz),
            spec: self.cfg.sm,
            frame: f,
            subframe: s,
            alloc: self.cfg.alloc,
            sdi_mod: self.cfg.sdi_mod,
            msd_mod: self.cfg.msd_mod,
            uniform: true,
            rate_hi: self.cfg.rate,
            ..Default::default()
        };
        let si_sym = si_symbols(&si);
        let (sn, cols) = (l.sn, l.cols);
        let mut buf = vec![C::new(0.0, 0.0); SUBFRAME_LEN + tp.tg];
        for (b, t) in buf.iter_mut().zip(self.tail.iter()) {
            *b = *t;
        }
        let tg = tp.tg;
        let place = |buf: &mut [C], start: usize, tr: usize, body: &[C]| {
            let tu = body.len();
            for t in 0..tr + tu + tg {
                let w = if t < tg {
                    0.5 + 0.5 * (PI + PI * (t as f64 + 0.5) / tg as f64).cos()
                } else if t >= tr + tu {
                    0.5 + 0.5 * (PI * ((t - tr - tu) as f64 + 0.5) / tg as f64).cos()
                } else {
                    1.0
                };
                let k = (t as i64 - tr as i64).rem_euclid(tu as i64) as usize;
                if let Some(o) = buf.get_mut(start + t) {
                    *o += body[k] * w as f32;
                }
            }
        };
        // beacon: two copies of the sync signal and a cyclic prefix
        {
            let nb = tp.nb;
            let mut x = vec![C::new(0.0, 0.0); nb];
            for (n, &k) in l.sync_carrier.iter().enumerate() {
                x[k.rem_euclid(nb as i32) as usize] = l.beacon_seq[n];
            }
            self.fft_b.process(&mut x);
            let g = self.scale / (nb as f32).sqrt();
            let body: Vec<C> = (0..tp.tu).map(|i| x[i % nb] * g).collect();
            place(&mut buf, 0, tp.tbcp, &body);
        }
        let ns = tp.ns;
        let lv = &self.logical[p];
        let mut x = vec![C::new(0.0, 0.0); ns];
        for a in 0..sn {
            x.fill(C::new(0.0, 0.0));
            for c in 0..cols {
                let e = a * cols + c;
                let z = match l.kind[e] {
                    ELEM_SI => si_sym
                        .get(l.si_sym[e].max(0) as usize)
                        .copied()
                        .unwrap_or_default(),
                    ELEM_PILOT => l.pilot[e],
                    _ => lv.get(q * sn * cols + e).copied().unwrap_or_default(),
                };
                x[l.carrier[c].rem_euclid(ns as i32) as usize] = z;
            }
            self.fft_s.process(&mut x);
            let g = self.scale / (ns as f32).sqrt();
            for v in x.iter_mut() {
                *v *= g;
            }
            place(&mut buf, tp.tb + a * tp.ts, tp.tcp, &x);
        }
        out.extend_from_slice(&buf[..SUBFRAME_LEN]);
        self.tail = buf[SUBFRAME_LEN..].to_vec();
    }

    /// Appends one sub-frame (130560 samples, unit mean power).
    pub fn next_subframe(&mut self, out: &mut Vec<C>) {
        let Some(l) = self.lay.clone() else {
            out.resize(out.len() + SUBFRAME_LEN, C::new(0.0, 0.0));
            return;
        };
        if self.slot >= 16 {
            self.logical = (0..4).map(|_| self.build_logical(&l)).collect();
            self.slot = 0;
        }
        self.synth_subframe(&l, self.slot / 4, self.slot % 4, out);
        self.slot += 1;
    }
}

/// The generator of the mode: the transmitter, the analogue FM host of the hybrid modes, noise and a carrier offset.
pub struct CdrGen {
    tx: CdrTransmitter,
    cfg: CdrGenConfig,
    q: Vec<C>,
    qpos: usize,
    host: bool,
    host_dev: f64,
    dig_amp: f32,
    sigma: f32,
    fm: f64,
    tone1: f64,
    tone2: f64,
    ph: f64,
    noise: Noise,
}

impl Default for CdrGen {
    fn default() -> Self {
        Self::new()
    }
}

impl CdrGen {
    pub fn new() -> Self {
        Self::with_config(CdrGenConfig::default())
    }

    pub fn with_config(cfg: CdrGenConfig) -> Self {
        let tx = CdrTransmitter::new(cfg.clone());
        let sp = spectrum_mode(cfg.sm);
        let host = cfg.host && sp.is_some_and(|s| s.inner_khz > 0);
        // stereo programme between +-150 kHz, mono between +-100 kHz
        let host_dev = if sp.is_some_and(|s| s.inner_khz >= 150) {
            50_000.0
        } else {
            30_000.0
        };
        let dig_amp: f32 = if host { 0.08 } else { 0.2 };
        let bw = tx.layout().map_or(100e3, |l| l.cols as f64 * l.tp.df);
        let p_sig = (dig_amp * dig_amp) as f64;
        let sigma = if cfg.snr_db >= 100.0 {
            0.0
        } else {
            (p_sig / 10f64.powf(cfg.snr_db / 10.0) * FS / bw / 2.0).sqrt() as f32
        };
        CdrGen {
            tx,
            noise: Noise::new(7 + cfg.seed as u64),
            cfg,
            q: Vec::new(),
            qpos: 0,
            host,
            host_dev,
            dig_amp,
            sigma,
            fm: 0.0,
            tone1: 0.0,
            tone2: 0.0,
            ph: 0.0,
        }
    }

    pub fn plan(&self) -> &CdrTxPlan {
        &self.tx.plan
    }
}

impl Generator for CdrGen {
    fn mode(&self) -> ModeId {
        super::ID
    }

    fn generate(&mut self, out: &mut [C]) {
        let w = 2.0 * PI * self.cfg.cfo_hz / FS;
        let mut done = 0;
        while done < out.len() {
            if self.qpos >= self.q.len() {
                self.q.clear();
                self.qpos = 0;
                self.tx.next_subframe(&mut self.q);
                for v in self.q.iter_mut() {
                    *v *= self.dig_amp;
                }
            }
            let k = (out.len() - done).min(self.q.len() - self.qpos);
            for i in 0..k {
                let mut v = self.q[self.qpos + i];
                if self.host {
                    let m = 0.6 * self.tone1.sin() + 0.4 * self.tone2.sin();
                    self.tone1 = (self.tone1 + 2.0 * PI * 1000.0 / FS) % (2.0 * PI);
                    self.tone2 = (self.tone2 + 2.0 * PI * 2300.0 / FS) % (2.0 * PI);
                    self.fm += 2.0 * PI * self.host_dev * m / FS;
                    if self.fm > PI {
                        self.fm -= 2.0 * PI;
                    } else if self.fm < -PI {
                        self.fm += 2.0 * PI;
                    }
                    let a = self.dig_amp * 10f32.sqrt();
                    v += C::new(a * self.fm.cos() as f32, a * self.fm.sin() as f32);
                }
                if w != 0.0 {
                    v *= C::new(self.ph.cos() as f32, self.ph.sin() as f32);
                    self.ph += w;
                    if self.ph > PI {
                        self.ph -= 2.0 * PI;
                    } else if self.ph < -PI {
                        self.ph += 2.0 * PI;
                    }
                }
                out[done + i] = v;
            }
            self.noise.add(&mut out[done..done + k], self.sigma);
            self.qpos += k;
            done += k;
        }
    }
}
