// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRaWAN test signal: frames on several channels of a regional plan at once (different spreading factors, 125 / 250 / 500 kHz,
//! gateway downlinks with inverted IQ) and FSK (DR7) frames on the plan's FSK channel, over white noise. Payloads and MICs are
//! made up. Port of core/src/lorawan/lorawan_gen.cpp (it uses the LoRa modulator of the mesh crate).

use super::fsk;
use super::plan::*;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mode_mesh::phy::{Params, TxFrame, air_seconds, auto_ldro, encode};

#[derive(Clone, Debug)]
pub struct GenFrame {
    pub mhz: f64,
    pub p: Params,
    pub payload: Vec<u8>,
    pub inverted: bool,
    pub gap_sec: f64,
    pub snr_off_db: f64,
    pub cfo_hz: f64,
    /// Some: fixed start within the scene; None: after the previous frame.
    pub start_sec: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct FskFrame {
    pub mhz: f64,
    pub payload: Vec<u8>,
    pub start_sec: f64,
    pub cfo_hz: f64,
    pub bt: f64,
    pub preamble: u8,
}

/// The LoRa scene of a plan: about ten frames on the 125 kHz channels nearest the plan's centre and one of its other width.
pub fn test_schedule(plan: usize) -> Vec<GenFrame> {
    let dial = plan_centre_mhz(plan);
    let mut ch125 = Vec::new();
    let mut alt = Vec::new();
    for c in plan_channels(plan) {
        if !c.uplink || (c.mhz - dial).abs() > 1.3 {
            continue;
        }
        if c.bw_khz == 125.0 {
            ch125.push(c);
        } else {
            alt.push(c);
        }
    }
    ch125.sort_by(|a, b| (a.mhz - dial).abs().total_cmp(&(b.mhz - dial).abs()));
    let mut v = Vec::new();
    if ch125.is_empty() {
        return v;
    }
    let slot = |i: usize| ch125[i % ch125.len()];
    let mk = |c: PlanChannel, sf: u32, inv: bool, pl: Vec<u8>, snr_off: f64, cfo: f64| {
        let (lo, hi) = plan_sf_range(plan, c.bw_khz, inv);
        let sf = sf.clamp(lo, hi);
        let bw = c.bw_khz * 1e3;
        GenFrame {
            mhz: c.mhz,
            p: Params {
                sf,
                bw_hz: bw,
                cr: 5,
                crc: !inv,
                preamble: 8,
                sync_word: 0x34,
                ldro: auto_ldro(sf, bw),
                ..Params::default()
            },
            payload: pl,
            inverted: inv,
            gap_sec: 0.2,
            snr_off_db: snr_off,
            cfo_hz: cfo,
            start_sec: None,
        }
    };
    let usau = plan == US915 || plan == AU915;
    let b = Build {
        mtype: 2,
        dev_addr: 0x26011A2B,
        adr: true,
        fcnt: 100,
        fport: Some(1),
        frm: noise_bytes(8, 1),
        mic: 0xA1B2C3D4,
        ..Build::default()
    };
    let mut f = mk(slot(0), 7, false, build(&b), 0.0, 1300.0);
    f.start_sec = Some(0.05);
    v.push(f);
    let b = Build {
        mtype: 2,
        dev_addr: 0x26014C01,
        fcnt: 3041,
        fport: Some(2),
        frm: noise_bytes(20, 2),
        mic: 0x0BADF00D,
        ..Build::default()
    };
    let mut f = mk(slot(1), 11, false, build(&b), 0.0, -2100.0);
    f.start_sec = Some(0.05);
    v.push(f);
    let jr = build_join_request(0x70B3D57ED0000001, 0x70B3D57ED0123456, 0x4A2B, 0x12345678);
    let mut f = mk(slot(2), 12, false, jr, 0.0, 900.0);
    f.start_sec = Some(0.5);
    f.gap_sec = 0.3;
    v.push(f);
    if !usau {
        v.push(mk(slot(2), 12, true, build_join_accept(17, 3), 0.0, 0.0));
    }
    let b = Build {
        mtype: 4,
        dev_addr: 0x260B1234,
        fcnt: 7,
        fport: Some(10),
        frm: noise_bytes(11, 4),
        fopts: vec![0x06, 0x4F, 0x0A, 0x02],
        mic: 0x55AA55AA,
        adr: true,
        adr_ack_req: true,
        ..Build::default()
    };
    v.push(mk(slot(3), 9, false, build(&b), 0.0, 1700.0));
    let b = Build {
        mtype: 3,
        dev_addr: 0x260B1234,
        fcnt: 2001,
        ack: true,
        fopts: vec![0x03, 0x51, 0xFF, 0x00, 0x01],
        mic: 0xC001D00D,
        ..Build::default()
    };
    if !usau {
        v.push(mk(slot(3), 9, true, build(&b), 0.0, 0.0));
    }
    if let Some(&a) = alt.first() {
        let b = Build {
            mtype: 2,
            dev_addr: 0x2701AAAA,
            fcnt: 2,
            fport: Some(5),
            frm: noise_bytes(14, 6),
            mic: 0x01020304,
            ..Build::default()
        };
        v.push(mk(a, 7, false, build(&b), 3.0, -900.0));
    }
    let b = Build {
        mtype: 2,
        dev_addr: 0x27023C00,
        fcnt: 55,
        fport: Some(1),
        frm: noise_bytes(5, 7),
        fopts: vec![0x02],
        mic: 0xDEADBEEF,
        ..Build::default()
    };
    v.push(mk(slot(4), 10, false, build(&b), 0.0, 2400.0));
    let mut pr = noise_bytes(13, 8);
    pr[0] = 0xE0;
    v.push(mk(slot(5), 8, false, pr, 0.0, -300.0));
    v
}

pub fn scene_seconds(v: &[GenFrame]) -> f64 {
    let (mut t, mut end) = (0.05f64, 0.0f64);
    for f in v {
        let s = f.start_sec.unwrap_or(t);
        let e = s + air_seconds(&f.p, f.payload.len());
        end = end.max(e);
        t = t.max(e + f.gap_sec);
    }
    end + 0.2
}

/// The FSK frames of a plan's scene (none when it has no FSK channel).
pub fn fsk_test_schedule(plan: usize) -> Vec<FskFrame> {
    let ch = plan_fsk_channels_mhz(plan);
    let Some(&mhz) = ch.first() else {
        return Vec::new();
    };
    let mk = |payload: Vec<u8>, start_sec: f64, cfo_hz: f64, bt: f64, preamble: u8| FskFrame {
        mhz,
        payload,
        start_sec,
        cfo_hz,
        bt,
        preamble,
    };
    let b = Build {
        mtype: 2,
        dev_addr: 0x26015A7E,
        adr: true,
        fcnt: 812,
        fport: Some(3),
        frm: noise_bytes(24, 11),
        mic: 0x6C1E2F33,
        ..Build::default()
    };
    let b2 = Build {
        mtype: 3,
        dev_addr: 0x26015A7E,
        fcnt: 77,
        ack: true,
        fopts: vec![0x03, 0x71, 0x07, 0x00, 0x01],
        mic: 0x0DDBA110,
        ..Build::default()
    };
    vec![
        mk(build(&b), 0.12, 3000.0, 1.0, 0x55),
        mk(
            build_join_request(0x70B3D57ED0000002, 0x0004A30B001C0530, 0x1D2C, 0x7E57F00D),
            0.6,
            -4200.0,
            0.0,
            0xAA,
        ),
        mk(build(&b2), 1.12, 0.0, 1.0, 0x55),
    ]
}

/// Options of the test signal.
#[derive(Clone, Debug)]
pub struct GenCfg {
    pub plan: usize,
    pub rate: f64,
    /// The frequency at 0 Hz of the samples.
    pub dial_mhz: f64,
    /// SNR of a 125 kHz frame in its bandwidth; >= 99: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub ppm: f64,
    pub amp: f64,
    pub seed: u64,
    pub frames: Vec<GenFrame>,
    pub fsk: Vec<FskFrame>,
}

impl GenCfg {
    pub fn for_plan(plan: usize, rate: f64) -> Self {
        GenCfg {
            plan,
            rate,
            dial_mhz: plan_centre_mhz(plan),
            snr_db: 10.0,
            cfo_hz: 0.0,
            ppm: 0.0,
            amp: 0.3,
            seed: 1,
            frames: test_schedule(plan),
            fsk: fsk_test_schedule(plan),
        }
    }
}

struct Active {
    f: TxFrame,
    inverted: bool,
}

/// The looping LoRaWAN test signal.
pub struct LwGen {
    c: GenCfg,
    rng: Rng,
    noise_pw: f64,
    pos: i64,
    period: f64,
    cycle: i64,
    active: Vec<Active>,
    fsk: Vec<(i64, Vec<Complex32>)>,
    tmp: Vec<Complex32>,
}

impl LwGen {
    pub fn new(c: GenCfg) -> Self {
        let noise_pw = if c.snr_db < 99.0 {
            c.amp * c.amp / (10f64.powf(c.snr_db / 10.0) * 125e3 / c.rate)
        } else {
            0.0
        };
        let fsk_end = c
            .fsk
            .iter()
            .map(|f| f.start_sec + fsk::air_seconds(f.payload.len()))
            .fold(0.0, f64::max);
        let period = scene_seconds(&c.frames).max(fsk_end + 0.05) + 0.3;
        LwGen {
            rng: Rng::new(c.seed),
            c,
            noise_pw,
            pos: 0,
            period,
            cycle: -1,
            active: Vec::new(),
            fsk: Vec::new(),
            tmp: Vec::new(),
        }
    }

    fn schedule_cycle(&mut self, k: i64) {
        let base = k as f64 * self.period;
        let mut t = 0.05;
        for g in &self.c.frames {
            let s = g.start_sec.unwrap_or(t);
            let off = (g.mhz - self.c.dial_mhz) * 1e6 + self.c.cfo_hz + g.cfo_hz;
            let f = TxFrame {
                p: g.p.clone(),
                data: encode(&g.p, &g.payload),
                start_sec: base + s,
                freq_hz: if g.inverted { -off } else { off },
                sro_ppm: self.c.ppm,
                amp: (self.c.amp * 10f64.powf(g.snr_off_db / 20.0)) as f32,
                phase0: self.rng.uniform(),
            };
            t = t.max(s + air_seconds(&g.p, g.payload.len()) + g.gap_sec);
            self.active.push(Active {
                f,
                inverted: g.inverted,
            });
        }
        for g in &self.c.fsk {
            let at_f = (base + g.start_sec) * self.c.rate;
            let at = at_f.floor() as i64;
            let off = (g.mhz - self.c.dial_mhz) * 1e6 + self.c.cfo_hz + g.cfo_hz;
            let bits = fsk::frame_bits(&g.payload, g.preamble);
            let s = fsk::modulate_fsk(
                &bits,
                fsk::BIT_RATE,
                fsk::DEVIATION_HZ,
                self.c.rate,
                off,
                g.bt,
                self.c.ppm,
                at as f64 - at_f,
                self.c.amp as f32,
                self.rng.uniform() * std::f64::consts::TAU,
            );
            self.fsk.push((at, s));
        }
    }
}

impl Generator for LwGen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let n = out.len();
        out.iter_mut().for_each(|v| *v = Complex32::default());
        let rate = self.c.rate;
        let t0 = self.pos as f64 / rate;
        let t1 = (self.pos + n as i64) as f64 / rate;
        while ((self.cycle + 1) as f64) * self.period <= t1 + 0.5 {
            self.cycle += 1;
            let k = self.cycle;
            self.schedule_cycle(k);
        }
        for a in &self.active {
            if a.f.start_sec > t1 || a.f.end_sec() < t0 {
                continue;
            }
            if !a.inverted {
                a.f.render(out, t0, rate);
            } else {
                self.tmp.clear();
                self.tmp.resize(n, Complex32::default());
                a.f.render(&mut self.tmp, t0, rate);
                for (o, v) in out.iter_mut().zip(&self.tmp) {
                    *o += v.conj();
                }
            }
        }
        let p0 = self.pos;
        for (at, s) in &self.fsk {
            let s0 = (*at).max(p0);
            let s1 = (*at + s.len() as i64).min(p0 + n as i64);
            for j in s0..s1 {
                out[(j - p0) as usize] += s[(j - at) as usize];
            }
        }
        self.active.retain(|a| a.f.end_sec() >= t1);
        self.fsk
            .retain(|(at, s)| at + s.len() as i64 > p0 + n as i64);
        self.rng.add_noise(out, self.noise_pw);
        self.pos += n as i64;
    }
}
