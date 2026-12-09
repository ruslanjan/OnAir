// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// VDES (ITU-R M.2092): ASM messages on channels 2027 / 2028 (161.950 / 162.000 MHz, GMSK 9.6 kbit/s with the AIS
// framing, CRC checked) decoded, AIS-like ones with their position; VDE-TER bursts on the 100 kHz channels of
// 157.2 and 161.8 MHz detected with bandwidth (25 / 50 / 100 kHz from the 25 kHz sub-channels they occupy), level,
// carrier offset and modulation class (pi/4-QPSK, 8PSK or 16QAM from the symbol statistics); VDE-TER content is
// not decoded. Port of core/src/vdes (vdes_rx.cpp, vdes_gen.cpp); the ASM physical layer is the AIS one (gmsk.rs).
//
// Input: 480 kHz complex centred on the tuned frequency (161.9 MHz by default: the ASM channels at +50 and +100
// kHz, the 161.8 MHz VDE-TER channel at -100 kHz). Channels outside the span are skipped.

use super::*;

// ---- test signal

/// A VDE-TER burst of the test signal.
#[derive(Debug, Clone, Copy)]
pub struct VdeSpec {
    pub band: usize,
    pub first_sub: usize,
    pub n_sub: usize,
    /// 1 pi/4-QPSK, 2 8PSK, 3 16QAM.
    pub modulation: usize,
    pub start: f64,
    pub dur: f64,
    pub seed: u64,
}

/// An ASM burst of the test signal: channel 0 (A) or 1 (B), the payload without FCS.
#[derive(Debug, Clone)]
pub struct AsmSpec {
    pub channel: usize,
    pub start: f64,
    pub payload: Vec<u8>,
}

/// Settings of a rendered signal.
#[derive(Debug, Clone, Copy)]
pub struct RenderCfg {
    pub duration: f64,
    pub dial: f64,
    /// A 25 kHz VDE-TER burst's power to the noise in 25 kHz; below -100 no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub seed: u64,
}

impl Default for RenderCfg {
    fn default() -> Self {
        RenderCfg {
            duration: 1.0,
            dial: DEFAULT_DIAL,
            snr_db: 30.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            seed: 1,
        }
    }
}

pub(super) const AMP: f64 = 0.3;

pub(super) const TAB: usize = 64;

pub(super) const SPAN: i64 = 8;

pub(super) fn vde_symbols(modulation: usize, n: usize, seed: u64) -> Vec<Complex32> {
    let mut rng = Rng::new(seed);
    let mut ph = 0.0;
    (0..n)
        .map(|_| {
            let r = rng.next_u64();
            match modulation {
                1 => {
                    ph += (2.0 * (r & 3) as f64 + 1.0) * PI / 4.0;
                    Complex32::new(ph.cos() as f32, ph.sin() as f32)
                }
                2 => {
                    let p = (r & 7) as f64 * PI / 4.0;
                    Complex32::new(p.cos() as f32, p.sin() as f32)
                }
                _ => {
                    let s = 1.0 / 10f32.sqrt();
                    Complex32::new(
                        ((r & 3) as f32 * 2.0 - 3.0) * s,
                        (((r >> 2) & 3) as f32 * 2.0 - 3.0) * s,
                    )
                }
            }
        })
        .collect()
}

pub(super) fn add_vde(out: &mut [Complex32], s: &VdeSpec, c: &RenderCfg) {
    let r = SYM_RATE_25 * s.n_sub as f64 * (1.0 + c.sro_ppm * 1e-6);
    let n_sym = ((s.dur * r).round() as usize).max(8);
    let a = vde_symbols(s.modulation, n_sym, s.seed);
    let tab: Vec<f32> = (0..(2 * SPAN as usize * TAB + 2))
        .map(|i| {
            rrc(
                (i as f64 - (SPAN as usize * TAB) as f64) / TAB as f64,
                ROLLOFF,
            ) as f32
        })
        .collect();
    let amp = (AMP * (s.n_sub as f64).sqrt()) as f32;
    let subc = (s.first_sub as f64 + (s.n_sub as f64 - 1.0) / 2.0 - 1.5) * 25_000.0;
    let f = VDE_BAND_HZ[s.band.min(1)] - c.dial + subc + c.cfo_hz;
    let w = 2.0 * PI * f / RATE;
    let i0 = ((s.start - SPAN as f64 / r) * RATE).floor().max(0.0) as usize;
    let i1 = (((s.start + (n_sym as f64 + SPAN as f64) / r) * RATE).ceil() as usize).min(out.len());
    for i in i0..i1 {
        let u = (i as f64 / RATE - s.start) * r;
        let k0 = u.floor() as i64;
        let mut v = Complex32::default();
        for k in (k0 - SPAN + 1)..=(k0 + SPAN) {
            if k < 0 || k >= n_sym as i64 {
                continue;
            }
            let pos = (u - k as f64 + SPAN as f64) * TAB as f64;
            let ip = pos as usize;
            if ip + 1 >= tab.len() {
                continue;
            }
            let fr = (pos - ip as f64) as f32;
            v += a[k as usize] * (tab[ip] + (tab[ip + 1] - tab[ip]) * fr);
        }
        let ph = w * i as f64;
        out[i] += v * amp * Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
}

/// ASM and VDE-TER bursts in one baseband at 480 kHz.
pub fn render(asm: &[AsmSpec], vde: &[VdeSpec], c: &RenderCfg) -> Vec<Complex32> {
    let mut out = vec![Complex32::default(); (c.duration * RATE) as usize];
    for (k, a) in asm.iter().enumerate() {
        let line = gmsk::burst_line_bits(&a.payload);
        let fc = ASM_HZ[a.channel.min(1)] - c.dial + c.cfo_hz;
        let start = (a.start * RATE) as usize;
        gmsk::add_burst(
            &mut out,
            start,
            &line,
            RATE,
            9600.0 * (1.0 + c.sro_ppm * 1e-6),
            fc,
            AMP as f32,
            k as f64 * 1.7,
        );
    }
    for v in vde {
        add_vde(&mut out, v, c);
    }
    if c.snr_db > -100.0 {
        let pn = AMP * AMP / 10f64.powf(c.snr_db / 10.0) * (RATE / 25_000.0);
        let sigma = (pn / 2.0).sqrt() as f32;
        crate::util::add_noise(&mut out, sigma, &mut Rng::new(c.seed));
    }
    out
}

/// An AIS position report (type 1) as payload bits: MMSI, position, speed and course.
pub fn ais_position_payload(mmsi: u32, lat: f64, lon: f64, sog_kn: f64, cog: f64) -> Vec<u8> {
    let mut b = vec![0u8; 168];
    let mut put = |pos: usize, len: usize, v: u64| {
        for i in 0..len {
            b[pos + i] = ((v >> (len - 1 - i)) & 1) as u8;
        }
    };
    put(0, 6, 1);
    put(8, 30, u64::from(mmsi));
    put(38, 4, 0);
    put(42, 8, 128);
    put(50, 10, (sog_kn * 10.0).round() as u64);
    put(60, 1, 1);
    put(
        61,
        28,
        ((lon * 600_000.0).round() as i64 as u64) & 0x0FFF_FFFF,
    );
    put(
        89,
        27,
        ((lat * 600_000.0).round() as i64 as u64) & 0x07FF_FFFF,
    );
    put(116, 12, (cog * 10.0).round() as u64);
    put(128, 9, cog.round() as u64);
    put(137, 6, 30);
    b
}

/// The demo bursts (as the C++ test signal): six ASM frames, one of them an AIS-like position report, and seven
/// VDE-TER bursts of each bandwidth and modulation on 161.8 MHz.
pub fn demo() -> (Vec<AsmSpec>, Vec<VdeSpec>) {
    let mut rng = Rng::new(5);
    let mut asm = Vec::new();
    for (k, (ch, t)) in [
        (0, 0.10),
        (1, 0.60),
        (0, 1.20),
        (1, 1.70),
        (0, 2.30),
        (1, 2.70),
    ]
    .into_iter()
    .enumerate()
    {
        let payload = if k == 2 {
            ais_position_payload(257_123_450, 59.91, 10.73, 12.3, 145.0)
        } else {
            let n = 96 + rng.below(120) as usize;
            let mut p: Vec<u8> = (0..n).map(|_| (rng.next_u64() & 1) as u8).collect();
            p[..6].fill(0); // message type 0: not an AIS message (the C++ cleared three bits, which left types 1 .. 7)
            p
        };
        asm.push(AsmSpec {
            channel: ch,
            start: t,
            payload,
        });
    }
    let v = |first_sub, n_sub, modulation, start, dur, seed| VdeSpec {
        band: 1,
        first_sub,
        n_sub,
        modulation,
        start,
        dur,
        seed,
    };
    let vde = vec![
        v(0, 1, 1, 0.30, 0.025, 100),
        v(3, 1, 2, 0.75, 0.025, 101),
        v(1, 2, 2, 0.90, 0.030, 102),
        v(0, 4, 3, 1.40, 0.030, 103),
        v(2, 1, 3, 1.90, 0.025, 104),
        v(2, 2, 1, 2.10, 0.030, 105),
        v(0, 4, 1, 2.50, 0.030, 106),
    ];
    (asm, vde)
}

/// The test signal: the demo cycle of 3 s, 25 dB SNR in 25 kHz, 300 Hz off, repeated.
pub struct VdesGen {
    pub(super) cyc: Vec<Complex32>,
    pub(super) pos: usize,
}

impl Default for VdesGen {
    fn default() -> Self {
        Self::new()
    }
}

impl VdesGen {
    pub fn new() -> VdesGen {
        let (a, v) = demo();
        let cyc = render(
            &a,
            &v,
            &RenderCfg {
                duration: 3.0,
                snr_db: 25.0,
                cfo_hz: 300.0,
                ..RenderCfg::default()
            },
        );
        VdesGen { cyc, pos: 0 }
    }
}

impl Generator for VdesGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.cyc[self.pos];
            self.pos = (self.pos + 1) % self.cyc.len();
        }
    }
}
