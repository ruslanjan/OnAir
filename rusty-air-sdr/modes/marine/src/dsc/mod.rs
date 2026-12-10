// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! DSC, digital selective calling (ITU-R M.493 / M.541): MF/HF calls (100 Bd FSK, 170 Hz shift, 2187.5 kHz and the
//! HF distress frequencies) and VHF channel 70 calls (1200 Bd AFSK 1300 / 2100 Hz on FM). Every call format is
//! parsed: distress alerts with position and time, acknowledgements and relays, all ships, group, individual and
//! geographic area calls with their telecommands and proposed frequencies. Port of the DSC part of
//! core/src/marine (marine_rx.cpp, marine_dsc.cpp, marine_dsp.cpp, marine_gen.cpp).
//!
//! Input: 48 kHz complex centred on the assigned frequency (MF/HF: the FSK pair is searched in +-5 kHz; VHF: the FM
//! carrier within +-4 kHz).

pub mod proto;
pub mod tone;

#[cfg(test)]
mod tests;

use crate::util::{Rng, db, sigma_for};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rusty_air_sdr_dsp::FirDecimator;
use rusty_air_sdr_mode_cw::sitor::fsk::FskFront;
use proto::{DscCall, DscDecoder};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("dsc");
pub const RATE: f64 = 48_000.0;

const BANDS: &[&str] = &["auto", "MF/HF", "VHF"];

/// The decode of one call.
pub fn call_decode(id: ModeId, c: &DscCall) -> Decode {
    let mut d = Decode::new(id, format!("{}: {}", c.kind, c.text))
        .field("kind", &c.kind)
        .field("band", if c.vhf { "VHF ch 70" } else { "MF/HF" })
        .field("format", &c.format_name)
        .field("category", &c.category_name)
        .field("from", &c.from_mmsi)
        .field("to", &c.to);
    let mut opt = |k: &str, v: &str| {
        if !v.is_empty() {
            d.fields.push((k.to_owned(), v.to_owned()));
        }
    };
    opt("from_country", &c.from_country);
    opt("from_type", &c.from_type);
    opt("to_country", &c.to_country);
    opt("to_type", &c.to_type);
    if c.nature >= 0 {
        opt("nature", &c.nature_name);
    }
    opt("distress_mmsi", &c.distress_mmsi);
    opt("position", &c.pos_text);
    if let Some((h, m)) = c.time {
        opt("utc", &format!("{h:02}:{m:02}"));
    }
    opt("telecommand", &c.telecmd_text);
    opt("freq_rx", &c.freq_rx);
    opt("freq_tx", &c.freq_tx);
    let mut d = d
        .field(
            "eos",
            match c.eos {
                117 => "acknowledgement requested",
                122 => "acknowledgement",
                _ => "other",
            },
        )
        .field("repaired_symbols", c.repaired);
    if let Some((la, lo)) = c.pos {
        d = d.at(la, lo);
    }
    d
}

pub struct DscReceiver {
    band: usize,
    dial: Hz,
    dec4: FirDecimator<Complex32>,
    dec2: FirDecimator<Complex32>,
    hf_in: Vec<Complex32>,
    vhf_in: Vec<Complex32>,
    bits: Vec<f32>,
    front: FskFront,
    vhf: tone::VhfSlicer,
    hf: [DscDecoder; 2],
    vh: [DscDecoder; 2],
    level: f32,
    ok: u64,
    bad: u64,
    log: Vec<(String, String, String, String)>,
    recent: Vec<(String, u64)>,
    samples: u64,
}

impl Default for DscReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl DscReceiver {
    pub fn new() -> DscReceiver {
        DscReceiver {
            band: 0,
            dial: 0.0,
            dec4: FirDecimator::new(4, 0.8),
            dec2: FirDecimator::new(2, 0.8),
            hf_in: Vec::new(),
            vhf_in: Vec::new(),
            bits: Vec::new(),
            front: FskFront::new(12_000.0, 170.0, 100.0),
            vhf: tone::VhfSlicer::new(),
            hf: [DscDecoder::new(false, false), DscDecoder::new(true, false)],
            vh: [DscDecoder::new(false, true), DscDecoder::new(true, true)],
            level: -200.0,
            ok: 0,
            bad: 0,
            log: Vec::new(),
            recent: Vec::new(),
            samples: 0,
        }
    }

    fn hf_on(&self) -> bool {
        self.band == 1 || (self.band == 0 && !(self.dial > 30e6))
    }
    fn vhf_on(&self) -> bool {
        self.band == 2 || (self.band == 0 && (self.dial <= 0.0 || self.dial > 30e6))
    }

    fn take(&mut self, calls: Vec<DscCall>, out: &mut RxOutput) {
        for c in calls {
            // a call that failed its check is not shown (it may be noise); it is counted
            if !c.ecc_ok {
                self.bad += 1;
                continue;
            }
            // the same call from both polarities or the second copy of a repeated call within 2 s
            let now = self.samples;
            self.recent
                .retain(|(_, t)| now.saturating_sub(*t) < 2 * RATE as u64);
            if self.recent.iter().any(|(t, _)| *t == c.text) {
                continue;
            }
            self.recent.push((c.text.clone(), now));
            self.ok += 1;
            out.decodes.push(call_decode(ID, &c));
            self.log.insert(
                0,
                (
                    if c.vhf {
                        "VHF 70".into()
                    } else {
                        "MF/HF".into()
                    },
                    c.kind.clone(),
                    c.from_mmsi.clone(),
                    c.text.clone(),
                ),
            );
            self.log.truncate(100);
            out.tables.push(TableOut {
                key: "dsc".into(),
                title: "DSC calls".into(),
                columns: vec!["Band".into(), "Kind".into(), "From".into(), "Call".into()],
                rows: self
                    .log
                    .iter()
                    .map(|(a, b, c, d)| vec![a.clone(), b.clone(), c.clone(), d.clone()])
                    .collect(),
            });
        }
    }
}

impl Receiver for DscReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| crate::util::clean(*v)).collect();
        let p = x.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / x.len() as f64;
        self.level = db(p) as f32;
        self.samples += x.len() as u64;
        if self.hf_on() {
            self.dec4.process(&x, &mut self.hf_in);
            self.bits.clear();
            self.front.process(&self.hf_in, &mut self.bits);
            for &b in &self.bits {
                for d in self.hf.iter_mut() {
                    d.push_bit(-b); // M.493: the higher tone is B = 0
                }
            }
            for k in 0..2 {
                let calls = std::mem::take(&mut self.hf[k].calls);
                self.take(calls, out);
            }
        }
        if self.vhf_on() {
            self.dec2.process(&x, &mut self.vhf_in);
            self.bits.clear();
            self.vhf.process(&self.vhf_in, &mut self.bits);
            for &b in &self.bits {
                for d in self.vh.iter_mut() {
                    d.push_bit(b); // 1300 Hz = Y = 1
                }
            }
            for k in 0..2 {
                let calls = std::mem::take(&mut self.vh[k].calls);
                self.take(calls, out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let hf_lock = self.hf.iter().any(DscDecoder::locked);
        let vh_lock = self.vh.iter().any(DscDecoder::locked);
        let info = self.front.info;
        let mut text = String::new();
        if self.hf_on() {
            text += &if info.found {
                format!("MF/HF FSK at {:+.0} Hz", info.centre_hz)
            } else {
                "MF/HF: searching for 170 Hz FSK".into()
            };
        }
        if self.vhf_on() {
            if !text.is_empty() {
                text += "; ";
            }
            text += &format!("VHF ch 70 (AFC {:+.0} Hz)", self.vhf.afc_hz());
        }
        text += &format!("; {} calls, {} failed the check", self.ok, self.bad);
        RxStatus {
            locked: hf_lock || vh_lock,
            level_db: self.level,
            snr_db: (self.hf_on() && info.found).then_some(info.snr_db as f32),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        let (band, dial) = (self.band, self.dial);
        *self = DscReceiver::new();
        self.band = band;
        self.dial = dial;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::choice("band", "Band", BANDS[self.band], BANDS)]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "band" => {
                let i = BANDS
                    .iter()
                    .position(|b| *b == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": not one of the choices")))?;
                self.band = i;
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() {
            self.dial = f;
        }
    }
}

// ---- test signal

/// One transmission of the test signal.
#[derive(Debug, Clone)]
pub struct Burst {
    pub bits: Vec<u8>,
    pub vhf: bool,
    /// Silence after it, seconds.
    pub gap: f64,
}

/// The demo calls of the C++ test signal (distress alert, all-ships safety call, individual call, distress
/// acknowledgement), for MF/HF (`vhf` false) or VHF channel 70.
pub fn demo_bursts(vhf: bool) -> Vec<Burst> {
    let dots_dist = if vhf { 20 } else { 200 };
    let gap = if vhf { 1.2 } else { 2.5 };
    let tc1 = if vhf { 100 } else { 109 };
    let freq = if vhf { 900006 } else { 82910 };
    let pos = Some((50.85, -1.3));
    let mk = |body: Vec<i32>, eos: i32, dots: usize| Burst {
        bits: proto::frame_bits(&body, eos, dots),
        vhf,
        gap,
    };
    vec![
        mk(
            proto::build_distress("232123456", 103, pos, Some((12, 34)), tc1),
            127,
            dots_dist,
        ),
        mk(
            proto::build_all_ships("235012345", 108, tc1, 126, freq, -1),
            127,
            dots_dist,
        ),
        mk(
            proto::build_individual("002320064", 100, "232123456", tc1, 126, freq, freq),
            117,
            20,
        ),
        mk(
            proto::build_distress_ack("002320064", "232123456", 103, pos, Some((12, 34)), tc1),
            127,
            dots_dist,
        ),
    ]
}

/// Settings of a rendered test signal.
#[derive(Debug, Clone, Copy)]
pub struct TxCfg {
    pub rate: f64,
    /// Carrier offset, Hz.
    pub offset_hz: f64,
    /// Symbol clock error, ppm.
    pub clock_ppm: f64,
    /// Amplitude of the signal.
    pub amp: f32,
}

impl Default for TxCfg {
    fn default() -> Self {
        TxCfg {
            rate: RATE,
            offset_hz: 0.0,
            clock_ppm: 0.0,
            amp: 0.2,
        }
    }
}

/// Bits as continuous phase FSK (MF/HF: 100 Bd, +-85 Hz, Y = the lower tone) or as FM of 1300 / 2100 Hz tones
/// (VHF: 1200 Bd, 3 kHz deviation, Y = 1300 Hz).
pub fn modulate(bits: &[u8], vhf: bool, cfg: &TxCfg) -> Vec<Complex32> {
    let baud = if vhf { 1200.0 } else { 100.0 } * (1.0 + cfg.clock_ppm * 1e-6);
    let spb = cfg.rate / baud;
    let n = (bits.len() as f64 * spb) as usize;
    let (mut ph, mut aph) = (0f64, 0f64);
    let w0 = 2.0 * PI * cfg.offset_hz / cfg.rate;
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let k = ((i as f64 / spb) as usize).min(bits.len().saturating_sub(1));
        let y = bits.get(k).copied().unwrap_or(0) == 1;
        let f = if vhf {
            aph = (aph + 2.0 * PI * if y { 1300.0 } else { 2100.0 } / cfg.rate) % (2.0 * PI);
            3000.0 * aph.sin()
        } else if y {
            -85.0
        } else {
            85.0
        };
        ph = (ph + 2.0 * PI * f / cfg.rate + w0) % (2.0 * PI);
        out.push(Complex32::new(
            cfg.amp * ph.cos() as f32,
            cfg.amp * ph.sin() as f32,
        ));
    }
    out
}

/// The bursts one after another with their gaps.
pub fn render(bursts: &[Burst], cfg: &TxCfg) -> Vec<Complex32> {
    let mut v = Vec::new();
    for b in bursts {
        v.extend(modulate(&b.bits, b.vhf, cfg));
        v.extend(vec![Complex32::default(); (b.gap * cfg.rate) as usize]);
    }
    v
}

/// The test signal: the four demo calls on MF/HF, then on VHF channel 70; MF/HF at 20 dB SNR in 3 kHz, VHF at 20 dB
/// in 12.5 kHz.
pub struct DscGen {
    loop_: Vec<Complex32>,
    vhf_from: usize,
    pos: usize,
    rng: Rng,
    sig_hf: f32,
    sig_vhf: f32,
}

impl Default for DscGen {
    fn default() -> Self {
        Self::new()
    }
}

impl DscGen {
    pub fn new() -> DscGen {
        let cfg = TxCfg {
            offset_hz: 120.0,
            ..TxCfg::default()
        };
        let mut v = vec![Complex32::default(); RATE as usize / 2];
        v.extend(render(&demo_bursts(false), &cfg));
        let vhf_from = v.len();
        v.extend(render(&demo_bursts(true), &cfg));
        let p = f64::from(cfg.amp * cfg.amp);
        DscGen {
            loop_: v,
            vhf_from,
            pos: 0,
            rng: Rng::new(70),
            sig_hf: sigma_for(p, 20.0, 3000.0, RATE),
            sig_vhf: sigma_for(p, 20.0, 12_500.0, RATE),
        }
    }
}

impl Generator for DscGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let s = if self.pos < self.vhf_from {
                self.sig_hf
            } else {
                self.sig_vhf
            };
            *o = self.loop_[self.pos]
                + Complex32::new(self.rng.gauss() as f32 * s, self.rng.gauss() as f32 * s);
            self.pos = (self.pos + 1) % self.loop_.len();
        }
    }
}
