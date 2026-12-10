// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signal workbench: takes a capture of the input (a quarter of a second by
//! default), then takes the signal in it apart: spectrum, noise floor, peaks,
//! bandwidths, SNR, power over time and bursts, symbol rate, a modulation
//! guess, and a demodulation of the band with its constellation, eye and bits.
//! Then the next capture. Port of core/src/wb (the analysis of a recording;
//! here the recording is the latest capture of the live input).

pub mod analyse;
pub mod demod;
pub mod signal;

use crate::common::{Win, extract_band, finite, freq_text, lin, parse_bool, parse_f64};
use crate::plot::{self, Canvas};
use analyse::{
    Burst, SpecMeasure, SymEstimate, detect_bursts, estimate_symbol_rate, spectrum_measure,
};
use demod::{DemodParams, DemodResult, Guess, demodulate, guess};
use rusty_air_sdr_core::{Complex32, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut};

pub const ID: ModeId = ModeId("signal_workbench");
pub const RATE: f64 = 2e6;
/// Longest capture, samples.
pub const MAX_CAPTURE: usize = 1 << 21;

/// Modulations the workbench knows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Am,
    Fm,
    Cw,
    Ask,
    Fsk2,
    Fsk4,
    Msk,
    Gmsk,
    Bpsk,
    Qpsk,
    Psk8,
    Qam16,
}

impl Kind {
    pub const DIGITAL: [Kind; 9] = [
        Kind::Ask,
        Kind::Fsk2,
        Kind::Fsk4,
        Kind::Msk,
        Kind::Gmsk,
        Kind::Bpsk,
        Kind::Qpsk,
        Kind::Psk8,
        Kind::Qam16,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Kind::Am => "AM",
            Kind::Fm => "FM",
            Kind::Cw => "CW / carrier",
            Kind::Ask => "ASK / OOK",
            Kind::Fsk2 => "2-FSK",
            Kind::Fsk4 => "4-FSK",
            Kind::Msk => "MSK",
            Kind::Gmsk => "GMSK",
            Kind::Bpsk => "BPSK",
            Kind::Qpsk => "QPSK",
            Kind::Psk8 => "8PSK",
            Kind::Qam16 => "16-QAM",
        }
    }

    pub fn has_bits(self) -> bool {
        Kind::DIGITAL.contains(&self)
    }

    pub fn is_psk(self) -> bool {
        matches!(self, Kind::Bpsk | Kind::Qpsk | Kind::Psk8)
    }
}

/// The nearest standard rate within 2 %, else the rate itself.
pub fn snap_baud(b: f64) -> f64 {
    const STD: [f64; 31] = [
        45.45, 50.0, 75.0, 100.0, 110.0, 150.0, 200.0, 300.0, 600.0, 1200.0, 1800.0, 2400.0,
        3600.0, 4800.0, 7200.0, 9600.0, 14400.0, 19200.0, 25000.0, 28800.0, 38400.0, 50000.0,
        57600.0, 76800.0, 100000.0, 115200.0, 230400.0, 250000.0, 270833.0, 500000.0, 1000000.0,
    ];
    let mut best = b;
    for s in STD {
        if (b - s).abs() < 0.02 * s && (best == b || (b - s).abs() < (b - best).abs()) {
            best = s;
        }
    }
    best
}

#[derive(Clone, Debug)]
struct Cfg {
    capture_s: f64,
    fft: usize,
    band_lo: f64,
    band_hi: f64,
    kind: Option<Kind>,
    baud: f64,
    differential: bool,
    rolloff: f64,
}

/// One capture's analysis.
#[derive(Clone, Debug, Default)]
pub struct WbResult {
    pub spec: SpecMeasure,
    pub signal: bool,
    pub ex_rate: f64,
    pub ex_centre: f64,
    pub power: Vec<f32>,
    pub power_step: f64,
    pub bursts: Vec<Burst>,
    pub burst_thr: f64,
    pub duty: f64,
    pub sym: Option<SymEstimate>,
    pub baud: Option<f64>,
    pub guess: Guess,
    pub demod: Option<DemodResult>,
    pub demod_kind: Option<Kind>,
}

pub struct WbReceiver {
    rate: f64,
    cfg: Cfg,
    buf: Vec<Complex32>,
    centre: Hz,
    last: Option<WbResult>,
    captures: u64,
}

impl WbReceiver {
    pub fn new() -> WbReceiver {
        WbReceiver::with_rate(RATE)
    }

    pub fn with_rate(rate: f64) -> WbReceiver {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            RATE
        };
        WbReceiver {
            rate,
            cfg: Cfg {
                capture_s: 0.25,
                fft: 8192,
                band_lo: 0.0,
                band_hi: 0.0,
                kind: None,
                baud: 0.0,
                differential: false,
                rolloff: 0.35,
            },
            buf: Vec::new(),
            centre: 0.0,
            last: None,
            captures: 0,
        }
    }

    pub fn result(&self) -> Option<&WbResult> {
        self.last.as_ref()
    }

    fn capture_len(&self) -> usize {
        ((self.cfg.capture_s * self.rate) as usize).clamp(4096, MAX_CAPTURE)
    }

    fn emit(&self, r: &WbResult, out: &mut RxOutput) {
        let s = &r.spec;
        let abs = |hz: f64| freq_text(self.centre + hz);
        // spectrum
        let top = ((s.peak_db / 10.0).ceil() * 10.0 + 10.0) as f32;
        let bottom = top - 100.0;
        let mut c = Canvas::new(1024, 300, plot::BG);
        let (rate, cw) = (self.rate, c.w as f64);
        let x_of = |hz: f64| ((hz / rate + 0.5) * cw) as i64;
        if r.signal {
            c.band(x_of(s.obw_lo_hz), x_of(s.obw_hi_hz), plot::BAND);
        }
        c.grid(10, 10);
        plot::trace(&mut c, &s.psd, bottom, top, plot::LIVE);
        out.images.push(c.image(
            "wb_spectrum",
            format!(
                "Spectrum: {} span, ref {top:.0} dBFS, 10 dB/div, bin {:.1} Hz; shaded: 99 % band",
                freq_text(self.rate),
                s.bin_hz
            ),
        ));
        let mut rows: Vec<Vec<String>> = vec![
            vec![
                "Capture".into(),
                format!(
                    "{:.3} s at {}",
                    self.capture_len() as f64 / self.rate,
                    freq_text(self.rate).replace("Hz", "sps")
                ),
            ],
            vec![
                "Noise floor".into(),
                format!("{:.1} dBFS / bin", s.floor_db),
            ],
            vec!["Peak".into(), format!("{:.1} dBFS", s.peak_db)],
            vec!["Band power".into(), format!("{:.1} dBFS", s.band_power_db)],
        ];
        if r.signal {
            rows.extend([
                vec!["Carrier (strongest peak)".into(), abs(s.carrier_hz)],
                vec![
                    "Centre (99 % band)".into(),
                    format!("{} ({:+.1} Hz)", abs(s.centre_hz), s.centre_hz),
                ],
                vec!["Occupied BW 99 %".into(), freq_text(s.obw_hz)],
                vec!["BW -3 dB".into(), freq_text(s.bw3_hz)],
                vec![
                    "BW -20 dB".into(),
                    format!(
                        "{}{}",
                        freq_text(s.bw20_hz),
                        if s.bw20_limited {
                            " (at the floor)"
                        } else {
                            ""
                        }
                    ),
                ],
                vec!["SNR in the band".into(), format!("{:.1} dB", s.snr_db)],
                vec![
                    "Bursts".into(),
                    if r.bursts.is_empty() {
                        "continuous".into()
                    } else {
                        format!("{} (duty {:.0} %)", r.bursts.len(), r.duty * 100.0)
                    },
                ],
            ]);
            match &r.sym {
                Some(e) => rows.push(vec![
                    "Symbol rate".into(),
                    format!("{:.1} Bd ({}, {:.1} dB)", e.baud, e.method, e.strength_db),
                ]),
                None => rows.push(vec!["Symbol rate".into(), "no line found".into()]),
            }
            rows.push(vec![
                "Modulation guess".into(),
                match r.guess.kind {
                    Some(k) => format!(
                        "{} ({:.0} %): {}",
                        k.name(),
                        r.guess.confidence * 100.0,
                        r.guess.why
                    ),
                    None => format!("unknown: {}", r.guess.why),
                },
            ]);
        } else {
            rows.push(vec!["Signal".into(), "none over the floor".into()]);
        }
        if let (Some(d), Some(k)) = (&r.demod, r.demod_kind) {
            if d.ok {
                rows.extend([
                    vec![
                        "Demodulated as".into(),
                        format!(
                            "{} at {:.2} Bd ({:.2} samples a symbol)",
                            k.name(),
                            d.baud,
                            d.sps
                        ),
                    ],
                    vec!["Symbols".into(), d.symbols.to_string()],
                    vec!["Frequency offset".into(), format!("{:+.1} Hz", d.cfo_hz)],
                    vec![
                        "Symbol SNR (EVM / eye)".into(),
                        format!("{:.1} dB", d.snr_db),
                    ],
                ]);
                if d.dev_hz > 0.0 && !k.is_psk() && k != Kind::Qam16 && k != Kind::Ask {
                    rows.push(vec!["Deviation".into(), format!("{:.1} Hz", d.dev_hz)]);
                }
                let hex: String = d
                    .bits
                    .chunks_exact(8)
                    .take(32)
                    .map(|b| format!("{:02x}", b.iter().fold(0u8, |a, &x| a << 1 | x)))
                    .collect::<Vec<_>>()
                    .join(" ");
                rows.push(vec!["Bits (first 32 bytes)".into(), hex]);
            } else {
                rows.push(vec!["Demodulation".into(), d.msg.clone()]);
            }
        }
        out.tables.push(TableOut {
            key: "wb_measure".into(),
            title: "Measurements".into(),
            columns: vec!["Quantity".into(), "Value".into()],
            rows,
        });
        out.tables.push(TableOut {
            key: "wb_peaks".into(),
            title: "Peaks".into(),
            columns: ["#", "Offset", "Frequency", "Level dBFS", "Width -3 dB"]
                .map(String::from)
                .to_vec(),
            rows: s
                .peaks
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    vec![
                        (i + 1).to_string(),
                        format!("{:+.1} Hz", p.freq_hz),
                        abs(p.freq_hz),
                        format!("{:.2}", p.level_db),
                        freq_text(p.width_hz),
                    ]
                })
                .collect(),
        });
        if !r.bursts.is_empty() {
            out.tables.push(TableOut {
                key: "wb_bursts".into(),
                title: "Bursts".into(),
                columns: ["#", "Start s", "Length ms", "Peak dB", "Mean dB"]
                    .map(String::from)
                    .to_vec(),
                rows: r
                    .bursts
                    .iter()
                    .take(100)
                    .enumerate()
                    .map(|(i, b)| {
                        vec![
                            (i + 1).to_string(),
                            format!("{:.4}", b.start_s),
                            format!("{:.2}", b.len_s * 1e3),
                            format!("{:.1}", b.peak_db),
                            format!("{:.1}", b.mean_db),
                        ]
                    })
                    .collect(),
            });
        }
        if !r.power.is_empty() {
            let mx = r.power.iter().cloned().fold(f32::MIN, f32::max);
            let top = (mx / 10.0).ceil() * 10.0 + 5.0;
            let mut c = Canvas::new(800, 160, plot::BG);
            c.grid(10, 6);
            plot::trace(&mut c, &r.power, top - 60.0, top, plot::AVG);
            out.images.push(c.image(
                "wb_power",
                format!(
                    "Power of the band over the capture ({:.0} ms), 10 dB/div",
                    r.power.len() as f64 * r.power_step * 1e3
                ),
            ));
        }
        if let Some(d) = r.demod.as_ref().filter(|d| d.ok) {
            if !d.constellation.is_empty() {
                out.images
                    .push(plot::constellation(&d.constellation, 1.6, 320).image(
                        "wb_constellation",
                        "Constellation (unit power, ±1.6)".into(),
                    ));
            }
            if d.eye_len > 1 && !d.eye.is_empty() {
                out.images.push(
                    plot::eye(&d.eye, d.eye_len, 1.8, 480, 240)
                        .image("wb_eye", "Eye: two symbols, levels at ±1".into()),
                );
            }
        }
    }
}

impl Default for WbReceiver {
    fn default() -> Self {
        Self::new()
    }
}

mod capture;
mod receiver;
#[cfg(test)]
mod tests;

use capture::analyse_capture;
