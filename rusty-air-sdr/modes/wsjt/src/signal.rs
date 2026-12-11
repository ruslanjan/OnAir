// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Test signals: one slot with the stations of each mode (messages, frequencies, levels and time offsets of the C++ app's
//! `ftxTestStations`), as complex baseband at 12 kHz (the upper sideband: tones at +f), repeated every slot. Port of
//! core/src/hfdig/hfdig_ftx_gen.cpp and of the waveform functions (`addWave`, `addFsk`, `addJt65`, `addQ65`, `addFst4`,
//! `addMsk144` ...). Nothing is transmitted.

use crate::common::AUDIO_RATE;
use crate::wave::{Mode, Wave, spec_cfg};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// One station of the test signal.
#[derive(Clone, Debug)]
pub struct Station {
    pub msg: &'static str,
    pub hz: f64,
    pub rel_db: f64,
    pub dt: f64,
}

const fn st(msg: &'static str, hz: f64, rel_db: f64, dt: f64) -> Station {
    Station {
        msg,
        hz,
        rel_db,
        dt,
    }
}

/// The stations of the test signal of a mode.
pub fn test_stations(mode: Mode) -> Vec<Station> {
    match mode {
        Mode::Ft8 => vec![
            st("CQ K1ABC FN42", 600.0, 0.0, 0.0),
            st("K1ABC W9XYZ -12", 900.0, -6.0, 0.3),
            st("W9XYZ K1ABC R-05", 1250.0, -10.0, -0.4),
            st("CQ PJ4/K1ABC", 1500.0, -3.0, 0.1),
            st("TNX BOB 73 GL", 1800.0, -12.0, 0.6),
            st("G4ABC DL1XYZ RR73", 2100.0, -8.0, 0.0),
            st("CQ JA1XYZ PM95", 2450.0, -14.0, 1.0),
            st("7123456789ABCDEF01", 2800.0, -9.0, -0.2),
        ],
        Mode::Ft4 => vec![
            st("CQ K1ABC FN42", 700.0, 0.0, 0.0),
            st("K1ABC W9XYZ EN37", 1100.0, -5.0, 0.2),
            st("W9XYZ K1ABC +03", 1600.0, -8.0, -0.3),
            st("CQ TEST DL1XYZ JO62", 2100.0, -3.0, 0.0),
            st("VK2ABC ZL1XYZ 73", 2600.0, -10.0, 0.5),
        ],
        Mode::Ft2 => vec![
            st("CQ K1ABC FN42", 800.0, 0.0, 0.0),
            st("K1ABC W9XYZ -10", 1400.0, -4.0, 0.1),
            st("W9XYZ K1ABC RRR", 2200.0, -7.0, -0.1),
        ],
        Mode::Wspr => vec![
            st("K1ABC FN42 37", 1450.0, 0.0, 0.0),
            st("G4XYZ IO91 23", 1480.0, -6.0, 0.5),
            st("PJ4/K1ABC 30", 1520.0, -10.0, -0.5),
            st("DL1XYZ/P 10", 1550.0, -4.0, 1.0),
            st("<K1ABC> FN42AX 37", 1580.0, -8.0, 0.2),
        ],
        Mode::Jt65 | Mode::Jt9 => vec![
            st("CQ K1ABC FN42", 600.0, 0.0, 0.0),
            st("K1ABC W9XYZ -12", 1000.0, -4.0, 0.3),
            st("W9XYZ K1ABC R-05", 1400.0, -8.0, -0.4),
            st("CQ DX G4ABC IO91", 1800.0, -3.0, 0.1),
            st("TNX BOB 73 GL", 2200.0, -10.0, 0.6),
        ],
        Mode::Jt4 => vec![
            st("CQ K1ABC FN42", 600.0, 0.0, 0.0),
            st("K1ABC W9XYZ -12", 1000.0, -4.0, 0.3),
            st("W9XYZ K1ABC R-05", 1400.0, -8.0, -0.4),
            st("CQ DX G4ABC IO91", 1800.0, -3.0, 0.1),
        ],
        Mode::Q65 => vec![
            st("CQ K1ABC FN42", 700.0, 0.0, 0.0),
            st("K1ABC W9XYZ -12", 1200.0, -4.0, 0.3),
            st("W9XYZ K1ABC RRR", 1700.0, -8.0, -0.4),
            st("CQ DX G4ABC IO91", 2200.0, -3.0, 0.1),
        ],
        Mode::Fst4 => vec![
            st("CQ K1ABC FN42", 700.0, 0.0, 0.0),
            st("K1ABC W9XYZ -12", 1100.0, -4.0, 0.3),
            st("W9XYZ K1ABC RRR", 1500.0, -8.0, -0.4),
            st("CQ DX G4ABC IO91", 2000.0, -3.0, 0.1),
            st("TNX BOB 73 GL", 2500.0, -6.0, 0.2),
        ],
        Mode::Fst4w => vec![
            st("K1ABC FN42 37", 1400.0, 0.0, 0.0),
            st("G4XYZ IO91 23", 1500.0, -4.0, 0.3),
            st("PJ4/K1ABC 30", 1600.0, -8.0, -0.4),
        ],
        Mode::Msk144 => vec![st("CQ K1ABC FN42", 1500.0, 0.0, 0.0)],
    }
}

/// Phase-continuous FSK: symbol k at freqs[k] Hz for sym_sec, the first symbol `start` s into out; added as amp e^{j phase}.
pub fn add_fsk(
    freqs: &[f64],
    sym_sec: f64,
    amp: f64,
    rate: f64,
    start: f64,
    out: &mut [Complex32],
) {
    let total = freqs.len() as f64 * sym_sec;
    let n0 = (start * rate).floor().max(0.0) as usize;
    let n1 = (((start + total) * rate).ceil().max(0.0) as usize).min(out.len());
    let mut cum = vec![0f64; freqs.len() + 1];
    for j in 0..freqs.len() {
        cum[j + 1] = cum[j] + freqs[j] * sym_sec;
    }
    for (n, o) in out.iter_mut().enumerate().take(n1).skip(n0) {
        let t = n as f64 / rate - start;
        let k = (t / sym_sec).floor();
        if k < 0.0 || k as usize >= freqs.len() {
            continue;
        }
        let k = k as usize;
        let ph = 2.0 * PI * ((cum[k] + freqs[k] * (t - k as f64 * sym_sec)) % 1.0);
        *o += Complex32::new((amp * ph.cos()) as f32, (amp * ph.sin()) as f32);
    }
}

fn add_wave(w: &Wave, tones: &[u8], amp: f64, start: f64, out: &mut [Complex32]) {
    let len = out.len();
    w.render(tones, start, len, |n, env, ph| {
        out[n] += Complex32::new((amp * env * ph.cos()) as f32, (amp * env * ph.sin()) as f32);
    });
}

/// Adds one transmission of `msg` (tone 0 at `hz`, starting `start_sec` into out at `rate`). False when the message cannot be sent.
#[allow(clippy::too_many_arguments)]
pub fn add_transmission(
    mode: Mode,
    msg: &str,
    hz: f64,
    amp: f64,
    rate: f64,
    start_sec: f64,
    sub: usize,
    period: f64,
    out: &mut [Complex32],
) -> bool {
    let sp = spec_cfg(mode, sub, period);
    let fsk = |tones: &[u8], step: f64, out: &mut [Complex32]| {
        let fr: Vec<f64> = tones.iter().map(|&t| hz + f64::from(t) * step).collect();
        add_fsk(&fr, sp.sym_sec, amp, rate, start_sec, out);
    };
    match mode {
        Mode::Ft8 | Mode::Ft4 | Mode::Ft2 => {
            let Some(b) = crate::msg77::pack77(msg) else {
                return false;
            };
            let tones = crate::ftx::ftx_tones(mode, &b);
            add_wave(
                &Wave::ftx(mode, hz, rate, false),
                &tones,
                amp,
                start_sec * rate,
                out,
            );
        }
        Mode::Wspr => {
            let Some(tones) = crate::wsprmsg::symbols(msg) else {
                return false;
            };
            add_wave(
                &Wave::ftx(mode, hz, rate, false),
                &tones,
                amp,
                start_sec * rate,
                out,
            );
        }
        Mode::Jt65 => {
            let Some(t) = crate::jt65::tones(msg) else {
                return false;
            };
            fsk(&t, sp.spacing, out);
        }
        Mode::Jt9 => {
            let Some(t) = crate::jt9::tones(msg) else {
                return false;
            };
            fsk(&t, sp.spacing, out);
        }
        Mode::Jt4 => {
            let Some(t) = crate::jt4::tones(msg) else {
                return false;
            };
            fsk(&t, sp.spacing, out);
        }
        Mode::Q65 => {
            let Some(t) = crate::q65::tones(msg) else {
                return false;
            };
            fsk(&t, sp.spacing, out);
        }
        Mode::Fst4 | Mode::Fst4w => {
            let Some(t) = crate::fst4::tones(msg, mode == Mode::Fst4w) else {
                return false;
            };
            let w = Wave {
                f0: hz,
                spacing: sp.spacing,
                rate,
                sym: sp.sym_sec * rate,
                bt: 2.0,
                lead: 0,
                ramp: 0.25,
                hold: false,
                mirrored: false,
            };
            add_wave(&w, &t, amp, start_sec * rate, out);
        }
        Mode::Msk144 => {
            let Some(bits) = crate::msk144::frame(msg) else {
                return false;
            };
            let fr = crate::msk144::tone_freqs(&bits, hz, sp.period);
            add_fsk(&fr, 1.0 / 2000.0, amp, rate, start_sec, out);
        }
    }
    true
}

/// The test-signal generator of a mode: every slot the same stations, from sample 0 = the start of a slot (or, with
/// `utc_align`, from where the system clock is in the slot).
pub struct WsjtGen {
    id: ModeId,
    slot: Vec<Complex32>,
    pos: usize,
}

/// Options of [`WsjtGen`].
#[derive(Clone, Debug)]
pub struct GenOptions {
    pub mode: Mode,
    pub sub: usize,
    pub period: f64,
    /// Added to every station's audio frequency, Hz.
    pub offset_hz: f64,
    /// Amplitude of the 0 dB station.
    pub amp: f64,
    /// Start where the system clock is in the slot (a live demonstration).
    pub utc_align: bool,
    /// The stations (default: [`test_stations`]).
    pub stations: Option<Vec<Station>>,
}

impl GenOptions {
    pub fn new(mode: Mode) -> GenOptions {
        GenOptions {
            mode,
            sub: 0,
            period: 0.0,
            offset_hz: 0.0,
            amp: 0.5,
            utc_align: false,
            stations: None,
        }
    }
}

impl WsjtGen {
    pub fn new(id: ModeId, o: GenOptions) -> WsjtGen {
        let sp = spec_cfg(o.mode, o.sub, o.period);
        let n = (sp.period * AUDIO_RATE).round() as usize;
        let mut slot = vec![Complex32::default(); n];
        let stations = o.stations.clone().unwrap_or_else(|| test_stations(o.mode));
        for s in &stations {
            let amp = o.amp * 10f64.powf(s.rel_db / 20.0);
            if o.mode == Mode::Msk144 {
                add_transmission(
                    o.mode,
                    s.msg,
                    s.hz + o.offset_hz,
                    amp,
                    AUDIO_RATE,
                    0.0,
                    o.sub,
                    sp.period,
                    &mut slot,
                );
                continue;
            }
            for w in -1..=1 {
                let t = sp.t0 + s.dt + f64::from(w) * sp.period;
                add_transmission(
                    o.mode,
                    s.msg,
                    s.hz + o.offset_hz,
                    amp,
                    AUDIO_RATE,
                    t,
                    o.sub,
                    sp.period,
                    &mut slot,
                );
            }
        }
        let mut pos = 0;
        if o.utc_align && n > 0 {
            let now = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_secs_f64())
                .unwrap_or(0.0);
            pos = ((now % sp.period) * AUDIO_RATE) as usize % n;
        }
        WsjtGen { id, slot, pos }
    }
}

impl Generator for WsjtGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        if self.slot.is_empty() {
            out.fill(Complex32::default());
            return;
        }
        for o in out {
            *o = self.slot[self.pos];
            self.pos += 1;
            if self.pos >= self.slot.len() {
                self.pos = 0;
            }
        }
    }
}
