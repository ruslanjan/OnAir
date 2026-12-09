// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF beacons: which NCDXF/IARU International Beacon Project beacons, Australian Long Dashes and Russian single-letter
//! beacons can be heard, by band, with SNR, distance and bearing. Port of core/src/hfbeacon (receiver, analyser, list,
//! test signal). The receiver watches every listed beacon inside 80 % of a wide capture at once.

pub mod dsp;
pub mod list;
pub mod signal;

#[cfg(test)]
mod tests;

use crate::common::{clean, fmt_f, from_maidenhead, hms, now_utc};
use dsp::{Analyzer, HfbTelemetry};
use list::{Kind, default_beacons};
use onair_core::{
    AudioBlock, Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use onair_dsp::{Agc, Mixer, Resampler, Sideband, SsbDemod};

pub const ID: ModeId = ModeId("hf_beacons");
/// The receiver's input rate: a wide capture (1.92 MHz watched).
pub const RATE: f64 = 2_400_000.0;
/// The mode's default frequency: the span holds the 13.5277 MHz single-letter cluster and the NCDXF 14.100 MHz channel.
pub const DEFAULT_HZ: f64 = 14.0e6;
const AUDIO_RATE: f64 = 48_000.0;

/// The receiver of the mode.
pub struct HfbReceiver {
    an: Analyzer,
    rate: f64,
    centre: f64,
    started: bool,
    clock: bool,
    origin: Option<f64>,
    ppm: f64,
    clock_off: f64,
    locator: String,
    list_file: String,
    list_note: String,
    n_in: u64,
    next_pub: u64,
    next_table: u64,
    logged: Vec<bool>,
    tel: HfbTelemetry,
    decodes: u64,
    // listening: one beacon's channel in USB, the carrier at 700 Hz
    listen_khz: f64,
    mix: Mixer,
    rs: Resampler,
    ssb: SsbDemod,
    agc: Agc,
    buf: Vec<Complex32>,
    base: Vec<Complex32>,
    aud: Vec<f32>,
    listen_shift: f64,
}

impl Default for HfbReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl HfbReceiver {
    pub fn new() -> HfbReceiver {
        Self::with_rate(RATE)
    }
    pub fn with_rate(rate: f64) -> HfbReceiver {
        let mut an = Analyzer::new();
        an.set_beacons(default_beacons());
        HfbReceiver {
            an,
            rate,
            centre: DEFAULT_HZ,
            started: false,
            clock: true,
            origin: None,
            ppm: 0.0,
            clock_off: 0.0,
            locator: String::new(),
            list_file: String::new(),
            list_note: String::new(),
            n_in: 0,
            next_pub: 0,
            next_table: 0,
            logged: Vec::new(),
            tel: HfbTelemetry::default(),
            decodes: 0,
            listen_khz: 0.0,
            mix: Mixer::new(rate, 0.0),
            rs: Resampler::new(rate, AUDIO_RATE),
            ssb: SsbDemod::new(AUDIO_RATE as f32, Sideband::Upper, 200.0, 2800.0),
            agc: Agc::audio(AUDIO_RATE as f32),
            buf: Vec::new(),
            base: Vec::new(),
            aud: Vec::new(),
            listen_shift: f64::NAN,
        }
    }
    /// The UTC second of the stream's first sample (None: the computer clock when the stream starts) and whether that
    /// clock is true UTC (NCDXF slots are judged only then: a recording without a time has none).
    pub fn set_origin(&mut self, origin: Option<f64>, clock_valid: bool) {
        self.origin = origin;
        self.clock = clock_valid;
        self.started = false;
    }
    pub fn analyzer(&self) -> &Analyzer {
        &self.an
    }
    pub fn telemetry(&self) -> &HfbTelemetry {
        &self.tel
    }

    fn restart(&mut self) {
        let origin = self
            .origin
            .unwrap_or_else(|| if self.clock { now_utc() } else { 0.0 });
        self.an
            .configure(self.rate, self.centre, origin, self.clock);
        self.an.set_ppm(self.ppm);
        self.an.set_clock_offset(self.clock_off);
        self.started = true;
        self.n_in = 0;
        self.next_pub = 0;
        self.next_table = 0;
    }

    fn publish(&mut self, out: &mut RxOutput) {
        self.tel = self.an.fill();
        let list = self.an.beacons();
        if self.logged.len() != self.tel.beacons.len() {
            self.logged = vec![false; self.tel.beacons.len()];
        }
        for (i, s) in self.tel.beacons.iter().enumerate() {
            let h = s.heard && s.conf == 2;
            if h && !self.logged[i] {
                let b = &list[i];
                let mut d = Decode::new(
                    ID,
                    format!(
                        "{} {:.1} kHz heard, {:.1} dB in 100 Hz",
                        b.name, b.khz, s.snr
                    ),
                )
                .field("beacon", &b.name)
                .field("kHz", format!("{:.1}", b.khz))
                .field("kind", b.kind.name())
                .field("SNR dB (100 Hz)", fmt_f(s.snr as f64, 1))
                .field("how", &s.note)
                .field("UTC", hms(s.last_heard));
                if b.kind == Kind::Ncdxf {
                    d = d.field("power steps", s.steps);
                }
                if s.dist_km.is_finite() {
                    d = d
                        .field("distance km", format!("{:.0}", s.dist_km))
                        .field("bearing", format!("{:.0}", s.bearing));
                }
                if b.uncertain {
                    d = d.field("note", "position or identity uncertain in the source");
                }
                out.decodes.push(d.at(b.lat, b.lon));
                self.decodes += 1;
            }
            self.logged[i] = h;
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        let list = self.an.beacons();
        let mut rows = Vec::new();
        for (i, s) in self.tel.beacons.iter().enumerate() {
            if !s.in_span && s.last_heard <= 0.0 {
                continue;
            }
            let b = &list[i];
            rows.push(vec![
                b.name.clone(),
                format!("{:.1}", b.khz),
                b.kind.name().into(),
                if s.heard {
                    if s.conf == 2 { "yes" } else { "likely" }
                } else if s.conf == 1 {
                    "energy"
                } else {
                    ""
                }
                .into(),
                if s.heard {
                    fmt_f(s.snr as f64, 1)
                } else {
                    "-".into()
                },
                if b.kind == Kind::Ncdxf && s.heard {
                    s.steps.to_string()
                } else {
                    "".into()
                },
                fmt_f(s.best1h as f64, 1),
                fmt_f(s.best24h as f64, 1),
                if s.last_heard > 0.0 {
                    hms(s.last_heard)
                } else {
                    "-".into()
                },
                fmt_f(s.dist_km, 0),
                fmt_f(s.bearing, 0),
                s.note.clone(),
            ]);
        }
        out.tables.push(TableOut {
            key: "hfb-beacons".into(),
            title: "Beacons in the span".into(),
            columns: [
                "Beacon",
                "kHz",
                "Kind",
                "Heard",
                "SNR dB",
                "Steps",
                "Best 1 h",
                "Best 24 h",
                "Last (UTC)",
                "km",
                "Bearing",
                "Note",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        out.tables.push(TableOut {
            key: "hfb-bands".into(),
            title: "Bands".into(),
            columns: ["Band", "Listed", "In span", "Heard", "Farthest km"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: self
                .tel
                .bands
                .iter()
                .map(|b| {
                    vec![
                        b.name.into(),
                        b.total.to_string(),
                        b.in_span.to_string(),
                        b.heard.to_string(),
                        fmt_f(b.best_km, 0),
                    ]
                })
                .collect(),
        });
    }

    fn listen(&mut self, x: &[Complex32], out: &mut RxOutput) {
        if self.listen_khz <= 0.0 {
            return;
        }
        // the dial 700 Hz below the carrier: USB puts the carrier at 700 Hz
        let off = self.listen_khz * 1e3 - 700.0 - self.centre;
        if off.abs() >= 0.45 * self.rate {
            return;
        }
        if off != self.listen_shift {
            self.mix.set_shift(-off);
            self.listen_shift = off;
        }
        self.buf.clear();
        self.buf.extend(x.iter().map(|v| clean(*v)));
        self.mix.process_in_place(&mut self.buf);
        self.rs.process(&self.buf, &mut self.base);
        self.ssb.process(&self.base, &mut self.aud);
        self.agc.process_in_place(&mut self.aud);
        if !self.aud.is_empty() {
            out.audio = Some(AudioBlock {
                rate: AUDIO_RATE as u32,
                channels: 1,
                samples: std::mem::take(&mut self.aud),
            });
        }
    }
}

impl Receiver for HfbReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !self.started {
            self.restart();
        }
        self.an.feed(iq);
        self.listen(iq, out);
        self.n_in += iq.len() as u64;
        if self.n_in >= self.next_pub {
            self.next_pub = self.n_in + (self.rate / 4.0) as u64;
            self.publish(out);
            if self.n_in >= self.next_table {
                self.next_table = self.n_in + self.rate as u64;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let t = &self.tel;
        let in_span = t.beacons.iter().filter(|b| b.in_span).count();
        let mut text = if !t.configured {
            "HF beacons: waiting for samples".to_string()
        } else {
            format!(
                "{:.2} - {:.2} MHz, {} beacon{} in the span, {} heard now, {:.1} dBFS{}",
                t.span_lo_hz / 1e6,
                t.span_hi_hz / 1e6,
                in_span,
                if in_span == 1 { "" } else { "s" },
                t.heard_now,
                t.power_db,
                if self.clock {
                    ""
                } else {
                    " (no clock: NCDXF slots not judged)"
                }
            )
        };
        if !self.list_note.is_empty() {
            text += " | ";
            text += &self.list_note;
        }
        let best = t
            .beacons
            .iter()
            .filter(|b| b.heard)
            .map(|b| b.snr)
            .fold(f32::NAN, f32::max);
        RxStatus {
            locked: t.heard_now > 0,
            level_db: t.power_db as f32,
            snr_db: best.is_finite().then_some(best),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.started = false;
        self.logged.clear();
        self.rs.reset();
        self.ssb.reset();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "clock",
                "Time base",
                if self.clock {
                    "computer clock"
                } else {
                    "none (recording)"
                },
                &["computer clock", "none (recording)"],
            ),
            Param::float("ppm", "Radio frequency error, ppm", self.ppm, -200.0, 200.0),
            Param::float(
                "clock_offset",
                "Computer clock ahead of UTC, s",
                self.clock_off,
                -60.0,
                60.0,
            ),
            Param::text(
                "locator",
                "Your locator (distance and bearing)",
                &self.locator,
            ),
            Param::float(
                "listen_khz",
                "Listen to (kHz, 0 off)",
                self.listen_khz,
                0.0,
                1e6,
            ),
            Param::text(
                "beacon_file",
                "Beacon list JSON file (empty: the shipped list)",
                &self.list_file,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = |w: &str| Err(Error::Format(format!("{key}: {w}")));
        let num = |v: &str, lo: f64, hi: f64| -> Option<f64> {
            v.trim()
                .parse::<f64>()
                .ok()
                .filter(|x| x.is_finite() && *x >= lo && *x <= hi)
        };
        match key {
            "clock" => match value {
                "computer clock" => self.set_origin(None, true),
                "none (recording)" => self.set_origin(None, false),
                _ => return bad("not a choice"),
            },
            "ppm" => match num(value, -200.0, 200.0) {
                Some(v) => {
                    self.ppm = v;
                    self.an.set_ppm(v);
                }
                None => return bad("-200 .. 200"),
            },
            "clock_offset" => match num(value, -60.0, 60.0) {
                Some(v) => {
                    self.clock_off = v;
                    self.an.set_clock_offset(v);
                }
                None => return bad("-60 .. 60"),
            },
            "locator" => {
                let v = value.trim();
                if v.is_empty() {
                    self.an.set_observer(None);
                } else if let Some(p) = from_maidenhead(v) {
                    self.an.set_observer(Some(p));
                } else {
                    return bad("not a Maidenhead locator");
                }
                self.locator = v.to_string();
            }
            "listen_khz" => match num(value, 0.0, 1e6) {
                Some(v) => {
                    self.listen_khz = v;
                    self.listen_shift = f64::NAN;
                }
                None => return bad("0 .. 1000000"),
            },
            "beacon_file" => {
                let p = value.trim();
                if p.is_empty() {
                    self.an.set_beacons(default_beacons());
                    self.list_note.clear();
                } else {
                    let meta = std::fs::metadata(p).map_err(Error::Io)?;
                    if meta.len() > 16 << 20 {
                        return bad("file over 16 MB");
                    }
                    let text = std::fs::read_to_string(p).map_err(Error::Io)?;
                    let l = list::from_json(&text).map_err(Error::Format)?;
                    self.list_note = format!("{} beacons from {}", l.len(), p);
                    self.an.set_beacons(l);
                }
                self.list_file = p.to_string();
                self.logged.clear();
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        if c.is_finite() && c != self.centre {
            self.centre = c;
            self.started = false;
            self.listen_shift = f64::NAN;
        }
    }
}

/// The test signal of the mode: single-letter beacons D and K (keyed at +15 dB in 100 Hz) on the 13.5277 MHz cluster
/// and a steady carrier that is no beacon, plus the NCDXF beacons on 14.100 MHz on the computer clock (the slot of each
/// beacon, at 10 to 25 dB), centred on the mode's default frequency.
pub struct HfbGen {
    g: signal::Gen,
}

impl HfbGen {
    pub fn new(rate: f64, centre: f64, start_utc: f64) -> HfbGen {
        let mut g = signal::Gen::new(rate, centre, start_utc, 0.04, 7);
        let fits = |f: f64| (f - centre).abs() < 0.4 * rate - 3000.0;
        let letter = |khz: f64, c: char| signal::GenSrc {
            kind: signal::SrcKind::Letter,
            freq_hz: khz * 1e3,
            letter: c,
            snr100_db: 15.0,
            unit: 0.1,
            gap_units: 7.0,
            ..signal::GenSrc::default()
        };
        for s in [
            letter(13527.7, 'D'),
            letter(13528.3, 'K'),
            signal::GenSrc {
                freq_hz: 13528.45e3,
                snr100_db: 15.0,
                ..signal::GenSrc::default()
            },
        ] {
            if fits(s.freq_hz) {
                g.add(s);
            }
        }
        if fits(14.1e6) {
            for k in 0..list::NCDXF_BEACONS {
                g.add(signal::GenSrc {
                    kind: signal::SrcKind::Ncdxf,
                    freq_hz: 14.1e6,
                    ncdxf_idx: k,
                    band: 0,
                    snr100_db: 10.0 + (k % 4) as f64 * 5.0,
                    ..signal::GenSrc::default()
                });
            }
        }
        HfbGen { g }
    }
}

impl Generator for HfbGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.g.generate(out);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(HfbReceiver::new())
}
pub fn generator() -> Box<dyn Generator> {
    Box::new(HfbGen::new(RATE, DEFAULT_HZ, now_utc()))
}
