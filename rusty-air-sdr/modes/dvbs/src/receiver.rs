// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "DVB-S/S2" mode: the demodulator of [`crate::demod`] with the TV front end of `rusty-air-sdr-mode-tvcore` (services,
//! guide, player, recording) behind it, and its test signal.

use crate::demod::{BbFrame, Demod, DemodSink, DemodStatus, Standard};
use crate::s1::S1Tx;
use crate::s2::tx::{S2Tx, S2TxConfig, Step};
use crate::signal::{Signal, SignalConfig};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use rusty_air_sdr_mode_tvcore::frontend::TvFrontEnd;
use rusty_air_sdr_mode_tvcore::ts::TsSink;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};

pub const DVBS: ModeId = ModeId("dvbs");
/// The input rate of the mode (the C++ default): carriers up to about 5.7 Msym/s.
pub const RATE: f64 = 10e6;

pub(crate) fn level_db(x: &[Complex32]) -> f32 {
    let (mut s, mut n) = (0f64, 0usize);
    for v in x {
        if v.re.is_finite() && v.im.is_finite() {
            s += v.norm_sqr() as f64;
            n += 1;
        }
    }
    if n == 0 {
        return -120.0;
    }
    (10.0 * (s / n as f64).max(1e-12).log10()) as f32
}

/// Draws symbols as a 192 x 192 constellation picture.
pub(crate) fn constellation_image(cells: &[Complex32], title: &str) -> ImageOut {
    let w = 192usize;
    let mut rgba = vec![0u8; w * w * 4];
    for px in rgba.chunks_exact_mut(4) {
        px.copy_from_slice(&[16, 20, 28, 255]);
    }
    for i in 0..w {
        for &(x, y) in &[(i, w / 2), (w / 2, i)] {
            let o = (y * w + x) * 4;
            rgba[o..o + 4].copy_from_slice(&[50, 56, 70, 255]);
        }
    }
    let scale = w as f32 / 3.2;
    for c in cells {
        if !(c.re.is_finite() && c.im.is_finite()) {
            continue;
        }
        let x = (w as f32 / 2.0 + c.re * scale) as i64;
        let y = (w as f32 / 2.0 - c.im * scale) as i64;
        if x < 0 || y < 0 || x >= w as i64 || y >= w as i64 {
            continue;
        }
        let o = (y as usize * w + x as usize) * 4;
        rgba[o] = rgba[o].saturating_add(60).max(120);
        rgba[o + 1] = rgba[o + 1].saturating_add(80).max(200);
        rgba[o + 2] = 255;
    }
    ImageOut {
        key: "constellation".into(),
        title: title.into(),
        width: w as u32,
        height: w as u32,
        rgba,
        partial: false,
    }
}

struct FeSink<'a> {
    fe: &'a mut TvFrontEnd,
    frames: &'a mut u64,
    ip: &'a mut crate::ip::BbIp,
    scratch: Vec<Vec<u8>>,
}

impl DemodSink for FeSink<'_> {
    fn ts_packet(&mut self, p: &[u8; 188]) {
        self.fe.push_packet(p);
    }
    fn ts_loss(&mut self) {
        self.fe.mark_loss();
    }
    fn bbframe(&mut self, f: &BbFrame) {
        *self.frames += 1;
        self.scratch.clear();
        self.ip.frame(f, &mut self.scratch);
    }
    fn frame_lost(&mut self) {
        self.ip.discontinuity();
    }
}

/// Description of a locked signal (empty when nothing is locked).
pub(crate) fn describe(s: &DemodStatus) -> String {
    if !s.locked {
        return String::new();
    }
    let mut d = format!(
        "{} {}, {:.3} Msym/s",
        s.state,
        s.modcod,
        s.symbol_rate / 1e6
    );
    if s.vcm {
        d += ", VCM/ACM";
    }
    if s.mis {
        d += &format!(", ISI {}", s.isi.unwrap_or(0));
    }
    if s.inverted {
        d += ", spectrum inverted";
    }
    d
}

/// The DVB-S/S2 receiver.
pub struct DvbsReceiver {
    demod: Demod,
    fe: TvFrontEnd,
    level: f32,
    announced: String,
    own_decodes: u64,
    frames: u64,
    since_image: f64,
    since_table: f64,
    ip: crate::ip::BbIp,
    // settings as text
    standard: String,
    symbol_rate_k: f64,
    roll_off: String,
    isi: i64,
    pl_code: i64,
    carrier_khz: f64,
}

impl Default for DvbsReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl DvbsReceiver {
    pub fn new() -> Self {
        DvbsReceiver {
            demod: Demod::new(RATE),
            fe: TvFrontEnd::new(DVBS),
            level: -120.0,
            announced: String::new(),
            own_decodes: 0,
            frames: 0,
            since_image: 0.0,
            since_table: 0.0,
            ip: crate::ip::BbIp::new(),
            standard: "auto".into(),
            symbol_rate_k: 0.0,
            roll_off: "auto".into(),
            isi: -1,
            pl_code: 0,
            carrier_khz: 0.0,
        }
    }

    fn signal_table(&self, s: &DemodStatus) -> TableOut {
        let mut rows: Vec<Vec<String>> = vec![
            vec!["State".into(), s.state.into()],
            vec![
                "Symbol rate".into(),
                format!("{:.4} Msym/s", s.symbol_rate / 1e6),
            ],
            vec!["Roll-off".into(), format!("{:.2}", s.roll_off)],
            vec!["Carrier".into(), format!("{:+.1} kHz", s.carrier_hz / 1e3)],
        ];
        if let Some(v) = s.snr_db {
            rows.push(vec!["Es/N0".into(), format!("{v:.1} dB")]);
        }
        if !s.modcod.is_empty() {
            rows.push(vec!["MODCOD".into(), s.modcod.clone()]);
        }
        rows.push(vec![
            "Packets".into(),
            format!("{} ({} bad)", s.packets, s.packets_bad),
        ]);
        if s.state == "DVB-S2" {
            rows.push(vec![
                "Frames".into(),
                format!(
                    "{} ok, {} failed, {:.1} LDPC iterations",
                    s.frames_ok, s.frames_bad, s.ldpc_iterations
                ),
            ]);
            if let Some(t) = s.ts_gs {
                rows.push(vec![
                    "Stream".into(),
                    match t {
                        3 => "transport stream",
                        1 => "generic continuous (GSE)",
                        0 => "generic packetized",
                        _ => "GSE-HEM",
                    }
                    .into(),
                ]);
            }
        }
        if self.ip.stats.packets > 0 {
            rows.push(vec!["IP packets".into(), self.ip.stats.summary()]);
        }
        TableOut {
            key: "signal".into(),
            title: "DVB-S/S2 signal".into(),
            columns: vec!["".into(), "".into()],
            rows,
        }
    }
}

impl Receiver for DvbsReceiver {
    fn mode(&self) -> ModeId {
        DVBS
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let db = level_db(iq);
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.1 * (db - self.level)
        };
        let mut sink = FeSink {
            fe: &mut self.fe,
            frames: &mut self.frames,
            ip: &mut self.ip,
            scratch: Vec::new(),
        };
        self.demod.process(iq, &mut sink);
        let s = self.demod.status();
        let d = describe(&s);
        if !d.is_empty() && d != self.announced {
            self.announced = d.clone();
            self.own_decodes += 1;
            let mut dec = Decode::new(DVBS, format!("Signal: {d}"))
                .field("standard", s.state)
                .field("symbol_rate", format!("{:.0}", s.symbol_rate))
                .field("modcod", &s.modcod)
                .field("carrier_offset_hz", format!("{:.0}", s.carrier_hz));
            if let Some(v) = s.snr_db {
                dec = dec.field("esn0_db", format!("{v:.1}"));
            }
            out.decodes.push(dec);
        }
        let dt = iq.len() as f64 / RATE;
        self.since_image += dt;
        self.since_table += dt;
        if self.since_image >= 0.5 && !self.demod.cells().is_empty() {
            self.since_image = 0.0;
            out.images
                .push(constellation_image(self.demod.cells(), "Constellation"));
        }
        if self.since_table >= 1.0 {
            self.since_table = 0.0;
            out.tables.push(self.signal_table(&s));
        }
        self.fe.advance(dt);
        self.fe.output(out);
    }

    fn status(&self) -> RxStatus {
        let s = self.demod.status();
        let fe = self.fe.status();
        let mut text = if s.locked {
            describe(&s)
        } else if s.state == "searching" {
            "searching for a carrier".into()
        } else {
            format!(
                "{} ({:.3} Msym/s, {:+.0} kHz)",
                if s.state == "hunting" {
                    "carrier found, looking for frames"
                } else {
                    s.state
                },
                s.symbol_rate / 1e6,
                s.carrier_hz / 1e3
            )
        };
        if s.locked {
            text += " | ";
            text += &fe.text;
        }
        RxStatus {
            locked: s.locked,
            level_db: self.level,
            snr_db: s.snr_db,
            text,
            decodes: fe.decodes + self.own_decodes,
        }
    }

    fn reset(&mut self) {
        self.demod.reset();
        self.fe.reset();
        self.announced.clear();
        self.ip = crate::ip::BbIp::new();
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![
            Param::choice(
                "standard",
                "Standard",
                &self.standard,
                &["auto", "DVB-S", "DVB-S2"],
            ),
            Param::float(
                "symbol_rate",
                "Symbol rate, ksym/s (0: automatic)",
                self.symbol_rate_k,
                0.0,
                10_000.0,
            ),
            Param::choice(
                "roll_off",
                "Roll-off",
                &self.roll_off,
                &["auto", "0.35", "0.25", "0.20", "0.15", "0.10", "0.05"],
            ),
            Param::int(
                "isi",
                "DVB-S2 input stream (-1: the first)",
                self.isi,
                -1,
                255,
            ),
            Param::int(
                "pl_code",
                "DVB-S2 PL scrambling code",
                self.pl_code,
                0,
                262_142,
            ),
            Param::float(
                "carrier",
                "Carrier offset, kHz (0: nearest the centre)",
                self.carrier_khz,
                -5000.0,
                5000.0,
            ),
        ];
        v.extend(self.fe.params());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if let Some(p) = self.params().into_iter().find(|p| p.key == key) {
            p.kind.check(value)?;
        } else {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let v = value.trim();
        let num = |v: &str| v.parse::<f64>().map_err(|_| Error::Format(v.into()));
        match key {
            "standard" => {
                self.standard = v.into();
                self.demod.set_standard(match v {
                    "DVB-S" => Standard::DvbS,
                    "DVB-S2" => Standard::DvbS2,
                    _ => Standard::Auto,
                });
            }
            "symbol_rate" => {
                self.symbol_rate_k = num(v)?;
                self.demod.set_symbol_rate(
                    (self.symbol_rate_k > 0.0).then_some(self.symbol_rate_k * 1e3),
                );
            }
            "roll_off" => {
                self.roll_off = v.into();
                self.demod.set_roll_off(v.parse::<f64>().ok());
            }
            "isi" => {
                self.isi = num(v)? as i64;
                self.demod
                    .set_isi((self.isi >= 0).then_some(self.isi as u8));
            }
            "pl_code" => {
                self.pl_code = num(v)? as i64;
                self.demod.set_pl_code(self.pl_code as u32);
            }
            "carrier" => {
                self.carrier_khz = num(v)?;
                self.demod
                    .select_carrier((self.carrier_khz != 0.0).then_some(self.carrier_khz * 1e3));
            }
            _ => return self.fe.set_param(key, value),
        }
        self.announced.clear();
        Ok(())
    }
}

// ---------------------------------------------------------------------- generator
/// A test signal of the mode: a DVB-S or DVB-S2 transmitter carrying the tvcore test multiplex.
pub struct DvbsGen {
    mode: ModeId,
    sig: Signal,
}

impl Generator for DvbsGen {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.sig.generate(out);
    }
}

/// The transport stream source of the test signals: the tvcore test multiplex padded to `rate` bit/s.
pub fn ts_source(rate: f64) -> Box<dyn FnMut() -> [u8; 188] + Send> {
    let mut g = TsGen::new(TsGenConfig {
        mux_rate: rate,
        ..TsGenConfig::default()
    });
    Box::new(move || g.next_packet())
}

/// Test signal settings of [`make_generator`].
#[derive(Clone, Debug)]
pub struct GenConfig {
    /// `None`: DVB-S at the rate index; `Some(step)`: DVB-S2.
    pub s2: Option<Step>,
    pub s1_rate: usize,
    pub signal: SignalConfig,
}

/// A DVB-S / DVB-S2 test signal with the test multiplex.
pub fn make_generator(mode: ModeId, g: GenConfig) -> DvbsGen {
    let rs = g.signal.symbol_rate;
    let src: crate::signal::SymbolSource = match g.s2 {
        Some(step) => {
            let c = S2TxConfig {
                step,
                roll_off: g.signal.roll_off,
                ..Default::default()
            };
            let mut tx = S2Tx::new(c.clone(), Some(ts_source(S2Tx::net_bitrate(&c, rs))), None);
            Box::new(move |o| tx.generate(o))
        }
        None => {
            let mut tx = S1Tx::new(g.s1_rate, Some(ts_source(S1Tx::net_bitrate(g.s1_rate, rs))));
            Box::new(move |o| tx.generate(o))
        }
    };
    DvbsGen {
        mode,
        sig: Signal::new(g.signal, src),
    }
}

/// The mode's test signal: DVB-S2 QPSK 2/3, normal frames, 5 Msym/s, Es/N0 20 dB, 25 kHz off the centre.
pub fn generator() -> Box<dyn Generator> {
    Box::new(make_generator(
        DVBS,
        GenConfig {
            s2: Some(Step {
                modulation: 0,
                rate: 5,
                short: false,
                pilots: false,
            }),
            s1_rate: 0,
            signal: SignalConfig {
                sample_rate: RATE,
                symbol_rate: 5e6,
                esn0_db: 20.0,
                cfo_hz: 25e3,
                ..Default::default()
            },
        },
    ))
}
