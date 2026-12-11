// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "DTMB" mode: the demodulator ([`DtmbCore`]) with the TV front end of `rusty-air-sdr-mode-tvcore` behind it, the displays
//! (constellation, channel impulse response, signal table) and the test signal.

use crate::defs::*;
use crate::rx::{DtmbCore, TsEvent, WidthMeter};
use crate::signal::{Signal, SignalConfig};
use crate::tx::TxConfig;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut, TextOut,
};
use rusty_air_sdr_mode_tvcore::TsSink;
use rusty_air_sdr_mode_tvcore::frontend::TvFrontEnd;
use rusty_air_sdr_mode_tvcore::text::Encoding;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};

pub const DTMB: ModeId = ModeId("dtmb");
/// The input rate.
pub const RATE: f64 = 10e6;

const WIDTHS: [&str; 3] = ["8 MHz", "6 MHz", "auto"];
const DISPLAY_PERIOD: f64 = 0.5;
const CHUNK: usize = 65536;

pub struct DtmbReceiver {
    core: DtmbCore,
    fe: TvFrontEnd,
    width: usize,
    bw_mhz: f64,
    meter: WidthMeter,
    level: f32,
    clean: Vec<Complex32>,
    announced: String,
    since_display: f64,
    own_decodes: u64,
}

impl Default for DtmbReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl DtmbReceiver {
    pub fn new() -> Self {
        let mut fe = TvFrontEnd::new(DTMB);
        fe.set_text_encoding(Encoding::Gb2312);
        let mut core = DtmbCore::new();
        core.configure(RATE, 8.0);
        DtmbReceiver {
            core,
            fe,
            width: 0,
            bw_mhz: 8.0,
            meter: WidthMeter::new(RATE),
            level: -120.0,
            clean: Vec::new(),
            announced: String::new(),
            since_display: 0.0,
            own_decodes: 0,
        }
    }

    /// The demodulator (tests, tools).
    pub fn core(&self) -> &DtmbCore {
        &self.core
    }

    fn set_width(&mut self, bw: f64) {
        self.bw_mhz = bw;
        self.core.configure(RATE, bw);
    }

    /// One line on the signal (empty until the system information is known).
    fn describe(&self) -> String {
        let t = self.core.telemetry();
        match (t.header, t.profile) {
            (Some(h), Some(p)) => format!(
                "{} {} {} mode {}{}{}",
                h.name(),
                mapping_name(p.map),
                rate_name(p.rate),
                if p.mode2 { 2 } else { 1 },
                if t.carriers == 1 { " C=1" } else { " C=3780" },
                if self.bw_mhz < 7.0 { ", 6 MHz" } else { "" }
            ),
            _ => String::new(),
        }
    }

    fn displays(&self, out: &mut RxOutput) {
        let t = self.core.telemetry();
        if t.state > 0 {
            out.images
                .push(constellation(&self.core.cells, t.profile.map(|p| p.map)));
            out.images.push(cir_image(&self.core.cir));
        }
        let mut rows = vec![
            vec![
                "state".into(),
                ["searching", "frames tracked", "decoding"][t.state.min(2) as usize].into(),
            ],
            vec![
                "channel".into(),
                format!(
                    "{} MHz, {:.2} Msym/s",
                    self.bw_mhz,
                    self.core.sym_rate / 1e6
                ),
            ],
        ];
        if let Some(h) = t.header {
            rows.push(vec![
                "frame header".into(),
                format!(
                    "{} ({})",
                    h.name(),
                    if t.rotates {
                        "phase rotating"
                    } else {
                        "phase fixed"
                    }
                ),
            ]);
        }
        if let Some(p) = t.profile {
            rows.push(vec![
                "carriers".into(),
                if t.carriers == 1 {
                    "C=1 (single carrier)".into()
                } else {
                    "C=3780 (multi-carrier)".into()
                },
            ]);
            rows.push(vec!["modulation".into(), mapping_name(p.map).into()]);
            rows.push(vec!["code rate".into(), rate_name(p.rate).into()]);
            rows.push(vec![
                "time interleaver".into(),
                if p.mode2 {
                    "mode 2 (M = 720, about 253 ms)".into()
                } else {
                    "mode 1 (M = 240, about 84 ms)".into()
                },
            ]);
            rows.push(vec![
                "system information".into(),
                format!("index {} (score {:.2})", t.si_index, t.si_score),
            ]);
            rows.push(vec![
                "net bit rate".into(),
                format!("{:.3} Mbit/s", t.net_mbps),
            ]);
            rows.push(vec!["MER".into(), format!("{:.1} dB", t.mer_db)]);
        }
        if t.state > 0 {
            rows.push(vec![
                "C/N (PN header)".into(),
                format!("{:.1} dB", t.snr_pn_db),
            ]);
            rows.push(vec!["carrier offset".into(), format!("{:.0} Hz", t.cfo_hz)]);
            rows.push(vec![
                "clock offset".into(),
                format!("{:.1} ppm", t.clock_ppm),
            ]);
            rows.push(vec![
                "echo span".into(),
                format!("{:.2} us", t.echo_span_us),
            ]);
            rows.push(vec![
                "frames lost".into(),
                format!("{:.1} %", t.frame_loss_pct),
            ]);
        }
        let s = t.stats;
        if s.cw_ok + s.cw_bad > 0 {
            rows.push(vec![
                "LDPC ok / bad / skipped".into(),
                format!("{} / {} / {}", s.cw_ok, s.cw_bad, s.cw_skipped),
            ]);
            rows.push(vec![
                "LDPC iterations".into(),
                format!("{:.1}", s.last_iter_avg),
            ]);
            rows.push(vec!["BCH corrected".into(), s.bch_corrected.to_string()]);
            rows.push(vec!["packets".into(), s.packets.to_string()]);
        }
        if t.mirrored {
            rows.push(vec!["spectrum".into(), "I and Q swapped".into()]);
        }
        out.tables.push(TableOut {
            key: "dtmb".into(),
            title: "DTMB signal".into(),
            columns: vec!["".into(), "".into()],
            rows,
        });
    }
}

impl Receiver for DtmbReceiver {
    fn mode(&self) -> ModeId {
        DTMB
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.clean.clear();
        self.clean.extend(iq.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e6 && v.im.abs() < 1e6 {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            }
        }));
        let p =
            self.clean.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / self.clean.len() as f64;
        let db = (10.0 * p.max(1e-12).log10()) as f32;
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.05 * (db - self.level)
        };
        let x = std::mem::take(&mut self.clean);
        for chunk in x.chunks(CHUNK) {
            if self.width == 2 && self.core.telemetry().state == 0 {
                self.meter.feed(chunk);
                let f = self.meter.found;
                if f != 0 && f as f64 != self.bw_mhz {
                    self.core
                        .log
                        .push(format!("channel width measured: {f} MHz"));
                    self.set_width(f as f64);
                }
            }
            self.core.feed(chunk);
            for e in self.core.events.drain(..) {
                match e {
                    TsEvent::Packets(p) => self.fe.push_packets(&p),
                    TsEvent::Loss => self.fe.mark_loss(),
                }
            }
        }
        self.clean = x;
        for l in self.core.log.drain(..) {
            out.text.push(TextOut {
                channel: "dtmb".into(),
                text: l + "\n",
            });
        }
        let d = self.describe();
        if !d.is_empty() && d != self.announced {
            self.announced = d.clone();
            let t = self.core.telemetry();
            let mut dec = Decode::new(DTMB, format!("Signal: DTMB {d}"))
                .field("bandwidth_mhz", self.bw_mhz)
                .field("cn_db", format!("{:.1}", t.snr_pn_db))
                .field("cfo_hz", format!("{:.0}", t.cfo_hz));
            if let (Some(h), Some(p)) = (t.header, t.profile) {
                dec = dec
                    .field("header", h.name())
                    .field("modulation", mapping_name(p.map))
                    .field("code_rate", rate_name(p.rate))
                    .field("interleaver", if p.mode2 { 2 } else { 1 })
                    .field("carriers", t.carriers)
                    .field("net_mbps", format!("{:.3}", t.net_mbps));
            }
            out.decodes.push(dec);
            self.own_decodes += 1;
        }
        let dt = iq.len() as f64 / RATE;
        self.since_display += dt;
        if self.since_display >= DISPLAY_PERIOD {
            self.since_display = 0.0;
            self.displays(out);
        }
        self.fe.advance(dt);
        self.fe.output(out);
    }

    fn status(&self) -> RxStatus {
        let t = self.core.telemetry();
        let fe = self.fe.status();
        let mut text = match t.state {
            0 => "DTMB: searching".to_string(),
            _ if t.profile.is_none() => format!(
                "DTMB: {} frames tracked, system information not decoded | C/N {:.1} dB | CFO {:.0} Hz",
                t.header.map_or("?", |h| h.name()),
                t.snr_pn_db,
                t.cfo_hz
            ),
            _ => format!(
                "DTMB {} | C/N {:.1} dB | MER {:.1} dB | CFO {:.0} Hz | LDPC ok {} bad {}{}",
                self.describe(),
                t.snr_pn_db,
                t.mer_db,
                t.cfo_hz,
                t.stats.cw_ok,
                t.stats.cw_bad,
                if t.ts_lock { " | TS lock" } else { "" }
            ),
        };
        if !self.core.ready() {
            text = "DTMB: the input rate is too low for this channel".into();
        }
        if t.ts_lock {
            text += " | ";
            text += &fe.text;
        }
        let snr = if t.state == 0 {
            None
        } else if t.profile.is_some() && t.mer_db > 8.0 && t.mer_db < t.snr_pn_db {
            Some(t.mer_db)
        } else {
            Some(t.snr_pn_db)
        };
        RxStatus {
            locked: t.ts_lock && fe.locked,
            level_db: self.level,
            snr_db: snr,
            text,
            decodes: fe.decodes + self.own_decodes,
        }
    }

    fn reset(&mut self) {
        let bw = self.bw_mhz;
        self.set_width(bw);
        self.meter.reset();
        self.fe.reset();
        self.announced.clear();
        self.since_display = 0.0;
    }

    fn params(&self) -> Vec<Param> {
        let mut p = vec![Param::choice(
            "bandwidth",
            "Channel",
            WIDTHS[self.width],
            &WIDTHS,
        )];
        p.extend(self.fe.params());
        p
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key == "bandwidth" {
            let Some(i) = WIDTHS.iter().position(|w| *w == value) else {
                return Err(Error::Unsupported(format!("bandwidth \"{value}\"")));
            };
            self.width = i;
            let bw = if i == 1 { 6.0 } else { 8.0 };
            self.meter.reset();
            self.set_width(bw);
            self.fe.reset();
            self.announced.clear();
            return Ok(());
        }
        self.fe.set_param(key, value)
    }
}

// ---------------------------------------------------------------------- displays
fn put(img: &mut [u8], w: usize, x: usize, y: usize, c: [u8; 3]) {
    let i = (y * w + x) * 4;
    if i + 3 < img.len() {
        img[i] = c[0];
        img[i + 1] = c[1];
        img[i + 2] = c[2];
        img[i + 3] = 255;
    }
}

/// The equalised data cells of the last frame on the unit power scale.
fn constellation(cells: &[Complex32], map: Option<Mapping>) -> ImageOut {
    const N: usize = 256;
    let mut img = vec![0u8; N * N * 4];
    for px in img.chunks_exact_mut(4) {
        px.copy_from_slice(&[16, 18, 22, 255]);
    }
    let scale = N as f32 / 3.2;
    for i in 0..N {
        put(&mut img, N, i, N / 2, [50, 55, 60]);
        put(&mut img, N, N / 2, i, [50, 55, 60]);
    }
    let mut hits = vec![0u16; N * N];
    for c in cells {
        let x = (c.re * scale + N as f32 / 2.0) as i64;
        let y = (N as f32 / 2.0 - c.im * scale) as i64;
        if x >= 0 && y >= 0 && (x as usize) < N && (y as usize) < N {
            let h = &mut hits[y as usize * N + x as usize];
            *h = h.saturating_add(1);
        }
    }
    for (k, &h) in hits.iter().enumerate() {
        if h > 0 {
            let v = (90 + 40 * h as u32).min(255) as u8;
            put(&mut img, N, k % N, k / N, [v / 3, v, v / 2 + 40]);
        }
    }
    if let Some(m) = map {
        for p in qam_points(m) {
            let x = (p.re * scale + N as f32 / 2.0) as usize;
            let y = (N as f32 / 2.0 - p.im * scale) as usize;
            if x < N && y < N {
                put(&mut img, N, x, y, [240, 90, 90]);
            }
        }
    }
    ImageOut {
        key: "constellation".into(),
        title: "Constellation (data cells)".into(),
        width: N as u32,
        height: N as u32,
        rgba: img,
        partial: false,
    }
}

/// The channel impulse response (dB below the strongest path).
fn cir_image(cir: &[f32]) -> ImageOut {
    const W: usize = 512;
    const H: usize = 128;
    let mut img = vec![0u8; W * H * 4];
    for px in img.chunks_exact_mut(4) {
        px.copy_from_slice(&[16, 18, 22, 255]);
    }
    for db in [-20.0f32, -40.0, -60.0] {
        let y = ((-db / 80.0) * (H - 1) as f32) as usize;
        for x in 0..W {
            put(&mut img, W, x, y, [40, 44, 50]);
        }
    }
    if !cir.is_empty() {
        let n = cir.len();
        for x in 0..W {
            let v = cir[(x * n / W).min(n - 1)].clamp(-80.0, 0.0);
            let top = ((-v / 80.0) * (H - 1) as f32) as usize;
            for y in top..H {
                put(&mut img, W, x, y, [90, 170, 230]);
            }
        }
    }
    ImageOut {
        key: "cir".into(),
        title: "Channel impulse response (0 to -80 dB)".into(),
        width: W as u32,
        height: H as u32,
        rgba: img,
        partial: false,
    }
}

// ---------------------------------------------------------------------- generator
/// The test signal of the mode: PN945, 64QAM rate 0.6, interleaver mode 1, C=3780, the test multiplex, C/N 30 dB.
pub struct DtmbGen {
    sig: Signal,
}

impl DtmbGen {
    pub fn new(cfg: SignalConfig) -> Self {
        let rate = net_bitrate(cfg.tx.header, &cfg.tx.profile, cfg.symbol_rate);
        let mut g = TsGen::new(TsGenConfig {
            mux_rate: rate,
            ..TsGenConfig::default()
        });
        DtmbGen {
            sig: Signal::new(
                &cfg,
                Box::new(move |p: &mut [u8; 188]| *p = g.next_packet()),
            ),
        }
    }
}

impl Default for DtmbGen {
    fn default() -> Self {
        DtmbGen::new(SignalConfig {
            tx: TxConfig::default(),
            rate: RATE,
            snr_db: 30.0,
            ..SignalConfig::default()
        })
    }
}

impl Generator for DtmbGen {
    fn mode(&self) -> ModeId {
        DTMB
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.sig.generate(out);
    }
}
