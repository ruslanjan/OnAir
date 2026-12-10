// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ARDOP (the HF modem of Winlink) monitor: the two-tone leader and the 4FSK frame type of every frame, connect
//! requests, IDs and pings with call signs and locator, ACK / NAK quality, and the data of the 4FSK frames that pass
//! their Reed-Solomon code and CRC; PSK and QAM data frames are listed by header. Port of core/src/ardop. Input: 12 kHz
//! complex, the upper sideband audio at positive frequencies (the frame headers sit at 1425 .. 1575 Hz).

pub mod proto;
pub mod rx;

#[cfg(test)]
mod tests;

use crate::common::{RATE, Rng, add_noise, clean, db, push_text};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::Resampler;
use proto::Kind;

pub const ID: ModeId = ModeId("ardop");
const CHANNEL: &str = "ARDOP";

#[derive(Debug, Clone, Default)]
struct Station {
    call: String,
    locator: String,
    heard_to: String,
    count: u32,
    last: String,
}

pub struct ArdopReceiver {
    rs: Resampler,
    y8: Vec<Complex32>,
    rx: rx::ArdopRx,
    stations: Vec<Station>,
    level: f32,
    decodes: u64,
    last: Option<rx::FrameLog>,
    since_table: usize,
    changed: bool,
}

impl Default for ArdopReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn printable(p: &[u8]) -> String {
    p.iter()
        .map(|&c| match c {
            b'\n' | b'\r' => '\n',
            0x20..=0x7E => c as char,
            _ => '.',
        })
        .collect()
}

impl ArdopReceiver {
    pub fn new() -> ArdopReceiver {
        ArdopReceiver {
            rs: Resampler::with_passband(RATE, rx::FS, 0.95),
            y8: Vec::new(),
            rx: rx::ArdopRx::new(),
            stations: Vec::new(),
            level: -200.0,
            decodes: 0,
            last: None,
            since_table: 0,
            changed: false,
        }
    }

    fn station(&mut self, f: &rx::FrameLog) {
        if f.from.is_empty() {
            return;
        }
        let i = match self.stations.iter().position(|s| s.call == f.from) {
            Some(i) => i,
            None => {
                self.stations.insert(
                    0,
                    Station {
                        call: f.from.clone(),
                        ..Default::default()
                    },
                );
                0
            }
        };
        let mut s = self.stations.remove(i);
        s.count += 1;
        s.last = f.def.name.clone();
        if !f.locator.is_empty() {
            s.locator = f.locator.clone();
        }
        if !f.to.is_empty() {
            s.heard_to = f.to.clone();
        }
        self.stations.insert(0, s);
        self.stations.truncate(50);
        self.changed = true;
    }

    fn frame(&mut self, f: rx::FrameLog, out: &mut RxOutput) {
        let k = f.def.kind;
        let has_body = proto::body_length(f.code).unwrap_or(0) > 0;
        // a frame with a body goes out only when the body passed its check; header-only frames passed the type check
        if has_body && !f.body_ok {
            self.last = Some(f);
            return;
        }
        if f.body_ok {
            self.station(&f);
        }
        let mut summary = format!("{} ({})", f.def.name, k.name());
        if !f.from.is_empty() {
            summary += &format!(" {}", f.from);
        }
        if !f.to.is_empty() {
            summary += &format!(" -> {}", f.to);
        }
        if !f.locator.is_empty() {
            summary += &format!(" {}", f.locator);
        }
        if let Some(q) = f.quality {
            summary += &format!(", quality {q}");
        }
        if !f.payload.is_empty() {
            summary += &format!(": {}", printable(&f.payload));
        }
        let mut d = Decode::new(ID, summary)
            .field("frame", &f.def.name)
            .field("kind", k.name())
            .field("code", format!("0x{:02X}", f.code))
            .field("session", format!("0x{:02X}", f.sid))
            .field("offset_hz", format!("{:+.1}", f.offset_hz))
            .field("tone_snr_db", format!("{:.0}", f.tone_snr_db));
        if f.def.kind == Kind::Data && !f.def.fsk {
            d = d.field("note", format!("{} data: header only", f.def.modulation));
        }
        for (key, v) in [("from", &f.from), ("to", &f.to), ("locator", &f.locator)] {
            if !v.is_empty() {
                d = d.field(key, v);
            }
        }
        if let Some(v) = f.leader_ms {
            d = d.field("leader_ms", v);
        }
        if let Some(v) = f.snr_db {
            d = d.field("reported_snr_db", v);
        }
        if let Some(v) = f.quality {
            d = d.field("quality", v);
        }
        if f.rs_fixed > 0 {
            d = d.field("rs_corrected", f.rs_fixed);
        }
        if !f.payload.is_empty() {
            d = d.field("text", printable(&f.payload));
            let mut t = printable(&f.payload);
            if !t.ends_with('\n') {
                t.push(' ');
            }
            push_text(out, CHANNEL, &t);
        }
        if k == Kind::Id
            && let Some((lat, lon)) = proto::locator_lat_lon(&f.locator)
        {
            d = d.at(lat, lon);
        }
        out.decodes.push(d);
        self.decodes += 1;
        self.last = Some(f);
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "ardop-stations".into(),
            title: "ARDOP stations".into(),
            columns: ["Call", "Locator", "Heard to", "Frames", "Last"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: self
                .stations
                .iter()
                .map(|s| {
                    vec![
                        s.call.clone(),
                        s.locator.clone(),
                        s.heard_to.clone(),
                        s.count.to_string(),
                        s.last.clone(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for ArdopReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| clean(*v)).collect();
        let p = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
        self.level = db(p) as f32;
        self.y8.clear();
        self.rs.process(&x, &mut self.y8);
        for v in self.y8.iter_mut() {
            *v = clean(*v);
        }
        let y8 = std::mem::take(&mut self.y8);
        // one 8 kHz sample at a time is what the receiver sees; frames are taken out after each sample run, which
        // does not depend on the block size because nothing else reads them in between
        self.rx.process(&y8);
        self.y8 = y8;
        for f in std::mem::take(&mut self.rx.frames) {
            self.frame(f, out);
        }
        self.since_table += iq.len();
        if self.changed && self.since_table >= RATE as usize {
            self.since_table = 0;
            self.changed = false;
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.rx.busy(),
            level_db: self.level,
            snr_db: self.last.as_ref().map(|f| f.tone_snr_db as f32),
            text: format!(
                "ARDOP monitor: {} leaders, {} frames, {} bad headers{}",
                self.rx.leaders,
                self.rx.headers_ok,
                self.rx.headers_bad,
                match &self.last {
                    Some(f) => format!(", last {} at {:+.1} Hz", f.def.name, f.offset_hz),
                    None => String::new(),
                }
            ),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        *self = ArdopReceiver::new();
    }
}

/// One frame of the test signal.
#[derive(Debug, Clone)]
pub struct GenFrame {
    pub code: u8,
    pub sid: u8,
    pub body: Vec<u8>,
    pub leader_ms: u32,
    pub gap_sec: f64,
}

fn gf(code: u8, sid: u8, body: Vec<u8>, gap: f64) -> GenFrame {
    GenFrame {
        code,
        sid,
        body,
        leader_ms: 200,
        gap_sec: gap,
    }
}

/// The C++ test frames: ID, connect request, connect acknowledge, ping, ping acknowledge, 4FSK data at 50 and 100
/// baud with ACK / NAK, disconnect, end, and an 8PSK frame header.
pub fn test_frames() -> Vec<GenFrame> {
    use proto::*;
    let data = |c: u8, s: &str| make_data_block(c, s.as_bytes()).unwrap_or_default();
    vec![
        gf(0x30, 0xFF, make_id_frame("LY2ABC", "KO24HL"), 0.5),
        gf(0x32, 0xFF, make_call_frame("LY2ABC", "LY1XYZ"), 0.5),
        gf(0x3A, 0xFF, make_con_ack(160), 0.5),
        gf(0x3E, 0xFF, make_call_frame("LY1XYZ", "LY2ABC"), 0.5),
        gf(0x3D, 0xFF, make_ping_ack(12, 80), 0.5),
        gf(0x48, 0x5A, data(0x48, "CQ CQ DE LY2ABC"), 0.5),
        gf(0xF0, 0x5A, vec![], 0.5),
        gf(0x4C, 0x5A, data(0x4C, "HELLO FROM LY2ABC"), 0.5),
        gf(0xF4, 0x5A, vec![], 0.5),
        gf(
            0x4B,
            0x5A,
            data(0x4B, "ARDOP 4FSK 500 Hz monitor test, 100 baud, odd frame."),
            0.5,
        ),
        gf(0x05, 0x5A, vec![], 0.5),
        gf(0x29, 0x5A, vec![], 0.5),
        gf(0x2C, 0x5A, vec![], 0.5),
        gf(0x44, 0x5A, vec![], 4.2),
    ]
}

#[derive(Clone, Copy)]
struct Sym {
    f1: f64,
    f2: f64,
    sign: f64,
    len: usize,
}

fn render(fr: &GenFrame, rate: f64, ppm: f64) -> Vec<Sym> {
    let scale = rate * (1.0 + ppm * 1e-6);
    let s50 = (0.02 * scale).round() as usize;
    let s100 = (0.01 * scale).round() as usize;
    let ls = (fr.leader_ms / 20).clamp(5, 50) as usize;
    let mut v = Vec::new();
    let mut sign = if ls & 1 == 1 { -1.0 } else { 1.0 };
    for i in 0..ls {
        v.push(Sym {
            f1: 1475.0,
            f2: 1525.0,
            sign: if i == ls - 1 { -sign } else { sign },
            len: s50,
        });
        sign = -sign;
    }
    let bytes = proto::make_frame_bytes(fr.code, fr.sid, &fr.body);
    for j in 0..2 {
        for k in 0..5 {
            let s = if k < 4 {
                (bytes[j] >> (6 - 2 * k)) & 3
            } else {
                proto::type_parity(bytes[0])
            };
            v.push(Sym {
                f1: 1425.0 + 50.0 * s as f64,
                f2: 0.0,
                sign: if (5 * j + k) & 1 == 1 { -1.0 } else { 1.0 },
                len: s50,
            });
        }
    }
    let fsk100 = proto::frame_def(fr.code).is_some_and(|d| d.kind == Kind::Data && d.baud == 100);
    for &b in &bytes[2..] {
        for k in 0..4 {
            let s = ((b >> (6 - 2 * k)) & 3) as f64;
            v.push(Sym {
                f1: if fsk100 {
                    1350.0 + 100.0 * s
                } else {
                    1425.0 + 50.0 * s
                },
                f2: 0.0,
                sign: if k & 1 == 1 { -1.0 } else { 1.0 },
                len: if fsk100 { s100 } else { s50 },
            });
        }
    }
    v
}

/// ARDOP test signal at 12 kHz (the audio at positive frequencies), the frames repeated; SNR of a tone in 2.5 kHz.
pub struct ArdopGen {
    samples: Vec<Complex32>,
    pos: usize,
    sigma: f32,
    noise: Rng,
}

impl ArdopGen {
    pub fn new(
        frames: &[GenFrame],
        snr_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
        seed: u64,
    ) -> ArdopGen {
        let sigma = 0.05f64;
        let amp = (10f64.powf(snr_db / 10.0) * 2.0 * 2500.0 * sigma * sigma / RATE).sqrt();
        let mut v = vec![Complex32::default(); (0.3 * RATE) as usize];
        let tau = 2.0 * std::f64::consts::PI;
        for fr in frames {
            for s in render(fr, RATE, clock_ppm) {
                for n in 0..s.len {
                    let t = n as f64 / RATE;
                    // -j e^{j phi}: the analytic signal of sin()
                    let one = |f: f64| {
                        Complex32::from_polar(1.0, ((tau * f * t) % tau - tau / 4.0) as f32)
                    };
                    let z = if s.f2 > 0.0 {
                        (one(s.f1) + one(s.f2)) * 0.5
                    } else {
                        one(s.f1)
                    };
                    // the tuning error: a carrier that runs on over the whole signal
                    let c = Complex32::from_polar(
                        1.0,
                        ((tau * cfo_hz * v.len() as f64 / RATE) % tau) as f32,
                    );
                    v.push(z * c * (s.sign * amp) as f32);
                }
            }
            v.extend(std::iter::repeat_n(
                Complex32::default(),
                (fr.gap_sec * RATE) as usize,
            ));
        }
        v.extend(std::iter::repeat_n(
            Complex32::default(),
            (2.0 * RATE) as usize,
        ));
        ArdopGen {
            samples: v,
            pos: 0,
            sigma: sigma as f32,
            noise: Rng::new(seed),
        }
    }

    pub fn seconds(&self) -> f64 {
        self.samples.len() as f64 / RATE
    }
}

impl Generator for ArdopGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.samples[self.pos];
            self.pos = (self.pos + 1) % self.samples.len();
        }
        add_noise(out, self.sigma, &mut self.noise);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(ArdopReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(ArdopGen::new(&test_frames(), 20.0, 0.0, 0.0, 1))
}
