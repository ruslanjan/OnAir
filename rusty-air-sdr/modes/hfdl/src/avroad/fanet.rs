// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FANET (Skytraxx, the published protocol.txt of 3s1d/fanet-stm32): LoRa SF7, CR 4/5, sync word 0xF1, 250 kHz at 868.2 MHz in
//! Europe, 500 kHz at 920.8 MHz elsewhere. The LoRa physical layer is the one of the mesh modes (`rusty_air_sdr_mode_mesh::phy`).
//! Receive only.

use super::{Dec, Facts, Sink};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_mesh::phy::{ChanBuf, Channelizer, Demod, Params, RxFrame};

fn s24(p: &[u8]) -> i32 {
    let v = p[0] as i32 | ((p[1] as i32) << 8) | ((p[2] as i32) << 16);
    if v & 0x800000 != 0 { v - (1 << 24) } else { v }
}

/// A parsed FANET frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FanetFrame {
    pub kind: u8,
    pub forward: bool,
    pub manufacturer: u8,
    pub device: u16,
    pub unicast: bool,
    pub has_signature: bool,
    pub dest_manufacturer: u8,
    pub dest_device: u16,
    pub pos: Option<(f64, f64)>,
    pub aircraft_type: u8,
    pub alt_m: i32,
    pub speed_kmh: f32,
    pub climb_ms: f32,
    pub heading_deg: f32,
    pub online: bool,
    /// A name, a message, or a description of the rest.
    pub text: String,
    pub valid: bool,
}

fn printable(a: &[u8]) -> String {
    a.iter()
        .map(|&c| {
            if (32..127).contains(&c) {
                c as char
            } else {
                '.'
            }
        })
        .collect()
}

pub fn fanet_parse(p: &[u8]) -> FanetFrame {
    let mut f = FanetFrame::default();
    let n = p.len();
    if n < 4 {
        return f;
    }
    let ext = p[0] & 0x80 != 0;
    f.forward = p[0] & 0x40 != 0;
    f.kind = p[0] & 0x3F;
    f.manufacturer = p[1];
    f.device = p[2] as u16 | ((p[3] as u16) << 8);
    let mut i = 4;
    if ext {
        if n < 5 {
            return f;
        }
        let e = p[4];
        i = 5;
        f.unicast = e & 0x20 != 0;
        f.has_signature = e & 0x10 != 0;
        if f.unicast {
            if n < i + 3 {
                return f;
            }
            f.dest_manufacturer = p[i];
            f.dest_device = p[i + 1] as u16 | ((p[i + 2] as u16) << 8);
            i += 3;
        }
        if f.has_signature {
            if n < i + 4 {
                return f;
            }
            i += 4;
        }
    }
    let q = &p[i..];
    let m = q.len();
    f.valid = true;
    let pos = |q: &[u8]| (s24(q) as f64 / 93206.0, s24(&q[3..]) as f64 / 46603.0);
    match f.kind {
        0 => f.text = "acknowledge".into(),
        1 => {
            if m < 11 {
                f.valid = false;
            } else {
                f.pos = Some(pos(q));
                let t = q[6] as u16 | ((q[7] as u16) << 8);
                f.online = t >> 15 != 0;
                f.aircraft_type = ((t >> 12) & 7) as u8;
                f.alt_m = (t & 0x7FF) as i32 * if t & 0x800 != 0 { 4 } else { 1 };
                f.speed_kmh = (q[8] & 0x7F) as f32 * 0.5 * if q[8] & 0x80 != 0 { 5.0 } else { 1.0 };
                let mut c = (q[9] & 0x7F) as i32;
                if c & 0x40 != 0 {
                    c -= 0x80;
                }
                f.climb_ms = c as f32 * 0.1 * if q[9] & 0x80 != 0 { 5.0 } else { 1.0 };
                f.heading_deg = q[10] as f32 * 360.0 / 256.0;
                const AC: [&str; 8] = [
                    "other",
                    "paraglider",
                    "hang glider",
                    "balloon",
                    "glider",
                    "powered aircraft",
                    "helicopter",
                    "UAV",
                ];
                f.text = format!(
                    "{}, {} m, {:.1} km/h, climb {:.1} m/s, heading {:.0}",
                    AC[f.aircraft_type as usize], f.alt_m, f.speed_kmh, f.climb_ms, f.heading_deg
                );
            }
        }
        2 => f.text = format!("name: {}", printable(q)),
        3 => {
            f.text = if m > 0 {
                format!("message: {}", printable(&q[1..]))
            } else {
                "message".into()
            }
        }
        4 => {
            if m < 1 {
                f.valid = false;
            } else {
                let h = q[0];
                let mut o = 1;
                if h & 1 != 0 {
                    o += 1;
                }
                let mut s = String::from("service");
                if h & 0x80 != 0 {
                    s += ", internet gateway";
                }
                if m >= o + 6 && (h & 0x7E) != 0 {
                    f.pos = Some(pos(&q[o..]));
                    o += 6;
                }
                if h & 0x40 != 0 && m > o {
                    s += &format!(", {:.1} C", q[o] as i8 as f64 * 0.5);
                    o += 1;
                }
                if h & 0x20 != 0 && m >= o + 3 {
                    let sp =
                        |v: u8| (v & 0x7F) as f32 * 0.2 * if v & 0x80 != 0 { 5.0 } else { 1.0 };
                    s += &format!(
                        ", wind {:.0} deg {:.1} km/h gust {:.1}",
                        q[o] as f64 * 360.0 / 256.0,
                        sp(q[o + 1]),
                        sp(q[o + 2])
                    );
                    o += 3;
                }
                if h & 0x10 != 0 && m > o {
                    s += &format!(", humidity {:.0}%", q[o] as f64 * 0.4);
                    o += 1;
                }
                if h & 0x08 != 0 && m >= o + 2 {
                    s += &format!(
                        ", {:.1} hPa",
                        (q[o] as u32 | ((q[o + 1] as u32) << 8)) as f64 * 0.1 + 430.0
                    );
                }
                f.text = s;
            }
        }
        7 => {
            if m < 7 {
                f.valid = false;
            } else {
                f.pos = Some(pos(q));
                const G: [&str; 16] = [
                    "other",
                    "walking",
                    "vehicle",
                    "bike",
                    "boot",
                    "",
                    "",
                    "",
                    "need a ride",
                    "landed well",
                    "",
                    "",
                    "need technical support",
                    "need medical help",
                    "distress call",
                    "distress call automatically",
                ];
                f.text = format!("on the ground: {}", G[(q[6] >> 4) as usize]);
            }
        }
        9 => f.text = "thermal".into(),
        k => f.text = format!("type {k}, {m} bytes"),
    }
    f
}

/// The LoRa settings of FANET for a bandwidth.
pub fn fanet_params(bw: f64) -> Params {
    Params {
        sf: 7,
        bw_hz: bw,
        cr: 5,
        preamble: 8,
        sync_word: 0xF1,
        more_sync: Vec::new(),
        ldro: false,
        crc: true,
        implicit_len: None,
    }
}

pub struct Fanet {
    fs: f64,
    freq: f64,
    bw: f64,
    ch: Channelizer,
    buf: ChanBuf,
    dm: Demod,
    frames_out: Vec<RxFrame>,
    frames: u64,
}

impl Fanet {
    pub fn new(fs: f64) -> Fanet {
        let bw = 250e3;
        let ch = Channelizer::new(fs, 0.0, bw);
        let dm = Demod::new(fanet_params(bw), ch.out_rate());
        Fanet {
            fs,
            freq: 868.2e6,
            bw,
            ch,
            buf: ChanBuf::default(),
            dm,
            frames_out: Vec::new(),
            frames: 0,
        }
    }
    fn wide(&self) -> bool {
        self.freq > 900e6
    }
    fn build(&mut self) {
        self.bw = if self.wide() { 500e3 } else { 250e3 };
        self.ch = Channelizer::new(self.fs, 0.0, self.bw);
        self.dm = Demod::new(fanet_params(self.bw), self.ch.out_rate());
        self.buf = ChanBuf::default();
    }
}

impl Dec for Fanet {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        self.ch.process(x, &mut self.buf);
        self.frames_out.clear();
        self.dm.process(&self.buf, &mut self.frames_out);
        self.buf.trim(self.dm.oldest_needed());
        if self.dm.busy() {
            s.energy();
        }
        for fr in std::mem::take(&mut self.frames_out) {
            if !fr.crc_ok {
                s.bad();
                continue;
            }
            let f = fanet_parse(&fr.payload);
            if !f.valid {
                s.bad();
                continue;
            }
            self.frames += 1;
            s.good(fr.snr_db as f32, fr.cfo_hz);
            let kind = match f.kind {
                1 => "Tracking",
                7 => "Ground",
                2 => "Name",
                3 => "Message",
                4 => "Service",
                _ => "Other",
            };
            s.row(
                kind,
                &format!("{:02X}:{:04X}", f.manufacturer, f.device),
                &f.text,
                fr.level_db as f32,
                f.pos,
            );
        }
    }
    fn reset(&mut self) {
        self.build();
    }
    fn set_freq(&mut self, hz: f64) {
        let was = self.wide();
        self.freq = hz;
        if was != self.wide() {
            self.build();
        }
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.frames > 0 {
            format!("{} frames", self.frames)
        } else {
            "listening for FANET".into()
        };
        t.fact(
            "channel",
            if self.wide() {
                "920.8 MHz, 500 kHz (Americas, Asia-Pacific)"
            } else {
                "868.2 MHz, 250 kHz (Europe)"
            },
        );
    }
}

/// A tracking frame (for the generator and the tests).
pub fn fanet_track(mfg: u8, dev: u16, lat: f64, lon: f64, alt: u16) -> Vec<u8> {
    let mut p = vec![1, mfg, dev as u8, (dev >> 8) as u8];
    let la = (lat * 93206.0).round() as i32;
    let lo = (lon * 46603.0).round() as i32;
    for i in 0..3 {
        p.push((la >> (8 * i)) as u8);
    }
    for i in 0..3 {
        p.push((lo >> (8 * i)) as u8);
    }
    let t = (alt & 0x7FF) | (1 << 12) | (1 << 15);
    p.extend([t as u8, (t >> 8) as u8, 40, 12, 64]);
    p
}

/// Frames at `freq` Hz from the channel centre.
pub fn fanet_iq(fs: f64, pk: &[Vec<u8>], bw: f64, freq: f64, ppm: f64) -> Vec<Complex32> {
    use rusty_air_sdr_mode_mesh::phy::{TxFrame, encode};
    let mut lp = fanet_params(bw);
    lp.preamble = 12;
    let mut out = vec![Complex32::default(); (fs * (0.05 + 0.06 * pk.len() as f64)) as usize];
    let mut t = 0.02;
    for p in pk {
        let f = TxFrame {
            p: lp.clone(),
            data: encode(&lp, p),
            start_sec: t,
            freq_hz: freq,
            sro_ppm: ppm,
            amp: 1.0,
            phase0: 0.0,
        };
        f.render(&mut out, 0.0, fs);
        t = f.end_sec() + 0.01;
    }
    out
}
