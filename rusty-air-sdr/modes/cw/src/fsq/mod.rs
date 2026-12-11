// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! FSQ (Fast Simple QSO): 33-tone incremental keying, speeds 1.5 to 6 baud found automatically, directed messages
//! "SENDER:crc ADDRESSEE?text" with the sender's CRC-8. Port of core/src/fsq (kbd33, kbd33_station, fsq_rx, fsq_gen).
//! Input: 12 kHz complex, the upper sideband audio at positive frequencies (100 .. 3900 Hz searched).

pub mod kbd33;

#[cfg(test)]
mod tests;

use crate::common::{RATE, Rng, add_noise, clean, db, keep_tail, push_text, sigma_for};
use kbd33::{CHUNK, Rx};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use rusty_air_sdr_dsp::Resampler;

pub const ID: ModeId = ModeId("fsq");
const CHANNEL: &str = "FSQ";

const TRIGGERS: &str = " !#$%&'()*+,-.;<=>?@[\\]^_{|}~";

/// What an FSQ command character asks for.
pub fn trigger_meaning(c: char) -> &'static str {
    match c {
        ' ' => "text",
        '?' => "asks for the signal report",
        '*' => "asks for an acknowledgement",
        '+' => "asks for a file",
        ';' => "relay this message",
        '!' => "repeat now",
        '~' => "repeat in 15 s",
        '#' => "store this text",
        '$' => "asks for the heard list",
        '@' => "asks for the location",
        '&' => "asks for the message of the day",
        '^' => "asks for the software version",
        '%' => "picture follows",
        '|' => "alert",
        '>' => "speed up",
        '<' => "speed down",
        '[' => "relayed message",
        _ => "",
    }
}

/// A line of FSQ text taken apart.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FsqMsg {
    pub from: String,
    pub crc_ok: bool,
    pub to: String,
    pub trigger: char,
    pub text: String,
}

fn is_call(w: &str) -> bool {
    (3..=20).contains(&w.len()) && crate::cw::morse::is_callsign(&w.to_ascii_uppercase())
}

/// "LY2ABC:5f LY2XYZ? how are you" -> from LY2ABC (CRC checked), to LY2XYZ, trigger '?'.
pub fn parse_line(line: &str) -> FsqMsg {
    let mut m = FsqMsg {
        trigger: ' ',
        ..Default::default()
    };
    let mut body = line.trim_start_matches(' ').to_string();
    if let Some(colon) = body.find(':') {
        let call = &body[..colon];
        if (3..=20).contains(&colon)
            && call.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'/')
            && is_call(call)
        {
            m.from = call.to_ascii_uppercase();
            let rest = &body[colon + 1..];
            let rb = rest.as_bytes();
            let mut rest = rest.to_string();
            if rb.len() >= 2 && rb[0].is_ascii_hexdigit() && rb[1].is_ascii_hexdigit() {
                let h = rest[..2].to_ascii_lowercase();
                m.crc_ok = h == kbd33::crc8hex(call) || h == kbd33::crc8hex(&m.from);
                rest = rest[2..].to_string();
            }
            body = rest;
        }
    }
    let body = body.trim_start_matches(' ');
    let e = body
        .find(|c: char| c == ' ' || TRIGGERS.contains(c))
        .unwrap_or(body.len());
    let w = &body[..e];
    let lw = w.to_ascii_lowercase();
    if !w.is_empty() && (lw == "allcall" || lw == "cqcqcq" || is_call(w)) {
        m.to = if lw == "allcall" || lw == "cqcqcq" {
            lw
        } else {
            w.to_ascii_uppercase()
        };
        let next = body[e..].chars().next();
        m.trigger = next.filter(|c| TRIGGERS.contains(*c)).unwrap_or(' ');
        m.text = body[e..].chars().skip(1).collect();
    } else {
        m.text = body.to_string();
    }
    m.text = m.text.trim_matches(' ').to_string();
    m
}

pub struct FsqReceiver {
    rs: Resampler,
    y8: Vec<Complex32>,
    buf: Vec<Complex32>,
    rx: Rx,
    cur: String,
    last_ch: i32,
    chars: u64,
    level: f32,
    decodes: u64,
    calls: Vec<String>,
    text: String,
}

impl Default for FsqReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl FsqReceiver {
    pub fn new() -> FsqReceiver {
        FsqReceiver {
            rs: Resampler::with_passband(RATE, kbd33::FS, 0.95),
            y8: Vec::new(),
            buf: Vec::with_capacity(CHUNK),
            rx: Rx::new(),
            cur: String::new(),
            last_ch: 0,
            chars: 0,
            level: -200.0,
            decodes: 0,
            calls: Vec::new(),
            text: String::new(),
        }
    }

    fn close_line(&mut self, out: &mut RxOutput) {
        let line = std::mem::take(&mut self.cur);
        if line.trim().is_empty() {
            return;
        }
        let m = parse_line(&line);
        // the sender's CRC is the only check FSQ has: a line goes out as a message only with a good one
        if m.from.is_empty() || !m.crc_ok {
            return;
        }
        let summary = if m.to.is_empty() {
            format!("{}: {}", m.from, m.text)
        } else {
            format!(
                "{} -> {}{} {}",
                m.from,
                m.to,
                if m.trigger == ' ' { ' ' } else { m.trigger },
                m.text
            )
        };
        let mut d = Decode::new(ID, summary.trim_end().to_string())
            .field("from", &m.from)
            .field("text", &m.text)
            .field("speed", kbd33::SPEED_NAMES[self.rx.speed.max(0) as usize]);
        if !m.to.is_empty() {
            d = d
                .field("to", &m.to)
                .field("command", trigger_meaning(m.trigger));
        }
        for c in [&m.from, &m.to] {
            if !c.is_empty() && c != "allcall" && c != "cqcqcq" && !self.calls.contains(c) {
                self.calls.push(c.clone());
                if self.calls.len() > 50 {
                    self.calls.remove(0);
                }
            }
        }
        out.decodes.push(d);
        self.decodes += 1;
    }

    fn put_char(&mut self, ch: i32, out: &mut RxOutput) {
        self.chars += 1;
        if ch == 10 && self.last_ch == 13 {
            self.last_ch = ch;
            return;
        }
        self.last_ch = ch;
        if ch == 13 || ch == 10 || ch == 8 {
            self.close_line(out);
            if !self.text.is_empty() && !self.text.ends_with('\n') {
                self.text.push('\n');
                push_text(out, CHANNEL, "\n");
            }
            return;
        }
        let ch = if ch == 9 { 32 } else { ch };
        let u = match ch {
            32..=126 => (ch as u8 as char).to_string(),
            163 | 176 | 177 | 215 | 247 => char::from_u32(ch as u32)
                .map(|c| c.to_string())
                .unwrap_or_default(),
            _ => return,
        };
        self.cur.push_str(&u);
        keep_tail(&mut self.cur, 2000);
        self.text.push_str(&u);
        keep_tail(&mut self.text, 4000);
        push_text(out, CHANNEL, &u);
    }
}

impl Receiver for FsqReceiver {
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
        let y8 = std::mem::take(&mut self.y8);
        for v in &y8 {
            self.buf.push(clean(*v));
            if self.buf.len() == CHUNK {
                self.rx.process(&self.buf);
                self.buf.clear();
                for (c, _) in std::mem::take(&mut self.rx.chars) {
                    self.put_char(c, out);
                }
            }
        }
        self.y8 = y8;
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.rx.locked,
            level_db: self.level,
            snr_db: self.rx.locked.then_some(self.rx.snr.max(-5.0) as f32),
            text: if self.rx.locked {
                format!(
                    "FSQ {} baud: tones from {:.0} Hz, AFC {:+.1} Hz, quality {:.2}, {} chars{}",
                    kbd33::SPEED_NAMES[self.rx.speed.max(0) as usize],
                    self.rx.grid_hz(),
                    self.rx.afc,
                    self.rx.ema_pf,
                    self.chars,
                    if self.calls.is_empty() {
                        String::new()
                    } else {
                        format!(", calls {}", self.calls.join(" "))
                    }
                )
            } else {
                "searching for FSQ".into()
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        let req = self.rx.speed_req;
        *self = FsqReceiver::new();
        self.rx.speed_req = req;
    }
    fn params(&self) -> Vec<Param> {
        let mut names = vec!["auto"];
        names.extend(kbd33::SPEED_NAMES);
        let cur = if self.rx.speed_req < 0 {
            "auto"
        } else {
            kbd33::SPEED_NAMES[self.rx.speed_req as usize]
        };
        vec![Param::choice("speed", "Speed (baud)", cur, &names)]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        self.rx.speed_req = kbd33::SPEED_NAMES
            .iter()
            .position(|s| *s == value)
            .map(|i| i as i32)
            .unwrap_or(-1);
        Ok(())
    }
}

/// An FSQ frame as the programs send it: " \nCALL:crc" + body, then a backspace for a directed one.
pub fn frame(call: &str, body: &str, directed: bool) -> String {
    format!(
        " \n{call}:{}{body}{}",
        kbd33::crc8hex(call),
        if directed { "  \u{8}  " } else { "\n " }
    )
}

/// FSQ test signal at 12 kHz: tones centred at `centre` Hz, the text repeated with a pause.
pub struct FsqGen {
    pub tones: Vec<i32>,
    pub speed: usize,
    pub centre: f64,
    pub start_sec: f64,
    pub pause_sec: f64,
    pub clock_ppm: f64,
    pub drift_hz_min: f64,
    amp: f64,
    sigma: f32,
    noise: Rng,
    n: u64,
    ph: f64,
    env: f64,
}

impl FsqGen {
    /// SNR in the 290 Hz band of the 33 tones.
    pub fn new(text: &str, speed: usize, centre: f64, snr_db: f64, seed: u64) -> FsqGen {
        let amp = 0.1;
        FsqGen {
            tones: kbd33::tone_sequence(text, 0, 2),
            speed,
            centre,
            start_sec: 1.0,
            pause_sec: 2.0,
            clock_ppm: 0.0,
            drift_hz_min: 0.0,
            amp,
            sigma: sigma_for(amp * amp, snr_db, kbd33::band_hz(), RATE),
            noise: Rng::new(seed),
            n: 0,
            ph: 0.0,
            env: 0.0,
        }
    }

    fn sample(&mut self) -> Complex32 {
        let t = self.n as f64 / RATE;
        self.n += 1;
        let ts = kbd33::sym_sec(self.speed) * (1.0 + self.clock_ppm * 1e-6);
        let period = self.tones.len() as f64 * ts + self.pause_sec;
        let (active, tone) = if t < self.start_sec {
            (false, 0)
        } else {
            let k = (((t - self.start_sec) % period) / ts) as usize;
            if k < self.tones.len() {
                (true, self.tones[k])
            } else {
                (false, 0)
            }
        };
        let f = self.centre + (tone - 16) as f64 * kbd33::SPACING + self.drift_hz_min * t / 60.0;
        self.ph = (self.ph + 2.0 * std::f64::consts::PI * f / RATE) % (2.0 * std::f64::consts::PI);
        let ramp = 60.0;
        self.env = if active {
            (self.env + 1.0 / ramp).min(1.0)
        } else {
            (self.env - 1.0 / ramp).max(0.0)
        };
        let g = self.amp * (0.5 - 0.5 * (std::f64::consts::PI * self.env).cos());
        Complex32::new((g * self.ph.cos()) as f32, (g * self.ph.sin()) as f32)
    }
}

impl Generator for FsqGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.sample();
        }
        add_noise(out, self.sigma, &mut self.noise);
    }
}

/// The C++ test station: LY2ABC asking LY2XYZ for a report at 3 baud, 1500 Hz, 8 dB in the band.
pub fn test_text() -> String {
    frame("LY2ABC", "LY2XYZ? snr please", true)
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(FsqReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(FsqGen::new(&test_text(), 2, 1500.0, 8.0, 1))
}
