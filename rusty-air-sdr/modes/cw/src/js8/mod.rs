// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! JS8Call: every JS8 signal from dial + 200 Hz to dial + 3.2 kHz, normal (15 s), fast (10 s) and turbo (6 s) at
//! once, and the frames put together into messages. Port of core/src/js8.
//!
//! The 12 kHz input is mixed so dial + 1750 Hz is at 0 Hz and brought to 4 kHz. The C++ cuts the stream at the UTC
//! slot boundaries; here the decoder needs no clock: every few seconds the last window (one transmission plus the
//! step) is searched for every start, so a recording, a test signal or a radio with a wrong clock decode the same.
//! A frame seen in two windows is reported once; frames of one station in consecutive slots make a message.

pub mod decoder;
pub mod proto;
pub mod signal;
pub mod tables;

#[cfg(test)]
mod tests;

use crate::common::{RATE, clean, db, push_text};
use decoder::{FS, WindowDecoder};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rusty_air_sdr_dsp::{FirDecimator, Mixer};
use proto::{FrameType, SPECS};

pub const ID: ModeId = ModeId("js8call");
const STEP_SEC: [f64; 3] = [3.0, 2.0, 1.5];
const KEEP_SEC: f64 = 20.0;

#[derive(Debug, Clone)]
struct Seen {
    mode: usize,
    msg: [u8; 72],
    flags: u8,
    t: f64,
}

#[derive(Debug, Clone)]
struct Open {
    mode: usize,
    hz: f64,
    last_t: f64,
    from: String,
    to: String,
    cmd: String,
    text: String,
    snr: f32,
    frames: u32,
    relay: bool,
}

#[derive(Debug, Clone, Default)]
struct Station {
    call: String,
    grid: String,
    hz: f64,
    snr: f32,
    submode: usize,
    frames: u64,
    last_t: f64,
    last_text: String,
}

pub struct Js8Receiver {
    mix: Mixer,
    dec: FirDecimator<Complex32>,
    tmp: Vec<Complex32>,
    tmp2: Vec<Complex32>,
    buf: Vec<Complex32>,
    buf_start: u64,
    n4: u64,
    next_at: [u64; 3],
    enabled: [bool; 3],
    decs: [WindowDecoder; 3],
    seen: Vec<Seen>,
    open: Vec<Open>,
    stations: Vec<Station>,
    frames_ok: u64,
    /// The lock: decoded frames, held for three 15 s cycles of input.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
    messages: u64,
    last_snr: Option<f32>,
    level: f32,
    acc: f64,
    nacc: u64,
}

impl Default for Js8Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Js8Receiver {
    pub fn new() -> Js8Receiver {
        Js8Receiver {
            mix: Mixer::new(RATE, -decoder::CENTRE_HZ),
            dec: FirDecimator::new(3, 0.8),
            tmp: Vec::new(),
            tmp2: Vec::new(),
            buf: Vec::new(),
            buf_start: 0,
            n4: 0,
            next_at: std::array::from_fn(|m| {
                ((SPECS[m].dur_sec() + STEP_SEC[m] + 0.6) * FS) as u64
            }),
            enabled: [true; 3],
            decs: [
                WindowDecoder::new(0),
                WindowDecoder::new(1),
                WindowDecoder::new(2),
            ],
            seen: Vec::new(),
            open: Vec::new(),
            stations: Vec::new(),
            frames_ok: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(45.0),
            messages: 0,
            last_snr: None,
            level: -200.0,
            acc: 0.0,
            nacc: 0,
        }
    }

    /// Decodes the windows that are complete now (`all`: also the last, shorter one: the end of a recording).
    fn run_windows(&mut self, out: &mut RxOutput, all: bool) {
        for m in 0..3 {
            let win = ((SPECS[m].dur_sec() + STEP_SEC[m] + 0.6) * FS) as u64;
            let step = (STEP_SEC[m] * FS) as u64;
            while self.n4 >= self.next_at[m] || (all && self.next_at[m] < self.n4 + step) {
                let end = self.next_at[m].min(self.n4);
                self.next_at[m] += step;
                if !self.enabled[m] {
                    continue;
                }
                let a = end.saturating_sub(win).max(self.buf_start);
                if end <= a || ((end - a) as f64) < SPECS[m].dur_sec() * FS {
                    continue;
                }
                let mut x = self.buf
                    [(a - self.buf_start) as usize..(end - self.buf_start) as usize]
                    .to_vec();
                let found = self.decs[m].decode(&mut x);
                for f in found {
                    let t = (a + f.s as u64) as f64 / FS;
                    self.frame(m, f, t, out);
                }
                if all && end == self.n4 {
                    break;
                }
            }
        }
        // messages that did not go on are over
        let now = self.n4 as f64 / FS;
        let mut i = 0;
        while i < self.open.len() {
            let o = &self.open[i];
            if now - o.last_t > 2.0 * SPECS[o.mode].period + SPECS[o.mode].dur_sec() {
                let o = self.open.remove(i);
                self.message(o, false, out);
            } else {
                i += 1;
            }
        }
    }

    fn frame(&mut self, m: usize, f: decoder::Found, t: f64, out: &mut RxOutput) {
        if self
            .seen
            .iter()
            .any(|s| s.mode == m && s.msg == f.msg72 && s.flags == f.flags && (s.t - t).abs() < 1.0)
        {
            return;
        }
        self.seen.push(Seen {
            mode: m,
            msg: f.msg72,
            flags: f.flags,
            t,
        });
        if self.seen.len() > 400 {
            self.seen.drain(..100);
        }
        self.frames_ok += 1;
        self.last_snr = Some(f.snr);
        let fr = proto::unpack_frame(&f.msg72, f.flags);
        let text = fr.display();
        push_text(
            out,
            "JS8",
            &format!(
                "{} {:4.0} Hz {:+3.0} dB {}  {}\n",
                SPECS[m].name.chars().next().unwrap_or('?'),
                f.hz,
                f.snr,
                proto::bits_to_chars(&f.msg72),
                text
            ),
        );
        // the station list
        if !fr.from.is_empty() && !fr.from.starts_with('@') && !fr.from.starts_with('<') {
            let st = match self.stations.iter_mut().position(|s| s.call == fr.from) {
                Some(i) => &mut self.stations[i],
                None => {
                    self.stations.push(Station {
                        call: fr.from.clone(),
                        ..Station::default()
                    });
                    if self.stations.len() > 200 {
                        self.stations.remove(0);
                    }
                    self.stations.last_mut().expect("just pushed")
                }
            };
            st.hz = f.hz;
            st.snr = f.snr;
            st.submode = m;
            st.frames += 1;
            st.last_t = t;
            st.last_text = text.clone();
            if !fr.grid.is_empty() {
                st.grid = fr.grid.clone();
            }
        }
        // the frames of one transmission at one frequency in consecutive slots make a message
        let p = SPECS[m].period;
        let tol = 2.0 * SPECS[m].baud();
        let first = f.flags & proto::FIRST != 0 || fr.kind == Some(FrameType::Heartbeat);
        let idx = self.open.iter().position(|o| {
            o.mode == m && (o.hz - f.hz).abs() < tol && ((t - o.last_t) - p).abs() < 1.5
        });
        let idx = match (first, idx) {
            (false, Some(i)) => {
                let o = &mut self.open[i];
                o.text.push_str(&text);
                o.frames += 1;
                o.last_t = t;
                o.hz = f.hz;
                i
            }
            _ => {
                // a new message: whatever was open at this frequency is over
                let mut j = 0;
                while j < self.open.len() {
                    if self.open[j].mode == m && (self.open[j].hz - f.hz).abs() < tol {
                        let o = self.open.remove(j);
                        self.message(o, false, out);
                    } else {
                        j += 1;
                    }
                }
                self.open.push(Open {
                    mode: m,
                    hz: f.hz,
                    last_t: t,
                    from: fr.from.clone(),
                    to: fr.to.clone(),
                    cmd: fr.cmd.clone(),
                    text: if first { text } else { format!("... {text}") },
                    snr: f.snr,
                    frames: 1,
                    relay: fr.kind == Some(FrameType::Directed) && fr.cmd_code == Some(5),
                });
                self.open.len() - 1
            }
        };
        if f.flags & proto::LAST != 0 || fr.kind == Some(FrameType::Heartbeat) {
            let o = self.open.remove(idx);
            self.message(o, true, out);
        }
    }

    fn message(&mut self, o: Open, complete: bool, out: &mut RxOutput) {
        self.messages += 1;
        let mut d = Decode::new(
            ID,
            format!("{}{}", o.text, if complete { "" } else { " (incomplete)" }),
        )
        .field("submode", SPECS[o.mode].name)
        .field("audio_hz", format!("{:.0}", o.hz))
        .field("snr_db", format!("{:.0}", o.snr))
        .field("frames", o.frames)
        .field("complete", complete);
        if !o.from.is_empty() {
            d = d.field("from", &o.from);
        }
        if !o.to.is_empty() {
            d = d.field("to", &o.to);
        }
        if !o.cmd.trim().is_empty() {
            d = d.field("command", o.cmd.trim());
        }
        if o.relay
            && let Some(gt) = o.text.find('>')
        {
            let rest = &o.text[gt + 1..];
            d = d.field("relay_to", rest.split(' ').next().unwrap_or(""));
        }
        if let Some(st) = self
            .stations
            .iter()
            .find(|s| s.call == o.from && !s.grid.is_empty())
        {
            d = d.field("grid", &st.grid);
            if let Some((la, lo)) = proto::grid_to_lat_lon(&st.grid) {
                d = d.at(la, lo);
            }
        }
        out.decodes.push(d);
    }

    fn table(&self) -> TableOut {
        let mut st: Vec<&Station> = self.stations.iter().collect();
        st.sort_by(|a, b| b.last_t.total_cmp(&a.last_t));
        TableOut {
            key: "js8-stations".into(),
            title: "JS8 stations".into(),
            columns: [
                "Call", "Grid", "Audio Hz", "SNR dB", "Submode", "Frames", "Last",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: st
                .into_iter()
                .map(|s| {
                    vec![
                        s.call.clone(),
                        s.grid.clone(),
                        format!("{:.0}", s.hz),
                        format!("{:.0}", s.snr),
                        SPECS[s.submode].name.into(),
                        s.frames.to_string(),
                        s.last_text.clone(),
                    ]
                })
                .collect(),
        }
    }

    /// Decodes what is left (the end of a recording).
    pub fn flush(&mut self, out: &mut RxOutput) {
        self.run_windows(out, true);
        for o in std::mem::take(&mut self.open) {
            self.message(o, false, out);
        }
    }
}

impl Receiver for Js8Receiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.lock_hold.count(self.frames_ok, iq.len() as f64 / RATE);
        self.tmp.clear();
        for v in iq {
            let v = clean(*v);
            self.acc += v.norm_sqr() as f64;
            self.tmp.push(v);
        }
        self.nacc += iq.len() as u64;
        self.mix.process_in_place(&mut self.tmp);
        self.dec.process(&self.tmp, &mut self.tmp2);
        let before = self.frames_ok;
        self.buf.extend_from_slice(&self.tmp2);
        self.n4 += self.tmp2.len() as u64;
        self.run_windows(out, false);
        let keep = (KEEP_SEC * FS) as usize;
        if self.buf.len() > 2 * keep {
            let drop = self.buf.len() - keep;
            self.buf.drain(..drop);
            self.buf_start += drop as u64;
        }
        if self.frames_ok != before || (self.nacc as f64) > RATE * 5.0 {
            if self.nacc > 0 {
                self.level = db(self.acc / self.nacc as f64) as f32;
            }
            self.acc = 0.0;
            self.nacc = 0;
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: self.level,
            snr_db: self.last_snr,
            text: format!(
                "{} frames, {} messages, {} stations",
                self.frames_ok,
                self.messages,
                self.stations.len()
            ),
            decodes: self.messages,
        }
    }
    fn reset(&mut self) {
        let en = self.enabled;
        *self = Js8Receiver::new();
        self.enabled = en;
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool("normal", "Normal (15 s)", self.enabled[0]),
            Param::bool("fast", "Fast (10 s)", self.enabled[1]),
            Param::bool("turbo", "Turbo (6 s)", self.enabled[2]),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let i = match key {
            "normal" => 0,
            "fast" => 1,
            "turbo" => 2,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        };
        rusty_air_sdr_core::ParamKind::Bool.check(value)?;
        self.enabled[i] = value == "true";
        Ok(())
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(Js8Receiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::Js8Gen::new(RATE, signal::test_stations(), 0.02, 1))
}
