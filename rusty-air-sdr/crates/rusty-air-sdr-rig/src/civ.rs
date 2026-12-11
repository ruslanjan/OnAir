// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Icom CI-V over a serial port (the rig's USB port or a CT-17 bus). RustyAirSDR's
//! own CAT: no Hamlib. A frame is `FE FE <to> <from> <cmd> [sub] [data] FD`;
//! the rig answers `FB` (good) or `FA` (refused). The bus echoes every
//! frame: frames from the controller address are skipped, as are
//! broadcasts (transceive) and frames for other controllers.
//!
//! Frequencies are 5 BCD bytes, the 1 Hz / 10 Hz digits first.

use crate::link::{Link, Port};
use crate::{Mode, Rig};
use rusty_air_sdr_core::{Error, Result};
use std::time::Duration;

pub const PREAMBLE: u8 = 0xFE;
pub const END: u8 = 0xFD;
pub const OK: u8 = 0xFB;
pub const NG: u8 = 0xFA;
pub const CONTROLLER: u8 = 0xE0;

pub mod cmd {
    pub const READ_FREQ: u8 = 0x03;
    pub const READ_MODE: u8 = 0x04;
    pub const SET_FREQ: u8 = 0x05;
    pub const SET_MODE: u8 = 0x06;
    pub const SPLIT: u8 = 0x0F;
    pub const EXT: u8 = 0x1A;
    pub const PTT: u8 = 0x1C;
    /// 0x25: the frequency of a VFO (0 = selected, 1 = unselected); IC-7300 and later.
    pub const VFO_FREQ: u8 = 0x25;
}

/// The CI-V addresses of common rigs (the rig's menu can change them).
pub const ADDRESSES: [(&str, u8); 12] = [
    ("IC-705", 0xA4),
    ("IC-7100", 0x88),
    ("IC-7300", 0x94),
    ("IC-7610", 0x98),
    ("IC-7851", 0x8E),
    ("IC-9700", 0xA2),
    ("IC-905", 0xAC),
    ("IC-7000", 0x70),
    ("IC-718", 0x5E),
    ("IC-746", 0x56),
    ("IC-756PROIII", 0x6E),
    ("IC-R8600", 0x96),
];

/// 5 BCD bytes, low digits first.
pub fn freq_bcd(hz: f64) -> [u8; 5] {
    let mut v = hz.max(0.0).round() as u64;
    let mut b = [0u8; 5];
    for x in &mut b {
        let lo = (v % 10) as u8;
        v /= 10;
        let hi = (v % 10) as u8;
        v /= 10;
        *x = hi << 4 | lo;
    }
    b
}

pub fn bcd_freq(b: &[u8]) -> Option<f64> {
    let mut v = 0u64;
    for x in b.iter().rev() {
        let (hi, lo) = (x >> 4, x & 0xf);
        if hi > 9 || lo > 9 {
            return None;
        }
        v = v * 100 + u64::from(hi) * 10 + u64::from(lo);
    }
    Some(v as f64)
}

/// The CI-V mode byte and data flag for a mode.
pub fn mode_code(m: Mode) -> (u8, bool) {
    let c = match m.voice() {
        Mode::Lsb => 0x00,
        Mode::Usb => 0x01,
        Mode::Am => 0x02,
        Mode::Cw => 0x03,
        Mode::Rtty => 0x04,
        Mode::Fm => 0x05,
        Mode::CwR => 0x07,
        Mode::RttyR => 0x08,
        _ => 0x01,
    };
    (c, m.is_data())
}

pub fn code_mode(c: u8, data: bool) -> Option<Mode> {
    let m = match c {
        0x00 => Mode::Lsb,
        0x01 => Mode::Usb,
        0x02 => Mode::Am,
        0x03 => Mode::Cw,
        0x04 => Mode::Rtty,
        0x05 | 0x06 => Mode::Fm,
        0x07 => Mode::CwR,
        0x08 => Mode::RttyR,
        _ => return None,
    };
    Some(match (m, data) {
        (Mode::Usb, true) => Mode::PktUsb,
        (Mode::Lsb, true) => Mode::PktLsb,
        (Mode::Fm, true) => Mode::PktFm,
        (m, _) => m,
    })
}

/// A frame to `to` from `from`.
pub fn frame(to: u8, from: u8, body: &[u8]) -> Vec<u8> {
    let mut v = vec![PREAMBLE, PREAMBLE, to, from];
    v.extend_from_slice(body);
    v.push(END);
    v
}

/// A frame split into (to, from, body without the end); None when malformed.
pub fn parse_frame(f: &[u8]) -> Option<(u8, u8, &[u8])> {
    let start = f.iter().position(|&b| b != PREAMBLE)?;
    if start < 2 || f.len() < start + 3 || *f.last()? != END {
        return None;
    }
    Some((f[start], f[start + 1], &f[start + 2..f.len() - 1]))
}

pub struct Civ {
    port: Port,
    pub addr: u8,
    pub ctrl: u8,
    name: String,
    /// The data mode command (0x1A 0x06) is known; off after a refusal.
    data_cmd: bool,
}

impl Civ {
    pub fn new(link: Box<dyn Link>, addr: u8, name: String) -> Civ {
        Civ {
            port: Port::new(link, Duration::from_millis(1000)),
            addr,
            ctrl: CONTROLLER,
            name,
            data_cmd: true,
        }
    }

    /// Sends a command and returns the rig's answer body (after cmd byte).
    pub fn transact(&mut self, body: &[u8]) -> Result<Vec<u8>> {
        self.port.drain()?;
        self.port.send(&frame(self.addr, self.ctrl, body))?;
        loop {
            let f = self.port.read_until(&[END])?;
            let Some((to, from, b)) = parse_frame(&f) else {
                continue;
            };
            // the echo of our own frame, broadcasts and other controllers' traffic
            if from != self.addr || to != self.ctrl {
                continue;
            }
            return match b.first() {
                Some(&NG) => Err(Error::Device(format!(
                    "the rig refused the CI-V command {:02X} (not in this mode or rig?)",
                    body[0]
                ))),
                Some(&OK) => Ok(Vec::new()),
                Some(&c) if c == body[0] => Ok(b[1..].to_vec()),
                _ => continue,
            };
        }
    }

    fn set(&mut self, body: &[u8]) -> Result<()> {
        self.transact(body).map(|_| ())
    }
}

impl Rig for Civ {
    fn name(&self) -> String {
        self.name.clone()
    }
    fn freq(&mut self) -> Result<f64> {
        let b = self.transact(&[cmd::READ_FREQ])?;
        bcd_freq(&b[..b.len().min(5)])
            .ok_or_else(|| Error::Format("CI-V: unreadable frequency".into()))
    }
    fn set_freq(&mut self, hz: f64) -> Result<()> {
        let mut b = vec![cmd::SET_FREQ];
        b.extend(freq_bcd(hz));
        self.set(&b)
    }
    fn mode(&mut self) -> Result<Mode> {
        let b = self.transact(&[cmd::READ_MODE])?;
        let c = *b
            .first()
            .ok_or_else(|| Error::Format("CI-V: empty mode".into()))?;
        let data = if self.data_cmd && matches!(c, 0x00 | 0x01 | 0x05) {
            match self.transact(&[cmd::EXT, 0x06]) {
                Ok(d) => d.get(1).is_some_and(|&x| x != 0),
                Err(_) => {
                    self.data_cmd = false;
                    false
                }
            }
        } else {
            false
        };
        code_mode(c, data).ok_or_else(|| Error::Format(format!("CI-V: unknown mode {c:02X}")))
    }
    fn set_mode(&mut self, m: Mode) -> Result<()> {
        let (c, data) = mode_code(m);
        self.set(&[cmd::SET_MODE, c])?;
        if self.data_cmd && matches!(c, 0x00 | 0x01 | 0x05) {
            let r = self.set(&[cmd::EXT, 0x06, u8::from(data), u8::from(data)]);
            if r.is_err() && data {
                return Err(Error::Unsupported(format!(
                    "this rig has no data mode for {m}"
                )));
            }
        }
        Ok(())
    }
    fn ptt(&mut self) -> Result<bool> {
        let b = self.transact(&[cmd::PTT, 0x00])?;
        Ok(b.get(1).is_some_and(|&x| x != 0))
    }
    fn set_ptt(&mut self, on: bool) -> Result<()> {
        self.set(&[cmd::PTT, 0x00, u8::from(on)])
    }
    fn set_split(&mut self, on: bool, tx_hz: f64) -> Result<()> {
        self.set(&[cmd::SPLIT, u8::from(on)])?;
        if on {
            let mut b = vec![cmd::VFO_FREQ, 0x01];
            b.extend(freq_bcd(tx_hz));
            self.set(&b)?;
        }
        Ok(())
    }
    fn split_freq(&mut self) -> Result<f64> {
        let b = self.transact(&[cmd::VFO_FREQ, 0x01])?;
        bcd_freq(b.get(1..6).unwrap_or(&[]))
            .ok_or_else(|| Error::Format("CI-V: unreadable frequency".into()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::fake::FakeSerial;
    use std::sync::{Arc, Mutex};

    #[derive(Default)]
    struct State {
        freq: f64,
        mode: u8,
        data: bool,
        ptt: bool,
        split: bool,
        sub: f64,
    }

    /// An IC-7300 at 0x94 on a bus that echoes, with a transceive broadcast now and then.
    fn fake_7300(st: Arc<Mutex<State>>) -> FakeSerial {
        FakeSerial::new(Box::new(move |w: &[u8]| {
            let mut out = w.to_vec(); // echo
            let Some((to, from, b)) = parse_frame(w) else {
                return out;
            };
            if to != 0x94 {
                return out;
            }
            let mut g = st.lock().unwrap();
            let reply = |body: &[u8]| frame(from, 0x94, body);
            let r = match b {
                [cmd::READ_FREQ] => {
                    let mut v = vec![cmd::READ_FREQ];
                    v.extend(freq_bcd(g.freq));
                    reply(&v)
                }
                [cmd::SET_FREQ, f @ ..] => {
                    g.freq = bcd_freq(f).unwrap();
                    // a transceive broadcast of the new frequency comes first
                    let mut bc = vec![0x00];
                    bc.extend_from_slice(f);
                    out.extend(frame(0x00, 0x94, &bc));
                    reply(&[OK])
                }
                [cmd::READ_MODE] => reply(&[cmd::READ_MODE, g.mode, 1]),
                [cmd::SET_MODE, m] if *m != 0x17 => {
                    g.mode = *m;
                    reply(&[OK])
                }
                [cmd::EXT, 0x06] => reply(&[cmd::EXT, 0x06, u8::from(g.data), 1]),
                [cmd::EXT, 0x06, d, _] => {
                    g.data = *d != 0;
                    reply(&[OK])
                }
                [cmd::PTT, 0x00] => reply(&[cmd::PTT, 0x00, u8::from(g.ptt)]),
                [cmd::PTT, 0x00, v] => {
                    g.ptt = *v != 0;
                    reply(&[OK])
                }
                [cmd::SPLIT, v] => {
                    g.split = *v != 0;
                    reply(&[OK])
                }
                [cmd::VFO_FREQ, 0x01, f @ ..] if !f.is_empty() => {
                    g.sub = bcd_freq(f).unwrap();
                    reply(&[OK])
                }
                [cmd::VFO_FREQ, 0x01] => {
                    let mut v = vec![cmd::VFO_FREQ, 0x01];
                    v.extend(freq_bcd(g.sub));
                    reply(&v)
                }
                _ => reply(&[NG]),
            };
            out.extend(r);
            out
        }))
        .0
    }

    #[test]
    fn bcd_and_frames() {
        assert_eq!(freq_bcd(14_074_000.0), [0x00, 0x40, 0x07, 0x14, 0x00]);
        assert_eq!(
            bcd_freq(&[0x00, 0x40, 0x07, 0x14, 0x00]),
            Some(14_074_000.0)
        );
        assert_eq!(bcd_freq(&[0x0a]), None);
        assert_eq!(freq_bcd(1_296_123_456.0), [0x56, 0x34, 0x12, 0x96, 0x12]);
        let f = frame(0x94, 0xE0, &[0x03]);
        assert_eq!(f, [0xFE, 0xFE, 0x94, 0xE0, 0x03, 0xFD]);
        assert_eq!(parse_frame(&f), Some((0x94, 0xE0, &[0x03][..])));
        assert_eq!(parse_frame(&[0x94, 0xFD]), None);
    }

    #[test]
    fn fake_ic7300() {
        let st = Arc::new(Mutex::new(State {
            freq: 7_074_000.0,
            mode: 1,
            ..State::default()
        }));
        let mut r = Civ::new(Box::new(fake_7300(Arc::clone(&st))), 0x94, "IC-7300".into());
        assert_eq!(r.freq().unwrap(), 7_074_000.0);
        r.set_freq(14_074_000.0).unwrap();
        assert_eq!(st.lock().unwrap().freq, 14_074_000.0);
        assert_eq!(r.freq().unwrap(), 14_074_000.0);
        assert_eq!(r.mode().unwrap(), Mode::Usb);
        r.set_mode(Mode::PktUsb).unwrap();
        assert!(st.lock().unwrap().data);
        assert_eq!(r.mode().unwrap(), Mode::PktUsb);
        r.set_mode(Mode::Cw).unwrap();
        assert_eq!(r.mode().unwrap(), Mode::Cw);
        r.set_ptt(true).unwrap();
        assert!(r.ptt().unwrap());
        r.set_ptt(false).unwrap();
        assert!(!st.lock().unwrap().ptt);
        r.set_split(true, 14_076_000.0).unwrap();
        assert_eq!(r.split_freq().unwrap(), 14_076_000.0);
        // a rig at another address never answers
        let mut other = Civ::new(Box::new(fake_7300(st)), 0x98, "IC-7610".into());
        other.port.timeout = Duration::from_millis(100);
        assert!(other.freq().is_err());
    }
}
