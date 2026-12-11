// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Kenwood-style text CAT: commands end with `;`, a read is the command with
//! no parameter (`FA;` -> `FA00014074000;`), a set sends nothing back, `?;`
//! is an error. Kenwood (TS-480/590/890/990), Elecraft (K3, KX2, KX3, K4),
//! QRP Labs (QDX, QMX), Xiegu and the newer Yaesu rigs (FT-991, FT-710,
//! FTDX10/101; 9-digit frequency, other mode codes) speak it.
//!
//! A set is checked by reading the value back, as the C++ RigKeeper does.

use crate::link::{Link, Port};
use crate::{Mode, Rig};
use rusty_air_sdr_core::{Error, Result};
use std::time::Duration;

/// Which variant of the protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dialect {
    /// Kenwood, Elecraft, QRP Labs, Xiegu: FA 11 digits, MDn, DA for data.
    Kenwood,
    /// Elecraft K3/K4/KX: as Kenwood, data mode with MD6 + DT0.
    Elecraft,
    /// Yaesu FT-991 / FT-710 / FTDX10 / FTDX101: FA 9 digits, MD0x.
    Yaesu,
}

impl Dialect {
    pub fn parse(s: &str) -> Option<Dialect> {
        match s.to_ascii_lowercase().as_str() {
            "kenwood" | "ts" | "qdx" | "xiegu" => Some(Dialect::Kenwood),
            "elecraft" | "k3" | "k4" | "kx" => Some(Dialect::Elecraft),
            "yaesu" | "ft" => Some(Dialect::Yaesu),
            _ => None,
        }
    }
}

/// The mode command (without ";") for a dialect.
pub fn mode_cmd(d: Dialect, m: Mode) -> String {
    match d {
        Dialect::Yaesu => {
            let c = match m {
                Mode::Lsb => '1',
                Mode::Usb => '2',
                Mode::Cw => '3',
                Mode::Fm => '4',
                Mode::Am => '5',
                Mode::Rtty => '6',
                Mode::CwR => '7',
                Mode::PktLsb => '8',
                Mode::RttyR => '9',
                Mode::PktFm => 'A',
                Mode::PktUsb => 'C',
            };
            format!("MD0{c}")
        }
        _ => {
            let c = match m.voice() {
                Mode::Lsb => 1,
                Mode::Usb => 2,
                Mode::Cw => 3,
                Mode::Fm => 4,
                Mode::Am => 5,
                Mode::Rtty => 6,
                Mode::CwR => 7,
                Mode::RttyR => 9,
                _ => 2,
            };
            if d == Dialect::Elecraft && m.is_data() {
                "MD6".into()
            } else {
                format!("MD{c}")
            }
        }
    }
}

/// The mode of a mode answer ("MD2", "MD0C"); `data`: the data flag (DA1 / DT).
pub fn parse_mode(d: Dialect, s: &str, data: bool) -> Option<Mode> {
    let v = s.strip_prefix("MD")?;
    if d == Dialect::Yaesu {
        return Some(match v.strip_prefix('0').unwrap_or(v) {
            "1" => Mode::Lsb,
            "2" => Mode::Usb,
            "3" => Mode::Cw,
            "4" | "B" => Mode::Fm,
            "5" | "D" => Mode::Am,
            "6" => Mode::Rtty,
            "7" => Mode::CwR,
            "8" => Mode::PktLsb,
            "9" => Mode::RttyR,
            "A" => Mode::PktFm,
            "C" => Mode::PktUsb,
            _ => return None,
        });
    }
    let m = match v {
        "1" => Mode::Lsb,
        "2" => Mode::Usb,
        "3" => Mode::Cw,
        "4" => Mode::Fm,
        "5" => Mode::Am,
        "6" if d == Dialect::Elecraft => {
            return Some(if data { Mode::PktLsb } else { Mode::PktUsb });
        }
        "6" => Mode::Rtty,
        "7" => Mode::CwR,
        "9" => Mode::RttyR,
        _ => return None,
    };
    Some(match (m, data) {
        (Mode::Usb, true) => Mode::PktUsb,
        (Mode::Lsb, true) => Mode::PktLsb,
        (Mode::Fm, true) => Mode::PktFm,
        (m, _) => m,
    })
}

pub struct Kenwood {
    port: Port,
    pub dialect: Dialect,
    name: String,
}

impl Kenwood {
    pub fn new(link: Box<dyn Link>, dialect: Dialect, name: String) -> Kenwood {
        Kenwood {
            port: Port::new(link, Duration::from_millis(1000)),
            dialect,
            name,
        }
    }

    /// Sends a read and returns the answer that starts with `prefix` (without ";").
    pub fn read(&mut self, cmd: &str, prefix: &str) -> Result<String> {
        self.port.drain()?;
        self.port.send(format!("{cmd};").as_bytes())?;
        loop {
            let b = self.port.read_until(b";")?;
            let s = String::from_utf8_lossy(&b[..b.len() - 1]).trim().to_owned();
            if s == "?" {
                return Err(Error::Device(format!("the rig refused \"{cmd};\"")));
            }
            if s.starts_with(prefix) {
                return Ok(s);
            }
            // auto-information (AI) lines and other replies are skipped
        }
    }

    pub fn write(&mut self, cmd: &str) -> Result<()> {
        self.port.send(format!("{cmd};").as_bytes())
    }

    fn digits(&self) -> usize {
        if self.dialect == Dialect::Yaesu {
            9
        } else {
            11
        }
    }

    fn vfo_freq(&mut self, vfo: &str) -> Result<f64> {
        let s = self.read(vfo, vfo)?;
        s[2..]
            .parse::<f64>()
            .map_err(|_| Error::Format(format!("CAT: unreadable frequency \"{s}\"")))
    }

    fn set_vfo_freq(&mut self, vfo: &str, hz: f64) -> Result<()> {
        self.write(&format!(
            "{vfo}{:0w$}",
            hz.max(0.0).round() as u64,
            w = self.digits()
        ))?;
        let back = self.vfo_freq(vfo)?;
        if (back - hz).abs() > 1.0 {
            return Err(Error::Device(format!(
                "the rig is at {back:.0} Hz, not at {hz:.0} Hz (out of its range?)"
            )));
        }
        Ok(())
    }

    fn data_flag(&mut self) -> bool {
        match self.dialect {
            Dialect::Kenwood => self.read("DA", "DA").is_ok_and(|s| s.ends_with('1')),
            // DT0 = DATA A (USB-like); the K3 shows the sideband with a reversed flag in MD6
            Dialect::Elecraft => false,
            Dialect::Yaesu => false,
        }
    }
}

impl Rig for Kenwood {
    fn name(&self) -> String {
        self.name.clone()
    }
    fn freq(&mut self) -> Result<f64> {
        self.vfo_freq("FA")
    }
    fn set_freq(&mut self, hz: f64) -> Result<()> {
        self.set_vfo_freq("FA", hz)
    }
    fn mode(&mut self) -> Result<Mode> {
        let prefix = if self.dialect == Dialect::Yaesu {
            "MD0"
        } else {
            "MD"
        };
        let s = self.read(prefix, "MD")?;
        let data = self.data_flag();
        parse_mode(self.dialect, &s, data)
            .ok_or_else(|| Error::Format(format!("CAT: unknown mode \"{s}\"")))
    }
    fn set_mode(&mut self, m: Mode) -> Result<()> {
        self.write(&mode_cmd(self.dialect, m))?;
        match self.dialect {
            Dialect::Kenwood if matches!(m.voice(), Mode::Usb | Mode::Lsb | Mode::Fm) => {
                self.write(&format!("DA{}", u8::from(m.is_data())))?
            }
            Dialect::Elecraft if m.is_data() => self.write("DT0")?,
            _ => {}
        }
        let back = self.mode()?;
        if back != m && back.voice() != m.voice() {
            return Err(Error::Device(format!("the rig is in {back}, not in {m}")));
        }
        Ok(())
    }
    fn ptt(&mut self) -> Result<bool> {
        if self.dialect == Dialect::Yaesu {
            let s = self.read("TX", "TX")?;
            return Ok(!s.ends_with('0'));
        }
        // the IF answer carries TX/RX at character 28 (0-based, after "IF")
        let s = self.read("IF", "IF")?;
        Ok(s.as_bytes().get(28).is_some_and(|&c| c == b'1'))
    }
    fn set_ptt(&mut self, on: bool) -> Result<()> {
        if self.dialect == Dialect::Yaesu {
            self.write(if on { "TX1" } else { "TX0" })
        } else {
            self.write(if on { "TX" } else { "RX" })
        }
    }
    fn set_split(&mut self, on: bool, tx_hz: f64) -> Result<()> {
        if self.dialect == Dialect::Yaesu {
            self.write(if on { "ST1" } else { "ST0" })?;
        } else {
            // receive on VFO A, transmit on VFO B
            self.write("FR0")?;
            self.write(if on { "FT1" } else { "FT0" })?;
        }
        if on {
            self.set_vfo_freq("FB", tx_hz)?;
        }
        Ok(())
    }
    fn split_freq(&mut self) -> Result<f64> {
        self.vfo_freq("FB")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::fake::FakeSerial;
    use std::sync::{Arc, Mutex};

    struct State {
        fa: u64,
        fb: u64,
        md: String,
        da: bool,
        tx: bool,
    }

    /// A TS-590 (or a Yaesu with `yaesu`): answers reads, keeps sets, ignores AI.
    fn fake_rig(st: Arc<Mutex<State>>, yaesu: bool) -> FakeSerial {
        let mut acc = Vec::new();
        FakeSerial::new(Box::new(move |w: &[u8]| {
            acc.extend_from_slice(w);
            let mut out = Vec::new();
            while let Some(i) = acc.iter().position(|&c| c == b';') {
                let c = String::from_utf8_lossy(&acc[..i]).to_string();
                acc.drain(..=i);
                let mut g = st.lock().unwrap();
                let digits = if yaesu { 9 } else { 11 };
                let r = match c.as_str() {
                    "FA" => format!("FA{:0digits$};", g.fa),
                    "FB" => format!("FB{:0digits$};", g.fb),
                    "MD" | "MD0" => {
                        // an auto-information line first
                        format!("FA{:0digits$};{};", g.fa, g.md)
                    }
                    "DA" => format!("DA{};", u8::from(g.da)),
                    "IF" => format!("IF{:011}     +000000000{}0000000;", g.fa, u8::from(g.tx)),
                    "TX" if yaesu => format!("TX{};", u8::from(g.tx)),
                    "TX" | "TX1" => {
                        g.tx = true;
                        String::new()
                    }
                    "RX" | "TX0" => {
                        g.tx = false;
                        String::new()
                    }
                    s if s.starts_with("FA") && s.len() == 2 + digits => {
                        let v: u64 = s[2..].parse().unwrap();
                        if v < 60_000_000 {
                            g.fa = v;
                        }
                        String::new()
                    }
                    s if s.starts_with("FB") && s.len() == 2 + digits => {
                        g.fb = s[2..].parse().unwrap();
                        String::new()
                    }
                    s if s.starts_with("MD") && s.len() > 2 => {
                        g.md = s.to_owned();
                        String::new()
                    }
                    s if s.starts_with("DA") => {
                        g.da = s.ends_with('1');
                        String::new()
                    }
                    "FR0" | "FT1" | "FT0" | "ST1" | "ST0" => String::new(),
                    _ => "?;".into(),
                };
                out.extend(r.into_bytes());
            }
            out
        }))
        .0
    }

    #[test]
    fn fake_ts590() {
        let st = Arc::new(Mutex::new(State {
            fa: 7_074_000,
            fb: 0,
            md: "MD2".into(),
            da: false,
            tx: false,
        }));
        let mut r = Kenwood::new(
            Box::new(fake_rig(Arc::clone(&st), false)),
            Dialect::Kenwood,
            "TS-590".into(),
        );
        assert_eq!(r.freq().unwrap(), 7_074_000.0);
        r.set_freq(14_074_000.0).unwrap();
        assert_eq!(st.lock().unwrap().fa, 14_074_000);
        // out of range: the read-back says so
        assert!(r.set_freq(144e6).is_err());
        assert_eq!(r.mode().unwrap(), Mode::Usb);
        r.set_mode(Mode::PktUsb).unwrap();
        assert!(st.lock().unwrap().da);
        assert_eq!(r.mode().unwrap(), Mode::PktUsb);
        r.set_mode(Mode::Lsb).unwrap();
        assert_eq!(r.mode().unwrap(), Mode::Lsb);
        r.set_ptt(true).unwrap();
        assert!(r.ptt().unwrap());
        r.set_ptt(false).unwrap();
        assert!(!r.ptt().unwrap());
        r.set_split(true, 14_076_000.0).unwrap();
        assert_eq!(r.split_freq().unwrap(), 14_076_000.0);
        assert!(r.read("ZZ", "ZZ").is_err());
    }

    #[test]
    fn fake_yaesu() {
        let st = Arc::new(Mutex::new(State {
            fa: 7_074_000,
            fb: 0,
            md: "MD02".into(),
            da: false,
            tx: false,
        }));
        let mut r = Kenwood::new(
            Box::new(fake_rig(Arc::clone(&st), true)),
            Dialect::Yaesu,
            "FT-991".into(),
        );
        r.set_freq(14_074_000.0).unwrap();
        assert_eq!(st.lock().unwrap().fa, 14_074_000);
        r.set_mode(Mode::PktUsb).unwrap();
        assert_eq!(st.lock().unwrap().md, "MD0C");
        assert_eq!(r.mode().unwrap(), Mode::PktUsb);
        r.set_ptt(true).unwrap();
        assert!(r.ptt().unwrap());
        assert_eq!(mode_cmd(Dialect::Elecraft, Mode::PktUsb), "MD6");
        assert_eq!(parse_mode(Dialect::Kenwood, "MD7", false), Some(Mode::CwR));
    }
}
