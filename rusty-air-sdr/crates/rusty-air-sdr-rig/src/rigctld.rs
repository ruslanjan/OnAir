// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A client of Hamlib's `rigctld` (the NET rigctl protocol, default port
//! 4532), which replaces `source_hamlib.cpp` / `hamlib_rig.cpp` for rigs
//! that Hamlib drives. One command per line; a "get" answers with value
//! lines, a "set" with `RPRT 0` (or `RPRT -n` for an error).

use crate::link::{self, Port};
use crate::{Mode, Rig};
use rusty_air_sdr_core::{Error, Result};
use std::time::Duration;

pub const DEFAULT_PORT: u16 = 4532;

pub struct Rigctld {
    port: Port,
    name: String,
}

/// "RPRT n" to its code; None for other lines.
pub fn rprt(line: &str) -> Option<i32> {
    line.strip_prefix("RPRT")?.trim().parse().ok()
}

fn check(code: i32, what: &str) -> Result<()> {
    if code == 0 {
        Ok(())
    } else {
        Err(Error::Device(format!(
            "rigctld refused {what} (Hamlib error {code})"
        )))
    }
}

impl Rigctld {
    pub fn connect(host: &str, port: u16) -> Result<Rigctld> {
        let s = link::tcp(host, port)?;
        Ok(Self::over(Box::new(s), format!("rigctld {host}:{port}")))
    }

    pub fn over(l: Box<dyn link::Link>, name: String) -> Rigctld {
        Rigctld {
            port: Port::new(l, Duration::from_millis(1500)),
            name,
        }
    }

    fn set(&mut self, cmd: &str, what: &str) -> Result<()> {
        self.port.drain()?;
        self.port.send(format!("{cmd}\n").as_bytes())?;
        let l = self.port.text_line()?;
        check(
            rprt(&l).ok_or_else(|| Error::Format(format!("rigctld: unexpected answer \"{l}\"")))?,
            what,
        )
    }

    /// The first value line of a get (an `RPRT` there is an error).
    fn get(&mut self, cmd: &str, what: &str) -> Result<String> {
        self.port.drain()?;
        self.port.send(format!("{cmd}\n").as_bytes())?;
        let l = self.port.text_line()?;
        if let Some(c) = rprt(&l) {
            check(c, what)?;
            return Err(Error::Format(format!("rigctld: no value for {what}")));
        }
        Ok(l)
    }

    fn num(&mut self, cmd: &str, what: &str) -> Result<f64> {
        let l = self.get(cmd, what)?;
        l.parse()
            .map_err(|_| Error::Format(format!("rigctld: \"{l}\" is not a number ({what})")))
    }
}

impl Rig for Rigctld {
    fn name(&self) -> String {
        self.name.clone()
    }
    fn freq(&mut self) -> Result<f64> {
        self.num("f", "the frequency")
    }
    fn set_freq(&mut self, hz: f64) -> Result<()> {
        self.set(&format!("F {hz:.0}"), "the frequency")
    }
    fn mode(&mut self) -> Result<Mode> {
        let m = self.get("m", "the mode")?;
        let _passband = self.port.text_line();
        Mode::parse(&m).ok_or_else(|| Error::Format(format!("rigctld: unknown mode \"{m}\"")))
    }
    fn set_mode(&mut self, m: Mode) -> Result<()> {
        // passband 0: the rig's default for the mode
        self.set(&format!("M {} 0", m.hamlib()), "the mode")
    }
    fn ptt(&mut self) -> Result<bool> {
        Ok(self.num("t", "PTT")? != 0.0)
    }
    fn set_ptt(&mut self, on: bool) -> Result<()> {
        self.set(&format!("T {}", u8::from(on)), "PTT")
    }
    fn set_split(&mut self, on: bool, tx_hz: f64) -> Result<()> {
        self.set(&format!("S {} VFOB", u8::from(on)), "split")?;
        if on {
            self.set(&format!("I {tx_hz:.0}"), "the split frequency")?;
        }
        Ok(())
    }
    fn split_freq(&mut self) -> Result<f64> {
        self.num("i", "the split frequency")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::fake::line_server;
    use std::sync::{Arc, Mutex};

    /// freq, mode, ptt, split freq
    type RigState = Arc<Mutex<(f64, String, bool, f64)>>;

    /// A rigctld with one rig.
    pub fn fake_rigctld() -> (u16, RigState) {
        let st = Arc::new(Mutex::new((14_074_000.0, "USB".to_owned(), false, 0.0)));
        let s = Arc::clone(&st);
        let port = line_server(move |l| {
            let mut g = s.lock().unwrap();
            let p: Vec<&str> = l.split_whitespace().collect();
            match p.as_slice() {
                ["f"] => format!("{}\n", g.0),
                ["F", hz] => match hz.parse() {
                    Ok(v) if v < 1e9 => {
                        g.0 = v;
                        "RPRT 0\n".into()
                    }
                    _ => "RPRT -1\n".into(),
                },
                ["m"] => format!("{}\n2400\n", g.1),
                ["M", m, _] if *m != "WFM" => {
                    g.1 = (*m).to_owned();
                    "RPRT 0\n".into()
                }
                ["t"] => format!("{}\n", u8::from(g.2)),
                ["T", v] => {
                    g.2 = *v == "1";
                    "RPRT 0\n".into()
                }
                ["S", _, _] => "RPRT 0\n".into(),
                ["I", hz] => {
                    g.3 = hz.parse().unwrap();
                    "RPRT 0\n".into()
                }
                ["i"] => format!("{}\n", g.3),
                _ => "RPRT -4\n".into(),
            }
        });
        (port, st)
    }

    #[test]
    fn loopback_rigctld() {
        let (port, st) = fake_rigctld();
        let mut r = Rigctld::connect("127.0.0.1", port).unwrap();
        assert_eq!(r.freq().unwrap(), 14_074_000.0);
        r.set_freq(7_074_000.0).unwrap();
        assert_eq!(st.lock().unwrap().0, 7_074_000.0);
        assert_eq!(r.freq().unwrap(), 7_074_000.0);
        assert_eq!(r.mode().unwrap(), Mode::Usb);
        r.set_mode(Mode::PktUsb).unwrap();
        assert_eq!(r.mode().unwrap(), Mode::PktUsb);
        r.set_ptt(true).unwrap();
        assert!(r.ptt().unwrap());
        r.set_ptt(false).unwrap();
        r.set_split(true, 7_076_000.0).unwrap();
        assert_eq!(r.split_freq().unwrap(), 7_076_000.0);
        let e = r.set_freq(5e9).unwrap_err();
        assert!(e.to_string().contains("error -1"), "{e}");
        // still in step after the error
        assert_eq!(r.freq().unwrap(), 7_074_000.0);
        assert_eq!(rprt("RPRT -11"), Some(-11));
        assert_eq!(rprt("14074000"), None);
    }
}
