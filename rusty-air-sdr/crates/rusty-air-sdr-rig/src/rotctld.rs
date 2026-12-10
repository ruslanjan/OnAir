// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A client of Hamlib's `rotctld` (default port 4533), as the rotctld
//! driver of `mount_driver.cpp`: `p` reads the position (two lines),
//! `P az el` moves, `S` stops, `K` parks.

use crate::link::{self, Port};
use crate::rigctld::rprt;
use crate::{Position, Rotator, norm_az};
use rusty_air_sdr_core::{Error, Result};
use std::time::Duration;

pub const DEFAULT_PORT: u16 = 4533;

pub struct Rotctld {
    port: Port,
    name: String,
}

impl Rotctld {
    pub fn connect(host: &str, port: u16) -> Result<Rotctld> {
        let s = link::tcp(host, port)?;
        Ok(Rotctld {
            port: Port::new(Box::new(s), Duration::from_millis(1500)),
            name: format!("rotctld {host}:{port}"),
        })
    }

    fn cmd(&mut self, c: &str, what: &str) -> Result<()> {
        self.port.drain()?;
        self.port.send(format!("{c}\n").as_bytes())?;
        let l = self.port.text_line()?;
        match rprt(&l) {
            Some(0) => Ok(()),
            Some(n) => Err(Error::Device(format!(
                "rotctld refused {what} (Hamlib error {n})"
            ))),
            None => Err(Error::Format(format!("rotctld: unexpected answer \"{l}\""))),
        }
    }
}

/// The command for a move (azimuth 0..360, three decimals).
pub fn set_pos_cmd(az: f64, el: f64) -> String {
    format!("P {:.3} {:.3}", norm_az(az), el)
}

impl Rotator for Rotctld {
    fn name(&self) -> String {
        self.name.clone()
    }
    fn position(&mut self) -> Result<Position> {
        self.port.drain()?;
        self.port.send(b"p\n")?;
        let l1 = self.port.text_line()?;
        if let Some(n) = rprt(&l1) {
            return Err(Error::Device(format!("rotctld error {n}")));
        }
        let l2 = self.port.text_line()?;
        let bad = || Error::Format(format!("rotctld: unreadable position \"{l1}\" \"{l2}\""));
        Ok(Position {
            az: Some(norm_az(l1.parse().map_err(|_| bad())?)),
            el: Some(l2.parse().map_err(|_| bad())?),
        })
    }
    fn goto(&mut self, az: f64, el: f64) -> Result<()> {
        self.cmd(&set_pos_cmd(az, el), "the move")
    }
    fn stop(&mut self) -> Result<()> {
        self.cmd("S", "stop")
    }
    fn park(&mut self) -> Result<()> {
        self.cmd("K", "park")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::fake::line_server;
    use std::sync::{Arc, Mutex};

    #[test]
    fn loopback_rotctld() {
        let st = Arc::new(Mutex::new((90.0f64, 10.0f64)));
        let s = Arc::clone(&st);
        let port = line_server(move |l| {
            let mut g = s.lock().unwrap();
            let p: Vec<&str> = l.split_whitespace().collect();
            match p.as_slice() {
                ["p"] => format!("{:.6}\n{:.6}\n", g.0, g.1),
                ["P", a, e] => {
                    let e: f64 = e.parse().unwrap();
                    if e > 90.0 {
                        return "RPRT -1\n".into();
                    }
                    *g = (a.parse().unwrap(), e);
                    "RPRT 0\n".into()
                }
                ["S"] | ["K"] => "RPRT 0\n".into(),
                _ => "RPRT -4\n".into(),
            }
        });
        let mut r = Rotctld::connect("127.0.0.1", port).unwrap();
        assert_eq!(
            r.position().unwrap(),
            Position {
                az: Some(90.0),
                el: Some(10.0)
            }
        );
        r.goto(-10.0, 45.0).unwrap();
        assert_eq!(*st.lock().unwrap(), (350.0, 45.0));
        assert!(r.goto(0.0, 100.0).is_err());
        r.stop().unwrap();
        r.park().unwrap();
        assert_eq!(set_pos_cmd(370.0, 5.0), "P 10.000 5.000");
    }
}
