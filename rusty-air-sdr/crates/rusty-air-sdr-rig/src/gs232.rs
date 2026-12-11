// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Yaesu GS-232 (A/B) rotator commands over a serial port or TCP
//! (PstRotator, K3NG Arduino rotators), port of the GS-232 part of
//! `rotator.cpp`. Commands end with CR: `C2` reads azimuth and elevation,
//! `Wddd eee` moves, `S` stops all.

use crate::link::{Link, Port};
use crate::{Position, Rotator, norm_az};
use rusty_air_sdr_core::{Error, Result};
use std::time::Duration;

/// Reads the position from an answer: "AZ=120 EL=045", "+0120+0045",
/// "+120-010", "120 045", "120/045". Azimuth 0..360.
pub fn parse_position(line: &str) -> Position {
    let s: String = line
        .chars()
        .filter(|c| c.is_ascii_digit() || matches!(c, '+' | '-' | ' ' | '.' | '/'))
        .collect();
    let mut rest = s.trim_start_matches(' ');
    let mut num = |allow_dot: bool| -> Option<f64> {
        rest = rest.trim_start_matches([' ', '/']);
        let (sign, body) = match rest.chars().next() {
            Some('+') => (1.0, &rest[1..]),
            Some('-') => (-1.0, &rest[1..]),
            _ => (1.0, rest),
        };
        let n = body
            .find(|c: char| !(c.is_ascii_digit() || (allow_dot && c == '.')))
            .unwrap_or(body.len());
        if n == 0 {
            return None;
        }
        let v: f64 = body[..n].parse().ok()?;
        rest = &body[n..];
        Some(sign * v)
    };
    let az = num(true).map(norm_az);
    let el = num(true);
    Position { az, el }
}

pub fn goto_cmd(az: f64, el: f64) -> String {
    format!(
        "W{:03} {:03}",
        (az.round() as i64).rem_euclid(360),
        el.round().clamp(0.0, 180.0) as i64
    )
}

pub struct Gs232 {
    port: Port,
    name: String,
}

impl Gs232 {
    pub fn new(link: Box<dyn Link>, name: String) -> Gs232 {
        Gs232 {
            port: Port::new(link, Duration::from_millis(800)),
            name,
        }
    }

    fn send(&mut self, c: &str) -> Result<()> {
        self.port.send(format!("{c}\r").as_bytes())
    }
}

impl Rotator for Gs232 {
    fn name(&self) -> String {
        self.name.clone()
    }
    fn position(&mut self) -> Result<Position> {
        self.port.drain()?;
        self.send("C2")?;
        let l = self.port.text_line()?;
        let p = parse_position(&l);
        if p.az.is_none() {
            return Err(Error::Format(format!(
                "GS-232: unreadable position \"{l}\""
            )));
        }
        Ok(p)
    }
    fn goto(&mut self, az: f64, el: f64) -> Result<()> {
        self.send(&goto_cmd(az, el))
    }
    fn stop(&mut self) -> Result<()> {
        self.send("S")
    }
    /// GS-232 has no park: the caller moves to its park position.
    fn park(&mut self) -> Result<()> {
        Err(Error::Unsupported("GS-232 has no park command".into()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::fake::line_server;
    use std::sync::{Arc, Mutex};

    #[test]
    fn positions() {
        let p = |az: f64, el: f64| Position {
            az: Some(az),
            el: Some(el),
        };
        assert_eq!(parse_position("AZ=120  EL=045"), p(120.0, 45.0));
        assert_eq!(parse_position("+0120+0045\r"), p(120.0, 45.0));
        assert_eq!(parse_position("+120-010"), p(120.0, -10.0));
        assert_eq!(parse_position("120/045"), p(120.0, 45.0));
        assert_eq!(
            parse_position("-10"),
            Position {
                az: Some(350.0),
                el: None
            }
        );
        assert_eq!(parse_position("?>"), Position { az: None, el: None });
        assert_eq!(goto_cmd(-5.0, 30.4), "W355 030");
    }

    #[test]
    fn loopback_gs232_over_tcp() {
        let st = Arc::new(Mutex::new((10.0, 20.0, false)));
        let s = Arc::clone(&st);
        let port = line_server(move |l| {
            let mut g = s.lock().unwrap();
            if l == "C2" {
                return format!("AZ={:03} EL={:03}\r\n", g.0 as i32, g.1 as i32);
            }
            if let Some(r) = l.strip_prefix('W') {
                let v: Vec<f64> = r.split(' ').map(|x| x.parse().unwrap()).collect();
                (g.0, g.1) = (v[0], v[1]);
            }
            if l == "S" {
                g.2 = true;
            }
            String::new()
        });
        let link = crate::link::tcp("127.0.0.1", port).unwrap();
        let mut r = Gs232::new(Box::new(link), "GS-232".into());
        assert_eq!(
            r.position().unwrap(),
            Position {
                az: Some(10.0),
                el: Some(20.0)
            }
        );
        r.goto(181.0, 33.0).unwrap();
        r.stop().unwrap();
        assert_eq!(
            r.position().unwrap(),
            Position {
                az: Some(181.0),
                el: Some(33.0)
            }
        );
        assert!(st.lock().unwrap().2);
        assert!(r.park().is_err());
    }
}
