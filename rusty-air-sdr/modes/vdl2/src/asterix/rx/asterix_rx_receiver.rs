// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ASTERIX receiver: ignores the IQ samples and reads surveillance data from a UDP port, a file (data blocks or a pcap capture) or the
// built-in demo traffic. The samples only drive the clock: track ages and the demo run on it, and each call reads what has arrived.

use super::*;

impl Receiver for AsterixRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let end = self.samples + iq.len() as u64;
        // the demo: a block of each source every second of the sample clock
        while self.demo && self.demo_next <= end {
            self.samples = self.demo_next;
            let t = (self.demo_next - self.demo_start) as f64 / RATE;
            let (la, lo) = self.origin.unwrap_or(DEFAULT_ORIGIN);
            for s in 0..3 {
                let b = demo_block(s, t, la, lo);
                self.ingest(&b, Input::Demo, out);
            }
            self.demo_next += RATE as u64;
        }
        self.samples = end;
        self.poll_udp(out);
        self.feed_file(out);
        if self.samples >= self.next_table {
            self.next_table = self.samples + RATE as u64;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let mut inputs = Vec::new();
        if self.sock.is_some() {
            inputs.push(format!(
                "UDP port {}{}",
                self.udp_port,
                if !self.udp_group.is_empty() {
                    format!(" (multicast {})", self.udp_group)
                } else if self.udp_lan {
                    " (all interfaces)".into()
                } else {
                    " (this computer only)".into()
                }
            ));
        }
        if let Some(f) = &self.file {
            let frac = match f {
                FileData::Raw(d, p) => *p as f64 / d.len().max(1) as f64,
                FileData::Datagrams(_, n) => *n as f64 / self.file_total.max(1) as f64,
            };
            inputs.push(format!("file {:.0}%", frac * 100.0));
        }
        if self.demo {
            inputs.push("demo".into());
        }
        let mut text = format!(
            "{}; {} tracks, {} blocks, {} records ({} cut), {} bad blocks, {} other categories, {} datagrams",
            if inputs.is_empty() {
                "idle".to_string()
            } else {
                inputs.join(", ")
            },
            self.tracks.len(),
            self.stats.blocks,
            self.stats.records,
            self.stats.partial_records,
            self.stats.bad_blocks,
            self.stats.other_category,
            self.datagrams
        );
        if !self.error.is_empty() {
            text += &format!("; {}", self.error);
        }
        RxStatus {
            locked: !self.tracks.is_empty(),
            level_db: -120.0,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        // the inputs are not radio: a retune changes nothing
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::int(
                "udp_port",
                "UDP port (0: off)",
                self.udp_port as i64,
                0,
                65535,
            ),
            Param::bool("udp_lan", "Listen on all interfaces", self.udp_lan),
            Param::text(
                "udp_group",
                "Multicast group (empty: none)",
                &self.udp_group,
            ),
            Param::text(
                "file",
                "File (data blocks or pcap; empty: none)",
                &self.file_path,
            ),
            Param::bool("demo", "Demo traffic", self.demo),
            Param::text(
                "origin",
                "Radar origin \"lat, lon\" (for polar and Cartesian positions)",
                &self
                    .origin
                    .map(|(a, b)| format!("{a}, {b}"))
                    .unwrap_or_default(),
            ),
            Param::float(
                "max_age",
                "Forget tracks after (s)",
                self.max_age,
                5.0,
                3600.0,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = value.trim();
        let fmt = |m: String| rusty_air_sdr_core::Error::Format(m);
        let as_bool = || match v.to_ascii_lowercase().as_str() {
            "1" | "true" | "yes" | "on" => Ok(true),
            "0" | "false" | "no" | "off" => Ok(false),
            _ => Err(fmt(format!("\"{v}\" is not yes / no"))),
        };
        match key {
            "udp_port" => {
                let p: u16 = v
                    .parse()
                    .map_err(|_| fmt("the port must be 0 to 65535".into()))?;
                self.udp_port = p;
                self.open_udp().map_err(|e| {
                    self.udp_port = 0;
                    fmt(e)
                })?;
            }
            "udp_lan" => {
                self.udp_lan = as_bool()?;
                self.open_udp().map_err(fmt)?;
            }
            "udp_group" => {
                let old = std::mem::replace(&mut self.udp_group, v.to_string());
                if let Err(e) = self.open_udp() {
                    self.udp_group = old;
                    let _ = self.open_udp();
                    return Err(fmt(e));
                }
            }
            "file" => {
                self.load_file(v).map_err(fmt)?;
                self.file_path = v.to_string();
            }
            "demo" => {
                let on = as_bool()?;
                if on && !self.demo {
                    self.demo_start = self.samples;
                    self.demo_next = self.samples;
                }
                self.demo = on;
            }
            "origin" => {
                if v.is_empty() {
                    self.origin = None;
                } else {
                    let p: Vec<f64> = v
                        .split([',', ' '])
                        .filter(|s| !s.is_empty())
                        .filter_map(|s| s.parse().ok())
                        .collect();
                    match p[..] {
                        [la, lo] if la.abs() <= 90.0 && lo.abs() <= 180.0 => {
                            self.origin = Some((la, lo))
                        }
                        _ => return Err(fmt(format!("\"{v}\": latitude, longitude in degrees"))),
                    }
                }
            }
            "max_age" => {
                let a: f64 = v
                    .parse()
                    .ok()
                    .filter(|a: &f64| a.is_finite())
                    .ok_or_else(|| fmt(format!("\"{v}\" is not a number")))?;
                self.max_age = a.clamp(5.0, 3600.0);
            }
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }
}
