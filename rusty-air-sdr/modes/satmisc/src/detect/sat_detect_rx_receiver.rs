// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Four methods, one per kind of system (see [`crate::systems`]):
// * carriers: a [`LineTracker`] follows narrow lines; each is named from the system's channel list and, with orbital
//   elements and a location loaded, matched to a satellite by its Doppler curve ([`crate::orbit::identify`]);
// * channels: averaged spectra every 20 ms, the bins grouped into channels, a channel is active after two hits in a row;
// * frame gap: the spectrum of the power envelope has lines at the frame rate and its harmonics (Starlink, 750 Hz);
// * repeated sequence: the product of the signal and itself one frame earlier, folded over the frame (OneWeb, 1 ms).

use super::*;

impl Receiver for SatDetectRx {
    fn mode(&self) -> ModeId {
        ModeId(self.sys.id)
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        if !self.note_sent {
            self.note_sent = true;
            out.text.push(TextOut {
                channel: "about".into(),
                text: format!("{}\n", self.sys.note),
            });
        }
        if self.base_utc.is_none() {
            let now = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_or(0.0, |d| d.as_secs_f64());
            self.base_utc = Some(now - self.now_sec());
        }
        // bounded pieces, so the publish cadence does not depend on the block size
        let piece = ((PUB_SEC * self.rate) as usize).max(1);
        let mut buf: Vec<Complex32> = Vec::with_capacity(iq.len().min(piece));
        for chunk in iq.chunks(piece) {
            buf.clear();
            buf.extend(chunk.iter().map(|&v| clean(v)));
            let p: f64 =
                buf.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / buf.len() as f64;
            self.level = 0.9 * self.level + 0.1 * p;
            let before = self.n_in;
            let left = self.next_pub.saturating_sub(before).max(1) as usize;
            // split at the publish instant
            let (a, b) = buf.split_at(left.min(buf.len()));
            for part in [a, b] {
                if part.is_empty() {
                    continue;
                }
                self.n_in += part.len() as u64;
                match self.sys.method {
                    Method::Carrier => self.carrier(part, out),
                    Method::Channel => self.channels(part, out),
                    Method::FrameGap => self.frame_gap(part, out),
                    Method::RepeatSeq => self.repeat_seq(part, out),
                }
                if self.n_in >= self.next_pub {
                    self.next_pub = self.n_in + (PUB_SEC * self.rate) as u64;
                    self.publish(out);
                }
            }
        }
    }

    fn status(&self) -> RxStatus {
        let (locked, snr, text) = match self.sys.method {
            Method::Carrier => {
                let l = self.current_lines();
                let act: Vec<&SdLine> = l.iter().filter(|x| x.active).collect();
                match act.first() {
                    Some(b) => (
                        true,
                        Some(b.snr_db),
                        format!(
                            "{} carrier(s); strongest {:+.0} Hz{}{}",
                            act.len(),
                            b.offset_hz,
                            if b.channel.is_empty() {
                                String::new()
                            } else {
                                format!(" {}", b.channel)
                            },
                            if b.sat.is_empty() {
                                String::new()
                            } else {
                                format!(" = {}", b.sat)
                            }
                        ),
                    ),
                    None => (
                        false,
                        None,
                        format!("searching for carriers{}", self.tle_note_text()),
                    ),
                }
            }
            Method::Channel => {
                let c = self.current_channels();
                let n = c.iter().filter(|x| x.active).count();
                (
                    n > 0,
                    c.first().map(|x| x.snr_db),
                    format!("{} channel(s) heard, {n} active now", c.len()),
                )
            }
            _ => (
                self.frame.detected,
                Some(self.frame.level_db),
                format!(
                    "{} frame structure, {:.1} dB",
                    if self.frame.detected {
                        "detected"
                    } else {
                        "no"
                    },
                    self.frame.level_db
                ),
            ),
        };
        RxStatus {
            locked,
            level_db: db(self.level) as f32,
            snr_db: snr,
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.setup();
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![Param::float(
            "threshold_db",
            "Threshold dB (0: default)",
            self.thr_req,
            0.0,
            60.0,
        )];
        if self.sys.tle_match {
            v.push(Param::text(
                "tle_file",
                "Orbital elements file (TLE)",
                &self.tle_file,
            ));
            v.push(Param::float("lat", "Latitude", self.lat, -90.0, 90.0));
            v.push(Param::float("lon", "Longitude", self.lon, -180.0, 180.0));
            v.push(Param::float(
                "alt_m", "Height m", self.alt_m, -500.0, 10000.0,
            ));
            v.push(Param::float(
                "start_utc",
                "Start time, unix s (0: now)",
                self.start_utc,
                0.0,
                1e11,
            ));
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> rusty_air_sdr_core::Result<()> {
        match key {
            "threshold_db" => {
                self.thr_req = parse_f64(key, value, 0.0, 60.0)?;
                self.setup();
            }
            "tle_file" if self.sys.tle_match => {
                let path = value.trim();
                if path.is_empty() {
                    self.sats.clear();
                    self.tle_file.clear();
                    self.tle_note.clear();
                    return Ok(());
                }
                use std::io::Read;
                let f = std::fs::File::open(path)?;
                let mut s = String::new();
                f.take(MAX_TLE_BYTES).read_to_string(&mut s)?;
                let sats = parse_tles(&s);
                if sats.is_empty() {
                    return Err(rusty_air_sdr_core::Error::Format(format!(
                        "no element sets in {path}"
                    )));
                }
                self.tle_note = format!("{} satellites loaded", sats.len());
                self.sats = sats;
                self.tle_file = path.to_owned();
            }
            "lat" | "lon" | "alt_m" if self.sys.tle_match => {
                let (lo, hi) = match key {
                    "lat" => (-90.0, 90.0),
                    "lon" => (-180.0, 180.0),
                    _ => (-500.0, 10000.0),
                };
                let v = parse_f64(key, value, lo, hi)?;
                match key {
                    "lat" => self.lat = v,
                    "lon" => self.lon = v,
                    _ => self.alt_m = v,
                }
                self.observer = Some(Observer {
                    lat_deg: self.lat,
                    lon_deg: self.lon,
                    alt_km: self.alt_m / 1000.0,
                });
            }
            "start_utc" if self.sys.tle_match => {
                let v = parse_f64(key, value, 0.0, 1e11)?;
                self.set_start_utc(v);
            }
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        self.centre = if c.is_finite() && center > 0.0 {
            c
        } else {
            0.0
        };
    }
}

impl SatDetectRx {
    pub(super) fn tle_note_text(&self) -> String {
        if !self.sys.tle_match {
            String::new()
        } else if self.sats.is_empty() {
            "; no orbital elements loaded".into()
        } else if self.observer.is_none() {
            format!("; {}, location not set", self.tle_note)
        } else {
            format!("; {}", self.tle_note)
        }
    }
}
