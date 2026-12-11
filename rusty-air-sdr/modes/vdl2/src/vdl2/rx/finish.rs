// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Vdl2Rx {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn finish(
        &mut self,
        m: Msg,
        freq: f64,
        lvl: f32,
        snr: f32,
        cfo: f64,
        t: f64,
        out: &mut RxOutput,
    ) {
        self.dirty = true;
        let src_air = m.src_type == 1;
        let dst_air = m.dst_type == 1;
        let ground = |k: i32| k == 4 || k == 5;
        let mut shown_pos = None;
        if src_air || dst_air {
            let a = if src_air { m.src } else { m.dst };
            let mut c = match self.aircraft.iter().position(|x| x.icao == a) {
                Some(i) => self.aircraft.remove(i),
                None => Aircraft {
                    icao: a,
                    ..Aircraft::default()
                },
            };
            c.messages += 1;
            c.freq = freq;
            c.last = t;
            if src_air {
                c.level_db = lvl;
                c.on_ground = m.on_ground;
                if ground(m.dst_type) {
                    c.station = m.dst;
                }
            } else if ground(m.src_type) {
                c.station = m.src;
            }
            if !m.reg.is_empty() {
                c.reg = m.reg.clone();
            }
            if !m.flight.is_empty() && src_air {
                c.flight = m.flight.clone();
            }
            if m.has_kin && src_air {
                c.kin = Some((m.ground_kt, m.track_deg));
                c.kin_adsc = true;
            }
            if m.has_pos && src_air {
                // a position that needs an impossible speed from the last one is a bad decode: ignored (twice at most, then
                // the new place is believed, so a real jump of a track does not lock the aircraft out)
                // an XID location is given to a tenth of a degree: it is only a coarse reference, and never replaces a finer fix
                let coarse = m.pos_kind.starts_with("XID");
                let slack = if coarse || c.pos_coarse { 4.0 } else { 0.0 };
                let implausible = c.pos.is_some_and(|(la, lo, pt)| {
                    !pos_plausible_within(la, lo, pt, m.lat, m.lon, t, slack)
                });
                if coarse && c.pos.is_some_and(|p| !c.pos_coarse && t - p.2 < 300.0) {
                    shown_pos = None;
                } else if implausible && c.rejects < 2 {
                    c.rejects += 1;
                } else {
                    c.rejects = 0;
                    c.pos = Some((m.lat, m.lon, t));
                    c.pos_coarse = coarse;
                    if m.has_alt {
                        c.alt_ft = Some(m.alt_ft);
                    }
                    c.pos_kind = m.pos_kind.clone();
                    if !coarse {
                        c.track_pts.push((m.lat, m.lon, t));
                    }
                    if c.track_pts.len() > 24 {
                        c.track_pts.remove(0);
                    }
                    if !c.kin_adsc && c.track_pts.len() >= 2 {
                        let p0 = c.track_pts[c.track_pts.len() - 2];
                        let p1 = c.track_pts[c.track_pts.len() - 1];
                        let seg = p1.2 - p0.2;
                        if seg > 3.0 && seg < 7200.0 {
                            let kt = dist_nm(p0.0, p0.1, p1.0, p1.1) / (seg / 3600.0);
                            if kt >= 15.0 {
                                let (_, brg) =
                                    crate::common::dist_bearing_km(p0.0, p0.1, p1.0, p1.1);
                                c.kin = Some((kt, brg));
                            }
                        }
                    }
                    shown_pos = Some((m.lat, m.lon));
                }
            }
            self.aircraft.insert(0, c);
            self.aircraft.truncate(MAX_AIRCRAFT);
        }
        if ground(m.src_type) || ground(m.dst_type) {
            let src = ground(m.src_type);
            let a = if src { m.src } else { m.dst };
            let mut g = match self.stations.iter().position(|x| x.addr == a) {
                Some(i) => self.stations.remove(i),
                None => Station {
                    addr: a,
                    ..Station::default()
                },
            };
            g.kind = if src { m.src_type } else { m.dst_type };
            g.last = t;
            if src {
                g.messages += 1;
                g.freq = freq;
                g.level_db = lvl;
                if m.has_pos && m.pos_kind == "XID ground station location" {
                    g.pos = Some((m.lat, m.lon));
                    shown_pos = Some((m.lat, m.lon));
                }
                if let Some(at) = m.detail.find("airport coverage ") {
                    let rest = &m.detail[at + 17..];
                    g.airports = rest.lines().next().unwrap_or("").to_string();
                }
            }
            self.stations.insert(0, g);
            self.stations.truncate(MAX_STATIONS);
        }
        // XID locations of aircraft: shown as given
        if shown_pos.is_none() && m.has_pos && !src_air && !ground(m.src_type) {
            shown_pos = Some((m.lat, m.lon));
        }
        self.decodes += 1;
        let mut d = Decode::new(
            super::super::ID,
            format!("{:06X} > {:06X} {}", m.src, m.dst, m.summary),
        )
        .field("freq_mhz", format!("{:.3}", freq / 1e6))
        .field("src", format!("{:06X}", m.src))
        .field("src_type", rusty_air_sdr_vdl2::avlc::addr_type_name(m.src_type))
        .field("dst", format!("{:06X}", m.dst))
        .field("dst_type", rusty_air_sdr_vdl2::avlc::addr_type_name(m.dst_type))
        .field("frame", &m.frame_name)
        .field("proto", &m.proto)
        .field("level_db", format!("{lvl:.1}"))
        .field("snr_db", format!("{snr:.1}"))
        .field("cfo_hz", format!("{cfo:.0}"))
        .field("time_s", format!("{t:.3}"));
        if !m.reg.is_empty() {
            d = d.field("reg", &m.reg);
        }
        if !m.flight.is_empty() {
            d = d.field("flight", &m.flight);
        }
        if !m.label.is_empty() {
            d = d.field("label", &m.label);
        }
        if m.acars_blocks > 1 || m.acars_incomplete {
            d = d
                .field("blocks", m.acars_blocks)
                .field("incomplete", m.acars_incomplete);
        }
        if m.has_pos {
            d = d.field("pos_kind", &m.pos_kind);
            if m.has_alt {
                d = d.field("alt_ft", m.alt_ft);
            }
        }
        d = d.field("detail", m.detail.trim_end());
        if let Some((la, lo)) = shown_pos {
            d = d.at(la, lo);
        }
        out.decodes.push(d);
    }

    pub(super) fn expire(&mut self, now: f64) {
        self.aircraft.retain(|a| now - a.last <= STALE_SEC);
        self.stations.retain(|g| now - g.last <= STALE_SEC);
    }

    pub(super) fn tables(&self, now: f64, out: &mut RxOutput) {
        let opt = |v: Option<String>| v.unwrap_or_default();
        let rows = self
            .aircraft
            .iter()
            .map(|a| {
                vec![
                    format!("{:06X}", a.icao),
                    a.reg.clone(),
                    a.flight.clone(),
                    format!("{:.3}", a.freq / 1e6),
                    opt(a.pos.map(|p| format!("{:.4}", p.0))),
                    opt(a.pos.map(|p| format!("{:.4}", p.1))),
                    opt(a.alt_ft.map(|v| v.to_string())),
                    opt(a.kin.map(|k| format!("{:.0}", k.0))),
                    opt(a.kin.map(|k| format!("{:.0}", k.1))),
                    if a.station != 0 {
                        format!("{:06X}", a.station)
                    } else {
                        String::new()
                    },
                    a.messages.to_string(),
                    format!("{:.1}", a.level_db),
                    format!("{:.0}", now - a.last),
                    if a.on_ground {
                        "ground".into()
                    } else {
                        "air".into()
                    },
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "vdl2_aircraft".into(),
            title: "VDL2 aircraft".into(),
            columns: [
                "ICAO", "Reg", "Flight", "MHz", "Lat", "Lon", "Alt ft", "GS kt", "Track",
                "Station", "Msgs", "dB", "Age s", "State",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let rows = self
            .stations
            .iter()
            .map(|g| {
                vec![
                    format!("{:06X}", g.addr),
                    rusty_air_sdr_vdl2::avlc::addr_type_name(g.kind).to_string(),
                    format!("{:.3}", g.freq / 1e6),
                    opt(g.pos.map(|p| format!("{:.1}", p.0))),
                    opt(g.pos.map(|p| format!("{:.1}", p.1))),
                    g.airports.clone(),
                    g.messages.to_string(),
                    format!("{:.0}", now - g.last),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "vdl2_stations".into(),
            title: "VDL2 ground stations".into(),
            columns: [
                "Address", "Type", "MHz", "Lat", "Lon", "Airports", "Msgs", "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let rows = self
            .ch
            .iter()
            .map(|k| {
                vec![
                    format!("{:.3}", k.freq / 1e6),
                    if k.in_band {
                        "yes".into()
                    } else {
                        "outside the capture".into()
                    },
                    k.info.bursts.to_string(),
                    k.info.good.to_string(),
                    k.info.bad.to_string(),
                    k.info.frames.to_string(),
                    format!("{:.1}", k.info.snr_db),
                    format!("{:.0}", k.info.cfo_hz),
                    if k.floor > 0.0 {
                        format!("{:.1}", 10.0 * k.floor.log10())
                    } else {
                        String::new()
                    },
                    if k.info.last_heard > 0.0 && now - k.info.last_heard < 2.0 {
                        "active".into()
                    } else {
                        String::new()
                    },
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "vdl2_channels".into(),
            title: "VDL2 channels".into(),
            columns: [
                "MHz", "In band", "Bursts", "Good", "Bad", "Frames", "SNR dB", "CFO Hz",
                "Noise dB", "",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for Vdl2Rx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.rebuild {
            self.setup();
        }
        if let Some(p) = self.pending_tune
            && self.ch.iter().all(|k| k.state == 0)
        {
            self.tune_err = p;
            self.pending_tune = None;
            self.retune();
        }
        let mut found = Vec::new();
        // in slices, so a burst's decode is not held back by a huge block and the rings never overflow
        for part in iq.chunks(32768) {
            for ci in 0..self.ch.len() {
                if !self.ch[ci].in_band {
                    continue;
                }
                let mut buf = std::mem::take(&mut self.scratch);
                self.ch[ci].cz.process(part, &mut buf);
                for &v in &buf {
                    let v = if v.re.is_finite() && v.im.is_finite() {
                        v
                    } else {
                        Complex32::default()
                    };
                    Self::push(&mut self.ch[ci], &self.h2, v);
                }
                self.scratch = buf;
                for _ in 0..10_000 {
                    let (at, st) = (self.ch[ci].search_at, self.ch[ci].state);
                    self.step(ci, &mut found);
                    if self.ch[ci].state == st && self.ch[ci].search_at == at {
                        break;
                    }
                }
            }
        }
        found.sort_by(|a, b| a.5.total_cmp(&b.5));
        for (m, f, l, s, c, t) in found {
            self.add_message(m, f, l, s, c, t, out);
        }
        self.n_in += iq.len() as u64;
        let now = self.now();
        for m in self.reasm.flush(now) {
            self.finish(m, 0.0, 0.0, 0.0, 0.0, now, out);
        }
        self.expire(now);
        if now >= self.next_table {
            self.next_table = now + 1.0;
            if self.dirty || !self.ch.is_empty() {
                self.tables(now, out);
                self.dirty = false;
            }
        }
    }

    fn status(&self) -> RxStatus {
        let now = self.now();
        let inb = self.ch.iter().filter(|k| k.in_band).count();
        RxStatus {
            locked: now - self.last_good < 30.0,
            level_db: self
                .ch
                .iter()
                .filter(|k| k.floor > 0.0)
                .map(|k| 10.0 * k.floor.log10())
                .fold(-120.0, f32::max),
            snr_db: if self.decodes > 0 {
                Some(self.last_snr)
            } else {
                None
            },
            text: format!(
                "{inb} of {} channels in the capture, {} aircraft, {} ground stations, tuning error {:.0} Hz, {} bad FCS",
                self.ch.len().max(self.want.len()),
                self.aircraft.len(),
                self.stations.len(),
                self.tune_err,
                self.fcs_bad
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.rebuild = true;
        self.reasm.clear();
        self.last_good = -1e9;
        self.pending_tune = None;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::text(
                "channels",
                "Channels (MHz, or europe / europe2027 / world)",
                &channels_text(&self.want),
            ),
            Param::bool("track", "Follow the tuning error", self.track),
            Param::float(
                "tune_error",
                "Tuning error (Hz)",
                self.tune_err,
                -20_000.0,
                20_000.0,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = |w: &str| Err(rusty_air_sdr_core::Error::Format(format!("\"{value}\": {w}")));
        match key {
            "channels" => {
                let v = match value.trim().to_ascii_lowercase().as_str() {
                    "europe" => europe(),
                    "europe2027" => europe2027(),
                    "world" => world(),
                    s => match parse_channels(s, 117.975, 137.0) {
                        Some(v) => v,
                        None => return bad("a list of frequencies between 118 and 137 MHz"),
                    },
                };
                self.want = v;
                self.rebuild = true;
            }
            "track" => match value {
                "true" => self.track = true,
                "false" => self.track = false,
                _ => return bad("true or false"),
            },
            "tune_error" => match value.trim().parse::<f64>() {
                Ok(v) if v.is_finite() && v.abs() <= 20_000.0 => self.pending_tune = Some(v),
                _ => return bad("a number of Hz within 20 kHz"),
            },
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        if center.is_finite()
            && offset.is_finite()
            && center > 0.0
            && (center != self.center || offset != self.offset)
        {
            self.center = center;
            self.offset = offset;
            self.rebuild = true;
        }
    }
}
