// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl IridiumRx {
    pub(super) fn acars_ingest(&mut self, a: &sbd::SbdAcars, p: &IdaPacket, out: &mut RxOutput) {
        let (kind, reg, icao) = acars_reg(&a.reg);
        let mut label = a.label.clone();
        if label.len() == 2 && label.ends_with('?') {
            label = format!("{}d", &label[..1]);
        }
        let key = format!("{}:{}:{}:{}", a.block_id, a.seq, a.flight, a.text);
        let t = p.time_sec;
        // a retransmission of a listed block
        for m in self.acars.iter_mut().rev().take(120) {
            if m.downlink == p.downlink
                && m.reg == reg
                && m.label == label
                && t - m.updated <= 180.0
                && m.keys.contains(&key)
            {
                m.repeats += 1;
                self.acars_repeats += 1;
                return;
            }
        }
        let mut idx = None;
        for (i, m) in self.acars.iter().enumerate().rev().take(60) {
            if m.more
                && m.downlink == p.downlink
                && m.reg == reg
                && m.label == label
                && m.block_id != a.block_id
                && t >= m.updated
                && t - m.updated <= 60.0
            {
                idx = Some(i);
                break;
            }
        }
        let i = match idx {
            Some(i) => {
                let m = &mut self.acars[i];
                m.text.push_str(&a.text);
                m.text = cut(&m.text, 4000);
                m.block_id = a.block_id;
                i
            }
            None => {
                self.acars.push(AcarsMsg {
                    time: t,
                    downlink: p.downlink,
                    reg: reg.clone(),
                    label: label.clone(),
                    block_id: a.block_id,
                    flight: a.flight.trim().to_string(),
                    text: a.text.clone(),
                    more: a.more,
                    updated: t,
                    keys: Vec::new(),
                    repeats: 0,
                    crc: a.crc,
                    freq_hz: p.freq_hz,
                    emitted: false,
                });
                if self.acars.len() > 200 {
                    self.acars.remove(0);
                }
                self.acars.len() - 1
            }
        };
        let m = &mut self.acars[i];
        m.updated = t;
        m.more = a.more;
        if m.keys.len() < 8 {
            m.keys.push(key);
        }
        m.crc = m.crc.max(a.crc);
        if m.more || m.emitted {
            return;
        }
        m.emitted = true;
        let m = m.clone();
        let from_aircraft = !p.downlink;
        let pos = if from_aircraft {
            parse_text_position(&m.label, &m.text)
        } else {
            None
        };
        let lt = label_text(&m.label);
        let dec = decode_text(&m.label, &m.text);
        let mut d = Decode::new(
            ID,
            format!(
                "ACARS {} {} {}{}: {}",
                if from_aircraft { "from" } else { "to" },
                if m.reg.is_empty() { "?" } else { &m.reg },
                m.label,
                if m.flight.is_empty() {
                    String::new()
                } else {
                    format!(" {}", m.flight)
                },
                cut(&m.text, 100)
            ),
        )
        .field("type", "ACARS")
        .field(
            "direction",
            if from_aircraft {
                "from aircraft"
            } else {
                "to aircraft"
            },
        )
        .field("registration", &m.reg)
        .field("label", &m.label)
        .field("label_text", &lt)
        .field("block_id", m.block_id)
        .field("flight", &m.flight)
        .field("text", &m.text)
        .field(
            "crc",
            ["not present", "ok", "bad"][m.crc.clamp(0, 2) as usize],
        )
        .field("freq_mhz", format!("{:.4}", m.freq_hz / 1e6));
        if !dec.is_empty() {
            d = d.field("decoded", &dec);
        }
        if kind == 2 {
            d = d.field("icao", format!("{icao:06X}"));
        }
        if let Some(pp) = &pos {
            d = d.field("position", &pp.kind).at(pp.lat, pp.lon);
            if let Some(a) = pp.alt_ft {
                d = d.field("alt_ft", a);
            }
        }
        // the aircraft list
        if !reg.is_empty() {
            let ac = match self.aircraft.iter().position(|x| x.reg == reg) {
                Some(j) => &mut self.aircraft[j],
                None => {
                    if self.aircraft.len() >= 200 {
                        self.aircraft.remove(0);
                    }
                    self.aircraft.push(Aircraft {
                        reg: reg.clone(),
                        icao,
                        ..Default::default()
                    });
                    self.aircraft.last_mut().expect("just pushed")
                }
            };
            ac.messages += 1;
            ac.last_label = m.label.clone();
            ac.last_heard = t;
            if from_aircraft && !m.flight.is_empty() {
                ac.flight = m.flight.clone();
            }
            if let Some(pp) = &pos {
                ac.pos = Some((pp.lat, pp.lon));
                ac.alt_ft = pp.alt_ft;
            }
        }
        self.push_decode(out, d);
    }

    pub(super) fn report(&mut self, out: &mut RxOutput) {
        if self.snr_n > 0 {
            self.snr_db = Some((self.snr_sum / self.snr_n as f64) as f32);
            self.snr_sum = 0.0;
            self.snr_n = 0;
        }
        let mut sats = TableOut {
            key: "iridium_sats".into(),
            title: "Iridium satellites".into(),
            columns: [
                "sat",
                "frames",
                "ring alerts",
                "broadcasts",
                "beams",
                "lat",
                "lon",
                "alt km",
                "last heard s",
            ]
            .map(String::from)
            .to_vec(),
            rows: Vec::new(),
        };
        for (id, s) in &self.sats {
            let (la, lo, al) = s
                .pos
                .map(|p| {
                    (
                        format!("{:.2}", p.0),
                        format!("{:.2}", p.1),
                        format!("{:.0}", p.2),
                    )
                })
                .unwrap_or_default();
            sats.rows.push(vec![
                id.to_string(),
                s.frames.to_string(),
                s.ira.to_string(),
                s.ibc.to_string(),
                s.beams.len().to_string(),
                la,
                lo,
                al,
                format!("{:.1}", s.last_heard),
            ]);
        }
        out.tables.push(sats);
        let mut types = TableOut {
            key: "iridium_types".into(),
            title: "Iridium frames".into(),
            columns: ["type", "count"].map(String::from).to_vec(),
            rows: self
                .type_count
                .iter()
                .map(|(k, v)| vec![k.clone(), v.to_string()])
                .collect(),
        };
        for (k, v) in [
            ("bursts", self.bursts),
            ("demodulated", self.demodulated),
            ("unique word ok", self.uw_ok),
            ("frames ok", self.frames_ok),
            ("frames failed", self.frames_bad),
            ("duplicates", self.duplicates),
            ("dropped", self.dropped),
            ("SBD packets", self.packets),
            ("ACARS repeats", self.acars_repeats),
        ] {
            types.rows.push(vec![k.into(), v.to_string()]);
        }
        out.tables.push(types);
        out.tables.push(TableOut {
            key: "iridium_ring_alerts".into(),
            title: "Ring alerts".into(),
            columns: ["time s", "sat", "beam", "lat", "lon", "alt km", "paged"]
                .map(String::from)
                .to_vec(),
            rows: self.ring_alerts.iter().rev().cloned().collect(),
        });
        out.tables.push(TableOut {
            key: "iridium_pager".into(),
            title: "Pager messages".into(),
            columns: ["time s", "ric", "seq", "complete", "text"]
                .map(String::from)
                .to_vec(),
            rows: self.pager_msgs.iter().rev().cloned().collect(),
        });
        out.tables.push(TableOut {
            key: "iridium_acars".into(),
            title: "Iridium ACARS".into(),
            columns: [
                "time s",
                "dir",
                "registration",
                "label",
                "block",
                "flight",
                "repeats",
                "text",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .acars
                .iter()
                .rev()
                .take(MAX_LIST)
                .map(|m| {
                    vec![
                        format!("{:.1}", m.time),
                        if m.downlink { "to" } else { "from" }.into(),
                        m.reg.clone(),
                        m.label.clone(),
                        m.block_id.to_string(),
                        m.flight.clone(),
                        m.repeats.to_string(),
                        cut(&m.text, 200),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "iridium_aircraft".into(),
            title: "Aircraft (Iridium ACARS)".into(),
            columns: [
                "registration",
                "icao",
                "flight",
                "messages",
                "last label",
                "lat",
                "lon",
                "alt ft",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .aircraft
                .iter()
                .map(|a| {
                    let (la, lo) = a
                        .pos
                        .map(|p| (format!("{:.3}", p.0), format!("{:.3}", p.1)))
                        .unwrap_or_default();
                    vec![
                        a.reg.clone(),
                        if a.icao != 0 {
                            format!("{:06X}", a.icao)
                        } else {
                            String::new()
                        },
                        a.flight.clone(),
                        a.messages.to_string(),
                        a.last_label.clone(),
                        la,
                        lo,
                        a.alt_ft.map(|v| v.to_string()).unwrap_or_default(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "iridium_safetycast".into(),
            title: "SafetyCast (carrier inferred, not verified on air)".into(),
            columns: [
                "time s", "priority", "service", "area", "id", "repeats", "text",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .safetycast
                .iter()
                .rev()
                .map(|(m, r, t)| {
                    vec![
                        format!("{t:.1}"),
                        m.priority.clone(),
                        m.service.clone(),
                        m.area.clone(),
                        m.msg_id.to_string(),
                        r.to_string(),
                        cut(&m.text, 200),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for IridiumRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C], out: &mut RxOutput) {
        for chunk in iq.chunks(32768) {
            let start = self.written;
            for (i, &x) in chunk.iter().enumerate() {
                self.ring[((start + i as u64) & self.mask) as usize] = clean(x);
            }
            let cleaned: Vec<C> = (0..chunk.len())
                .map(|i| self.ring[((start + i as u64) & self.mask) as usize])
                .collect();
            self.found.clear();
            // the detector sees the samples in pieces of at most one FFT frame: the bursts that end come out in order
            let mut found = std::mem::take(&mut self.found);
            self.det.feed(&cleaned, &mut found);
            self.bursts += found.len() as u64;
            for b in found.drain(..) {
                if self.waiting.len() >= QUEUE_CAP {
                    self.dropped += 1;
                } else {
                    self.waiting.push_back(b);
                }
            }
            self.found = found;
            self.written += chunk.len() as u64;
            while let Some(b) = self.waiting.front().copied() {
                if b.end > self.written {
                    break;
                }
                self.waiting.pop_front();
                self.handle_burst(b, out);
            }
            if self.written >= self.next_report {
                self.next_report = self.written + self.rate as u64;
                let t = self.now();
                for m in self.pager.expire(t) {
                    let d = Decode::new(
                        ID,
                        format!("Pager {} (incomplete): {}", m.ric, cut(&m.text, 120)),
                    )
                    .field("type", "MSG")
                    .field("ric", m.ric)
                    .field("complete", false)
                    .field("text", &m.text);
                    self.push_decode(out, d);
                }
                self.report(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let now = self.now();
        let locked = now - self.last_ok < 2.0;
        let mut text = format!(
            "{} bursts, {} frames ok, {} satellites",
            self.bursts,
            self.frames_ok,
            self.sats.len()
        );
        if let Some((u, at)) = self.iridium_utc {
            text += &format!(", Iridium time {}", utc_text(u + (now - at)));
        }
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: self.snr_db,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let (c, thr, soft) = (self.center_hz, self.thr_db, self.soft);
        *self = IridiumRx::with_rate(self.rate);
        self.center_hz = c;
        self.thr_db = thr;
        self.soft = soft;
        self.det.set_threshold(thr);
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "threshold",
                "Burst threshold (dB over noise)",
                self.thr_db,
                6.0,
                30.0,
            ),
            Param::bool("soft", "Soft repair of BCH blocks", self.soft),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| rusty_air_sdr_core::Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        match key {
            "threshold" => {
                self.thr_db = value.trim().parse().unwrap_or(13.0);
                self.det.set_threshold(self.thr_db);
            }
            _ => self.soft = value == "true",
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        if c.is_finite() && c > 0.0 {
            self.center_hz = c;
        }
    }
}
