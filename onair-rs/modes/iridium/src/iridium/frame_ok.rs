// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for IridiumRx {
    fn default() -> Self {
        Self::new()
    }
}

impl IridiumRx {
    pub fn new() -> IridiumRx {
        Self::with_rate(RATE)
    }

    pub fn with_rate(rate: f64) -> IridiumRx {
        let rate = if rate.is_finite() && rate >= 100e3 {
            rate
        } else {
            RATE
        };
        // 0.15 s of input or more: the longest burst with its margins and the detector's delay
        let mut n = 1usize << 16;
        while (n as f64) < 0.15 * rate {
            n <<= 1;
        }
        IridiumRx {
            rate,
            center_hz: DEFAULT_HZ,
            thr_db: 13.0,
            soft: true,
            det: BurstDetector::new(rate, 13.0),
            demod: BurstDemod::new(rate),
            ring: vec![C::default(); n],
            mask: n as u64 - 1,
            written: 0,
            found: Vec::new(),
            waiting: VecDeque::new(),
            recent: VecDeque::new(),
            pager: MsgAssembler::default(),
            ida: IdaAssembler::default(),
            bursts: 0,
            demodulated: 0,
            uw_ok: 0,
            frames_ok: 0,
            frames_bad: 0,
            dropped: 0,
            duplicates: 0,
            type_count: BTreeMap::new(),
            snr_sum: 0.0,
            snr_n: 0,
            snr_db: None,
            level_db: -100.0,
            last_ok: -1e9,
            decodes: 0,
            next_report: (rate) as u64,
            sats: BTreeMap::new(),
            ring_alerts: VecDeque::new(),
            pager_msgs: VecDeque::new(),
            acars: Vec::new(),
            acars_repeats: 0,
            aircraft: Vec::new(),
            safetycast: Vec::new(),
            packets: 0,
            iridium_utc: None,
        }
    }

    pub(super) fn now(&self) -> f64 {
        self.written as f64 / self.rate
    }

    pub(super) fn push_decode(&mut self, out: &mut RxOutput, d: Decode) {
        self.decodes += 1;
        out.decodes.push(d);
    }

    pub(super) fn handle_burst(&mut self, b: DetectedBurst, out: &mut RxOutput) {
        let len = b.end.saturating_sub(b.start);
        let size = self.ring.len() as u64;
        if self.written.saturating_sub(b.start) > size || len > size / 2 || len == 0 {
            self.dropped += 1;
            return;
        }
        let seg: Vec<C> = (b.start..b.end)
            .map(|i| self.ring[(i & self.mask) as usize])
            .collect();
        let t_burst = b.start as f64 / self.rate;
        let abs_hz = self.center_hz + b.freq_hz;
        let max_sym = if abs_hz >= SIMPLEX_MIN_HZ - 40e3 {
            MAX_SYMBOLS_SIMPLEX
        } else {
            MAX_SYMBOLS_NORMAL
        };
        let mut d = self.demod.demod(&seg, b.freq_hz, max_sym);
        if d.found {
            self.demodulated += 1;
        }
        if !d.uw_ok {
            return;
        }
        let t_uw = t_burst + d.uw_time;
        if self.recent.iter().any(|q| {
            (q.t - t_uw).abs() < 2e-4
                && ((q.f - d.freq_hz).abs() < 3e3
                    || ((q.f - d.freq_hz).abs() < 110e3 && q.level > d.level_db + 15.0))
        }) {
            self.duplicates += 1;
            return;
        }
        self.recent.push_back(Recent {
            t: t_uw,
            f: d.freq_hz,
            level: d.level_db,
        });
        if self.recent.len() > 64 {
            self.recent.pop_front();
        }
        self.uw_ok += 1;
        self.snr_sum += d.snr_db as f64;
        self.snr_n += 1;
        self.level_db = d.level_db;
        let bb = BurstBits {
            bits: std::mem::take(&mut d.bits),
            downlink: d.downlink,
            freq_hz: self.center_hz + d.freq_hz,
            time_sec: t_uw,
            level_db: d.level_db as f64,
            confidence: d.confidence as f64,
            snr_db: d.snr_db as f64,
            ref_unix: 0.0,
            rel: if self.soft {
                std::mem::take(&mut d.rel)
            } else {
                Vec::new()
            },
        };
        let f = decode_burst(&bb);
        *self.type_count.entry(f.type_name.clone()).or_insert(0) += 1;
        if f.ok {
            self.frames_ok += 1;
            self.last_ok = t_uw;
        } else if f.ftype != FrameType::Voice {
            self.frames_bad += 1;
        }
        if f.ok {
            self.frame_ok(&f, &bb, out);
        }
    }

    pub(super) fn frame_ok(&mut self, f: &Frame, bb: &BurstBits, out: &mut RxOutput) {
        let t = bb.time_sec;
        if f.sat_id >= 0 && f.sat_id < 128 {
            let s = self.sats.entry(f.sat_id).or_insert_with(|| SatInfo {
                last_decode: -1e9,
                last_time_decode: -1e9,
                ..Default::default()
            });
            s.frames += 1;
            s.last_heard = t;
            if (0..64).contains(&f.beam_id) && !s.beams.contains(&f.beam_id) && s.beams.len() < 48 {
                s.beams.push(f.beam_id);
                s.beams.sort_unstable();
            }
        }
        match f.ftype {
            FrameType::Ira => self.ring_alert(f, bb, out),
            FrameType::Ibc => {
                let Some(s) = self.sats.get_mut(&f.sat_id) else {
                    return;
                };
                s.ibc += 1;
                if f.has_time {
                    self.iridium_utc = Some((f.unix_time, t));
                    if t - s.last_time_decode >= 60.0 {
                        s.last_time_decode = t;
                        let d = Decode::new(
                            ID,
                            format!(
                                "IBC sat {} beam {}: Iridium time {} UTC",
                                f.sat_id,
                                f.beam_id,
                                utc_text(f.unix_time)
                            ),
                        )
                        .field("type", "IBC")
                        .field("satellite", f.sat_id)
                        .field("beam", f.beam_id)
                        .field("iridium_time", utc_text(f.unix_time))
                        .field("frame_counter", f.lbfc)
                        .field("freq_mhz", format!("{:.4}", bb.freq_hz / 1e6));
                        self.push_decode(out, d);
                    }
                }
            }
            FrameType::Msg => {
                for m in self.pager.feed(f, t) {
                    let d = Decode::new(
                        ID,
                        format!(
                            "Pager {}{}: {}",
                            m.ric,
                            if m.complete { "" } else { " (incomplete)" },
                            cut(&m.text, 120)
                        ),
                    )
                    .field("type", "MSG")
                    .field("ric", m.ric)
                    .field("seq", m.seq)
                    .field("format", if m.fmt == 5 { "ASCII" } else { "BCD" })
                    .field("complete", m.complete)
                    .field("text", &m.text);
                    self.pager_msgs.push_back(vec![
                        format!("{:.1}", m.time_sec),
                        m.ric.to_string(),
                        m.seq.to_string(),
                        if m.complete { "yes" } else { "no" }.into(),
                        cut(&m.text, 200),
                    ]);
                    if self.pager_msgs.len() > MAX_LIST {
                        self.pager_msgs.pop_front();
                    }
                    self.push_decode(out, d);
                }
            }
            FrameType::Ida => {
                let packets = self.ida.feed(f, bb.downlink, bb.freq_hz, t);
                for p in packets {
                    self.packet(p, out);
                }
            }
            _ => {}
        }
    }

    pub(super) fn ring_alert(&mut self, f: &Frame, bb: &BurstBits, out: &mut RxOutput) {
        let t = bb.time_sec;
        let satellite = f.alt_km > 100.0;
        let tm: Vec<String> = f.tmsis.iter().map(|x| format!("{x:08x}")).collect();
        self.ring_alerts.push_back(vec![
            format!("{t:.2}"),
            f.sat_id.to_string(),
            f.beam_id.to_string(),
            format!("{:.3}", f.lat),
            format!("{:.3}", f.lon),
            format!("{:.0}", f.alt_km),
            tm.join(" "),
        ]);
        if self.ring_alerts.len() > 30 {
            self.ring_alerts.pop_front();
        }
        let Some(s) = self.sats.get_mut(&f.sat_id) else {
            return;
        };
        s.ira += 1;
        if satellite {
            s.pos = Some((f.lat, f.lon, f.alt_km));
        }
        // a ring alert is sent every 90 ms per beam: one decode per satellite every 5 s (all of them in the table)
        if t - s.last_decode >= 5.0 {
            s.last_decode = t;
            let what = if satellite {
                "satellite"
            } else {
                "beam centre"
            };
            let mut d = Decode::new(
                ID,
                format!(
                    "IRA sat {} beam {}: {what} {:.2} {:.2}{}{}",
                    f.sat_id,
                    f.beam_id,
                    f.lat,
                    f.lon,
                    if satellite {
                        format!(" {:.0} km", f.alt_km)
                    } else {
                        String::new()
                    },
                    if tm.is_empty() {
                        String::new()
                    } else {
                        format!(", paging {}", tm.join(" "))
                    }
                ),
            )
            .field("type", "IRA")
            .field("satellite", f.sat_id)
            .field("beam", f.beam_id)
            .field("position_of", what)
            .field("lat", format!("{:.4}", f.lat))
            .field("lon", format!("{:.4}", f.lon))
            .field("alt_km", format!("{:.0}", f.alt_km))
            .field("paged", f.paged)
            .field("freq_mhz", format!("{:.4}", bb.freq_hz / 1e6))
            .at(f.lat, f.lon);
            if !tm.is_empty() {
                d = d.field("tmsi", tm.join(" "));
            }
            self.push_decode(out, d);
        }
    }

    pub(super) fn packet(&mut self, p: IdaPacket, out: &mut RxOutput) {
        if !p.complete {
            return;
        }
        self.packets += 1;
        let Some(sbd) = parse_sbd(&p.data, p.downlink) else {
            let d = Decode::new(ID, format!("SBD packet, {} bytes (not SBD)", p.data.len()))
                .field("type", "IDA packet")
                .field("hex", crate::util::hex(&p.data));
            self.push_decode(out, d);
            return;
        };
        if let Some(a) = &sbd.acars {
            self.acars_ingest(a, &p, out);
            return;
        }
        if let Some(m) = safetycast_from_sbd(&sbd) {
            if let Some(e) = self.safetycast.iter_mut().rev().find(|e| {
                e.0.msg_id == m.msg_id && e.0.c2 == m.c2 && e.0.c3 == m.c3 && e.0.text == m.text
            }) {
                e.1 += 1;
                return;
            }
            let mut d = Decode::new(
                ID,
                format!(
                    "SafetyCast {} {} {}: {}",
                    m.priority,
                    m.service,
                    m.area,
                    cut(&m.text, 100)
                ),
            )
            .field("type", "SafetyCast")
            .field("priority", &m.priority)
            .field("service", &m.service)
            .field("c2", m.c2)
            .field("address", &m.c3)
            .field("area", &m.area)
            .field("repetition", m.c4)
            .field("msg_id", m.msg_id)
            .field("test", m.test)
            .field("text", &m.text)
            .field("note", "carrier inferred (SBD), not verified on air");
            if m.area_kind >= 3 {
                d = d.at(m.lat, m.lon);
            }
            self.safetycast.push((m, 0, p.time_sec));
            if self.safetycast.len() > MAX_LIST {
                self.safetycast.remove(0);
            }
            self.push_decode(out, d);
            return;
        }
        let d = Decode::new(
            ID,
            format!(
                "SBD type {:04x}, {} payload bytes",
                sbd.sbd_type,
                sbd.payload.len()
            ),
        )
        .field("type", "SBD")
        .field("sbd_type", format!("{:04x}", sbd.sbd_type))
        .field("header", crate::util::hex(&sbd.header))
        .field("payload", crate::util::hex(&sbd.payload))
        .field("text", crate::util::printable7(&sbd.payload));
        self.push_decode(out, d);
    }
}
