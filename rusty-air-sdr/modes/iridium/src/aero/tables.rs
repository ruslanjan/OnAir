// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl AeroCore {
    pub fn tables(&self, out: &mut RxOutput) {
        let p = self.prefix;
        let cols = |c: &[&str]| c.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let f2 = |v: Option<f64>| v.map(|x| format!("{x:.4}")).unwrap_or_default();
        out.tables.push(TableOut {
            key: format!("{p}_messages"),
            title: "Aero ACARS messages".into(),
            columns: cols(&[
                "time s",
                "kHz",
                "bit/s",
                "dir",
                "AES",
                "GES",
                "registration",
                "flight",
                "label",
                "label text",
                "block",
                "msg no",
                "CRC",
                "lat",
                "lon",
                "text",
            ]),
            rows: self
                .messages
                .iter()
                .rev()
                .map(|e| {
                    let m = &e.msg;
                    vec![
                        format!("{:.1}", e.time),
                        format!("{:+.3}", e.offset_hz / 1000.0),
                        e.bit_rate.to_string(),
                        if m.uplink { "up" } else { "down" }.into(),
                        format!("{:06X}", m.aes_id),
                        m.ges_id.to_string(),
                        m.registration.clone(),
                        m.flight.clone(),
                        m.label.clone(),
                        if m.non_acars {
                            "Non-ACARS user data".into()
                        } else {
                            label_text(&m.label)
                        },
                        m.block_id.clone(),
                        m.msg_no.clone(),
                        if m.crc_ok { "ok" } else { "bad" }.into(),
                        f2(e.pos.map(|p| p.0)),
                        f2(e.pos.map(|p| p.1)),
                        cut(&m.text, 240),
                    ]
                })
                .collect(),
        });
        let mut air = self.aircraft.clone();
        air.sort_by(|a, b| b.last_heard.total_cmp(&a.last_heard));
        out.tables.push(TableOut {
            key: format!("{p}_aircraft"),
            title: "Aero aircraft".into(),
            columns: cols(&[
                "AES",
                "registration",
                "flight",
                "logged on",
                "messages",
                "positions",
                "lat",
                "lon",
                "alt ft",
                "track",
                "last label",
                "bit/s",
                "last heard s",
            ]),
            rows: air
                .iter()
                .map(|a| {
                    vec![
                        format!("{:06X}", a.aes),
                        a.reg.clone(),
                        a.flight.clone(),
                        a.logged_on
                            .map(|b| if b { "yes" } else { "no" })
                            .unwrap_or("")
                            .into(),
                        a.messages.to_string(),
                        a.positions.to_string(),
                        f2(a.pos.map(|p| p.0)),
                        f2(a.pos.map(|p| p.1)),
                        a.alt_ft.map(|v| v.to_string()).unwrap_or_default(),
                        a.track.map(|v| format!("{v:.0}")).unwrap_or_default(),
                        a.last_label.clone(),
                        if a.bit_rate > 0 {
                            a.bit_rate.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.1}", a.last_heard),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: format!("{p}_logons"),
            title: "Aero logons".into(),
            columns: cols(&["time s", "AES", "GES", "event", "channel"]),
            rows: self
                .logons
                .iter()
                .rev()
                .map(|(t, l, c)| {
                    vec![
                        format!("{t:.1}"),
                        format!("{:06X}", l.aes_id),
                        l.ges_id.to_string(),
                        if l.logon { "logon" } else { "logoff" }.into(),
                        c.to_string(),
                    ]
                })
                .collect(),
        });
        let now = self.now();
        out.tables.push(TableOut {
            key: format!("{p}_channels"),
            title: "Aero P channels".into(),
            columns: cols(&[
                "kHz",
                "bit/s",
                "state",
                "Eb/N0 dB",
                "level dB",
                "frames",
                "UW misses",
                "SUs ok",
                "SUs bad",
                "BER",
                "idle s",
            ]),
            rows: self
                .chans
                .iter()
                .zip(self.channel_list())
                .map(|(c, (off, rate, st, eb, fr))| {
                    vec![
                        format!("{:+.3}", off / 1000.0),
                        if rate > 0 {
                            rate.to_string()
                        } else {
                            String::new()
                        },
                        ["searching", "carrier", "frame sync", "data"][st as usize].into(),
                        format!("{eb:.1}"),
                        format!("{:.1}", c.level_db),
                        fr.to_string(),
                        c.uw_misses.to_string(),
                        c.sus_ok.to_string(),
                        c.sus_bad.to_string(),
                        format!("{:.3}", c.ber),
                        if c.last_good > 0.0 {
                            format!("{:.1}", now - c.last_good)
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: format!("{p}_system"),
            title: "Aero system table".into(),
            columns: cols(&[
                "kind",
                "satellite",
                "longitude",
                "GES",
                "bit/s",
                "P MHz",
                "spot beam",
                "count",
            ]),
            rows: self
                .sys
                .iter()
                .map(|e| {
                    vec![
                        if e.kind == 2 {
                            "satellite"
                        } else {
                            "P/R channel control"
                        }
                        .into(),
                        if e.sat_id >= 0 {
                            e.sat_id.to_string()
                        } else {
                            String::new()
                        },
                        if e.kind == 2 {
                            format!("{:.1}", e.lon)
                        } else {
                            String::new()
                        },
                        if e.ges >= 0 {
                            e.ges.to_string()
                        } else {
                            String::new()
                        },
                        if e.bit_rate > 0 {
                            e.bit_rate.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.4}", e.p_mhz),
                        if e.spot { "yes" } else { "" }.into(),
                        e.count.to_string(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: format!("{p}_su_types"),
            title: "Aero signal units".into(),
            columns: cols(&["type", "name", "count"]),
            rows: self
                .types
                .iter()
                .map(|(t, n)| {
                    vec![
                        if *t == 0xff {
                            "-".into()
                        } else {
                            format!("{t:02X}")
                        },
                        if *t == 0xff {
                            "Bad CRC"
                        } else {
                            su::type_name(*t)
                        }
                        .into(),
                        n.to_string(),
                    ]
                })
                .collect(),
        });
    }
}

impl Default for AeroRx {
    fn default() -> Self {
        Self::new()
    }
}

impl AeroRx {
    pub fn new() -> AeroRx {
        AeroRx {
            core: AeroCore::new(ID, "aero", RATE),
            next_report: RATE as u64,
            written: 0,
            level_db: -100.0,
            buf: Vec::new(),
        }
    }
    pub fn core(&self) -> &AeroCore {
        &self.core
    }
}

impl Receiver for AeroRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            let m = ((self.next_report - self.written) as usize).min(iq.len() - i);
            self.buf.clear();
            self.buf.extend(iq[i..i + m].iter().map(|&x| clean(x)));
            let p: f64 =
                self.buf.iter().map(|x| x.norm_sqr() as f64).sum::<f64>() / m.max(1) as f64;
            if m > 0 {
                self.level_db = 0.9 * self.level_db + 0.1 * (10.0 * p.max(1e-12).log10()) as f32;
            }
            let buf = std::mem::take(&mut self.buf);
            self.core.process(&buf, out);
            self.buf = buf;
            self.written += m as u64;
            i += m;
            if self.written >= self.next_report {
                self.next_report += RATE as u64;
                self.core.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.core.locked(),
            level_db: self.level_db,
            snr_db: self.core.best_ebn0(),
            text: self.core.status_text(),
            decodes: self.core.decodes,
        }
    }

    fn reset(&mut self) {
        self.core.reset_signal();
    }

    fn params(&self) -> Vec<Param> {
        Vec::new()
    }

    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(rusty_air_sdr_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }

    fn set_tuning(&mut self, _center: f64, offset: f64) {
        self.core.dc_hz =
            (offset.is_finite() && offset != 0.0 && offset.abs() < 0.45 * RATE).then_some(-offset);
    }
}
