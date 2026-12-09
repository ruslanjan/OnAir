// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl BganReceiver {
    pub(super) fn publish(&mut self, out: &mut RxOutput) {
        let rows = self.rows();
        for c in &self.chans {
            if let Some(d) = &c.demod {
                for (spot, p) in &d.status().sig.primaries {
                    if self.beams.len() < 512 || self.beams.contains_key(spot) {
                        self.beams
                            .insert(*spot, (p.mhz, fbearer_type_name(p.fb_type).to_string()));
                    }
                }
            }
        }
        let (mut bearers, mut gmr) = (0, 0);
        let mut sats: Vec<String> = Vec::new();
        let mut nets: Vec<String> = Vec::new();
        let mut decoded = false;
        let (mut ok, mut bad) = (0u64, 0u64);
        for r in &rows {
            bearers += i32::from(r.kind == 1);
            gmr += i32::from(r.kind == 2);
            decoded |= r.state == 2;
            ok += r.blocks_ok;
            bad += r.blocks_bad;
            if !r.satellite.is_empty() && !sats.contains(&r.satellite) {
                sats.push(r.satellite.clone());
            }
            if !r.plmn.is_empty() && !nets.contains(&r.plmn) {
                nets.push(r.plmn.clone());
            }
        }
        self.locked = decoded;
        self.best_snr = rows.iter().map(|r| r.snr_db).reduce(f32::max);
        let mut text = format!("{} carriers, {} BGAN bearers", rows.len(), bearers);
        if gmr > 0 {
            text += &format!(", {gmr} GMR-2 class");
        }
        if !sats.is_empty() {
            text += &format!(", {}", sats.join(", "));
        }
        if !nets.is_empty() {
            text += &format!(", network {}", nets.join(", "));
        }
        text += &format!(", FEC blocks {ok} good / {bad} bad");
        self.status_text = text;

        let dash = |s: &str| {
            if s.is_empty() {
                "-".to_string()
            } else {
                s.to_string()
            }
        };
        let state_text = |s: i32| match s {
            2 => "decoded",
            1 => "frame sync",
            _ => "searching",
        };
        let freq = |r: &CarrierRow| {
            if r.freq_hz > 0.0 {
                format!("{:.4}", r.freq_hz / 1e6)
            } else {
                format!("{:+.1} kHz", r.offset_hz / 1e3)
            }
        };
        out.tables.push(TableOut {
            key: "carriers".into(),
            title: "BGAN carriers".into(),
            columns: [
                "MHz",
                "Bearer",
                "State",
                "C/N0",
                "Spot",
                "Beam",
                "Satellite",
                "Network",
                "Load",
            ]
            .map(String::from)
            .to_vec(),
            rows: rows
                .iter()
                .map(|r| {
                    vec![
                        freq(r),
                        match r.kind {
                            1 => format!("{} {}", r.bearer, r.subtype),
                            2 => r.bearer.clone(),
                            _ if r.structure_only => "frame structure only".into(),
                            _ => "not identified".into(),
                        },
                        state_text(r.state).into(),
                        if r.cn0_dbhz > 0.0 {
                            format!("{:.1}", r.cn0_dbhz)
                        } else {
                            "-".into()
                        },
                        if r.spot_beam >= 0 {
                            r.spot_beam.to_string()
                        } else {
                            "-".into()
                        },
                        match r.beam_type {
                            0 => "global".into(),
                            1 => "regional".into(),
                            2 => "narrow".into(),
                            _ => "-".into(),
                        },
                        dash(&r.satellite),
                        dash(&r.plmn),
                        if r.load >= 0.0 {
                            format!("{:.0}%", r.load * 100.0)
                        } else {
                            "-".into()
                        },
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "beams".into(),
            title: "Primary bearers announced".into(),
            columns: ["Spot", "MHz", "Bearer"].map(String::from).to_vec(),
            rows: self
                .beams
                .iter()
                .map(|(s, (mhz, b))| vec![s.to_string(), format!("{mhz:.4}"), b.clone()])
                .collect(),
        });
        out.tables.push(TableOut {
            key: "signalling".into(),
            title: "What each carrier broadcasts".into(),
            columns: [
                "MHz",
                "RNC",
                "BCT",
                "Frame",
                "Return MHz",
                "Return bearer",
                "Reserved slots",
                "Connections",
                "PDUs bcast/conn/addr/bad",
                "GPS time",
                "System information",
            ]
            .map(String::from)
            .to_vec(),
            rows: rows
                .iter()
                .filter_map(|r| r.sig.as_ref().map(|s| (r, s)))
                .map(|(r, s)| {
                    vec![
                        freq(r),
                        s.rnc.to_string(),
                        s.bct_id.to_string(),
                        s.frame_no.to_string(),
                        if s.return_mhz > 0.0 {
                            format!("{:.4}", s.return_mhz)
                        } else {
                            "-".into()
                        },
                        if s.return_bearer >= 0 {
                            return_bearer_type_name(s.return_bearer).into()
                        } else {
                            "-".into()
                        },
                        if s.sched_slots_sum > 0 {
                            format!("{}/{}", s.sched_reserved_sum, s.sched_slots_sum)
                        } else {
                            "-".into()
                        },
                        s.connections_listed.to_string(),
                        format!(
                            "{}/{}/{}/{}",
                            s.broadcast_pdus, s.connection_pdus, s.addressed_pdus, s.bad_pdus
                        ),
                        s.utc.map_or("-".into(), |u| {
                            format!(
                                "{:04}-{:02}-{:02} {:02}:{:02}:{:02}",
                                u[0], u[1], u[2], u[3], u[4], u[5]
                            )
                        }),
                        dash(&s.sys_info_index),
                    ]
                })
                .collect(),
        });
    }
}

/// The line without its frame number (a new frame number alone is not news).
pub(super) fn strip_frame(l: &str) -> String {
    let mut out = Vec::new();
    let mut skip = false;
    for w in l.split(' ') {
        if skip {
            skip = false;
            continue;
        }
        if w == "frame" {
            skip = true;
            continue;
        }
        out.push(w);
    }
    out.join(" ")
}

impl Default for BganReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Receiver for BganReceiver {
    fn mode(&self) -> ModeId {
        crate::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            // segments end at the detector's search boundaries, so the plan is made at the same sample
            // whatever the block size
            let n = self.det.to_period_end().max(1).min(iq.len() - i);
            let seg = &iq[i..i + n];
            if self.det.feed(seg) {
                self.plan();
            }
            self.channelize(seg, out);
            i += n;
            if self.det.now() >= self.next_publish {
                self.next_publish = self.det.now() + 0.5;
                self.publish(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.locked,
            level_db: self.det.floor_db() as f32,
            snr_db: self.best_snr,
            text: self.status_text.clone(),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let chans = std::mem::take(&mut self.chans);
        for c in &chans {
            let r = self.row_for(c);
            self.archive_row(r);
        }
        self.det.reset();
        self.next_publish = 0.5;
        self.recent.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::int(
                "max_carriers",
                "Carriers demodulated at once",
                self.max_carriers as i64,
                1,
                16,
            ),
            Param::bool(
                "every_pdu",
                "Log every broadcast PDU (not only changes)",
                self.every_pdu,
            ),
            Param::bool(
                "decode_all",
                "Decode every FEC block (off: only the first of each frame)",
                self.decode_all,
            ),
            Param::text("clear", "Clear results (type yes)", ""),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Unsupported(format!("bad value \"{value}\" for {key}"));
        let parse_bool = |v: &str| match v {
            "true" | "1" | "on" | "yes" => Ok(true),
            "false" | "0" | "off" | "no" => Ok(false),
            _ => Err(bad()),
        };
        match key {
            "max_carriers" => {
                let n: usize = value.trim().parse().map_err(|_| bad())?;
                if !(1..=16).contains(&n) {
                    return Err(bad());
                }
                self.max_carriers = n;
                while self.chans.len() > n {
                    let c = self.chans.pop().expect("non-empty");
                    let r = self.row_for(&c);
                    self.archive_row(r);
                }
            }
            "every_pdu" => self.every_pdu = parse_bool(value)?,
            "decode_all" => {
                self.decode_all = parse_bool(value)?;
                for c in &mut self.chans {
                    if let Some(d) = &mut c.demod {
                        d.set_decode_all(self.decode_all);
                    }
                }
            }
            "clear" => {
                if value.trim() == "yes" {
                    self.archive.clear();
                    self.beams.clear();
                    self.recent.clear();
                    for c in &mut self.chans {
                        if let Some(d) = &mut c.demod {
                            d.reset();
                        }
                    }
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        self.center_hz = if f.is_finite() { f } else { 0.0 };
    }
}
