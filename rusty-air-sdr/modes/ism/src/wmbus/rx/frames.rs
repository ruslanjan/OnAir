// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver: the channel plan, finished frames, the meters and the tables.

use super::*;

impl WmbusReceiver {
    pub(super) fn rebuild(&mut self) {
        self.chans.clear();
        self.n_in = 0;
        self.done.clear();
        self.changed = true;
        if self.rate.is_nan() || self.rate < super::super::MIN_RATE - 1.0 {
            return;
        }
        for mut d in proto::channel_plan(self.centre, self.rate) {
            // a FIR decimator (the C++ integrates and dumps, which lets the R2 channels 60 kHz apart alias onto each other)
            let dec = (self.rate / d.fs_out).round().max(1.0) as usize;
            d.fs_out = self.rate / dec as f64;
            let taps = if d.wide {
                lowpass(16 * dec + 1, (0.3 * d.fs_out / self.rate).min(0.45))
            } else {
                lowpass(8 * dec + 1, (0.42 * d.fs_out / self.rate).min(0.45))
            };
            let ddc = Ddc::new(self.rate, d.freq_hz - self.centre, dec, taps);
            let slowest = d
                .phys
                .iter()
                .map(|&p| proto::phy_spec(p).chip_rate)
                .fold(1e9, f64::min);
            let mut chips = Vec::new();
            let mut tc_done = false;
            for &p in &d.phys {
                let tc = p == Phy::T1 || p == Phy::C1A;
                if tc && tc_done {
                    continue;
                }
                tc_done |= tc;
                chips.push(Chip {
                    phy: if p == Phy::C1A { Phy::T1 } else { p },
                    tc,
                    sps: d.fs_out / proto::phy_spec(p).chip_rate,
                    phase: 0.0,
                    acc_sum: 0.0,
                    acc_n: 0,
                    prev_slice: false,
                    sh: 0,
                    seen: 0,
                    collecting: false,
                    invert: false,
                    coding: Coding::Nrz,
                    format_b: false,
                    pend: Vec::new(),
                    decided: false,
                    chip_idx: 0,
                    sym_acc: 0,
                    nib: None,
                    man_prev: None,
                    sym_soft: [0.0; 6],
                    sym_n: 0,
                    bad_sym: 0,
                    bytes: Vec::new(),
                    need: 0,
                    rssi: -200.0,
                    cfo_hz: 0.0,
                });
            }
            let q = [0.5412, 1.3066];
            self.chans.push(Chan {
                ddc,
                tmp: Vec::with_capacity(2),
                k: 0,
                bq: [
                    Biquad::lowpass(d.lpf_hz, d.fs_out, q[0]),
                    Biquad::lowpass(d.lpf_hz, d.fs_out, q[1]),
                ],
                si: [[0.0; 2]; 2],
                sq: [[0.0; 2]; 2],
                prev: None,
                dc: 0.0,
                dc_alpha: 1.0 / (4.0 * d.fs_out / slowest),
                p_slow: 0.0,
                p_fast: 0.0,
                fast_alpha: 1.0 / (16.0 * d.fs_out / slowest),
                noise: 0.0,
                n_coll: 0,
                chips,
                frames: 0,
                bad: 0,
                norm: 1.0 / (2.0 * PI * proto::phy_spec(d.phys[0]).dev_hz / d.fs_out),
                def: d,
            });
        }
    }

    pub(super) fn finish(&mut self, out: &mut RxOutput) {
        let done = std::mem::take(&mut self.done);
        for d in done {
            let (f, ok) = proto::parse_frame(&d.bytes, d.format_b);
            let now = self.now();
            let mhz = self.chans.get(d.chan).map_or(0.0, |c| c.def.freq_hz / 1e6);
            if !ok {
                self.bad += 1;
                if let Some(c) = self.chans.get_mut(d.chan) {
                    c.bad += 1;
                }
                continue;
            }
            self.ok += 1;
            if let Some(c) = self.chans.get_mut(d.chan) {
                c.frames += 1;
            }
            self.last_good = now;
            self.level_db = d.rssi;
            self.snr_db = Some(match self.snr_db {
                None => d.snr,
                Some(s) => 0.8 * s + 0.2 * d.snr,
            });
            let summary_data = if let Some(w) = &f.wize {
                format!(
                    "Wize v{} net {} app {} msg {}, time stamp {}, {}",
                    w.vers,
                    w.netw_id,
                    w.app,
                    w.cpt,
                    w.tstamp,
                    if w.key_sel != 0 {
                        "L7 encrypted"
                    } else {
                        "L7 in clear"
                    }
                )
            } else if f.encrypted {
                "encrypted payload".to_string()
            } else if f.records.is_empty() {
                if f.payload.is_empty() {
                    "no data".to_string()
                } else if f.has_mfr_data {
                    "manufacturer data".to_string()
                } else {
                    f.ci_name.to_string()
                }
            } else {
                f.records
                    .iter()
                    .take(4)
                    .map(|r| format!("{} {}", r.quantity, r.value))
                    .collect::<Vec<_>>()
                    .join("; ")
            };
            if f.encrypted {
                self.enc += 1;
            }
            let mut dec = Decode::new(
                self.mode,
                format!(
                    "{} {} {} ({}): {}",
                    proto::phy_name(d.phy),
                    f.mfr,
                    f.id,
                    f.type_name,
                    summary_data
                ),
            )
            .field("mode", proto::phy_name(d.phy))
            .field("manufacturer", &f.mfr)
            .field("id", &f.id)
            .field("type", f.type_name)
            .field("version", f.version)
            .field("c", format!("{:02X} {}", f.c, f.c_name))
            .field("ci", format!("{:02X} {}", f.ci, f.ci_name))
            .field("encrypted", f.encrypted);
            if f.short_header || f.long_header {
                dec = dec.field("access", f.acc).field("status", &f.status_text);
            }
            if let Some(w) = &f.wize {
                dec = dec
                    .field("wize_version", w.vers)
                    .field("wize_network", w.netw_id)
                    .field("wize_app", w.app)
                    .field("wize_counter", w.cpt)
                    .field("wize_key_selector", w.key_sel)
                    .field("wize_timestamp", w.tstamp);
            }
            for (i, r) in f.records.iter().enumerate().take(40) {
                let key = if r.note.is_empty() {
                    format!("{}. {}", i + 1, r.quantity)
                } else {
                    format!("{}. {} ({})", i + 1, r.quantity, r.note)
                };
                dec = dec.field(&key, &r.value);
            }
            if f.has_mfr_data {
                dec = dec.field("manufacturer_data", true);
            }
            dec = dec
                .field("frequency_mhz", format!("{mhz:.4}"))
                .field("rssi_db", format!("{:.1}", d.rssi))
                .field("snr_db", format!("{:.1}", d.snr))
                .field("cfo_khz", format!("{:.1}", d.cfo_hz / 1e3))
                .field("time_s", format!("{now:.3}"))
                .field("hex", f.hex());
            out.decodes.push(dec);
            let pos = self
                .meters
                .iter()
                .position(|m| m.id == f.id && m.mfr == f.mfr && m.typ == f.type_name);
            let m = match pos {
                Some(p) => &mut self.meters[p],
                None => {
                    if self.meters.len() >= DEV_MAX {
                        // drop the one heard longest ago
                        if let Some((p, _)) = self
                            .meters
                            .iter()
                            .enumerate()
                            .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                        {
                            self.meters.remove(p);
                        }
                    }
                    self.meters.push(Meter {
                        mfr: f.mfr.clone(),
                        id: f.id.clone(),
                        typ: f.type_name,
                        version: 0,
                        phy: d.phy,
                        count: 0,
                        last_sec: now,
                        rssi: d.rssi,
                        encrypted: false,
                        status: String::new(),
                        last: String::new(),
                    });
                    self.meters.last_mut().expect("just pushed")
                }
            };
            m.version = f.version;
            m.phy = d.phy;
            m.count += 1;
            m.last_sec = now;
            m.rssi = d.rssi;
            m.encrypted = f.encrypted;
            m.status = f.status_text.clone();
            m.last = summary_data;
            self.changed = true;
        }
    }

    pub(super) fn tables(&self, out: &mut RxOutput) {
        let now = self.now();
        let col = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let mut ms: Vec<&Meter> = self.meters.iter().collect();
        ms.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        out.tables.push(TableOut {
            key: "meters".into(),
            title: "Wireless M-Bus meters".into(),
            columns: col(&[
                "Manufacturer",
                "ID",
                "Type",
                "Version",
                "Mode",
                "Frames",
                "RSSI dB",
                "Encrypted",
                "Status",
                "Last reading",
                "Age s",
            ]),
            rows: ms
                .iter()
                .map(|m| {
                    vec![
                        m.mfr.clone(),
                        m.id.clone(),
                        m.typ.to_string(),
                        m.version.to_string(),
                        proto::phy_name(m.phy).to_string(),
                        m.count.to_string(),
                        format!("{:.1}", m.rssi),
                        if m.encrypted { "yes" } else { "no" }.into(),
                        m.status.clone(),
                        m.last.clone(),
                        format!("{:.0}", now - m.last_sec),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "channels".into(),
            title: "Channels".into(),
            columns: col(&["Frequency MHz", "Modes", "Level dB", "Frames", "CRC failed"]),
            rows: self
                .chans
                .iter()
                .map(|c| {
                    let mut modes = Vec::new();
                    for &p in &c.def.phys {
                        modes.push(match p {
                            Phy::T1 => "T1",
                            Phy::C1A => "C1",
                            _ => proto::phy_name(p),
                        });
                    }
                    vec![
                        format!("{:.4}", c.def.freq_hz / 1e6),
                        modes.join(" "),
                        format!("{:.1}", to_db(c.p_slow)),
                        c.frames.to_string(),
                        c.bad.to_string(),
                    ]
                })
                .collect(),
        });
    }
}
