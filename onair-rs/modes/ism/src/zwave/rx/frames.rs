// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Bursts and frames: the networks, the nodes and the tables.

use super::*;

impl ZwaveReceiver {
    pub(super) fn burst_done(&mut self, gi: usize, out: &mut RxOutput) {
        let g = &self.groups[gi];
        let fs = g.chan_rate;
        let l = g.cur.len();
        if l < 400 {
            return;
        }
        self.bursts += 1;
        let mut d = vec![0f32; l];
        for i in 1..l {
            d[i] = ((g.cur[i] * g.cur[i - 1].conj()).arg() as f64 * fs / (2.0 * PI)) as f32;
        }
        let a = g.s0 + (0.0004 * fs) as usize;
        let e = l.min(g.s0 + (0.0024 * fs) as usize);
        let mut cfo = 0.0;
        if e > a + 20 {
            cfo = d[a..e].iter().map(|&v| v as f64).sum::<f64>() / (e - a) as f64;
        }
        for v in d.iter_mut() {
            *v -= cfo as f32;
        }
        let pb = l.min(g.s0 + (0.0004 * fs) as usize);
        let pend = if l > 200 { l - 160 } else { l };
        let (mut pw, mut np) = (0f64, 0usize);
        for v in &g.cur[pb.min(pend)..pend] {
            pw += v.norm_sqr() as f64;
            np += 1;
        }
        let pw = if np > 0 { pw / np as f64 } else { 0.0 };
        let level_db = (10.0 * (pw + 1e-20).log10()) as f32;
        let snr = (10.0
            * (pw / (g.nz_at_start as f64).max(1e-20) - 1.0)
                .max(1e-3)
                .log10()) as f32;
        let mut best = None;
        let mut saw = false;
        for r in 1..=3 {
            if g.mask & (1 << r) == 0 {
                continue;
            }
            let mut sof = false;
            let mut dec = if self.tone_chips {
                decode_rate(&d, a, r, fs, Some((&g.cur, cfo)), &mut sof)
            } else {
                None
            };
            if dec.is_none() {
                dec = decode_rate(&d, a, r, fs, None, &mut sof);
            }
            if dec.is_some() {
                best = dec;
                break;
            }
            saw |= sof;
        }
        let mhz = g.mhz;
        match best {
            Some(dec) => self.add_frame(mhz, dec, level_db, snr, cfo, out),
            None => {
                if saw {
                    self.bad += 1;
                }
            }
        }
    }

    pub(super) fn add_frame(
        &mut self,
        mhz: f64,
        dec: Decoded,
        level_db: f32,
        snr: f32,
        cfo: f64,
        out: &mut RxOutput,
    ) {
        let f = &dec.f;
        let now = self.now();
        self.ok += 1;
        self.last_good = now;
        self.level_db = level_db;
        self.snr_ema = Some(match self.snr_ema {
            None => snr,
            Some(s) => 0.8 * s + 0.2 * snr,
        });
        let enc = proto::encryption(&f.payload);
        if enc == 1 {
            self.enc_s0 += 1;
        } else if enc == 2 {
            self.enc_s2 += 1;
        }
        let home = format!("{:08X}", f.home_id);
        let dst = if f.header_type == HDR_MULTICAST {
            f.group
                .iter()
                .map(|g| g.to_string())
                .collect::<Vec<_>>()
                .join(",")
        } else {
            proto::node_text(f.dst)
        };
        let kind = if f.routed {
            "routed"
        } else {
            proto::header_name(f.header_type)
        };
        let text = proto::describe(f);
        let summary = format!(
            "{home} {} > {dst} {kind}{}{text}",
            f.src,
            if text.is_empty() { "" } else { ": " }
        );
        out.decodes.push(
            Decode::new(self.mode, summary)
                .field("home_id", &home)
                .field("source", f.src)
                .field("destination", &dst)
                .field("frame", kind)
                .field(
                    "rate",
                    format!(
                        "R{} ({:.1} kbit/s)",
                        dec.rate,
                        proto::bit_rate(dec.rate) / 1e3
                    ),
                )
                .field("sequence", f.seq)
                .field("ack_requested", f.ack_req)
                .field("encryption", ["none", "S0", "S2"][enc as usize])
                .field("command", &text)
                .field("frequency_mhz", format!("{mhz:.3}"))
                .field("cfo_khz", format!("{:.1}", cfo / 1e3))
                .field("level_db", format!("{level_db:.1}"))
                .field("snr_db", format!("{snr:.1}"))
                .field("hex", proto::hex(&dec.mpdu)),
        );
        let nt = self.nets.entry(f.home_id).or_default();
        nt.frames += 1;
        if enc != 0 {
            nt.encrypted += 1;
        }
        nt.last_sec = now;
        if f.src == 1 {
            nt.controller = true;
        }
        let s = self.nodes.entry((f.home_id, f.src)).or_default();
        s.sent += 1;
        if enc != 0 {
            s.encrypted += 1;
        }
        s.rate = dec.rate;
        s.last_sec = now;
        if !f.payload.is_empty() && f.header_type != HDR_ACK && !f.routed {
            let n = proto::cc_name(f.payload[0]);
            s.last_cc = if n.is_empty() {
                format!("0x{:02X}", f.payload[0])
            } else {
                n.to_owned()
            };
        }
        let dsts: Vec<i32> = if f.header_type == HDR_MULTICAST {
            f.group.clone()
        } else {
            vec![f.dst]
        };
        for dn in dsts {
            if (1..=232).contains(&dn) {
                self.nodes
                    .entry((f.home_id, dn as u8))
                    .or_default()
                    .received += 1;
            }
        }
        while self.nets.len() > NET_MAX {
            let k = *self
                .nets
                .iter()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                .map(|e| e.0)
                .unwrap_or(&0);
            self.nets.remove(&k);
        }
        while self.nodes.len() > NODE_MAX {
            let k = *self
                .nodes
                .iter()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                .map(|e| e.0)
                .unwrap_or(&(0, 0));
            self.nodes.remove(&k);
        }
        self.changed = true;
    }

    pub(super) fn tables(&self, out: &mut RxOutput) {
        let now = self.now();
        let col = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "networks".into(),
            title: "Z-Wave networks".into(),
            columns: col(&[
                "Home ID",
                "Frames",
                "Encrypted",
                "Nodes",
                "Controller heard",
                "Age s",
            ]),
            rows: self
                .nets
                .iter()
                .map(|(h, n)| {
                    vec![
                        format!("{h:08X}"),
                        n.frames.to_string(),
                        n.encrypted.to_string(),
                        self.nodes.keys().filter(|k| k.0 == *h).count().to_string(),
                        if n.controller { "yes" } else { "no" }.into(),
                        format!("{:.0}", now - n.last_sec),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "nodes".into(),
            title: "Z-Wave nodes".into(),
            columns: col(&[
                "Home ID",
                "Node",
                "Role",
                "Sent",
                "Received",
                "Encrypted",
                "Rate",
                "Last command class",
                "Age s",
            ]),
            rows: self
                .nodes
                .iter()
                .map(|((h, id), n)| {
                    vec![
                        format!("{h:08X}"),
                        id.to_string(),
                        if *id == 1 { "controller" } else { "node" }.into(),
                        n.sent.to_string(),
                        n.received.to_string(),
                        n.encrypted.to_string(),
                        if n.rate > 0 {
                            format!("R{}", n.rate)
                        } else {
                            String::new()
                        },
                        n.last_cc.clone(),
                        if n.sent > 0 {
                            format!("{:.0}", now - n.last_sec)
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        });
    }
}
