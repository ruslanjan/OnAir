// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver: the node and message tables.

use super::*;

impl MeshReceiver {
    pub(super) fn node(&mut self, id: &str) -> &mut NodeRow {
        if let Some(&i) = self.node_idx.get(id) {
            return &mut self.nodes[i];
        }
        if self.nodes.len() >= NODE_CAP {
            let old = (0..self.nodes.len())
                .min_by(|&a, &b| self.nodes[a].last.total_cmp(&self.nodes[b].last))
                .unwrap_or(0);
            self.nodes.remove(old);
            self.node_idx = self
                .nodes
                .iter()
                .enumerate()
                .map(|(i, n)| (n.id.clone(), i))
                .collect();
        }
        self.nodes.push(NodeRow {
            id: id.to_owned(),
            battery: -1.0,
            voltage: -1.0,
            hops: -1,
            ..NodeRow::default()
        });
        self.node_idx.insert(id.to_owned(), self.nodes.len() - 1);
        self.nodes.last_mut().expect("just pushed")
    }

    pub(super) fn update_tables(&mut self, t: f64, f: &RxFrame, p: &Packet) {
        let heard = |n: &mut NodeRow| {
            n.packets += 1;
            n.snr = f.snr_db;
            n.last = t;
        };
        // the sender: Meshtastic names it in every packet, APRS / MeshCom by call, LoRaWAN by DevAddr or DevEUI
        let sender = match self.cfg.proto {
            Proto::MeshCore => None,
            Proto::Lorawan => p
                .fields
                .iter()
                .find(|(k, _)| k == "DevAddr" || k == "DevEUI")
                .map(|(_, v)| v.clone()),
            _ => (!p.from.is_empty()).then(|| p.from.clone()),
        };
        if let Some(id) = sender {
            let hops = p.hops;
            let pos = p.position;
            let proto = self.cfg.proto;
            let kind = p.kind.clone();
            let fields = p.fields.clone();
            let n = self.node(&id);
            heard(n);
            if hops >= 0 && proto == Proto::Meshtastic {
                n.hops = hops;
            }
            if proto != Proto::Meshtastic {
                if let Some(pp) = pos {
                    n.pos = Some(pp);
                }
                n.detail = kind;
            }
            if proto == Proto::Lorawan {
                let get = |k: &str| {
                    fields
                        .iter()
                        .find(|(a, _)| a == k)
                        .map(|(_, v)| v.clone())
                        .unwrap_or_default()
                };
                n.name = [get("network"), get("vendor")]
                    .into_iter()
                    .find(|s| !s.is_empty())
                    .unwrap_or_default();
                let fc = get("FCnt");
                n.detail = if fc.is_empty() {
                    p.kind.clone()
                } else {
                    format!("{}, FCnt {fc}", p.kind)
                };
            }
            self.nodes_changed = true;
        }
        for u in &p.nodes {
            if u.id.is_empty() {
                continue;
            }
            let proto = self.cfg.proto;
            let hops = p.hops;
            let n = self.node(&u.id);
            if proto == Proto::MeshCore {
                heard(n);
                if hops >= 0 {
                    n.hops = hops;
                }
            }
            if !u.long_name.is_empty() {
                n.name = u.long_name.clone();
            }
            if !u.short_name.is_empty() {
                n.short = u.short_name.clone();
            }
            if !u.hw.is_empty() {
                n.hw = u.hw.clone();
            }
            if !u.role.is_empty() {
                n.role = u.role.clone();
            }
            if let Some((la, lo, _)) = u.pos {
                n.pos = Some((la, lo));
            }
            if u.battery_pct >= 0.0 {
                n.battery = u.battery_pct;
            }
            if u.voltage >= 0.0 {
                n.voltage = u.voltage;
            }
            if let Some((tc, h, hpa)) = u.env {
                n.detail = format!("{tc:.1} C, {h:.0} %, {hpa:.1} hPa");
            }
            if let Some(ok) = u.signature_ok {
                n.detail = if ok {
                    "signature OK".into()
                } else {
                    "signature BAD".into()
                };
            }
            self.nodes_changed = true;
        }
        for m in &p.messages {
            // a message relayed by several nodes arrives several times: keep the first
            let key = format!(
                "{}|{}|{}|{}",
                m.from,
                m.packet_id,
                m.sender_time,
                if m.packet_id != 0 { "" } else { &m.text }
            );
            if !self.msg_seen.insert(key) {
                continue;
            }
            if self.msg_seen.len() > 4000 {
                self.msg_seen.clear();
            }
            if self.msgs.len() >= MSG_CAP {
                self.msgs.pop_front();
            }
            self.msgs.push_back(MsgRow {
                time: t,
                channel: m.channel.clone(),
                from: m.from.clone(),
                to: m.to.clone(),
                text: m.text.chars().take(240).collect(),
                hops: m.hops,
            });
            self.msgs_changed = true;
        }
    }

    pub(super) fn tables(&mut self, out: &mut RxOutput) {
        let id = self.cfg.id.0;
        let name = self.cfg.proto.name();
        if self.nodes_changed {
            self.nodes_changed = false;
            let opt = |v: f64, prec: usize| {
                if v >= 0.0 {
                    format!("{v:.prec$}")
                } else {
                    String::new()
                }
            };
            let rows = self
                .nodes
                .iter()
                .map(|n| {
                    vec![
                        n.id.clone(),
                        n.name.clone(),
                        n.short.clone(),
                        n.hw.clone(),
                        n.role.clone(),
                        n.pos.map(|p| format!("{:.5}", p.0)).unwrap_or_default(),
                        n.pos.map(|p| format!("{:.5}", p.1)).unwrap_or_default(),
                        opt(n.battery, 0),
                        opt(n.voltage, 2),
                        n.detail.clone(),
                        format!("{:.1}", n.snr),
                        n.packets.to_string(),
                        if n.hops >= 0 {
                            n.hops.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.1}", n.last),
                    ]
                })
                .collect();
            let cols = [
                "ID",
                "Name",
                "Short",
                "Hardware",
                "Role",
                "Lat",
                "Lon",
                "Battery %",
                "Voltage",
                "Detail",
                "SNR dB",
                "Packets",
                "Hops",
                "Last heard s",
            ];
            out.tables.push(TableOut {
                key: format!("{id}_nodes"),
                title: format!("{name} nodes"),
                columns: cols.iter().map(|s| (*s).to_owned()).collect(),
                rows,
            });
        }
        if self.msgs_changed {
            self.msgs_changed = false;
            let rows = self
                .msgs
                .iter()
                .map(|m| {
                    vec![
                        format!("{:.1}", m.time),
                        m.channel.clone(),
                        m.from.clone(),
                        m.to.clone(),
                        m.text.clone(),
                        if m.hops >= 0 {
                            m.hops.to_string()
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect();
            out.tables.push(TableOut {
                key: format!("{id}_messages"),
                title: format!("{name} messages"),
                columns: ["Time s", "Channel", "From", "To", "Text", "Hops"]
                    .iter()
                    .map(|s| (*s).to_owned())
                    .collect(),
                rows,
            });
        }
    }
}

impl Receiver for MeshReceiver {
    fn mode(&self) -> ModeId {
        self.cfg.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.dirty {
            self.rebuild();
        }
        // non-finite samples become zero and huge ones are clipped, so no power sum can overflow
        self.pend.extend(iq.iter().map(|x| {
            if x.re.is_finite() && x.im.is_finite() {
                Complex32::new(x.re.clamp(-1e4, 1e4), x.im.clamp(-1e4, 1e4))
            } else {
                Complex32::default()
            }
        }));
        let mut at = 0;
        while self.pend.len() - at >= BLOCK {
            let blk: Vec<Complex32> = self.pend[at..at + BLOCK].to_vec();
            self.process_block(&blk, out);
            at += BLOCK;
        }
        self.pend.drain(..at);
        self.tables(out);
    }

    fn status(&self) -> RxStatus {
        let now = self.n_proc as f64 / self.cfg.rate;
        let busy = self
            .chans
            .iter()
            .any(|c| c.decs.iter().any(|d| d.dm.busy()));
        RxStatus {
            locked: busy || now - self.last_good_t < 10.0,
            level_db: self.last_level,
            snr_db: self.last_snr,
            text: format!(
                "{}; {} frames, {} CRC errors, {} nodes, {} messages",
                self.plan_text,
                self.n_frames,
                self.n_crc_bad,
                self.nodes.len(),
                self.msgs.len()
            ),
            decodes: self.n_good,
        }
    }

    fn reset(&mut self) {
        self.pend.clear();
        self.dirty = true;
    }

    fn params(&self) -> Vec<Param> {
        let mut v = Vec::new();
        match self.cfg.proto {
            Proto::Meshtastic => {
                v.push(Param::choice(
                    "region",
                    "Region",
                    &self.region,
                    &presets::meshtastic_regions(),
                ));
                v.push(Param::choice(
                    "preset",
                    "Modem preset",
                    &self.preset,
                    &presets::meshtastic_presets(),
                ));
                v.push(Param::bool(
                    "all_presets",
                    "Also the other presets of the region",
                    self.all_presets,
                ));
                v.push(Param::text(
                    "channels",
                    "Channels (name=base64 key; ...)",
                    &self.channels,
                ));
            }
            Proto::MeshCore => {
                v.push(Param::choice(
                    "region",
                    "Region",
                    &self.region,
                    CORE_REGIONS,
                ));
                let mut opts = vec![ALL];
                opts.extend(CORE_PRESETS.iter().map(|p| p.title));
                v.push(Param::choice(
                    "preset",
                    "Preset (All: every preset of the region)",
                    &self.preset,
                    &opts,
                ));
                v.push(Param::text(
                    "channels",
                    "Channels (#hashtag or name=secret; ...)",
                    &self.channels,
                ));
                v.push(Param::bool(
                    "directory",
                    "Try the known public hashtag channels",
                    self.directory,
                ));
            }
            Proto::LoraAprs | Proto::MeshCom => {
                let ps = if self.cfg.proto == Proto::LoraAprs {
                    presets::lora_aprs_presets()
                } else {
                    presets::meshcom_presets()
                };
                let mut opts = vec![ALL.to_owned()];
                opts.extend(ps.into_iter().map(|s| s.name));
                let o: Vec<&str> = opts.iter().map(String::as_str).collect();
                v.push(Param::choice(
                    "preset",
                    "Preset (All: every one inside the band)",
                    &self.preset,
                    &o,
                ));
            }
            Proto::Lorawan => v.push(Param::choice(
                "region",
                "Region",
                &self.region,
                &["EU868", "US915"],
            )),
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        match key {
            "region" => self.region = value.to_owned(),
            "preset" => self.preset = value.to_owned(),
            "all_presets" => self.all_presets = value == "true",
            "channels" | "directory" => {
                let (old_c, old_d) = (self.channels.clone(), self.directory);
                if key == "channels" {
                    self.channels = value.chars().take(4096).collect();
                } else {
                    self.directory = value == "true";
                }
                if let Err(e) = self.rebuild_keys() {
                    self.channels = old_c;
                    self.directory = old_d;
                    let _ = self.rebuild_keys();
                    return Err(e);
                }
                return Ok(());
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        self.dirty = true;
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() && f > 0.0 && (f - self.tuned_hz).abs() > 0.5 {
            self.tuned_hz = f;
            self.dirty = true;
        }
    }
}
