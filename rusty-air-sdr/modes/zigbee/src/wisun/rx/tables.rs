// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Wi-SUN FAN monitor. Port of core/src/wisun/wisun_rx.cpp.
//
// A polyphase filter bank cuts the input into bins of about 300 kHz (each at twice the bin rate). A burst detector per bin
// (smoothed power against a slow floor) collects each burst with some look-back; at its end the burst is demodulated on every
// band-plan channel of that bin, at every FSK mode the channel carries (fastest first): mixed to the channel, low-pass filtered,
// FM-discriminated, the 0101 preamble and the start-of-frame delimiter searched at eight sample phases, then the PHR and the
// PSDU sliced with a decision-directed level and timing. PN9 de-whitening, the FCS (a 4-octet FCS with up to 14 weak bits
// flipped by syndrome search) and the MAC / Wi-SUN IE parser (rust/rusty_air_sdr_wisun). One decode per frame; tables of frames, PANs,
// nodes and links. Everything runs in input order (no worker thread), so any block split gives the same decodes.

use super::*;

impl WisunReceiver {
    pub(super) fn tables(&self, out: &mut RxOutput) {
        let s = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "frames".into(),
            title: "Frames".into(),
            columns: s(&[
                "Time s",
                "MHz",
                "Ch",
                "kbit/s",
                "Type",
                "Source",
                "Destination",
                "PAN",
                "Bytes",
                "RSSI dB",
                "SNR dB",
                "IEs",
                "Info",
            ]),
            rows: self
                .log
                .iter()
                .map(|r| {
                    vec![
                        format!("{:.3}", r.sec),
                        format!("{:.3}", r.mhz),
                        if r.channel >= 0 {
                            r.channel.to_string()
                        } else {
                            "-".into()
                        },
                        (r.br / 1000).to_string(),
                        r.kind.clone(),
                        r.src.clone(),
                        r.dst.clone(),
                        r.pan.map_or("-".into(), |p| format!("0x{p:04X}")),
                        r.len.to_string(),
                        format!("{:.1}", r.rssi),
                        format!("{:.1}", r.snr),
                        r.ies.clone(),
                        r.info.clone(),
                    ]
                })
                .collect(),
        });
        let mut pans: Vec<&PanRow> = self.pans.iter().collect();
        pans.sort_by(|a, b| b.last.total_cmp(&a.last));
        out.tables.push(TableOut {
            key: "pans".into(),
            title: "PANs".into(),
            columns: s(&[
                "PAN",
                "Network name",
                "Packets",
                "Nodes",
                "PAN size",
                "PAN version",
                "Border router",
                "Unicast",
                "Broadcast",
                "PHY modes",
                "RSSI dB",
            ]),
            rows: pans
                .iter()
                .map(|p| {
                    vec![
                        format!("0x{:04X}", p.pan),
                        p.net_name.clone(),
                        p.packets.to_string(),
                        self.nodes
                            .iter()
                            .filter(|n| n.pan == Some(p.pan))
                            .count()
                            .to_string(),
                        if p.pan_size >= 0 {
                            p.pan_size.to_string()
                        } else {
                            String::new()
                        },
                        if p.pan_version >= 0 {
                            p.pan_version.to_string()
                        } else {
                            String::new()
                        },
                        p.border_router.clone(),
                        p.unicast.clone(),
                        p.broadcast.clone(),
                        p.phy_modes.clone(),
                        format!("{:.1}", p.rssi),
                    ]
                })
                .collect(),
        });
        let mut nodes: Vec<&NodeRow> = self.nodes.iter().collect();
        nodes.sort_by(|a, b| b.last.total_cmp(&a.last));
        out.tables.push(TableOut {
            key: "nodes".into(),
            title: "Nodes".into(),
            columns: s(&[
                "EUI-64",
                "Vendor",
                "Role",
                "PAN",
                "Packets",
                "Encrypted",
                "Frame counter",
                "RSSI dB",
                "SNR dB",
                "Last MHz",
                "Routing cost",
                "Authenticator",
                "EAP",
                "Unicast",
                "Last",
            ]),
            rows: nodes
                .iter()
                .map(|n| {
                    vec![
                        eui_text(n.eui),
                        vendor_of_ext(n.eui).to_string(),
                        n.role.clone(),
                        n.pan.map_or(String::new(), |p| format!("0x{p:04X}")),
                        n.packets.to_string(),
                        n.encrypted.to_string(),
                        if n.encrypted > 0 {
                            n.frame_counter.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.1}", n.rssi),
                        format!("{:.1}", n.snr),
                        if n.last_mhz > 0.0 {
                            format!("{:.3}", n.last_mhz)
                        } else {
                            String::new()
                        },
                        if n.packets > 0 && n.routing_cost >= 0 && !n.unicast.is_empty() {
                            n.routing_cost.to_string()
                        } else {
                            String::new()
                        },
                        n.authenticator.clone(),
                        n.eap.clone(),
                        n.unicast.clone(),
                        n.info.clone(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "links".into(),
            title: "Links".into(),
            columns: s(&["From", "To", "Frames", "Acks", "RSL dBm", "RSSI dB"]),
            rows: self
                .links
                .iter()
                .map(|l| {
                    vec![
                        eui_text(l.src),
                        eui_text(l.dst),
                        l.frames.to_string(),
                        l.acks.to_string(),
                        l.rsl.map_or(String::new(), |v| v.to_string()),
                        if l.frames > 0 {
                            format!("{:.1}", l.rssi)
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for WisunReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.lock_hold
            .count(self.ok, iq.len() as f64 / self.rate.max(1.0));
        if iq.is_empty() {
            return;
        }
        let mut pw = 0f64;
        for x in iq {
            if x.re.is_finite() && x.im.is_finite() {
                pw += (x.re as f64).powi(2) + (x.im as f64).powi(2);
            }
        }
        self.level = (10.0 * (pw / iq.len() as f64 + 1e-20).log10()) as f32;
        self.n_in += iq.len() as i64;
        if !self.running {
            return;
        }
        let before = self.ok;
        for x in iq {
            let (re, im) = if x.re.is_finite() && x.im.is_finite() {
                (x.re, x.im)
            } else {
                (0.0, 0.0)
            };
            self.xr.push(re);
            self.xi.push(im);
            if self.x_pos + self.n_taps <= self.xr.len() {
                self.pfb_frame();
                self.x_pos += self.dd;
            }
        }
        if self.x_pos > 65536 {
            self.xr.drain(..self.x_pos);
            self.xi.drain(..self.x_pos);
            self.x_pos = 0;
        }
        out.decodes.append(&mut self.pending);
        if self.ok != before {
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let text = if !self.running {
            "Wi-SUN needs 2 Msps or more".to_string()
        } else {
            format!(
                "{} ({}), {} channels; {} frames ({} encrypted, {} corrected, {} FCS bad, {} FEC, {} mode switch), {} PANs, {} nodes",
                self.band_name,
                self.region,
                self.chans.len(),
                self.ok,
                self.encrypted,
                self.corrected,
                self.bad,
                self.fec,
                self.mode_switches,
                self.pans.len(),
                self.nodes.len()
            )
        };
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: self.level,
            snr_db: (self.ok > 0).then_some(self.snr_avg as f32),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.log.clear();
        self.pans.clear();
        self.nodes.clear();
        self.node_idx.clear();
        self.links.clear();
        self.pending.clear();
        self.ok = 0;
        self.bad = 0;
        self.fec = 0;
        self.corrected = 0;
        self.mode_switches = 0;
        self.bursts = 0;
        self.encrypted = 0;
        self.snr_avg = 0.0;
        self.setup();
    }

    fn params(&self) -> Vec<Param> {
        let mut choices: Vec<&str> = vec!["auto"];
        choices.extend(BAND_PLANS.iter().map(|b| b.id));
        let v = if self.region_set.is_empty() {
            "auto"
        } else {
            self.region_set.as_str()
        };
        vec![Param::choice("region", "Band plan", v, &choices)]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "region" => {
                let v = if value == "auto" {
                    String::new()
                } else {
                    value.to_string()
                };
                if !v.is_empty() && band_plan(&v).is_none() {
                    return Err(Error::Format(format!("\"{value}\": no such band plan")));
                }
                if v != self.region_set {
                    self.region_set = v;
                    self.setup();
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        let c = if c.is_finite() { c } else { 0.0 };
        if c != self.centre {
            self.centre = c;
            self.setup();
        }
    }
}
