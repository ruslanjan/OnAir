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

pub(super) fn role_rank(r: &str) -> i32 {
    match r {
        "node" => 0,
        "LFN" => 1,
        "joining" => 2,
        "router" => 3,
        "border router" => 4,
        _ => -1,
    }
}

pub(super) fn set_role(n: &mut NodeRow, role: &str) {
    if role_rank(role) > role_rank(&n.role) {
        n.role = role.to_string();
    }
}

impl WisunReceiver {
    // ---------------------------------------------------------------- tables

    pub(super) fn node(&mut self, eui: u64) -> &mut NodeRow {
        if !self.node_idx.contains_key(&eui) {
            if self.nodes.len() >= NODE_MAX
                && let Some(old) = (0..self.nodes.len())
                    .min_by(|&a, &b| self.nodes[a].last.total_cmp(&self.nodes[b].last))
            {
                self.nodes.remove(old);
                self.node_idx = self
                    .nodes
                    .iter()
                    .enumerate()
                    .map(|(i, n)| (n.eui, i))
                    .collect();
            }
            self.nodes.push(NodeRow {
                eui,
                ..NodeRow::default()
            });
            self.node_idx.insert(eui, self.nodes.len() - 1);
        }
        let i = self.node_idx[&eui];
        &mut self.nodes[i]
    }

    pub(super) fn link(&mut self, a: u64, b: u64) -> &mut LinkRow {
        let i = match self.links.iter().position(|l| l.src == a && l.dst == b) {
            Some(i) => i,
            None => {
                if self.links.len() >= LINK_MAX
                    && let Some(old) = (0..self.links.len())
                        .min_by(|&x, &y| self.links[x].last.total_cmp(&self.links[y].last))
                {
                    self.links.remove(old);
                }
                self.links.push(LinkRow {
                    src: a,
                    dst: b,
                    ..LinkRow::default()
                });
                self.links.len() - 1
            }
        };
        &mut self.links[i]
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn accept(
        &mut self,
        psdu: &[u8],
        fcs2: bool,
        ci: usize,
        br: u32,
        rssi: f32,
        snr: f32,
        sec: f64,
        cfo: f64,
    ) {
        let mpdu = &psdu[..psdu.len() - if fcs2 { 2 } else { 4 }];
        let f: Box<Frame> = Box::new(mac::parse(mpdu));
        self.ok += 1;
        let encrypted = f.encrypted != 0;
        if encrypted {
            self.encrypted += 1;
        }
        let mhz = self.chans[ci].mhz;
        let mut ch_num = -1;
        let mut op_class = 0;
        for p in plans_of(&self.region) {
            if p.rates[0].bit_rate != br && p.rates[1].bit_rate != br {
                continue;
            }
            let c = channel_of(&p, mhz);
            if c >= 0 && (channel_mhz(&p, c) - mhz).abs() < 1e-6 {
                ch_num = c;
                op_class = p.op_class;
                break;
            }
        }
        let pan = if f.has_src_pan != 0 && f.src_pan != 0xFFFF {
            Some(f.src_pan)
        } else if f.has_dest_pan != 0 && f.dest_pan != 0xFFFF {
            Some(f.dest_pan)
        } else {
            None
        };
        let kind = if f.utt >= 0 {
            utt_name(f.utt)
        } else {
            frame_type_name(f.kind)
        }
        .to_string();
        let info = bytes_text(f.info.as_bytes());
        let ies = bytes_text(f.ies.as_bytes());
        let src = src_text(&f);
        let dst = dst_text(&f);
        let sec_now = self.sig_sec();
        // the decode
        let mut dcd = Decode::new(self.id, format!("{kind} {src} -> {dst}: {info}"))
            .field("type", &kind)
            .field("src", &src)
            .field("dst", &dst)
            .field("mhz", format!("{mhz:.3}"))
            .field("channel", ch_num)
            .field("op_class", op_class)
            .field("bit_rate", br)
            .field("length", psdu.len())
            .field("fcs", if fcs2 { "CRC-16" } else { "CRC-32" })
            .field("ies", &ies)
            .field("encrypted", encrypted)
            .field("rssi_dbfs", format!("{rssi:.1}"))
            .field("snr_db", format!("{snr:.1}"))
            .field("cfo_hz", format!("{cfo:.0}"))
            .field("time_s", format!("{sec:.4}"));
        if let Some(p) = pan {
            dcd = dcd.field("pan", format!("0x{p:04X}"));
        }
        if f.seq >= 0 {
            dcd = dcd.field("seq", f.seq);
        }
        if f.has_net_name != 0 {
            dcd = dcd.field("network_name", bytes_text(f.net_name.as_bytes()));
        }
        if f.secured != 0 {
            dcd = dcd
                .field("frame_counter", f.frame_counter)
                .field("key_index", f.key_index);
        }
        if f.has_pan_ie != 0 {
            dcd = dcd
                .field("pan_size", f.pan_size)
                .field("routing_cost", f.routing_cost);
        }
        if f.us.present != 0 {
            dcd = dcd.field("unicast_schedule", schedule_text(&f.us));
        }
        if f.bs.present != 0 {
            dcd = dcd.field("broadcast_schedule", schedule_text(&f.bs));
        }
        if f.rsl_dbm > -999 {
            dcd = dcd.field("rsl_dbm", f.rsl_dbm);
        }
        if f.ea_eui != 0 {
            dcd = dcd.field("authenticator", eui_text(f.ea_eui));
        }
        if f.src_mode == 3 {
            let v = vendor_of_ext(f.src_ext);
            if !v.is_empty() {
                dcd = dcd.field("vendor", v);
            }
        }
        dcd = dcd.field("hex", hex(mpdu, ""));
        self.pending.push(dcd);
        self.log.insert(
            0,
            LogRow {
                sec,
                mhz,
                channel: ch_num,
                br,
                kind: kind.clone(),
                src: src.clone(),
                dst,
                pan,
                len: psdu.len(),
                rssi,
                snr,
                ies,
                info: info.clone(),
            },
        );
        self.log.truncate(LOG_MAX);
        if f.ok == 0 {
            return;
        }
        let modes: Vec<String> = f
            .phy_modes
            .iter()
            .take(f.phy_mode_count.clamp(0, 2048) as usize)
            .map(|m| m.to_string())
            .collect();
        if let Some(pid) = pan {
            let i = match self.pans.iter().position(|p| p.pan == pid) {
                Some(i) => i,
                None => {
                    if self.pans.len() >= PAN_MAX
                        && let Some(old) = (0..self.pans.len())
                            .min_by(|&a, &b| self.pans[a].last.total_cmp(&self.pans[b].last))
                    {
                        self.pans.remove(old);
                    }
                    self.pans.push(PanRow {
                        pan: pid,
                        pan_size: -1,
                        pan_version: -1,
                        ..PanRow::default()
                    });
                    self.pans.len() - 1
                }
            };
            let p = &mut self.pans[i];
            p.packets += 1;
            p.rssi = rssi;
            p.last = sec_now;
            if f.has_net_name != 0 {
                p.net_name = bytes_text(f.net_name.as_bytes());
            }
            if f.pan_version >= 0 {
                p.pan_version = f.pan_version;
            }
            if f.has_pan_ie != 0 {
                p.pan_size = f.pan_size;
                if f.routing_cost == 0 && f.pan_size > 0 && f.src_mode == 3 {
                    p.border_router = eui_text(f.src_ext);
                }
            }
            if f.us.present != 0 && (f.utt == UTT_PA || p.unicast.is_empty()) {
                p.unicast = schedule_text(&f.us);
            }
            if f.bs.present != 0 {
                p.broadcast = schedule_text(&f.bs);
            }
            if !modes.is_empty() {
                p.phy_modes = modes.join(" ");
            }
        }
        if f.src_mode == 3 {
            let n = self.node(f.src_ext);
            n.packets += 1;
            n.rssi = rssi;
            n.snr = snr;
            n.last = sec_now;
            n.last_mhz = mhz;
            n.info = info.clone();
            if encrypted {
                n.encrypted += 1;
                n.frame_counter = f.frame_counter;
            }
            if pan.is_some() {
                n.pan = pan;
            }
            if f.us.present != 0 {
                n.unicast = schedule_text(&f.us);
            }
            if f.has_pan_ie != 0 {
                n.routing_cost = f.routing_cost;
            }
            let role = match f.utt {
                UTT_PA => {
                    if f.has_pan_ie != 0 && f.routing_cost == 0 && f.pan_size > 0 {
                        "border router"
                    } else {
                        "router"
                    }
                }
                UTT_PC | UTT_LPA | UTT_LPC => "router",
                UTT_PAS | UTT_PCS => "joining",
                UTT_LPAS | UTT_LPCS => "LFN",
                _ => "node",
            };
            set_role(n, role);
            if f.utt == UTT_EAPOL {
                if f.ea_eui != 0 {
                    n.authenticator = eui_text(f.ea_eui);
                }
                if n.role == "node" {
                    set_role(n, "joining");
                }
                n.eap = match info.find(", EAP") {
                    Some(c) => {
                        let rest = &info[c + 2..];
                        rest.split(',').next().unwrap_or("EAPOL").to_string()
                    }
                    None => "EAPOL".to_string(),
                };
            }
        }
        if f.src_mode == 3 && f.dest_mode == 3 {
            let ack = f.utt == UTT_ACK || f.kind == 2;
            let (a, b) = if ack {
                (f.dest_ext, f.src_ext)
            } else {
                (f.src_ext, f.dest_ext)
            };
            let l = self.link(a, b);
            if ack {
                l.acks += 1;
                if f.rsl_dbm > -999 {
                    l.rsl = Some(f.rsl_dbm);
                }
            } else {
                l.frames += 1;
                l.rssi = rssi;
            }
            l.last = sec_now;
            let peer = self.node(f.dest_ext);
            if peer.pan.is_none() {
                peer.pan = pan;
            }
            if peer.role.is_empty() {
                peer.role = "node".into();
            }
        }
    }
}
