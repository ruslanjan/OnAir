// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Zigbee / Thread monitor: the frames devices send openly on one 802.15.4 channel (2.4 GHz O-QPSK, or the sub-GHz BPSK
// channels at 868.3 / 906 - 924 MHz), as a sniffer shows them. Networks (PAN ID, extended PAN ID or Thread network name,
// coordinator, join state), devices (short and extended address, vendor, role) and one decode per good frame. Receive only:
// encrypted payloads stay encrypted. Port of core/src/zigbee/zigbee_rx.cpp without the key store decryption, the PCAP writer,
// the wire tap, the topology map and the results file.

use super::*;

impl Ieee154Receiver {
    pub(super) fn accept(&mut self, pf: &PhyFrame, out: &mut RxOutput) {
        let psdu = &pf.psdu;
        let mut f: Frame = mac::parse(psdu);
        if !f.ok && f.info.is_empty() {
            return;
        }
        let now = self.phy.seconds();
        let ch = self.channel();
        let mut th = ThreadFrame::default();
        if self.thread {
            th = thread::analyse(&f, psdu);
            f.has_nwk = false;
            f.has_aps = false;
            f.zb_beacon = false;
            if !th.info.is_empty() {
                f.info = th.info.clone();
            }
        }
        self.good += 1;
        self.snr_avg = if self.good == 1 {
            pf.snr_db
        } else {
            0.8 * self.snr_avg + 0.2 * pf.snr_db
        };
        self.cfo = pf.cfo_hz;
        self.last_good = now;
        self.per_type[(f.ftype & 7) as usize] += 1;
        if f.encrypted {
            self.encrypted += 1;
        }
        self.dirty = true;
        let pan = if f.ftype == BEACON && f.has_src_pan {
            Some(f.src_pan)
        } else if f.has_dest_pan && f.dest_pan != 0xFFFF {
            Some(f.dest_pan)
        } else if f.has_src_pan && f.src_pan != 0xFFFF {
            Some(f.src_pan)
        } else {
            None
        };
        // the decode
        let mut d = Decode::new(self.id, f.info.clone())
            .field("type", mac::frame_type_name(f.ftype))
            .field("src", mac::src_text(&f))
            .field("dst", mac::dst_text(&f));
        if let Some(p) = pan {
            d = d.field("pan", format!("0x{p:04X}"));
        }
        if f.seq >= 0 {
            d = d.field("seq", f.seq);
        }
        if ch != 0 {
            d = d.field("channel", mac::channel_code_name(ch));
        }
        d = d
            .field("length", psdu.len())
            .field("encrypted", f.encrypted)
            .field("ack_request", f.ack_req)
            .field("level_dbfs", format!("{:.1}", pf.rssi_db))
            .field("snr_db", format!("{:.1}", pf.snr_db))
            .field("cfo_hz", format!("{:.0}", pf.cfo_hz));
        if f.secured {
            d = d
                .field("security_level", f.sec_level)
                .field("key_index", f.sec_key_index)
                .field("frame_counter", f.frame_counter);
        }
        if f.zb_beacon {
            d = d
                .field("ext_pan", mac::addr_text(f.ext_pan_id))
                .field("stack_profile", f.stack_profile)
                .field("join", if f.assoc_permit { "open" } else { "closed" });
        }
        if f.has_nwk {
            d = d
                .field("nwk_src", mac::short_text(f.nwk_src))
                .field("nwk_dst", mac::short_text(f.nwk_dest))
                .field("nwk_radius", f.nwk_radius)
                .field("nwk_seq", f.nwk_seq);
            if f.nwk_has_src_ext {
                d = d.field("nwk_src_ext", mac::addr_text(f.nwk_src_ext));
            }
            if !f.nwk_relays.is_empty() {
                let r: Vec<String> = f.nwk_relays.iter().map(|&r| mac::short_text(r)).collect();
                d = d.field("nwk_relays", r.join(" "));
            }
        }
        if f.has_aps && f.aps_type == 0 {
            d = d
                .field("aps_cluster", format!("0x{:04X}", f.aps_cluster))
                .field("aps_profile", format!("0x{:04X}", f.aps_profile))
                .field(
                    "aps_endpoints",
                    format!("{} > {}", f.aps_src_ep, f.aps_dest_ep),
                );
        }
        if self.thread {
            if th.beacon {
                d = d
                    .field("network_name", &th.network_name)
                    .field("ext_pan", format!("{:016X}", th.ext_pan))
                    .field("thread_version", th.version);
            }
            if th.udp {
                d = d.field("udp", format!("{} > {}", th.src_port, th.dst_port));
            }
            if th.mle_command >= 0 {
                d = d.field("mle", mle_text(th.mle_command));
            }
        }
        if !f.encrypted && f.payload_len > 0 && f.ftype != ACK {
            d = d.field(
                "payload",
                hex(&psdu[f.payload_at..f.payload_at + f.payload_len], " "),
            );
        }
        out.decodes.push(d);
        // the PAN
        if let Some(p) = pan {
            let i = self.pan_entry(p, ch);
            let e = &mut self.pans[i];
            e.packets += 1;
            e.rssi = pf.rssi_db;
            e.last = now;
            let coord = |e: &mut Pan| {
                if f.pan_coordinator || e.coordinator.is_empty() {
                    e.coordinator = mac::src_text(&f);
                }
            };
            if self.thread && th.beacon {
                e.upper = true;
                e.network_name = th.network_name.clone();
                e.ext_pan = format!("{:016X}", th.ext_pan);
                e.thread_version = th.version;
                e.join_open = f.assoc_permit;
                coord(e);
            } else if f.zb_beacon {
                e.upper = true;
                e.ext_pan = mac::addr_text(f.ext_pan_id);
                e.stack_profile = f.stack_profile;
                e.join_open = f.assoc_permit;
                coord(e);
            } else if f.ftype == BEACON {
                e.join_open = f.assoc_permit;
                coord(e);
            }
            if self.thread && th.lowpan {
                e.upper = true;
            }
            if f.has_nwk {
                e.upper = true;
                if f.nwk_src == 0 && e.coordinator.is_empty() {
                    e.coordinator = "0x0000".into();
                }
            }
        }
        // the devices
        let dpan = pan.unwrap_or(if f.has_src_pan { f.src_pan } else { 0 });
        if f.src_mode == 2 || f.src_mode == 3 {
            let i = self.device(
                dpan,
                (f.src_mode == 2).then_some(f.src_short),
                if f.src_mode == 3 { f.src_ext } else { 0 },
                ch,
                now,
            );
            let d = &mut self.devs[i];
            if f.ftype == BEACON {
                d.role = if f.pan_coordinator || f.src_short == 0 {
                    "coordinator"
                } else {
                    "router"
                }
                .into();
            } else if d.role.is_empty() {
                d.role = if f.src_mode == 2 && f.src_short == 0 {
                    "coordinator"
                } else {
                    "device"
                }
                .into();
            }
            if f.has_nwk && f.nwk_type == 1 && d.role == "device" {
                d.role = "router".into();
            }
            d.packets += 1;
            d.rssi = pf.rssi_db;
            d.last_sec = now;
            d.last = f.info.clone();
        }
        if f.has_nwk && !(f.src_mode == 2 && f.src_short == f.nwk_src) {
            let ext = if f.nwk_has_src_ext { f.nwk_src_ext } else { 0 };
            let i = self.device(dpan, Some(f.nwk_src), ext, ch, now);
            let d = &mut self.devs[i];
            if d.role.is_empty() {
                d.role = if f.nwk_src == 0 {
                    "coordinator"
                } else {
                    "device"
                }
                .into();
            }
            d.packets += 1;
            d.last_sec = now;
            d.last = f.info.clone();
        } else if f.has_nwk && f.nwk_has_src_ext {
            self.device(dpan, Some(f.nwk_src), f.nwk_src_ext, ch, now);
        }
        if f.ftype == COMMAND && f.command == 2 && f.dest_mode == 3 && f.payload_len >= 4 {
            let p = &psdu[f.payload_at..];
            let sa = p[1] as u16 | (p[2] as u16) << 8;
            if p[3] == 0 && sa != 0xFFFF {
                self.device(dpan, Some(sa), f.dest_ext, ch, now);
            }
        }
        // a clear ZDO device announcement: sequence, short address, IEEE address, capability at the end of the payload
        if f.has_aps
            && f.aps_type == 0
            && f.aps_profile == 0
            && f.aps_cluster == 0x0013
            && f.payload_len >= 12
        {
            let z = &psdu[f.payload_at + f.payload_len - 12..];
            let ext = (0..8).rev().fold(0u64, |v, i| v << 8 | z[3 + i] as u64);
            self.device(dpan, Some(z[1] as u16 | (z[2] as u16) << 8), ext, ch, now);
        }
    }
}
