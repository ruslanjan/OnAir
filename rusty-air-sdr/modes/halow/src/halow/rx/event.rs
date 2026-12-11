// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow network monitor: the receive chains (1 / 2 / 4 MHz on a 4 Msps grid, 8 MHz from 8 Msps, 16 MHz from 16 Msps), the
// sub-channel scan (1 and 2 MHz chains behind their own mixers off the centre: the primary channels of a wider BSS), the FCS, the
// frame parser, the network table and one decode per frame. Passive: nothing is sent, joined or decrypted.
// Port of core/src/halow/halow_rx.cpp.

use super::*;

impl HalowReceiver {
    pub(super) fn chan_text(&self, sub_hz: f64, w: usize) -> (Option<f64>, String) {
        let Some(f) = self.tuned_hz.map(|t| (t + sub_hz) / 1e6) else {
            return (None, String::new());
        };
        let ch = region_of(f).and_then(|r| nearest_channel(r, f, width_mhz(w)).map(|c| (r, c)));
        let s = match ch {
            Some((r, c)) => format!("{} ch {} ({:.1} MHz)", REGIONS[r].code, c.0, c.1),
            None => format!("{f:.3} MHz"),
        };
        (Some(f), s)
    }

    pub(super) fn on_event(&mut self, e: &Event, sub_hz: f64, chain_rate: f64, out: &mut RxOutput) {
        let t = e.at as f64 / chain_rate;
        let sg = &e.sig;
        let w = sg.w;
        let phy = format!(
            "{} MHz {} MCS {} ({}){}{}",
            width_mhz(w),
            preamble_name(sg.pre),
            sg.mcs,
            mcs_info(sg.mcs).name,
            if sg.nss() > 1 {
                format!(", {} streams", sg.nss())
            } else {
                String::new()
            },
            if sg.sgi { ", short GI" } else { "" }
        );
        let (freq, chan) = self.chan_text(sub_hz, w);
        let base = |d: Decode| {
            let d = d
                .field("time_s", format!("{t:.4}"))
                .field("width_mhz", width_mhz(w))
                .field("preamble", preamble_name(sg.pre))
                .field("mcs", sg.mcs)
                .field("modulation", mcs_info(sg.mcs).name)
                .field("streams", sg.nss())
                .field("short_gi", sg.sgi)
                .field(
                    "rate_mbps",
                    format!("{:.2}", data_rate_mbps(w, sg.mcs, sg.nss(), sg.sgi)),
                )
                .field("snr_db", format!("{:.1}", e.snr_db))
                .field("level_db", format!("{:.1}", e.rssi))
                .field("cfo_hz", format!("{:.0}", e.cfo_hz))
                .field("offset_mhz", format!("{:.1}", sub_hz / 1e6));
            if chan.is_empty() {
                d
            } else {
                d.field("channel", &chan)
            }
        };
        let Some(psdu) = &e.psdu else {
            self.undecoded += 1;
            self.last_good = t;
            self.tables_due = true;
            let what = if sg.ndp {
                format!("{} MHz null data packet", width_mhz(w))
            } else {
                format!(
                    "{phy}, {} {}: SIG field read, {} not decoded",
                    sg.len,
                    if sg.agg { "symbols" } else { "bytes" },
                    e.why
                )
            };
            out.decodes.push(
                base(Decode::new(super::super::ID, format!("PPDU {what}")))
                    .field("type", if sg.ndp { "NDP" } else { "PPDU" })
                    .field("not_decoded", e.why)
                    .field("partial_aid", sg.id),
            );
            return;
        };
        if !fcs_ok(psdu) {
            self.bad_fcs += 1;
            return;
        }
        if self
            .recent
            .iter()
            .any(|(p, s)| p == psdu && (s - t).abs() < 0.005)
        {
            return;
        }
        self.recent.push((psdu.clone(), t));
        if self.recent.len() > 16 {
            self.recent.remove(0);
        }
        self.ok += 1;
        self.last_good = t;
        self.snr_avg = if self.snr_avg == 0.0 {
            e.snr_db
        } else {
            0.8 * self.snr_avg + 0.2 * e.snr_db
        };
        self.tables_due = true;
        let body = &psdu[..psdu.len() - 4];
        let Some(f) = parse_frame(body) else {
            return;
        };
        let net = f.s1g_beacon || f.probe_resp || f.mgmt_beacon;
        let mut d = base(Decode::new(super::super::ID, String::new())).field("frame", &f.summary);
        if f.has_addrs {
            d = d.field("bssid", mac_text(&f.bssid));
            if f.sa != f.bssid && f.sa != [0; 6] {
                d = d.field("sa", mac_text(&f.sa));
            }
            if f.da != [0; 6] && f.da != [0xFF; 6] && f.da != f.bssid {
                d = d.field("da", mac_text(&f.da));
            }
        }
        let mut summary = format!(
            "{} {}",
            f.summary,
            if f.has_addrs {
                mac_text(&f.bssid)
            } else {
                String::new()
            }
        );
        if net {
            let i = self.net_entry(&mac_text(&f.bssid), t);
            let n = &mut self.nets[i];
            n.vendor = vendor_of(&f.bssid).to_string();
            n.seen_width_mhz = width_mhz(w);
            n.mcs = sg.mcs;
            n.nss = sg.nss();
            n.pre = sg.pre;
            n.snr_db = e.snr_db;
            n.rssi = e.rssi;
            n.packets += 1;
            if f.s1g_beacon || f.mgmt_beacon {
                n.beacons += 1;
            }
            n.last = t;
            if let Some(s) = &f.ssid {
                n.ssid = Some(s.clone());
            }
            if f.comp_ssid.is_some() {
                n.comp = f.comp_ssid;
            }
            if f.has_op {
                n.ccf = f.ccf;
                n.op_class = f.op_class;
                n.op_width_mhz = f.op_width_mhz;
                n.freq_mhz = chan_mhz(f.op_class, f.ccf).or(n.freq_mhz);
                n.primary_mhz = chan_mhz(f.op_class, f.primary).or(n.primary_mhz);
            }
            if n.freq_mhz.is_none() {
                n.freq_mhz = freq;
            }
            if !f.vendor_ies.is_empty() {
                n.vendor_ie = f
                    .vendor_ies
                    .iter()
                    .map(|o| {
                        let b: Vec<u8> = o
                            .split(':')
                            .filter_map(|h| u8::from_str_radix(h, 16).ok())
                            .collect();
                        let v = if o == "50:6F:9A" {
                            "Wi-Fi Alliance"
                        } else {
                            vendor_of(&b)
                        };
                        if v.is_empty() || v == "local" {
                            o.clone()
                        } else {
                            format!("{o} {v}")
                        }
                    })
                    .collect::<Vec<_>>()
                    .join(", ");
            }
            if let Some(c) = &f.country {
                n.country = c.clone();
            }
            n.security = security_name(f.security).to_string();
            if f.interval_tu > 0 {
                n.interval_tu = f.interval_tu;
            }
            // a compressed SSID resolved from a frame of the same network that carried the full one
            if let Some(s) = f.ssid.clone().filter(|s| !s.is_empty()) {
                let c = crc32(s.as_bytes());
                for o in &mut self.nets {
                    if o.ssid.is_none() && o.comp == Some(c) {
                        o.ssid = Some(s.clone());
                    }
                }
            }
            let i = self
                .nets
                .iter()
                .position(|x| x.bssid == mac_text(&f.bssid))
                .unwrap_or(0);
            if self.nets[i].ssid.is_none()
                && let Some(c) = self.nets[i].comp
                && let Some(s) = self
                    .nets
                    .iter()
                    .find(|o| o.comp == Some(c) && o.ssid.is_some())
                    .and_then(|o| o.ssid.clone())
            {
                self.nets[i].ssid = Some(s);
            }
            let n = &self.nets[i];
            summary = format!(
                "{} {} \"{}\"{}, {}, {}",
                if f.s1g_beacon {
                    if f.short_beacon {
                        "S1G short beacon"
                    } else {
                        "S1G beacon"
                    }
                } else if f.probe_resp {
                    "Probe response"
                } else {
                    "Beacon"
                },
                n.bssid,
                n.ssid
                    .clone()
                    .unwrap_or_else(|| n.comp.map(|c| format!("c:{c:08X}")).unwrap_or_default()),
                if n.vendor.is_empty() {
                    String::new()
                } else {
                    format!(" ({})", n.vendor)
                },
                n.security,
                phy
            );
            if let (Some(fm), true) = (n.freq_mhz, f.has_op) {
                summary.push_str(&format!(
                    ", ch {} {:.1} MHz / {} MHz",
                    f.ccf, fm, f.op_width_mhz
                ));
            }
            d = d.field("security", &n.security);
            if let Some(s) = &f.ssid {
                d = d.field("ssid", s);
            }
            if let Some(c) = f.comp_ssid {
                d = d.field("compressed_ssid", format!("{c:08X}"));
            }
            if f.has_op {
                d = d
                    .field("op_class", f.op_class)
                    .field("op_channel", f.ccf)
                    .field("op_width_mhz", f.op_width_mhz)
                    .field("primary_channel", f.primary);
                if let Some(m) = chan_mhz(f.op_class, f.ccf) {
                    d = d.field("op_freq_mhz", format!("{m:.1}"));
                }
            }
            if f.interval_tu > 0 {
                d = d.field("beacon_interval_tu", f.interval_tu);
            }
            if let Some(v) = f.dtim_period {
                d = d.field("dtim_period", v);
            }
            if let Some(c) = &f.country {
                d = d.field("country", c);
            }
            if let Some(p) = f.long_preamble {
                d = d.field("long_preamble", p);
            }
            if !n.vendor.is_empty() {
                d = d.field("vendor", &n.vendor);
            }
            if !n.vendor_ie.is_empty() {
                d = d.field("vendor_ies", &n.vendor_ie);
            }
            if f.has_raw {
                d = d.field("raw", true);
            }
            if f.has_twt {
                d = d.field("twt", true);
            }
        } else {
            summary = format!("{}, {} bytes, {phy}", summary.trim_end(), psdu.len());
        }
        d.summary = summary;
        out.decodes.push(
            d.field("bytes", psdu.len())
                .field("hex", hex(&psdu[..psdu.len().min(64)])),
        );
    }

    pub(super) fn net_entry(&mut self, key: &str, t: f64) -> usize {
        if let Some(i) = self.nets.iter().position(|n| n.bssid == key) {
            return i;
        }
        if self.nets.len() >= NET_MAX {
            let old = (0..self.nets.len())
                .min_by(|&a, &b| self.nets[a].last.total_cmp(&self.nets[b].last))
                .unwrap_or(0);
            self.nets.remove(old);
        }
        self.nets.push(Net {
            bssid: key.into(),
            first: t,
            ..Net::default()
        });
        self.nets.len() - 1
    }
}
