// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The WirelessHART monitor: the wide capture is split into every 802.15.4 channel (11 - 26) it holds whole, each with its own
//! O-QPSK demodulator, so the network's channel hopping does not matter. Networks by network ID (advertisements: ASN, join
//! control, channel map), devices by nickname or EUI-64, frames per type and channel, one decode per DLPDU. Payloads are
//! encrypted: headers only. Port of core/src/whart/whart_rx.cpp without the results file.

use super::proto::{self, ADVERTISE, DATA, Dlpdu};
use crate::ieee154::mac::{self, FIRST_CHANNEL, LAST_CHANNEL};
use crate::ieee154::oqpsk::PhyFrame;
use crate::ieee154::rx::{Phy, Phy154};
use crate::util::{Osc, hex};
use onair_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};

const NET_MAX: usize = 50;
const DEV_MAX: usize = 400;

struct Chan {
    ch: i32,
    osc: Osc,
    phy: Phy154,
}

#[derive(Clone, Debug, Default)]
struct Network {
    id: u16,
    packets: u64,
    adverts: u64,
    per_type: [u64; 8],
    last_asn: u64,
    join_control: u8,
    channel_map: u16,
    channels_seen: u32,
    rssi: f32,
    last: f64,
}

#[derive(Clone, Debug, Default)]
struct Device {
    net: u16,
    nick: Option<u16>,
    eui: u64,
    role: String,
    joined: bool,
    packets: u64,
    rssi: f32,
    channel: i32,
    last_sec: f64,
    last: String,
}

pub struct WhartReceiver {
    id: ModeId,
    rate: f64,
    center: Hz,
    mask: u32,
    chans: Vec<Chan>,
    buf: Vec<Complex32>,
    frames: Vec<PhyFrame>,
    n_in: i64,
    nets: Vec<Network>,
    devs: Vec<Device>,
    ok: u64,
    other: u64,
    adverts: u64,
    join_key: u64,
    per_type: [u64; 8],
    per_channel: [u64; 16],
    other_per_channel: [u64; 16],
    level: f32,
    snr: f64,
    last_good: f64,
    dirty: bool,
    next_table: f64,
}

impl WhartReceiver {
    pub fn new(id: ModeId, rate: f64) -> Self {
        let mut r = WhartReceiver {
            id,
            rate: if rate.is_finite() && rate > 0.0 {
                rate
            } else {
                20e6
            },
            center: 0.0,
            mask: 0xFFFF,
            chans: Vec::new(),
            buf: Vec::new(),
            frames: Vec::new(),
            n_in: 0,
            nets: Vec::new(),
            devs: Vec::new(),
            ok: 0,
            other: 0,
            adverts: 0,
            join_key: 0,
            per_type: [0; 8],
            per_channel: [0; 16],
            other_per_channel: [0; 16],
            level: -200.0,
            snr: 0.0,
            last_good: -100.0,
            dirty: false,
            next_table: 0.0,
        };
        r.build();
        r
    }

    fn sec(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    /// The channels whose whole 2 MHz lies inside the usable width of the capture (one channel of unknown number when the
    /// centre is not known).
    pub fn channels_for(rate: f64, center: f64, mask: u32) -> Vec<(i32, f64)> {
        if rate < 4e6 - 1.0 {
            return Vec::new();
        }
        if center <= 0.0 {
            return vec![(0, 0.0)];
        }
        let lim = if rate <= 5e6 {
            0.5 * rate + 1e3
        } else {
            0.46 * rate
        };
        (FIRST_CHANNEL..=LAST_CHANNEL)
            .filter(|ch| mask >> (ch - FIRST_CHANNEL) & 1 != 0)
            .map(|ch| (ch, mac::channel_mhz(ch) * 1e6 - center))
            .filter(|(_, off)| off.abs() + 1e6 <= lim)
            .collect()
    }

    fn build(&mut self) {
        self.chans = Self::channels_for(self.rate, self.center, self.mask)
            .into_iter()
            .map(|(ch, off)| Chan {
                ch,
                osc: Osc::new(-off, self.rate),
                phy: Phy154::new(self.rate, Phy::Oqpsk),
            })
            .collect();
    }

    fn network(&mut self, id: u16) -> usize {
        if let Some(i) = self.nets.iter().position(|n| n.id == id) {
            return i;
        }
        if self.nets.len() >= NET_MAX {
            let old = (0..self.nets.len())
                .min_by(|&a, &b| self.nets[a].last.total_cmp(&self.nets[b].last))
                .unwrap_or(0);
            self.nets.remove(old);
        }
        self.nets.push(Network {
            id,
            ..Network::default()
        });
        self.nets.len() - 1
    }

    fn device(&mut self, net: u16, nick: Option<u16>, eui: u64) -> usize {
        for (i, d) in self.devs.iter_mut().enumerate() {
            if d.net != net {
                continue;
            }
            if (nick.is_some() && d.nick == nick) || (eui != 0 && d.eui == eui) {
                if nick.is_some() && d.nick.is_none() {
                    d.nick = nick;
                }
                if eui != 0 && d.eui == 0 {
                    d.eui = eui;
                }
                return i;
            }
        }
        if self.devs.len() >= DEV_MAX {
            let old = (0..self.devs.len())
                .min_by(|&a, &b| self.devs[a].last_sec.total_cmp(&self.devs[b].last_sec))
                .unwrap_or(0);
            self.devs.remove(old);
        }
        let role = match nick {
            Some(0xF980) => "network manager",
            Some(0xF981) => "gateway",
            _ => "device",
        };
        self.devs.push(Device {
            net,
            nick,
            eui,
            role: role.into(),
            rssi: -200.0,
            ..Device::default()
        });
        self.devs.len() - 1
    }

    fn accept(&mut self, ch: i32, pf: &PhyFrame, out: &mut RxOutput) {
        let ci = (ch - FIRST_CHANNEL) as usize;
        let in_band = (FIRST_CHANNEL..=LAST_CHANNEL).contains(&ch);
        let Some(d) = proto::analyse(&pf.psdu) else {
            self.other += 1;
            if in_band {
                self.other_per_channel[ci] += 1;
            }
            return;
        };
        let now = self.sec();
        self.ok += 1;
        self.dirty = true;
        self.last_good = now;
        self.snr = if self.ok == 1 {
            pf.snr_db
        } else {
            0.8 * self.snr + 0.2 * pf.snr_db
        };
        self.per_type[(d.ptype & 7) as usize] += 1;
        if in_band {
            self.per_channel[ci] += 1;
        }
        if !d.network_key {
            self.join_key += 1;
        }
        let ni = self.network(d.network_id);
        let n = &mut self.nets[ni];
        n.packets += 1;
        n.per_type[(d.ptype & 7) as usize] += 1;
        n.rssi = pf.rssi_db;
        n.last = now;
        if in_band {
            n.channels_seen |= 1 << ci;
        }
        if d.ptype == ADVERTISE {
            n.adverts += 1;
            n.last_asn = d.asn;
            n.join_control = d.join_control;
            n.channel_map = d.channel_map;
            self.adverts += 1;
        }
        out.decodes.push(self.decode(ch, &d, pf));
        let i = self.device(
            d.network_id,
            (!d.src_long).then_some(d.src_short),
            if d.src_long { d.src_ext } else { 0 },
        );
        let dv = &mut self.devs[i];
        dv.packets += 1;
        dv.rssi = pf.rssi_db;
        dv.last_sec = now;
        dv.last = d.info.clone();
        if ch != 0 {
            dv.channel = ch;
        }
        if d.network_key {
            dv.joined = true;
        }
        if d.ptype == ADVERTISE && dv.role == "device" {
            dv.role = "advertising device".into();
        }
        if d.ptype == DATA && d.npdu {
            let same = d.net_src_long == d.src_long
                && if d.net_src_long {
                    d.net_src_ext == d.src_ext
                } else {
                    d.net_src_short == d.src_short
                };
            if !same {
                let i = self.device(
                    d.network_id,
                    (!d.net_src_long).then_some(d.net_src_short),
                    if d.net_src_long { d.net_src_ext } else { 0 },
                );
                let dv = &mut self.devs[i];
                dv.packets += 1;
                dv.last_sec = now;
                dv.last = d.info.clone();
            }
        }
    }

    fn decode(&self, ch: i32, d: &Dlpdu, pf: &PhyFrame) -> Decode {
        let mut x = Decode::new(self.id, d.info.clone())
            .field("type", proto::type_name(d.ptype))
            .field("network_id", format!("0x{:04X}", d.network_id))
            .field("src", proto::src_text(d))
            .field("dst", proto::dst_text(d))
            .field("seq", d.seq)
            .field("key", if d.network_key { "network" } else { "join" })
            .field("mic", format!("{:08X}", d.mic));
        if ch != 0 {
            x = x.field("channel", ch);
        }
        if d.ptype == DATA {
            x = x.field("priority", proto::priority_name(d.priority));
        }
        if d.ptype == ADVERTISE {
            x = x
                .field("asn", d.asn)
                .field("join_control", format!("0x{:02X}", d.join_control))
                .field("channel_map", format!("0x{:04X}", d.channel_map));
        }
        if d.npdu {
            x = x
                .field("net_src", proto::net_src_text(d))
                .field("net_dst", proto::net_dst_text(d))
                .field("graph", d.graph_id)
                .field("ttl", d.ttl);
            if d.proxy_route {
                x = x.field("proxy", mac::short_text(d.proxy));
            }
            if d.source_route {
                let r: Vec<String> = d.route.iter().map(|&r| mac::short_text(r)).collect();
                x = x.field("route", r.join(" "));
            }
        }
        x.field("length", pf.psdu.len())
            .field("level_dbfs", format!("{:.1}", pf.rssi_db))
            .field("snr_db", format!("{:.1}", pf.snr_db))
            .field("psdu", hex(&pf.psdu, " "))
    }

    fn tables(&self, out: &mut RxOutput) {
        let mut nets: Vec<&Network> = self.nets.iter().collect();
        nets.sort_by(|a, b| b.last.total_cmp(&a.last));
        let chans = |m: u32| -> String {
            (0..16)
                .filter(|k| m >> k & 1 != 0)
                .map(|k| (k + 11).to_string())
                .collect::<Vec<_>>()
                .join(" ")
        };
        out.tables.push(TableOut {
            key: "networks".into(),
            title: "Networks".into(),
            columns: [
                "Network ID",
                "Devices",
                "Frames",
                "Adverts",
                "Last ASN",
                "Join control",
                "Channel map",
                "Channels seen",
                "Level dBFS",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: nets
                .iter()
                .map(|n| {
                    vec![
                        format!("0x{:04X}", n.id),
                        self.devs
                            .iter()
                            .filter(|d| d.net == n.id)
                            .count()
                            .to_string(),
                        n.packets.to_string(),
                        n.adverts.to_string(),
                        if n.adverts > 0 {
                            n.last_asn.to_string()
                        } else {
                            String::new()
                        },
                        if n.adverts > 0 {
                            format!("0x{:02X}", n.join_control)
                        } else {
                            String::new()
                        },
                        if n.adverts > 0 {
                            format!("0x{:04X}", n.channel_map)
                        } else {
                            String::new()
                        },
                        chans(n.channels_seen),
                        format!("{:.1}", n.rssi),
                    ]
                })
                .collect(),
        });
        let mut devs: Vec<&Device> = self.devs.iter().collect();
        devs.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        out.tables.push(TableOut {
            key: "devices".into(),
            title: "Devices".into(),
            columns: [
                "Nickname",
                "EUI-64",
                "Network",
                "Role",
                "Joined",
                "Frames",
                "Channel",
                "Level dBFS",
                "Last frame",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: devs
                .iter()
                .map(|d| {
                    vec![
                        d.nick.map(mac::short_text).unwrap_or_default(),
                        if d.eui != 0 {
                            mac::addr_text(d.eui)
                        } else {
                            String::new()
                        },
                        format!("0x{:04X}", d.net),
                        d.role.clone(),
                        if d.joined { "yes" } else { "" }.into(),
                        d.packets.to_string(),
                        if d.channel != 0 {
                            d.channel.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.1}", d.rssi),
                        d.last.clone(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "channels".into(),
            title: "Frames per channel".into(),
            columns: vec![
                "Channel".into(),
                "WirelessHART".into(),
                "Other 802.15.4".into(),
            ],
            rows: self
                .chans
                .iter()
                .filter(|c| c.ch != 0)
                .map(|c| {
                    let i = (c.ch - FIRST_CHANNEL) as usize;
                    vec![
                        c.ch.to_string(),
                        self.per_channel[i].to_string(),
                        self.other_per_channel[i].to_string(),
                    ]
                })
                .collect(),
        });
        let names = [
            "ACK",
            "Advertise",
            "Keep-Alive",
            "Disconnect",
            "",
            "",
            "",
            "Data",
        ];
        out.tables.push(TableOut {
            key: "types".into(),
            title: "Packet types".into(),
            columns: vec!["Type".into(), "Frames".into()],
            rows: names
                .iter()
                .zip(self.per_type.iter())
                .filter(|(n, c)| !n.is_empty() && **c > 0)
                .map(|(n, c)| vec![n.to_string(), c.to_string()])
                .chain(std::iter::once(vec![
                    "join key".into(),
                    self.join_key.to_string(),
                ]))
                .collect(),
        });
    }
}

impl Receiver for WhartReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0f64;
        for x in iq {
            if x.re.is_finite() && x.im.is_finite() {
                p += (x.re as f64).powi(2) + (x.im as f64).powi(2);
            }
        }
        self.level = (10.0 * (p / iq.len() as f64 + 1e-20).log10()) as f32;
        let mut chans = std::mem::take(&mut self.chans);
        let mut frames = std::mem::take(&mut self.frames);
        let mut buf = std::mem::take(&mut self.buf);
        let mut got: Vec<(i32, PhyFrame)> = Vec::new();
        for c in chans.iter_mut() {
            for chunk in iq.chunks(65536) {
                buf.clear();
                buf.extend(chunk.iter().map(|&x| {
                    let x = if x.re.is_finite() && x.im.is_finite() {
                        x
                    } else {
                        Complex32::new(0.0, 0.0)
                    };
                    x * c.osc.step()
                }));
                c.phy.feed(&buf, &mut frames);
                got.extend(frames.drain(..).map(|f| (c.ch, f)));
            }
        }
        // frames of all channels in time order (the demodulators run at the same rate)
        got.sort_by_key(|(_, f)| f.start);
        self.n_in += iq.len() as i64;
        for (ch, f) in &got {
            self.accept(*ch, f, out);
        }
        self.chans = chans;
        self.frames = frames;
        self.buf = buf;
        let now = self.sec();
        if now >= self.next_table {
            self.next_table = now + 0.25;
            if self.dirty {
                self.dirty = false;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let text = if self.chans.is_empty() {
            "no 802.15.4 channel inside the capture (needs 4 Msps or more)".into()
        } else if self.ok == 0 {
            let list: Vec<String> = self
                .chans
                .iter()
                .filter(|c| c.ch != 0)
                .map(|c| c.ch.to_string())
                .collect();
            if list.is_empty() {
                "listening on one channel".into()
            } else {
                format!("listening on channels {}", list.join(" "))
            }
        } else {
            format!(
                "{} networks, {} devices, {} frames, {} adverts, {} other 802.15.4 frames",
                self.nets.len(),
                self.devs.len(),
                self.ok,
                self.adverts,
                self.other
            )
        };
        RxStatus {
            locked: self.sec() - self.last_good < 5.0,
            level_db: self.level,
            snr_db: (self.ok > 0).then_some(self.snr as f32),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.n_in = 0;
        self.last_good = -100.0;
        self.next_table = 0.0;
        self.build();
    }

    fn params(&self) -> Vec<Param> {
        let list: Vec<String> = (0..16)
            .filter(|k| self.mask >> k & 1 != 0)
            .map(|k| (k + 11).to_string())
            .collect();
        vec![Param::text(
            "channels",
            "Channels (11 - 26, space separated, empty: all)",
            &list.join(" "),
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "channels" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let mut m = 0u32;
        for w in value
            .split([' ', ','])
            .filter(|w| !w.is_empty())
        {
            let ch: i32 = w
                .parse()
                .map_err(|_| Error::Format(format!("\"{w}\": not a channel")))?;
            if !(FIRST_CHANNEL..=LAST_CHANNEL).contains(&ch) {
                return Err(Error::Format(format!("{ch}: channels are 11 - 26")));
            }
            m |= 1 << (ch - FIRST_CHANNEL);
        }
        self.mask = if m == 0 { 0xFFFF } else { m };
        self.build();
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        let c = if c.is_finite() { c } else { 0.0 };
        if c != self.center {
            self.center = c;
            self.build();
        }
    }
}
