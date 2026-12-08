// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Zigbee / Thread monitor: the frames devices send openly on one 802.15.4 channel (2.4 GHz O-QPSK, or the sub-GHz BPSK
//! channels at 868.3 / 906 - 924 MHz), as a sniffer shows them. Networks (PAN ID, extended PAN ID or Thread network name,
//! coordinator, join state), devices (short and extended address, vendor, role) and one decode per good frame. Receive only:
//! encrypted payloads stay encrypted. Port of core/src/zigbee/zigbee_rx.cpp without the key store decryption, the PCAP writer,
//! the wire tap, the topology map and the results file.

use super::bpsk::BpskDemod;
use super::mac::{self, ACK, BEACON, COMMAND, Frame};
use super::oqpsk::{DEMOD_RATE, OqpskDemod, PhyFrame};
use super::thread::{self, ThreadFrame};
use crate::util::{Front, hex};
use onair_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::HashMap;

/// Which 802.15.4 PHY to demodulate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phy {
    Oqpsk,
    Bpsk868,
    Bpsk915,
}

const PHY_CHOICES: &[&str] = &["auto", "2.4 GHz O-QPSK", "868 MHz BPSK", "915 MHz BPSK"];

/// One 802.15.4 channel's demodulator at the input rate: the front end and the PHY. Good frames (FCS checked) come out.
pub struct Phy154 {
    pub phy: Phy,
    rate: f64,
    front: Front,
    oq: OqpskDemod,
    bp: BpskDemod,
    out_rate: f64,
    bf: Vec<super::bpsk::BpskFrame>,
    pub fcs_bad: u64,
}

impl Phy154 {
    pub fn new(rate: f64, phy: Phy) -> Phy154 {
        let chip = match phy {
            Phy::Oqpsk => 2e6,
            Phy::Bpsk868 => 300e3,
            Phy::Bpsk915 => 600e3,
        };
        let (out_rate, cutoff) = if phy == Phy::Oqpsk {
            (DEMOD_RATE, 1.3e6)
        } else {
            (4.0 * chip, 1.1 * chip)
        };
        Phy154 {
            phy,
            rate,
            front: Front::new(rate, out_rate, cutoff.min(0.45 * rate)),
            oq: OqpskDemod::new(),
            bp: BpskDemod::new(chip),
            out_rate,
            bf: Vec::new(),
            fcs_bad: 0,
        }
    }

    pub fn set_soft(&mut self, on: bool) {
        self.oq.soft = on;
    }

    pub fn preambles(&self) -> u64 {
        self.oq.stats.preambles + self.bp.preambles
    }

    pub fn bad(&self) -> u64 {
        self.oq.stats.fcs_bad + self.fcs_bad
    }

    /// Input seconds consumed.
    pub fn seconds(&self) -> f64 {
        self.front.consumed() as f64 / self.rate
    }

    pub fn demod_rate(&self) -> f64 {
        self.out_rate
    }

    /// Feed input samples; good frames go to `out` (`start` in demodulator samples).
    pub fn feed(&mut self, iq: &[Complex32], out: &mut Vec<PhyFrame>) {
        let Phy154 {
            front,
            oq,
            bp,
            bf,
            phy,
            ..
        } = self;
        for &x in iq {
            if *phy == Phy::Oqpsk {
                front.push(x, |y| oq.push(y));
            } else {
                front.push(x, |y| bp.push(y, bf));
            }
        }
        if *phy == Phy::Oqpsk {
            oq.process(out);
        }
        for f in self.bf.drain(..) {
            if mac::fcs_ok(&f.psdu) {
                out.push(PhyFrame {
                    psdu: f.psdu,
                    rssi_db: f.rssi_db,
                    snr_db: f.snr_db,
                    cfo_hz: f.cfo_hz,
                    start: f.end_sample,
                    soft_fixed: false,
                });
            } else {
                self.fcs_bad += 1;
            }
        }
    }
}

#[derive(Clone, Debug, Default)]
struct Pan {
    pan: u16,
    channel: i32,
    ext_pan: String,
    network_name: String,
    thread_version: i32,
    coordinator: String,
    upper: bool,
    join_open: bool,
    stack_profile: i32,
    rssi: f32,
    packets: u64,
    last: f64,
}

#[derive(Clone, Debug, Default)]
struct Device {
    short: Option<u16>,
    ext: u64,
    vendor: &'static str,
    pan: u16,
    channel: i32,
    role: String,
    rssi: f32,
    packets: u64,
    last_sec: f64,
    last: String,
}

const PAN_MAX: usize = 100;
const DEV_MAX: usize = 600;

/// The receiver of the Zigbee and Thread modes.
pub struct Ieee154Receiver {
    id: ModeId,
    thread: bool,
    rate: f64,
    phy_choice: usize,
    phy: Phy154,
    center: Hz,
    offset: Hz,
    soft: bool,
    frames: Vec<PhyFrame>,
    pans: Vec<Pan>,
    devs: Vec<Device>,
    dev_short: HashMap<u32, usize>,
    dev_ext: HashMap<u64, usize>,
    good: u64,
    encrypted: u64,
    per_type: [u64; 8],
    snr_avg: f64,
    cfo: f64,
    level: f32,
    last_good: f64,
    dirty: bool,
    next_table: f64,
}

impl Ieee154Receiver {
    pub fn new(id: ModeId, thread: bool, rate: f64) -> Self {
        Ieee154Receiver {
            id,
            thread,
            rate,
            phy_choice: 0,
            phy: Phy154::new(rate, Phy::Oqpsk),
            center: 0.0,
            offset: 0.0,
            soft: true,
            frames: Vec::new(),
            pans: Vec::new(),
            devs: Vec::new(),
            dev_short: HashMap::new(),
            dev_ext: HashMap::new(),
            good: 0,
            encrypted: 0,
            per_type: [0; 8],
            snr_avg: 0.0,
            cfo: 0.0,
            level: -200.0,
            last_good: -100.0,
            dirty: false,
            next_table: 0.0,
        }
    }

    fn wanted_phy(&self) -> Phy {
        match self.phy_choice {
            1 => Phy::Oqpsk,
            2 => Phy::Bpsk868,
            3 => Phy::Bpsk915,
            _ => {
                let mhz = (self.center + self.offset) / 1e6;
                if self.center > 0.0 && mhz < 1000.0 && !self.thread {
                    if (mhz - 868.3).abs() < 5.0 {
                        Phy::Bpsk868
                    } else {
                        Phy::Bpsk915
                    }
                } else {
                    Phy::Oqpsk
                }
            }
        }
    }

    fn rebuild(&mut self) {
        let p = self.wanted_phy();
        if p != self.phy.phy {
            self.phy = Phy154::new(self.rate, p);
            self.phy.set_soft(self.soft);
        }
    }

    fn channel(&self) -> i32 {
        if self.center > 0.0 {
            mac::channel_code_of((self.center + self.offset) / 1e6)
        } else {
            0
        }
    }

    fn reindex(&mut self) {
        self.dev_short.clear();
        self.dev_ext.clear();
        for (i, d) in self.devs.iter().enumerate() {
            if let Some(s) = d.short {
                self.dev_short.insert((d.pan as u32) << 16 | s as u32, i);
            }
            if d.ext != 0 {
                self.dev_ext.insert(d.ext, i);
            }
        }
    }

    fn device(&mut self, pan: u16, short: Option<u16>, ext: u64, ch: i32, now: f64) -> usize {
        let si = short.and_then(|s| {
            self.dev_short
                .get(&((pan as u32) << 16 | s as u32))
                .copied()
        });
        let ei = if ext != 0 {
            self.dev_ext.get(&ext).copied()
        } else {
            None
        };
        let i = match si.or(ei) {
            Some(i) => i,
            None => {
                if self.devs.len() >= DEV_MAX {
                    let old = (0..self.devs.len())
                        .min_by(|&a, &b| self.devs[a].last_sec.total_cmp(&self.devs[b].last_sec))
                        .unwrap_or(0);
                    self.devs.remove(old);
                    self.reindex();
                }
                self.devs.push(Device {
                    pan,
                    channel: ch,
                    last_sec: now,
                    rssi: -200.0,
                    ..Device::default()
                });
                self.devs.len() - 1
            }
        };
        let d = &mut self.devs[i];
        if let (Some(s), None) = (short, d.short) {
            d.short = Some(s);
            self.dev_short.insert((pan as u32) << 16 | s as u32, i);
        }
        if ext != 0 && d.ext == 0 {
            d.ext = ext;
            d.vendor = mac::vendor_of_ext(ext);
            self.dev_ext.insert(ext, i);
        }
        d.pan = pan;
        if ch != 0 {
            d.channel = ch;
        }
        i
    }

    fn pan_entry(&mut self, pan: u16, ch: i32) -> usize {
        if let Some(i) = self
            .pans
            .iter()
            .position(|p| p.pan == pan && p.channel == ch)
        {
            return i;
        }
        if self.pans.len() >= PAN_MAX {
            let old = (0..self.pans.len())
                .min_by(|&a, &b| self.pans[a].last.total_cmp(&self.pans[b].last))
                .unwrap_or(0);
            self.pans.remove(old);
        }
        self.pans.push(Pan {
            pan,
            channel: ch,
            thread_version: -1,
            stack_profile: -1,
            ..Pan::default()
        });
        self.pans.len() - 1
    }

    fn accept(&mut self, pf: &PhyFrame, out: &mut RxOutput) {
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

    fn tables(&self, out: &mut RxOutput) {
        let mut pans: Vec<&Pan> = self.pans.iter().collect();
        pans.sort_by(|a, b| b.last.total_cmp(&a.last));
        let rows = pans
            .iter()
            .map(|p| {
                let n = self
                    .devs
                    .iter()
                    .filter(|d| {
                        d.pan == p.pan
                            && (d.channel == p.channel || d.channel == 0 || p.channel == 0)
                    })
                    .count();
                let mut r = vec![
                    format!("0x{:04X}", p.pan),
                    mac::channel_code_name(p.channel),
                    if self.thread {
                        p.network_name.clone()
                    } else {
                        p.ext_pan.clone()
                    },
                ];
                if self.thread {
                    r.push(p.ext_pan.clone());
                    r.push(if p.thread_version >= 0 {
                        p.thread_version.to_string()
                    } else {
                        String::new()
                    });
                } else {
                    r.push(if p.stack_profile >= 0 {
                        p.stack_profile.to_string()
                    } else {
                        String::new()
                    });
                    r.push(if p.upper { "yes" } else { "" }.into());
                }
                r.extend([
                    p.coordinator.clone(),
                    if p.join_open { "open" } else { "closed" }.into(),
                    n.to_string(),
                    p.packets.to_string(),
                    format!("{:.1}", p.rssi),
                ]);
                r
            })
            .collect();
        let cols: &[&str] = if self.thread {
            &[
                "PAN",
                "Channel",
                "Network name",
                "Ext PAN",
                "Version",
                "Coordinator",
                "Join",
                "Devices",
                "Frames",
                "Level dBFS",
            ]
        } else {
            &[
                "PAN",
                "Channel",
                "Ext PAN",
                "Stack profile",
                "Zigbee",
                "Coordinator",
                "Join",
                "Devices",
                "Frames",
                "Level dBFS",
            ]
        };
        out.tables.push(TableOut {
            key: "networks".into(),
            title: "Networks".into(),
            columns: cols.iter().map(|s| s.to_string()).collect(),
            rows,
        });
        let mut devs: Vec<&Device> = self.devs.iter().collect();
        devs.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        let rows = devs
            .iter()
            .map(|d| {
                vec![
                    d.short.map(mac::short_text).unwrap_or_default(),
                    if d.ext != 0 {
                        mac::addr_text(d.ext)
                    } else {
                        String::new()
                    },
                    d.vendor.to_string(),
                    format!("0x{:04X}", d.pan),
                    d.role.clone(),
                    d.packets.to_string(),
                    format!("{:.1}", d.rssi),
                    d.last.clone(),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "devices".into(),
            title: "Devices".into(),
            columns: [
                "Short",
                "Extended",
                "Vendor",
                "PAN",
                "Role",
                "Frames",
                "Level dBFS",
                "Last frame",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let names = [
            "Beacon",
            "Data",
            "Ack",
            "MAC cmd",
            "Reserved",
            "Multipurpose",
            "Fragment",
            "Extended",
        ];
        out.tables.push(TableOut {
            key: "stats".into(),
            title: "Frame types".into(),
            columns: vec!["Type".into(), "Frames".into()],
            rows: names
                .iter()
                .zip(self.per_type.iter())
                .filter(|(_, n)| **n > 0)
                .map(|(a, n)| vec![a.to_string(), n.to_string()])
                .chain(std::iter::once(vec![
                    "encrypted".into(),
                    self.encrypted.to_string(),
                ]))
                .collect(),
        });
    }
}

fn mle_text(c: i32) -> String {
    let n = thread::mle_command_name(c);
    if n.is_empty() {
        format!("command {c}")
    } else {
        n.to_string()
    }
}

impl Receiver for Ieee154Receiver {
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
        let mut frames = std::mem::take(&mut self.frames);
        for chunk in iq.chunks(65536) {
            self.phy.feed(chunk, &mut frames);
            for f in frames.drain(..) {
                self.accept(&f, out);
            }
        }
        self.frames = frames;
        let now = self.phy.seconds();
        if now >= self.next_table {
            self.next_table = now + 0.25;
            if self.dirty {
                self.dirty = false;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let ch = self.channel();
        let text = if self.good == 0 {
            if ch != 0 {
                format!("listening on channel {}", mac::channel_code_name(ch))
            } else {
                "listening for 802.15.4 frames".into()
            }
        } else {
            format!(
                "{} networks, {} devices, {} frames ({} FCS failed), CFO {:.1} kHz",
                self.pans.len(),
                self.devs.len(),
                self.good,
                self.phy.bad(),
                self.cfo / 1e3
            )
        };
        RxStatus {
            locked: self.phy.seconds() - self.last_good < 5.0,
            level_db: self.level,
            snr_db: (self.good > 0).then_some(self.snr_avg as f32),
            text,
            decodes: self.good,
        }
    }

    fn reset(&mut self) {
        self.phy = Phy154::new(self.rate, self.wanted_phy());
        self.phy.set_soft(self.soft);
        self.last_good = -100.0;
        self.next_table = 0.0;
    }

    fn params(&self) -> Vec<Param> {
        let mut v = Vec::new();
        if !self.thread {
            v.push(Param::choice(
                "phy",
                "PHY",
                PHY_CHOICES[self.phy_choice],
                PHY_CHOICES,
            ));
        }
        v.push(Param::bool(
            "soft",
            "Soft second try on FCS failure",
            self.soft,
        ));
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "phy" if !self.thread => {
                let i = PHY_CHOICES
                    .iter()
                    .position(|c| *c == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": not a PHY")))?;
                self.phy_choice = i;
                self.rebuild();
                Ok(())
            }
            "soft" => {
                self.soft = match value {
                    "true" => true,
                    "false" => false,
                    _ => return Err(Error::Format(format!("\"{value}\": not true or false"))),
                };
                self.phy.set_soft(self.soft);
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.center = if center.is_finite() { center } else { 0.0 };
        self.offset = if offset.is_finite() { offset } else { 0.0 };
        self.rebuild();
    }
}
