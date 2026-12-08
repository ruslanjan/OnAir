// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ASTERIX receiver: ignores the IQ samples and reads surveillance data from a UDP port, a file (data blocks or a pcap capture) or the
//! built-in demo traffic. The samples only drive the clock: track ages and the demo run on it, and each call reads what has arrived.

use super::proto::*;
use onair_core::{Complex32, Decode, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use std::collections::{BTreeMap, VecDeque};
use std::net::{Ipv4Addr, UdpSocket};

pub const RATE: f64 = 48_000.0;
/// Files larger than this are refused.
const MAX_FILE: u64 = 128 << 20;
const MAX_TRACKS: usize = 2000;
const TRAIL: usize = 40;
/// Decodes per call at most (the rest of a file waits for the next call).
const MAX_DECODES: usize = 500;
/// Datagrams read per call at most.
const MAX_DATAGRAMS: usize = 256;
const DEFAULT_ORIGIN: (f64, f64) = (54.687, 25.28);

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Input {
    Udp,
    File,
    Demo,
    Direct,
}

impl Input {
    fn name(self) -> &'static str {
        match self {
            Input::Udp => "udp",
            Input::File => "file",
            Input::Demo => "demo",
            Input::Direct => "direct",
        }
    }
}

#[derive(Clone, Debug, Default)]
struct Track {
    t: Target,
    pos: Option<(f64, f64)>,
    /// The position came as WGS-84 (not converted from polar / Cartesian).
    reported: bool,
    trail: VecDeque<(f64, f64)>,
    reports: u64,
    last: f64,
}

#[derive(Clone, Debug, Default)]
struct Source {
    per_cat: [u64; 3],
    reports: u64,
    last: f64,
}

/// The demo aircraft: (radius NM, start bearing, GS kt, FL, vrate, callsign, address, squawk, clockwise).
type DemoAc = (f64, f64, f64, f64, f64, &'static str, u32, u32, bool);
const RADAR_AC: [DemoAc; 5] = [
    (
        28.0, 10.0, 200.0, 120.0, 1200.0, "SAS4321", 0x4A1B2C, 2301, true,
    ),
    (
        45.0, 100.0, 250.0, 240.0, 0.0, "RYR58NK", 0x4CA7B1, 4521, true,
    ),
    (
        62.0, 200.0, 430.0, 330.0, 0.0, "DLH7PA", 0x3C65A1, 1234, false,
    ),
    (
        75.0, 280.0, 450.0, 370.0, -800.0, "BAW88Z", 0x400F3A, 7001, true,
    ),
    (
        90.0, 330.0, 470.0, 390.0, 0.0, "AFR1141", 0x3944C8, 5567, false,
    ),
];
const ADSB_AC: [DemoAc; 6] = [
    (
        20.0, 40.0, 160.0, 45.0, 2000.0, "WZZ1432", 0x471F2A, 0, true,
    ),
    (38.0, 80.0, 230.0, 180.0, 0.0, "FIN7CE", 0x461E40, 0, false),
    (55.0, 150.0, 300.0, 280.0, 0.0, "LOT3AW", 0x48AD0B, 0, true),
    (70.0, 220.0, 440.0, 340.0, 0.0, "UAE77", 0x896A11, 0, false),
    (
        82.0, 300.0, 460.0, 360.0, 500.0, "KLM1823", 0x484A21, 0, true,
    ),
    (100.0, 20.0, 480.0, 410.0, 0.0, "SIA321", 0x76CD0E, 0, false),
];
const TRACK_AC: [DemoAc; 5] = [
    (33.0, 0.0, 190.0, 100.0, 0.0, "TVS3FD", 0, 3711, false),
    (50.0, 120.0, 260.0, 220.0, -1500.0, "EZY91", 0, 5201, true),
    (66.0, 190.0, 420.0, 310.0, 0.0, "ITY540", 0, 2000, false),
    (80.0, 250.0, 450.0, 350.0, 0.0, "QTR9", 0, 1000, true),
    (95.0, 340.0, 470.0, 400.0, 0.0, "ETH715", 0, 6314, true),
];

/// A data block of the demo: source 0 radar (CAT 048, polar), 1 ADS-B (CAT 021), 2 tracker (CAT 062); `t` seconds into the demo.
pub fn demo_block(source: usize, t: f64, lat0: f64, lon0: f64) -> Vec<u8> {
    let (cat, set): (u8, &[DemoAc]) = match source {
        0 => (48, &RADAR_AC),
        1 => (21, &ADSB_AC),
        _ => (62, &TRACK_AC),
    };
    let tod = (43200.0 + t).rem_euclid(86400.0);
    let recs: Vec<Vec<u8>> = set
        .iter()
        .enumerate()
        .map(|(i, a)| {
            let (radius, ph0, gs, fl, vr, cs, addr, sq, cw) = *a;
            let dir = if cw { 1.0 } else { -1.0 };
            let deg_s = gs / 3600.0 / radius * 180.0 / std::f64::consts::PI;
            let brg = (ph0 + dir * deg_s * t).rem_euclid(360.0);
            let trk = (brg + if cw { 90.0 } else { 270.0 }).rem_euclid(360.0);
            let mut x = Target {
                cat,
                sac: 25,
                sic: source as i32 + 1,
                tod_s: Some(tod),
                flight_level: Some(fl),
                gs_kt: Some(gs),
                track_deg: Some(trk),
                callsign: cs.into(),
                squawk: (sq != 0).then_some(sq),
                address: (addr != 0).then_some(addr),
                ..Target::default()
            };
            if source == 0 {
                x.polar = Some((radius, brg));
                x.track_no = Some(100 + i as u32);
                x.kind = "Mode S roll-call + PSR".into();
            } else {
                x.lat_lon = Some(polar_to_lat_lon(lat0, lon0, radius, brg, 0.0));
                x.alt_ft = (source == 2).then_some(fl * 100.0);
                x.vrate_fpm = Some(vr);
                x.track_no = Some(if source == 2 { 1000 } else { 500 } + i as u32);
            }
            encode_record(&x)
        })
        .collect();
    wrap_block(cat, &recs)
}

enum FileData {
    /// A stream of data blocks and the read position.
    Raw(Vec<u8>, usize),
    /// pcap UDP payloads.
    Datagrams(VecDeque<Vec<u8>>, usize),
}

pub struct AsterixRx {
    samples: u64,
    tracks: BTreeMap<u64, Track>,
    sources: BTreeMap<u32, Source>,
    stats: BlockStats,
    origin: Option<(f64, f64)>,
    max_age: f64,
    // UDP
    udp_port: u16,
    udp_lan: bool,
    udp_group: String,
    sock: Option<UdpSocket>,
    udp_buf: Vec<u8>,
    datagrams: u64,
    bytes: u64,
    // file
    file_path: String,
    file: Option<FileData>,
    file_total: usize,
    // demo
    demo: bool,
    demo_start: u64,
    demo_next: u64,
    next_table: u64,
    no_identity: u64,
    decodes: u64,
    error: String,
}

impl Default for AsterixRx {
    fn default() -> Self {
        Self::new()
    }
}

fn opt<T: std::fmt::Display>(v: Option<T>) -> String {
    v.map(|x| x.to_string()).unwrap_or_default()
}

impl AsterixRx {
    pub fn new() -> AsterixRx {
        AsterixRx {
            samples: 0,
            tracks: BTreeMap::new(),
            sources: BTreeMap::new(),
            stats: BlockStats::default(),
            origin: None,
            max_age: 60.0,
            udp_port: 0,
            udp_lan: false,
            udp_group: String::new(),
            sock: None,
            udp_buf: vec![0; 65536],
            datagrams: 0,
            bytes: 0,
            file_path: String::new(),
            file: None,
            file_total: 0,
            demo: false,
            demo_start: 0,
            demo_next: 0,
            next_table: 0,
            no_identity: 0,
            decodes: 0,
            error: String::new(),
        }
    }

    fn now(&self) -> f64 {
        self.samples as f64 / RATE
    }

    /// Decodes a datagram or a chunk of whole data blocks and merges it (also for callers that bring their own data).
    pub fn ingest(&mut self, d: &[u8], from: Input, out: &mut RxOutput) -> usize {
        let mut v = Vec::new();
        let used = decode_blocks(d, &mut v, &mut self.stats);
        for t in v {
            self.apply(t, from, out);
        }
        used
    }

    fn apply(&mut self, t: Target, from: Input, out: &mut RxOutput) {
        let now = self.now();
        let sk = ((t.sac & 255) as u32) << 8 | (t.sic & 255) as u32;
        let s = self.sources.entry(sk).or_default();
        s.per_cat[match t.cat {
            21 => 0,
            48 => 1,
            _ => 2,
        }] += 1;
        s.reports += 1;
        s.last = now;
        let id = if t.cat == 21 {
            t.address
                .map(|a| 1u64 << 33 | a as u64)
                .or(t.track_no.map(|n| 1u64 << 32 | n as u64))
        } else {
            t.track_no
                .map(|n| 1u64 << 32 | n as u64)
                .or(t.address.map(|a| 1u64 << 33 | a as u64))
        };
        // the position: WGS-84 as given, or polar / Cartesian from the origin
        let alt_ft = t.flight_level.map(|f| f * 100.0);
        let mut pos = None;
        let mut reported = false;
        if let Some(p) = t.lat_lon {
            pos = Some(p);
            reported = true;
        } else if let (Some((la0, lo0)), Some((rho, th))) = (self.origin, t.polar) {
            let alt = alt_ft.or(id
                .and_then(|i| self.key(&t, i))
                .and_then(|k| self.tracks.get(&k))
                .and_then(|k| k.t.flight_level.map(|f| f * 100.0)));
            pos = Some(polar_to_lat_lon(la0, lo0, rho, th, alt.unwrap_or(0.0)));
        } else if let (Some((la0, lo0)), Some((x, y))) = (self.origin, t.xy) {
            pos = Some(xy_to_lat_lon(la0, lo0, x, y));
        }
        let pos = pos.filter(|p| {
            p.0.is_finite() && p.1.is_finite() && p.0.abs() <= 90.0 && p.1.abs() <= 180.0
        });
        self.emit(&t, pos, from, out);
        let Some(id) = id else {
            self.no_identity += 1;
            return;
        };
        let key = self.key(&t, id).unwrap_or(0);
        if !self.tracks.contains_key(&key)
            && self.tracks.len() >= MAX_TRACKS
            && let Some((&k, _)) = self
                .tracks
                .iter()
                .min_by(|a, b| a.1.last.total_cmp(&b.1.last))
        {
            self.tracks.remove(&k);
        }
        let k = self.tracks.entry(key).or_default();
        k.reports += 1;
        k.last = now;
        let a = &mut k.t;
        a.cat = t.cat;
        a.sac = t.sac;
        a.sic = t.sic;
        if t.track_no.is_some() {
            a.track_no = t.track_no;
        }
        if t.address.is_some() {
            a.address = t.address;
        }
        if !t.callsign.is_empty() {
            a.callsign = t.callsign.clone();
        }
        if t.squawk.is_some() {
            a.squawk = t.squawk;
        }
        macro_rules! keep {
            ($($f:ident),*) => { $( if t.$f.is_some() { a.$f = t.$f; } )* };
        }
        keep!(
            flight_level,
            alt_ft,
            gs_kt,
            track_deg,
            vrate_fpm,
            tod_s,
            tas_kt
        );
        if !t.kind.is_empty() {
            a.kind = t.kind.clone();
        }
        if !t.dep.is_empty() {
            a.dep = t.dep.clone();
        }
        if !t.dst.is_empty() {
            a.dst = t.dst.clone();
        }
        a.on_ground = t.on_ground;
        if let Some(p) = pos {
            k.pos = Some(p);
            k.reported = reported;
            if k.trail
                .back()
                .is_none_or(|b| (b.0 - p.0).abs() + (b.1 - p.1).abs() > 1e-4)
            {
                k.trail.push_back(p);
                if k.trail.len() > TRAIL {
                    k.trail.pop_front();
                }
            }
        }
    }

    fn key(&self, t: &Target, id: u64) -> Option<u64> {
        Some(
            (t.cat as u64) << 56 | ((t.sac & 255) as u64) << 48 | ((t.sic & 255) as u64) << 40 | id,
        )
    }

    fn emit(&mut self, t: &Target, pos: Option<(f64, f64)>, from: Input, out: &mut RxOutput) {
        let mut s = format!("CAT {:03} {}/{}", t.cat, t.sac, t.sic);
        if let Some(n) = t.track_no {
            s += &format!(" trk {n}");
        }
        if let Some(a) = t.address {
            s += &format!(" {a:06X}");
        }
        if !t.callsign.is_empty() {
            s += &format!(" {}", t.callsign);
        }
        if t.squawk.is_some() {
            s += &format!(" sq {}", squawk_text(t.squawk));
        }
        if let Some(fl) = t.flight_level {
            s += &format!(" FL{fl:03.0}");
        }
        if let Some((la, lo)) = t.lat_lon {
            s += &format!(" {la:.4} {lo:.4}");
        } else if let Some((r, th)) = t.polar {
            s += &format!(" {r:.1} NM {th:.1} deg");
        } else if let Some((x, y)) = t.xy {
            s += &format!(" x {x:.0} y {y:.0} m");
        }
        if !t.kind.is_empty() {
            s += &format!(" [{}]", t.kind);
        }
        if t.partial {
            s += " (record cut at an item of unknown length)";
        }
        let mut d = Decode::new(super::ID, s)
            .field("cat", format!("{:03}", t.cat))
            .field("source", format!("{}/{}", t.sac, t.sic))
            .field("input", from.name())
            .field("items", t.items.clone());
        let mut f = |k: &str, v: String| {
            if !v.is_empty() {
                d.fields.push((k.to_string(), v));
            }
        };
        f("track", opt(t.track_no));
        f(
            "address",
            t.address.map(|a| format!("{a:06X}")).unwrap_or_default(),
        );
        f("callsign", t.callsign.clone());
        f(
            "squawk",
            t.squawk.map(|_| squawk_text(t.squawk)).unwrap_or_default(),
        );
        f(
            "flight_level",
            t.flight_level
                .map(|v| format!("{v:.2}"))
                .unwrap_or_default(),
        );
        f(
            "alt_ft",
            t.alt_ft.map(|v| format!("{v:.0}")).unwrap_or_default(),
        );
        f(
            "gs_kt",
            t.gs_kt.map(|v| format!("{v:.1}")).unwrap_or_default(),
        );
        f(
            "track_deg",
            t.track_deg.map(|v| format!("{v:.1}")).unwrap_or_default(),
        );
        f(
            "vrate_fpm",
            t.vrate_fpm.map(|v| format!("{v:.0}")).unwrap_or_default(),
        );
        f("kind", t.kind.clone());
        f("dep", t.dep.clone());
        f("dst", t.dst.clone());
        f(
            "tod_s",
            t.tod_s.map(|v| format!("{v:.3}")).unwrap_or_default(),
        );
        if let Some((la, lo)) = pos {
            d = d.at(la, lo);
        }
        self.decodes += 1;
        out.decodes.push(d);
    }

    fn open_udp(&mut self) -> std::result::Result<(), String> {
        self.sock = None;
        let multi = !self.udp_group.is_empty();
        let group: Option<Ipv4Addr> = if multi {
            let g: Ipv4Addr = self
                .udp_group
                .parse()
                .map_err(|_| "not an IPv4 address".to_string())?;
            if !g.is_multicast() {
                return Err("not a multicast group address (224.0.0.0 to 239.255.255.255)".into());
            }
            Some(g)
        } else {
            None
        };
        if self.udp_port == 0 {
            return Ok(());
        }
        let bind = if self.udp_lan || multi {
            Ipv4Addr::UNSPECIFIED
        } else {
            Ipv4Addr::LOCALHOST
        };
        let s = UdpSocket::bind((bind, self.udp_port))
            .map_err(|e| format!("cannot listen on UDP port {} ({e})", self.udp_port))?;
        s.set_nonblocking(true).map_err(|e| e.to_string())?;
        if let Some(g) = group {
            s.join_multicast_v4(&g, &Ipv4Addr::UNSPECIFIED)
                .map_err(|e| format!("cannot join the multicast group ({e})"))?;
        }
        self.sock = Some(s);
        Ok(())
    }

    /// Reads a file of data blocks or a classic pcap capture.
    fn load_file(&mut self, path: &str) -> std::result::Result<(), String> {
        self.file = None;
        self.file_total = 0;
        if path.is_empty() {
            return Ok(());
        }
        let meta = std::fs::metadata(path).map_err(|e| format!("cannot open the file ({e})"))?;
        if meta.len() == 0 {
            return Err("the file is empty".into());
        }
        if meta.len() > MAX_FILE {
            return Err(format!("the file is larger than {} MB", MAX_FILE >> 20));
        }
        let data = std::fs::read(path).map_err(|e| format!("cannot read the file ({e})"))?;
        let pcap = data.len() >= 4
            && matches!(
                (data[0], data[1]),
                (0xD4, 0xC3) | (0xA1, 0xB2) | (0x4D, 0x3C) | (0x0A, 0x0D)
            );
        if pcap {
            let p = pcap_payloads(&data)?;
            if p.is_empty() {
                return Err("no UDP datagrams in the capture".into());
            }
            self.file_total = p.len();
            self.file = Some(FileData::Datagrams(p.into(), 0));
        } else {
            let len = if data.len() >= 3 {
                (data[1] as usize) << 8 | data[2] as usize
            } else {
                0
            };
            if len < 3 || len > data.len() {
                return Err("not ASTERIX data blocks or a pcap capture".into());
            }
            self.file_total = data.len();
            self.file = Some(FileData::Raw(data, 0));
        }
        Ok(())
    }

    fn poll_udp(&mut self, out: &mut RxOutput) {
        let Some(sock) = self.sock.take() else { return };
        let mut buf = std::mem::take(&mut self.udp_buf);
        for _ in 0..MAX_DATAGRAMS {
            match sock.recv_from(&mut buf) {
                Ok((n, _)) => {
                    self.datagrams += 1;
                    self.bytes += n as u64;
                    self.ingest(&buf[..n], Input::Udp, out);
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(e) => {
                    self.error = format!("UDP: {e}");
                    break;
                }
            }
        }
        self.udp_buf = buf;
        self.sock = Some(sock);
    }

    fn feed_file(&mut self, out: &mut RxOutput) {
        let Some(mut f) = self.file.take() else {
            return;
        };
        let start = out.decodes.len();
        let mut done = false;
        while out.decodes.len() - start < MAX_DECODES && !done {
            match &mut f {
                FileData::Raw(data, pos) => {
                    // one data block at a time
                    if *pos + 3 > data.len() {
                        done = true;
                        continue;
                    }
                    let len = (data[*pos + 1] as usize) << 8 | data[*pos + 2] as usize;
                    if len < 3 || *pos + len > data.len() {
                        // a bad length or a cut block: stop here
                        self.stats.bad_blocks += 1;
                        done = true;
                        continue;
                    }
                    let end = *pos + len;
                    let chunk = data[*pos..end].to_vec();
                    *pos = end;
                    self.ingest(&chunk, Input::File, out);
                }
                FileData::Datagrams(q, n) => match q.pop_front() {
                    Some(d) => {
                        *n += 1;
                        self.datagrams += 1;
                        self.bytes += d.len() as u64;
                        self.ingest(&d, Input::File, out);
                    }
                    None => done = true,
                },
            }
        }
        if !done {
            self.file = Some(f);
        }
    }

    fn tables(&mut self, out: &mut RxOutput) {
        let now = self.now();
        let age = self.max_age;
        self.tracks.retain(|_, k| now - k.last <= age);
        let mut v: Vec<&Track> = self.tracks.values().collect();
        v.sort_by(|a, b| b.last.total_cmp(&a.last));
        let rows = v
            .iter()
            .take(500)
            .map(|k| {
                let a = &k.t;
                vec![
                    format!("{:03}", a.cat),
                    format!("{}/{}", a.sac, a.sic),
                    opt(a.track_no),
                    a.address.map(|x| format!("{x:06X}")).unwrap_or_default(),
                    a.callsign.clone(),
                    a.squawk.map(|_| squawk_text(a.squawk)).unwrap_or_default(),
                    a.flight_level
                        .map(|x| format!("{x:.0}"))
                        .unwrap_or_default(),
                    a.alt_ft.map(|x| format!("{x:.0}")).unwrap_or_default(),
                    a.gs_kt.map(|x| format!("{x:.0}")).unwrap_or_default(),
                    a.track_deg.map(|x| format!("{x:.0}")).unwrap_or_default(),
                    a.vrate_fpm.map(|x| format!("{x:.0}")).unwrap_or_default(),
                    k.pos.map(|p| format!("{:.5}", p.0)).unwrap_or_default(),
                    k.pos.map(|p| format!("{:.5}", p.1)).unwrap_or_default(),
                    if k.pos.is_some() && !k.reported {
                        "from origin".into()
                    } else {
                        String::new()
                    },
                    a.kind.clone(),
                    a.dep.clone(),
                    a.dst.clone(),
                    k.reports.to_string(),
                    format!("{:.0}", now - k.last),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "asterix_tracks".into(),
            title: "ASTERIX tracks".into(),
            columns: [
                "Cat", "Source", "Track", "Address", "Callsign", "Squawk", "FL", "Alt ft", "GS kt",
                "Track", "V/S fpm", "Lat", "Lon", "Position", "Kind", "Dep", "Dst", "Reports",
                "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let rows = self
            .sources
            .iter()
            .map(|(k, s)| {
                vec![
                    format!("{}/{}", k >> 8, k & 255),
                    s.per_cat[0].to_string(),
                    s.per_cat[1].to_string(),
                    s.per_cat[2].to_string(),
                    s.reports.to_string(),
                    format!("{:.0}", now - s.last),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "asterix_sources".into(),
            title: "ASTERIX sources".into(),
            columns: [
                "SAC/SIC", "CAT 021", "CAT 048", "CAT 062", "Reports", "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for AsterixRx {
    fn mode(&self) -> onair_core::ModeId {
        super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let end = self.samples + iq.len() as u64;
        // the demo: a block of each source every second of the sample clock
        while self.demo && self.demo_next <= end {
            self.samples = self.demo_next;
            let t = (self.demo_next - self.demo_start) as f64 / RATE;
            let (la, lo) = self.origin.unwrap_or(DEFAULT_ORIGIN);
            for s in 0..3 {
                let b = demo_block(s, t, la, lo);
                self.ingest(&b, Input::Demo, out);
            }
            self.demo_next += RATE as u64;
        }
        self.samples = end;
        self.poll_udp(out);
        self.feed_file(out);
        if self.samples >= self.next_table {
            self.next_table = self.samples + RATE as u64;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let mut inputs = Vec::new();
        if self.sock.is_some() {
            inputs.push(format!(
                "UDP port {}{}",
                self.udp_port,
                if !self.udp_group.is_empty() {
                    format!(" (multicast {})", self.udp_group)
                } else if self.udp_lan {
                    " (all interfaces)".into()
                } else {
                    " (this computer only)".into()
                }
            ));
        }
        if let Some(f) = &self.file {
            let frac = match f {
                FileData::Raw(d, p) => *p as f64 / d.len().max(1) as f64,
                FileData::Datagrams(_, n) => *n as f64 / self.file_total.max(1) as f64,
            };
            inputs.push(format!("file {:.0}%", frac * 100.0));
        }
        if self.demo {
            inputs.push("demo".into());
        }
        let mut text = format!(
            "{}; {} tracks, {} blocks, {} records ({} cut), {} bad blocks, {} other categories, {} datagrams",
            if inputs.is_empty() {
                "idle".to_string()
            } else {
                inputs.join(", ")
            },
            self.tracks.len(),
            self.stats.blocks,
            self.stats.records,
            self.stats.partial_records,
            self.stats.bad_blocks,
            self.stats.other_category,
            self.datagrams
        );
        if !self.error.is_empty() {
            text += &format!("; {}", self.error);
        }
        RxStatus {
            locked: !self.tracks.is_empty(),
            level_db: -120.0,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        // the inputs are not radio: a retune changes nothing
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::int(
                "udp_port",
                "UDP port (0: off)",
                self.udp_port as i64,
                0,
                65535,
            ),
            Param::bool("udp_lan", "Listen on all interfaces", self.udp_lan),
            Param::text(
                "udp_group",
                "Multicast group (empty: none)",
                &self.udp_group,
            ),
            Param::text(
                "file",
                "File (data blocks or pcap; empty: none)",
                &self.file_path,
            ),
            Param::bool("demo", "Demo traffic", self.demo),
            Param::text(
                "origin",
                "Radar origin \"lat, lon\" (for polar and Cartesian positions)",
                &self
                    .origin
                    .map(|(a, b)| format!("{a}, {b}"))
                    .unwrap_or_default(),
            ),
            Param::float(
                "max_age",
                "Forget tracks after (s)",
                self.max_age,
                5.0,
                3600.0,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = value.trim();
        let fmt = |m: String| onair_core::Error::Format(m);
        let as_bool = || match v.to_ascii_lowercase().as_str() {
            "1" | "true" | "yes" | "on" => Ok(true),
            "0" | "false" | "no" | "off" => Ok(false),
            _ => Err(fmt(format!("\"{v}\" is not yes / no"))),
        };
        match key {
            "udp_port" => {
                let p: u16 = v
                    .parse()
                    .map_err(|_| fmt("the port must be 0 to 65535".into()))?;
                self.udp_port = p;
                self.open_udp().map_err(|e| {
                    self.udp_port = 0;
                    fmt(e)
                })?;
            }
            "udp_lan" => {
                self.udp_lan = as_bool()?;
                self.open_udp().map_err(fmt)?;
            }
            "udp_group" => {
                let old = std::mem::replace(&mut self.udp_group, v.to_string());
                if let Err(e) = self.open_udp() {
                    self.udp_group = old;
                    let _ = self.open_udp();
                    return Err(fmt(e));
                }
            }
            "file" => {
                self.load_file(v).map_err(fmt)?;
                self.file_path = v.to_string();
            }
            "demo" => {
                let on = as_bool()?;
                if on && !self.demo {
                    self.demo_start = self.samples;
                    self.demo_next = self.samples;
                }
                self.demo = on;
            }
            "origin" => {
                if v.is_empty() {
                    self.origin = None;
                } else {
                    let p: Vec<f64> = v
                        .split([',', ' '])
                        .filter(|s| !s.is_empty())
                        .filter_map(|s| s.parse().ok())
                        .collect();
                    match p[..] {
                        [la, lo] if la.abs() <= 90.0 && lo.abs() <= 180.0 => {
                            self.origin = Some((la, lo))
                        }
                        _ => return Err(fmt(format!("\"{v}\": latitude, longitude in degrees"))),
                    }
                }
            }
            "max_age" => {
                let a: f64 = v
                    .parse()
                    .ok()
                    .filter(|a: &f64| a.is_finite())
                    .ok_or_else(|| fmt(format!("\"{v}\" is not a number")))?;
                self.max_age = a.clamp(5.0, 3600.0);
            }
            _ => {
                return Err(onair_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }
}
