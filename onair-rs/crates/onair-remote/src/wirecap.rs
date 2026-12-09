// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wireshark output (C++ `core/src/wirecap/`, `docs/WIRESHARK-3.8.md`): the
//! decoded packets of the modes that are switched on go to a pcapng file per
//! mode, and to a live capture for the `onair-extcap` program.
//!
//! A packet is taken from the bytes a decode carries (`hex`, `psdu`,
//! `nmea`, ...). The link type follows the C++ table; a mode with raw bytes
//! but no Wireshark dissector goes out as DLT_USER2 (149).
//!
//! Every switch is off by default. The live socket binds to 127.0.0.1 only,
//! and only while a switch is on. Packets are written as received, before
//! any decryption.

use crate::bridge::DecodeSink;
use crate::feeds::{aprs_of, raw_bytes};
use crate::feeds_fmt::{ax25_ui, from_hex};
use crate::net::TcpServer;
use crate::policy::Event;
use crossbeam_channel::{Sender, bounded};
use onair_core::Decode;
use std::collections::{BTreeSet, HashMap};
use std::fs::File;
use std::io::{BufRead, BufReader, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

// ---------------------------------------------------------------- formats

pub const LINK_AX25: u32 = 3;
pub const LINK_RAW: u32 = 101;
pub const LINK_80211_RADIOTAP: u32 = 127;
pub const LINK_USER0: u32 = 147;
pub const LINK_USER1: u32 = 148;
pub const LINK_USER2: u32 = 149;
pub const LINK_154_FCS: u32 = 195;
pub const LINK_154_NOFCS: u32 = 230;
pub const LINK_BTLE: u32 = 251;
pub const LINK_LORATAP: u32 = 270;
/// Largest packet kept.
pub const SNAPLEN: u32 = 65535;
/// Largest file; the writer stops that file there.
pub const MAX_FILE: u64 = 1 << 30;

fn le16(o: &mut Vec<u8>, v: u32) {
    o.extend_from_slice(&(v as u16).to_le_bytes());
}
fn le32(o: &mut Vec<u8>, v: u32) {
    o.extend_from_slice(&v.to_le_bytes());
}
fn be16(o: &mut Vec<u8>, v: u32) {
    o.extend_from_slice(&(v as u16).to_be_bytes());
}
fn pad4(o: &mut Vec<u8>) {
    while !o.len().is_multiple_of(4) {
        o.push(0);
    }
}
fn option(o: &mut Vec<u8>, code: u16, v: &str) {
    le16(o, u32::from(code));
    le16(o, v.len() as u32);
    o.extend_from_slice(v.as_bytes());
    pad4(o);
}
fn block(kind: u32, mut body: Vec<u8>) -> Vec<u8> {
    pad4(&mut body);
    let total = body.len() as u32 + 12;
    let mut o = Vec::with_capacity(total as usize);
    le32(&mut o, kind);
    le32(&mut o, total);
    o.extend_from_slice(&body);
    le32(&mut o, total);
    o
}

/// The classic pcap file header (microseconds).
pub fn pcap_file_header(linktype: u32, snaplen: u32) -> Vec<u8> {
    let mut o = Vec::with_capacity(24);
    le32(&mut o, 0xA1B2_C3D4);
    le16(&mut o, 2);
    le16(&mut o, 4);
    le32(&mut o, 0);
    le32(&mut o, 0);
    le32(&mut o, snaplen);
    le32(&mut o, linktype);
    o
}

/// One classic pcap record; `t` in microseconds since 1970.
pub fn pcap_record(o: &mut Vec<u8>, t: i64, p: &[u8]) {
    le32(o, (t / 1_000_000) as u32);
    le32(o, (t % 1_000_000) as u32);
    le32(o, p.len() as u32);
    le32(o, p.len() as u32);
    o.extend_from_slice(p);
}

/// The pcapng section header block.
pub fn pcapng_section_header(application: &str) -> Vec<u8> {
    let mut b = Vec::new();
    le32(&mut b, 0x1A2B_3C4D);
    le16(&mut b, 1);
    le16(&mut b, 0);
    le32(&mut b, 0xFFFF_FFFF);
    le32(&mut b, 0xFFFF_FFFF);
    option(&mut b, 4, application);
    le32(&mut b, 0);
    block(0x0A0D_0D0A, b)
}

/// A pcapng interface description block (microsecond time stamps).
pub fn pcapng_interface(linktype: u32, name: &str, description: &str, snaplen: u32) -> Vec<u8> {
    let mut b = Vec::new();
    le16(&mut b, linktype);
    le16(&mut b, 0);
    le32(&mut b, snaplen);
    option(&mut b, 2, name);
    option(&mut b, 3, description);
    le32(&mut b, 0);
    block(1, b)
}

/// A pcapng enhanced packet block; `t` in microseconds since 1970.
pub fn pcapng_packet(iface: u32, t: i64, p: &[u8]) -> Vec<u8> {
    let mut b = Vec::with_capacity(p.len() + 24);
    le32(&mut b, iface);
    le32(&mut b, ((t as u64) >> 32) as u32);
    le32(&mut b, t as u32);
    le32(&mut b, p.len() as u32);
    le32(&mut b, p.len() as u32);
    b.extend_from_slice(p);
    block(6, b)
}

/// A payload in IPv4 + UDP (127.0.0.1 to 127.0.0.1; a placeholder header,
/// the packet never went over a network).
pub fn udp_in_ipv4(dst_port: u16, p: &[u8], src_port: u16) -> Vec<u8> {
    let total = 28 + p.len();
    let mut o = Vec::with_capacity(total);
    o.extend_from_slice(&[0x45, 0]);
    be16(&mut o, total.min(65535) as u32);
    be16(&mut o, 0);
    be16(&mut o, 0x4000);
    o.extend_from_slice(&[64, 17, 0, 0]);
    o.extend_from_slice(&[127, 0, 0, 1, 127, 0, 0, 1]);
    let mut s: u32 = (0..20)
        .step_by(2)
        .map(|i| u32::from(o[i]) << 8 | u32::from(o[i + 1]))
        .sum();
    while s >> 16 != 0 {
        s = (s & 0xFFFF) + (s >> 16);
    }
    let c = !(s as u16);
    o[10] = (c >> 8) as u8;
    o[11] = c as u8;
    be16(&mut o, u32::from(src_port));
    be16(&mut o, u32::from(dst_port));
    be16(&mut o, (p.len() + 8).min(65535) as u32);
    be16(&mut o, 0);
    o.extend_from_slice(p);
    o
}

/// GSMTAP version 2 header and payload.
#[allow(clippy::too_many_arguments)]
pub fn gsmtap(
    kind: u8,
    sub: u8,
    p: &[u8],
    arfcn: u16,
    timeslot: u8,
    fnum: u32,
    signal_dbm: i8,
    snr_db: i8,
) -> Vec<u8> {
    let mut o = vec![2, 4, kind, timeslot];
    be16(&mut o, u32::from(arfcn));
    o.extend_from_slice(&[signal_dbm as u8, snr_db as u8]);
    o.extend_from_slice(&fnum.to_be_bytes());
    o.extend_from_slice(&[sub, 0, 0, 0]);
    o.extend_from_slice(p);
    o
}

/// A radiotap header (flags, optional channel and dBm signal) and an 802.11 frame.
pub fn radiotap_80211(f: &[u8], freq_mhz: u32, dbm: f32) -> Vec<u8> {
    let has_freq = freq_mhz > 0;
    let has_dbm = dbm > -127.5 && dbm < 0.0;
    let mut present = 1u32 << 1;
    let mut body = vec![0u8];
    if has_freq {
        present |= 1 << 3;
        body.push(0);
        le16(&mut body, freq_mhz);
        le16(&mut body, if freq_mhz < 3000 { 0x0080 } else { 0x0100 });
    }
    if has_dbm {
        present |= 1 << 5;
        body.push(dbm.round() as i8 as u8);
    }
    let mut o = vec![0, 0];
    le16(&mut o, 8 + body.len() as u32);
    le32(&mut o, present);
    o.extend_from_slice(&body);
    o.extend_from_slice(f);
    o
}

/// The LoRaTap version 0 header and the PHY payload.
pub fn lora_tap(phy: &[u8], freq_hz: f64, bw_hz: f64, sf: i32, snr_db: f32, sync: u8) -> Vec<u8> {
    let mut o = vec![0, 0];
    be16(&mut o, 15);
    let f = if freq_hz > 0.0 && freq_hz < 4.3e9 {
        freq_hz.round() as u32
    } else {
        0
    };
    o.extend_from_slice(&f.to_be_bytes());
    o.push((bw_hz / 125_000.0).round().clamp(0.0, 255.0) as u8);
    o.push(sf.clamp(0, 255) as u8);
    o.extend_from_slice(&[255, 255, 255]);
    o.push((snr_db * 4.0).round().clamp(-128.0, 127.0) as i8 as u8);
    o.push(sync);
    o.extend_from_slice(phy);
    o
}

/// A Z-Wave MPDU under USER1: one byte for the rate (0: 9.6, 1: 40, 2: 100 kbit/s).
pub fn zwave_user(mpdu: &[u8], rate: i32) -> Vec<u8> {
    let mut o = vec![if (1..=3).contains(&rate) {
        (rate - 1) as u8
    } else {
        0
    }];
    o.extend_from_slice(mpdu);
    o
}

/// The Lua dissectors for the private link types (Wireshark plugins folder).
pub const LUA_DISSECTORS: &str = r#"-- OnAir: Wireshark helpers. Mode S / ADS-B (USER0) and Z-Wave (USER1) have
-- no dissector in Wireshark, so OnAir writes them under private link types
-- and this file reads them. It also turns on NMEA 0183 for UDP port 10110.
local user0 = (wtap_encaps and wtap_encaps.USER0) or (wtap and wtap.USER0) or 45
local user1 = (wtap_encaps and wtap_encaps.USER1) or (wtap and wtap.USER1) or 46

local adsb = Proto("onair_modes", "Mode S / ADS-B (OnAir)")
local f_df = ProtoField.uint8("onair_modes.df", "Downlink format", base.DEC, nil, 0xF8)
local f_ca = ProtoField.uint8("onair_modes.ca", "Capability / third field", base.DEC, nil, 0x07)
local f_icao = ProtoField.uint24("onair_modes.icao", "Address (DF 11, 17, 18)", base.HEX)
local f_me = ProtoField.bytes("onair_modes.me", "Message (ME)")
local f_tc = ProtoField.uint8("onair_modes.tc", "Type code", base.DEC, nil, 0xF8)
local f_pi = ProtoField.uint24("onair_modes.parity", "Parity", base.HEX)
adsb.fields = { f_df, f_ca, f_icao, f_me, f_tc, f_pi }
function adsb.dissector(tvb, pinfo, tree)
    local n = tvb:captured_len()
    if n ~= 7 and n ~= 14 then return 0 end
    pinfo.cols.protocol = "Mode S"
    local t = tree:add(adsb, tvb())
    local df = math.floor(tvb(0, 1):uint() / 8)
    t:add(f_df, tvb(0, 1))
    t:add(f_ca, tvb(0, 1))
    if df == 11 or df == 17 or df == 18 then
        t:add(f_icao, tvb(1, 3))
        pinfo.cols.info = string.format("DF %d, %06X", df, tvb(1, 3):uint())
    else
        pinfo.cols.info = string.format("DF %d", df)
    end
    if n == 14 and (df == 17 or df == 18) then
        t:add(f_me, tvb(4, 7))
        t:add(f_tc, tvb(4, 1))
    end
    t:add(f_pi, tvb(n - 3, 3))
    return n
end
DissectorTable.get("wtap_encap"):add(user0, adsb)

local zw = Proto("onair_zwave", "Z-Wave (OnAir)")
local rates = { [0] = "9.6 kbit/s", [1] = "40 kbit/s", [2] = "100 kbit/s" }
local z_rate = ProtoField.uint8("onair_zwave.rate", "Rate", base.DEC, rates)
local z_home = ProtoField.uint32("onair_zwave.home", "Home ID", base.HEX)
local z_src = ProtoField.uint8("onair_zwave.src", "Source node", base.DEC)
local z_rest = ProtoField.bytes("onair_zwave.rest", "Frame control, destination, payload and check")
zw.fields = { z_rate, z_home, z_src, z_rest }
function zw.dissector(tvb, pinfo, tree)
    if tvb:captured_len() < 6 then return 0 end
    pinfo.cols.protocol = "Z-Wave"
    local t = tree:add(zw, tvb())
    t:add(z_rate, tvb(0, 1))
    t:add(z_home, tvb(1, 4))
    t:add(z_src, tvb(5, 1))
    if tvb:captured_len() > 6 then t:add(z_rest, tvb(6)) end
    pinfo.cols.info = string.format("Home %08X, node %d", tvb(1, 4):uint(), tvb(5, 1):uint())
    return tvb:captured_len()
end
DissectorTable.get("wtap_encap"):add(user1, zw)

local nmea = Dissector.get("nmea0183")
if nmea then DissectorTable.get("udp.port"):add(10110, nmea) end
"#;

// ---------------------------------------------------------------- packets of decodes

/// The link type of a mode (a mode that is not listed uses USER2 when its
/// decodes carry raw bytes).
pub fn link_type(mode: &str) -> u32 {
    match mode {
        "ais" => LINK_RAW,
        "adsb" => LINK_USER0,
        "zwave" => LINK_USER1,
        "zigbee" | "thread" => LINK_154_FCS,
        "wisun" => LINK_154_NOFCS,
        "lorawan" => LINK_LORATAP,
        "aprs" => LINK_AX25,
        "wi_fi_networks" | "halow" => LINK_80211_RADIOTAP,
        _ => LINK_USER2,
    }
}

const RAW_KEYS: &[&str] = &[
    "hex",
    "raw_hex",
    "frame_hex",
    "data_hex",
    "payload_hex",
    "psdu",
    "mpdu",
];

/// The packets of one decode, for its mode's link type.
pub fn packets_of(e: &Event) -> Vec<Vec<u8>> {
    let num = |k: &str| e.field(k).and_then(|v| v.trim().parse::<f64>().ok());
    match e.mode_id.as_str() {
        "ais" => e
            .fields
            .iter()
            .filter(|(k, v)| k == "nmea" && v.starts_with('!'))
            .map(|(_, v)| udp_in_ipv4(10110, format!("{v}\r\n").as_bytes(), 10110))
            .collect(),
        "adsb" => raw_bytes(e, RAW_KEYS)
            .filter(|b| b.len() == 7 || b.len() == 14)
            .into_iter()
            .collect(),
        "zwave" => raw_bytes(e, RAW_KEYS)
            .map(|b| zwave_user(&b, num("rate_index").map_or(0, |r| r as i32)))
            .into_iter()
            .collect(),
        "lorawan" => raw_bytes(e, RAW_KEYS)
            .map(|b| {
                lora_tap(
                    &b,
                    e.freq_hz,
                    num("bw_hz").unwrap_or(125_000.0),
                    num("sf").map_or(0, |v| v as i32),
                    num("snr_db").unwrap_or(0.0) as f32,
                    0x34,
                )
            })
            .into_iter()
            .collect(),
        "aprs" => aprs_of(e)
            .filter(|a| a.4)
            .and_then(|(f, t, p, i, _)| ax25_ui(&f, &t, &p, i.as_bytes()))
            .into_iter()
            .collect(),
        "wi_fi_networks" | "halow" => raw_bytes(e, RAW_KEYS)
            .map(|b| radiotap_80211(&b, (e.freq_hz / 1e6).round() as u32, 0.0))
            .into_iter()
            .collect(),
        _ => RAW_KEYS
            .iter()
            .filter_map(|k| e.field(k))
            .find_map(from_hex)
            .into_iter()
            .collect(),
    }
}

// ---------------------------------------------------------------- the writer

/// The default port of the live capture socket.
pub const DEFAULT_LIVE_PORT: u16 = 47290;

/// The settings.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct WireConfig {
    /// The modes whose packets are captured (empty: none, all off).
    pub modes: BTreeSet<String>,
    /// Write pcapng files.
    pub files: bool,
    pub folder: PathBuf,
    /// Serve the live capture (127.0.0.1 only).
    pub live: bool,
    pub live_port: u16,
}

impl Default for WireConfig {
    fn default() -> Self {
        WireConfig {
            modes: BTreeSet::new(),
            files: true,
            folder: PathBuf::from("wireshark"),
            live: true,
            live_port: DEFAULT_LIVE_PORT,
        }
    }
}

struct OpenFile {
    f: File,
    path: PathBuf,
    bytes: u64,
}

/// Clients of one mode.
type Clients = Vec<Sender<Arc<Vec<u8>>>>;

#[derive(Default)]
struct Live {
    /// mode -> clients
    clients: Mutex<HashMap<String, Clients>>,
    sent: AtomicU64,
}

struct Running {
    tx: Sender<Arc<Event>>,
    th: Option<JoinHandle<()>>,
    srv: Option<TcpServer>,
}

/// The Wireshark output. Add it to a bridge as a [`DecodeSink`].
#[derive(Default)]
pub struct WireCap {
    run: Mutex<Option<Running>>,
    files: Arc<Mutex<Vec<(String, PathBuf, u64)>>>,
    packets: Arc<AtomicU64>,
    dropped: AtomicU64,
    error: Arc<Mutex<String>>,
}

impl DecodeSink for WireCap {
    fn event(&self, e: &Arc<Event>, _d: &Decode) {
        let g = self.run.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(r) = g.as_ref()
            && r.tx.try_send(e.clone()).is_err()
        {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
}

fn stamp(t: f64) -> String {
    let (y, mo, d, h, mi, s, _) = crate::feeds_fmt::utc_parts((t * 1000.0) as i64);
    format!("{y:04}{mo:02}{d:02}-{h:02}{mi:02}{s:02}")
}

impl WireCap {
    pub fn new() -> WireCap {
        WireCap::default()
    }

    /// Apply the settings (closes the files and opens new ones as packets come).
    pub fn configure(&self, c: &WireConfig) -> Result<(), String> {
        self.stop();
        self.error.lock().unwrap_or_else(|e| e.into_inner()).clear();
        if c.modes.is_empty() || (!c.files && !c.live) {
            return Ok(());
        }
        let live = Arc::new(Live::default());
        let srv = if c.live {
            let (l2, modes) = (live.clone(), c.modes.clone());
            let h: crate::net::Handler = Arc::new(move |s, _p, q| serve_live(&l2, &modes, s, q));
            match TcpServer::start("wire", false, c.live_port, 8, None, h) {
                Ok(s) => Some(s),
                Err(e) => {
                    *self.error.lock().unwrap_or_else(|e| e.into_inner()) = e.to_string();
                    None
                }
            }
        } else {
            None
        };
        let (tx, rx) = bounded::<Arc<Event>>(4096);
        let (cfg, files, packets, error) = (
            c.clone(),
            self.files.clone(),
            self.packets.clone(),
            self.error.clone(),
        );
        let th = std::thread::Builder::new()
            .name("onair-wirecap".into())
            .spawn(move || {
                let mut open: HashMap<String, Option<OpenFile>> = HashMap::new();
                for e in rx.iter() {
                    if !cfg.modes.contains(&e.mode_id) {
                        continue;
                    }
                    let pk = packets_of(&e);
                    if pk.is_empty() {
                        continue;
                    }
                    let t = (e.time * 1e6) as i64;
                    let lt = link_type(&e.mode_id);
                    if cfg.files {
                        let slot = open.entry(e.mode_id.clone()).or_insert_with(|| {
                            let _ = std::fs::create_dir_all(&cfg.folder);
                            let path =
                                cfg.folder
                                    .join(format!("{}-{}.pcapng", e.mode_id, stamp(e.time)));
                            match File::create(&path) {
                                Ok(mut f) => {
                                    let mut h = pcapng_section_header(&format!(
                                        "OnAir {}",
                                        env!("CARGO_PKG_VERSION")
                                    ));
                                    h.extend(pcapng_interface(
                                        lt,
                                        &format!("onair-{}", e.mode_id),
                                        &format!("OnAir: {}", e.mode),
                                        SNAPLEN,
                                    ));
                                    let ok = f.write_all(&h).is_ok();
                                    ok.then_some(OpenFile {
                                        f,
                                        path,
                                        bytes: h.len() as u64,
                                    })
                                }
                                Err(err) => {
                                    *error.lock().unwrap_or_else(|e| e.into_inner()) =
                                        format!("{}: {err}", path.display());
                                    None
                                }
                            }
                        });
                        if let Some(of) = slot.as_mut() {
                            for p in &pk {
                                let b = pcapng_packet(0, t, &p[..p.len().min(SNAPLEN as usize)]);
                                if of.bytes + b.len() as u64 > MAX_FILE {
                                    break;
                                }
                                if of.f.write_all(&b).is_ok() {
                                    of.bytes += b.len() as u64;
                                }
                            }
                            let _ = of.f.flush();
                            let mut fl = files.lock().unwrap_or_else(|e| e.into_inner());
                            match fl.iter_mut().find(|x| x.1 == of.path) {
                                Some(x) => x.2 = of.bytes,
                                None => fl.push((e.mode_id.clone(), of.path.clone(), of.bytes)),
                            }
                        }
                    }
                    let mut cl = live.clients.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(v) = cl.get_mut(&e.mode_id) {
                        let mut rec = Vec::new();
                        for p in &pk {
                            pcap_record(&mut rec, t, p);
                        }
                        let rec = Arc::new(rec);
                        v.retain(|s| {
                            !matches!(
                                s.try_send(rec.clone()),
                                Err(crossbeam_channel::TrySendError::Disconnected(_))
                            )
                        });
                        live.sent.fetch_add(1, Ordering::Relaxed);
                    }
                    packets.fetch_add(pk.len() as u64, Ordering::Relaxed);
                }
            })
            .map_err(|e| e.to_string())?;
        *self.run.lock().unwrap_or_else(|e| e.into_inner()) = Some(Running {
            tx,
            th: Some(th),
            srv,
        });
        let e = self.error.lock().unwrap_or_else(|e| e.into_inner()).clone();
        if e.is_empty() { Ok(()) } else { Err(e) }
    }

    /// Close the files and the live socket.
    pub fn stop(&self) {
        if let Some(mut r) = self.run.lock().unwrap_or_else(|e| e.into_inner()).take() {
            drop(r.tx);
            if let Some(t) = r.th.take() {
                let _ = t.join();
            }
            r.srv = None;
        }
    }

    /// The live socket's port (None when off).
    pub fn live_port(&self) -> Option<u16> {
        self.run
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .as_ref()
            .and_then(|r| r.srv.as_ref().map(|s| s.port()))
    }

    /// The files written: (mode, path, bytes).
    pub fn files(&self) -> Vec<(String, PathBuf, u64)> {
        self.files.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    pub fn packets(&self) -> u64 {
        self.packets.load(Ordering::Relaxed)
    }

    pub fn last_error(&self) -> String {
        self.error.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

impl Drop for WireCap {
    fn drop(&mut self) {
        self.stop();
    }
}

/// The extcap protocol: the client sends `ONAIR-WIRE 1 <mode>\n`; the
/// answer is `OK <link type>\n` and then pcap records, or `OFF\n`.
fn serve_live(live: &Live, modes: &BTreeSet<String>, s: std::net::TcpStream, quit: &AtomicBool) {
    let _ = s.set_read_timeout(Some(Duration::from_millis(100)));
    let mut r = BufReader::new(match s.try_clone() {
        Ok(c) => c,
        Err(_) => return,
    });
    let mut line = String::new();
    let t0 = std::time::Instant::now();
    loop {
        if quit.load(Ordering::Relaxed) || t0.elapsed() > Duration::from_secs(5) || line.len() > 200
        {
            return;
        }
        match r.read_line(&mut line) {
            Ok(0) => return,
            Ok(_) if line.ends_with('\n') => break,
            Ok(_) => {}
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(_) => return,
        }
    }
    let mut w = s;
    let _ = w.set_write_timeout(Some(Duration::from_secs(3)));
    let parts: Vec<&str> = line.split_whitespace().collect();
    let mode = match parts.as_slice() {
        ["ONAIR-WIRE", "1", m] if modes.contains(*m) => (*m).to_owned(),
        _ => {
            let _ = w.write_all(b"OFF\n");
            return;
        }
    };
    if w.write_all(format!("OK {}\n", link_type(&mode)).as_bytes())
        .is_err()
    {
        return;
    }
    let (tx, rx) = bounded::<Arc<Vec<u8>>>(1024);
    live.clients
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .entry(mode)
        .or_default()
        .push(tx);
    crate::feeds::serve_fanout_stream(w, rx, quit, &live.sent);
}

#[cfg(test)]
mod tests {
    use super::*;
    use onair_core::ModeId;
    use std::io::Read;

    /// Read a pcapng file back: (link types, packets (interface, time, bytes)).
    #[allow(clippy::type_complexity)]
    fn read_pcapng(b: &[u8]) -> (Vec<u32>, Vec<(u32, u64, Vec<u8>)>) {
        let u32le = |p: usize| u32::from_le_bytes([b[p], b[p + 1], b[p + 2], b[p + 3]]);
        let (mut links, mut pk) = (Vec::new(), Vec::new());
        let mut p = 0;
        while p + 12 <= b.len() {
            let (kind, len) = (u32le(p), u32le(p + 4) as usize);
            assert!(len >= 12 && len % 4 == 0 && p + len <= b.len());
            assert_eq!(u32le(p + len - 4) as usize, len, "trailing length");
            match kind {
                0x0A0D_0D0A => assert_eq!(u32le(p + 8), 0x1A2B_3C4D),
                1 => links.push(u32::from(u16::from_le_bytes([b[p + 8], b[p + 9]]))),
                6 => {
                    let t = (u64::from(u32le(p + 12)) << 32) | u64::from(u32le(p + 16));
                    let n = u32le(p + 20) as usize;
                    pk.push((u32le(p + 8), t, b[p + 28..p + 28 + n].to_vec()));
                }
                _ => panic!("block {kind:x}"),
            }
            p += len;
        }
        assert_eq!(p, b.len());
        (links, pk)
    }

    #[test]
    fn formats() {
        let h = pcap_file_header(147, 65535);
        assert_eq!(h.len(), 24);
        assert_eq!(&h[..4], &[0xD4, 0xC3, 0xB2, 0xA1]);
        let mut r = Vec::new();
        pcap_record(&mut r, 1_500_000, b"ab");
        assert_eq!(&r[..8], &[1, 0, 0, 0, 0x20, 0xA1, 0x07, 0]);
        let ip = udp_in_ipv4(10110, b"x", 10110);
        assert_eq!(ip.len(), 29);
        // the IPv4 header checksum sums to 0xFFFF
        let mut s: u32 = (0..20)
            .step_by(2)
            .map(|i| u32::from(ip[i]) << 8 | u32::from(ip[i + 1]))
            .sum();
        while s >> 16 != 0 {
            s = (s & 0xFFFF) + (s >> 16);
        }
        assert_eq!(s, 0xFFFF);
        assert_eq!(&ip[20..24], &[0x27, 0x7E, 0x27, 0x7E]);
        let rt = radiotap_80211(&[1, 2], 2412, -40.0);
        assert_eq!(&rt[..8], &[0, 0, 15, 0, 0x2A, 0, 0, 0]);
        assert_eq!(rt[8..14], [0, 0, 0x6C, 0x09, 0x80, 0]);
        assert_eq!(rt[14], (-40i8) as u8);
        let lt = lora_tap(&[9], 868.1e6, 125e3, 7, 9.5, 0x34);
        assert_eq!(lt.len(), 16);
        assert_eq!((lt[8], lt[9], lt[13], lt[14]), (1, 7, 38, 0x34));
        assert_eq!(zwave_user(&[5], 2), [1, 5]);
        let g = gsmtap(2, 1, &[7], 10, 3, 5, -50, 10);
        assert_eq!(&g[..4], &[2, 4, 2, 3]);
        assert_eq!(g.len(), 17);
        let mut f = pcapng_section_header("OnAir");
        f.extend(pcapng_interface(147, "a", "b", SNAPLEN));
        f.extend(pcapng_packet(0, 0x1_0000_0002, &[1, 2, 3]));
        let (l, p) = read_pcapng(&f);
        assert_eq!(l, [147]);
        assert_eq!(p, [(0, 0x1_0000_0002, vec![1, 2, 3])]);
    }

    #[test]
    fn packets_of_decodes() {
        let ev = |d: Decode| Event::from_decode(&d, 162e6);
        let a = ev(Decode::new(ModeId("ais"), "x")
            .field("nmea", "!A")
            .field("nmea", "!B"));
        let p = packets_of(&a);
        assert_eq!(p.len(), 2);
        assert_eq!(&p[1][28..], b"!B\r\n");
        let m = ev(Decode::new(ModeId("adsb"), "x").field("hex", "8D4840D6202CC371C32CE0576098"));
        assert_eq!(packets_of(&m)[0].len(), 14);
        assert!(packets_of(&ev(Decode::new(ModeId("adsb"), "x").field("hex", "00"))).is_empty());
        let g = ev(Decode::new(ModeId("pocsag"), "x"));
        assert!(packets_of(&g).is_empty());
        let x = ev(Decode::new(ModeId("wisun"), "x").field("hex", "01 02"));
        assert_eq!(packets_of(&x), [vec![1, 2]]);
        assert_eq!(link_type("wisun"), 230);
        assert_eq!(link_type("mystery"), LINK_USER2);
    }

    #[test]
    fn files_and_live() {
        let dir = std::env::temp_dir().join(format!("onair-wire-{}", std::process::id()));
        let w = WireCap::new();
        let cfg = WireConfig {
            modes: ["adsb".to_owned()].into(),
            folder: dir.clone(),
            live_port: 0,
            ..WireConfig::default()
        };
        w.configure(&cfg).unwrap();
        let port = w.live_port().unwrap();
        // a mode that is off
        let mut c = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        c.write_all(b"ONAIR-WIRE 1 ais\n").unwrap();
        let mut s = String::new();
        c.read_to_string(&mut s).unwrap();
        assert_eq!(s, "OFF\n");
        let mut c = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        c.write_all(b"ONAIR-WIRE 1 adsb\n").unwrap();
        let mut ok = [0u8; 7];
        c.read_exact(&mut ok).unwrap();
        assert_eq!(&ok, b"OK 147\n");
        std::thread::sleep(Duration::from_millis(100));
        let d = Decode::new(ModeId("adsb"), "x").field("hex", "8D4840D6202CC371C32CE0576098");
        let e = Arc::new(Event::from_decode(&d, 1090e6));
        for _ in 0..3 {
            w.event(&e, &d);
        }
        w.event(
            &Arc::new(Event::from_decode(
                &Decode::new(ModeId("ais"), "x").field("nmea", "!x"),
                0.0,
            )),
            &d,
        );
        let mut rec = [0u8; 16 + 14];
        c.read_exact(&mut rec).unwrap();
        assert_eq!(u32::from_le_bytes([rec[8], rec[9], rec[10], rec[11]]), 14);
        assert_eq!(rec[16], 0x8D);
        let t = std::time::Instant::now();
        while w.packets() < 3 && t.elapsed() < Duration::from_secs(3) {
            std::thread::sleep(Duration::from_millis(10));
        }
        w.stop();
        let files = w.files();
        assert_eq!(files.len(), 1);
        assert!(
            files[0]
                .1
                .file_name()
                .unwrap()
                .to_str()
                .unwrap()
                .starts_with("adsb-")
        );
        let b = std::fs::read(&files[0].1).unwrap();
        let (links, pk) = read_pcapng(&b);
        assert_eq!(links, [147]);
        assert_eq!(pk.len(), 3);
        assert_eq!(pk[0].2[..4], [0x8D, 0x48, 0x40, 0xD6]);
        assert!(w.live_port().is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
