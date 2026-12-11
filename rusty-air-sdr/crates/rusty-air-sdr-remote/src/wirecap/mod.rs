// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wireshark output (C++ `core/src/wirecap/`, `docs/WIRESHARK-3.8.md`): the
//! decoded packets of the modes that are switched on go to a pcapng file per
//! mode, and to a live capture for the `rusty-air-sdr-extcap` program.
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
use rusty_air_sdr_core::Decode;
use std::collections::{BTreeSet, HashMap};
use std::fs::File;
use std::io::{BufRead, BufReader, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

mod capture;
mod pcap;

pub use pcap::{
    gsmtap, link_type, lora_tap, packets_of, pcap_file_header, pcap_record, pcapng_interface,
    pcapng_packet, pcapng_section_header, radiotap_80211, udp_in_ipv4, zwave_user,
};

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

/// The Lua dissectors for the private link types (Wireshark plugins folder).
pub const LUA_DISSECTORS: &str = r#"-- RustyAirSDR: Wireshark helpers. Mode S / ADS-B (USER0) and Z-Wave (USER1) have
-- no dissector in Wireshark, so RustyAirSDR writes them under private link types
-- and this file reads them. It also turns on NMEA 0183 for UDP port 10110.
local user0 = (wtap_encaps and wtap_encaps.USER0) or (wtap and wtap.USER0) or 45
local user1 = (wtap_encaps and wtap_encaps.USER1) or (wtap and wtap.USER1) or 46

local adsb = Proto("rusty_air_sdr_modes", "Mode S / ADS-B (RustyAirSDR)")
local f_df = ProtoField.uint8("rusty_air_sdr_modes.df", "Downlink format", base.DEC, nil, 0xF8)
local f_ca = ProtoField.uint8("rusty_air_sdr_modes.ca", "Capability / third field", base.DEC, nil, 0x07)
local f_icao = ProtoField.uint24("rusty_air_sdr_modes.icao", "Address (DF 11, 17, 18)", base.HEX)
local f_me = ProtoField.bytes("rusty_air_sdr_modes.me", "Message (ME)")
local f_tc = ProtoField.uint8("rusty_air_sdr_modes.tc", "Type code", base.DEC, nil, 0xF8)
local f_pi = ProtoField.uint24("rusty_air_sdr_modes.parity", "Parity", base.HEX)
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

local zw = Proto("rusty_air_sdr_zwave", "Z-Wave (RustyAirSDR)")
local rates = { [0] = "9.6 kbit/s", [1] = "40 kbit/s", [2] = "100 kbit/s" }
local z_rate = ProtoField.uint8("rusty_air_sdr_zwave.rate", "Rate", base.DEC, rates)
local z_home = ProtoField.uint32("rusty_air_sdr_zwave.home", "Home ID", base.HEX)
local z_src = ProtoField.uint8("rusty_air_sdr_zwave.src", "Source node", base.DEC)
local z_rest = ProtoField.bytes("rusty_air_sdr_zwave.rest", "Frame control, destination, payload and check")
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

const RAW_KEYS: &[&str] = &[
    "hex",
    "raw_hex",
    "frame_hex",
    "data_hex",
    "payload_hex",
    "psdu",
    "mpdu",
];

// ---------------------------------------------------------------- the writer

/// The default port of the live capture socket.
pub const DEFAULT_LIVE_PORT: u16 = 47390;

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

#[cfg(test)]
mod tests;
