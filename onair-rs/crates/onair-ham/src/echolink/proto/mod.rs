// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EchoLink wire formats: the directory (station list) protocol over TCP, and the RTP / RTCP packets that peers send over UDP.
//!
//! Ported from the OnAir C++ `core/src/echolink/el_proto.cpp`. The layouts follow SvxLink's echolib (EchoLinkDirectory.cpp,
//! EchoLinkQso.cpp, rtpacket.cpp; GPL-2.0-or-later, Tobias Blomberg SM0SVX); see THIRD_PARTY.md. The tests check these layouts against
//! local fakes only, never against the real servers.
//!
//! UDP, two ports for each station (5198 audio, 5199 control):
//! - control port: RTCP with the header bits 0xC0: an empty receiver report, then SDES (connect request and keep-alive, every 10 s)
//!   or BYE ("jan2002").
//! - audio port: RTP 0xC0, payload type 3 (GSM 06.10), sequence number, then 4 GSM frames of 33 bytes (80 ms). Text packets start
//!   with "oNDATA": "oNDATA\r<info>" or "oNDATA<CALL>><message>\r\n", both with a NUL at the end.
//!
//! TCP directory (port 5200), one command for each connection: "l" log-in, "s" station list.

use super::gsm610::FRAME_BYTES;

mod packets;

pub use packets::{
    classify_audio_port, is_rtcp_bye, is_rtcp_sdes, login_command, login_command_redacted,
    make_audio_packet, make_bye, make_chat_packet, make_info_packet, make_sdes, parse_audio_packet,
    parse_chat_packet, parse_info_packet, sanitize_callsign, sdes_item, search_stations,
    split_sdes_name, station_kind, upper_call, valid_callsign,
};

pub const DEFAULT_AUDIO_PORT: u16 = 5198;
pub const DIRECTORY_PORT: u16 = 5200;
pub const FRAMES_PER_PACKET: usize = 4;
pub const RTP_HEADER_BYTES: usize = 12;
pub const AUDIO_PACKET_BYTES: usize = RTP_HEADER_BYTES + FRAMES_PER_PACKET * FRAME_BYTES;
pub const PT_GSM: u8 = 0x03;
pub const KEEP_ALIVE_MS: i64 = 10_000;
pub const CONNECT_TIMEOUT_MS: i64 = 50_000;
pub const CONNECT_RETRIES: u32 = 5;
pub const MAX_LOCATION: usize = 27;

const RTP_VERSION_BITS: u8 = 3;
const RTCP_SR: u8 = 200;
const RTCP_RR: u8 = 201;
const RTCP_SDES: u8 = 202;
const RTCP_BYE: u8 = 203;
const SDES_END: u8 = 0;
const SDES_CNAME: u8 = 1;
const SDES_NAME: u8 = 2;
const SDES_EMAIL: u8 = 3;
const SDES_PHONE: u8 = 4;
const SDES_PRIV: u8 = 8;

/// What came in on the audio port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioPortKind {
    Audio,
    Info,
    Chat,
    Unknown,
}

/// The status that the directory shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DirStatus {
    Online,
    Busy,
    Offline,
}

/// The kind of station.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StationKind {
    #[default]
    User,
    Link,
    Repeater,
    Conference,
}

/// One station of the directory list.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Station {
    pub call: String,
    pub description: String,
    pub ip: String,
    pub time: String,
    pub id: i64,
    pub busy: bool,
    pub online: bool,
    pub kind: StationKind,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum PState {
    #[default]
    Start,
    Count,
    Call,
    Data,
    Id,
    Ip,
    End,
    Done,
    Failed,
}

/// Reads the "s" answer as it arrives, in chunks of any size.
#[derive(Clone, Debug, Default)]
pub struct StationListParser {
    st: PState,
    buf: Vec<u8>,
    left: i64,
    cur: Station,
    out: Vec<Station>,
    msg: String,
}

#[cfg(test)]
mod tests;
