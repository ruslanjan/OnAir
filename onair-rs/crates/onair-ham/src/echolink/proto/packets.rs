// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from the OnAir C++ `core/src/echolink/el_proto.cpp`. The layouts follow SvxLink's echolib (EchoLinkDirectory.cpp,
// EchoLinkQso.cpp, rtpacket.cpp; GPL-2.0-or-later, Tobias Blomberg SM0SVX); see THIRD_PARTY.md. The tests check these layouts against
// local fakes only, never against the real servers.

use super::*;

fn add_text(v: &mut Vec<u8>, t: &str) {
    let b = &t.as_bytes()[..t.len().min(255)];
    v.push(b.len() as u8);
    v.extend_from_slice(b);
}

fn null_receiver_report(v: &mut Vec<u8>) {
    v.extend_from_slice(&[RTP_VERSION_BITS << 6, RTCP_RR, 0, 1, 0, 0, 0, 0]);
}

fn finish_subpacket(v: &mut Vec<u8>, start: usize) {
    while (v.len() - start) & 3 != 0 {
        v.push(0);
    }
    let len = (v.len() - start) / 4 - 1;
    v[start + 2] = (len >> 8) as u8;
    v[start + 3] = len as u8;
}

fn version_ok(b: u8) -> bool {
    let ver = (b >> 6) & 3;
    ver == RTP_VERSION_BITS || ver == 1
}

/// Walks an RTCP compound packet. The first subpacket must be SR or RR without padding.
fn walk_rtcp(p: &[u8], mut f: impl FnMut(&[u8]) -> bool) -> bool {
    if p.len() < 4 || !version_ok(p[0]) || p[0] & 0x20 != 0 || (p[1] != RTCP_SR && p[1] != RTCP_RR)
    {
        return false;
    }
    let mut off = 0;
    while off + 4 <= p.len() && version_ok(p[off]) {
        let len = ((((p[off + 2] as usize) << 8) | p[off + 3] as usize) + 1) * 4;
        if off + len > p.len() {
            break;
        }
        if f(&p[off..off + len]) {
            return true;
        }
        off += len;
    }
    false
}

fn no_crlf(s: &str) -> String {
    s.chars().filter(|&c| c != '\r' && c != '\n').collect()
}

fn subpacket_header(v: &mut Vec<u8>, kind: u8) -> usize {
    let start = v.len();
    let ver: u16 = ((RTP_VERSION_BITS as u16) << 14) | kind as u16 | (1 << 8);
    v.extend_from_slice(&ver.to_be_bytes());
    v.extend_from_slice(&[0, 0, 0, 0, 0, 0]);
    start
}

/// SDES: what a station sends to connect and to keep the connection. `privacy` is the optional PRIV item ("" = none).
pub fn make_sdes(call: &str, name: &str, privacy: &str) -> Vec<u8> {
    let mut v = Vec::new();
    null_receiver_report(&mut v);
    let start = subpacket_header(&mut v, RTCP_SDES);
    v.push(SDES_CNAME);
    add_text(&mut v, "CALLSIGN");
    v.push(SDES_NAME);
    add_text(&mut v, &format!("{call:<15}{name}"));
    v.push(SDES_EMAIL);
    add_text(&mut v, "CALLSIGN");
    v.push(SDES_PHONE);
    add_text(&mut v, "08:30");
    if !privacy.is_empty() {
        v.push(SDES_PRIV);
        add_text(&mut v, privacy);
    }
    v.extend_from_slice(&[SDES_END, 0]);
    finish_subpacket(&mut v, start);
    v
}

pub fn make_bye() -> Vec<u8> {
    let mut v = Vec::new();
    null_receiver_report(&mut v);
    let start = subpacket_header(&mut v, RTCP_BYE);
    add_text(&mut v, "jan2002");
    finish_subpacket(&mut v, start);
    v
}

pub fn is_rtcp_bye(p: &[u8]) -> bool {
    walk_rtcp(p, |s| s[1] == RTCP_BYE)
}

pub fn is_rtcp_sdes(p: &[u8]) -> bool {
    walk_rtcp(p, |s| s[1] == RTCP_SDES)
}

/// The text of SDES item `item` (1 CNAME, 2 NAME, 8 PRIV ...). None when the packet has no such item. Never reads past the end.
pub fn sdes_item(p: &[u8], item: u8) -> Option<String> {
    let mut out = None;
    walk_rtcp(p, |s| {
        if s[1] != RTCP_SDES || s[0] & 0x1F == 0 {
            return false;
        }
        let mut c = 8;
        while c + 2 <= s.len() {
            let (t, il) = (s[c], s[c + 1] as usize);
            if t == SDES_END || c + 2 + il > s.len() {
                break;
            }
            if t == item {
                out = Some(String::from_utf8_lossy(&s[c + 2..c + 2 + il]).into_owned());
                break;
            }
            c += 2 + il;
        }
        true
    });
    out
}

/// Letters, digits, - / * _ only, at most 32 characters (the remote station controls this text).
pub fn sanitize_callsign(s: &str) -> String {
    s.chars()
        .filter(|&c| c.is_ascii_alphanumeric() || matches!(c, '-' | '/' | '*' | '_'))
        .take(32)
        .collect()
}

/// The NAME item "LY1ABC         Kris": (callsign, name). None when no callsign is left.
pub fn split_sdes_name(item: &str) -> Option<(String, String)> {
    let ws = |c: char| matches!(c, ' ' | '\t' | '\r' | '\n');
    let (c, rest) = match item.find(ws) {
        Some(i) => (&item[..i], item[i..].trim_start_matches(ws)),
        None => (item, ""),
    };
    let call = sanitize_callsign(c);
    let name: String = rest.chars().filter(|&c| c >= ' ').take(64).collect();
    (!call.is_empty()).then_some((call, name))
}

/// An RTP audio packet with 4 GSM frames.
pub fn make_audio_packet(seq: u16, frames: &[[u8; FRAME_BYTES]; FRAMES_PER_PACKET]) -> Vec<u8> {
    let mut v = vec![0u8; AUDIO_PACKET_BYTES];
    v[0] = 0xC0;
    v[1] = PT_GSM;
    v[2..4].copy_from_slice(&seq.to_be_bytes());
    for (i, f) in frames.iter().enumerate() {
        v[RTP_HEADER_BYTES + i * FRAME_BYTES..RTP_HEADER_BYTES + (i + 1) * FRAME_BYTES]
            .copy_from_slice(f);
    }
    v
}

pub fn classify_audio_port(p: &[u8]) -> AudioPortKind {
    match p.first() {
        None => AudioPortKind::Unknown,
        Some(0xC0) => AudioPortKind::Audio,
        _ if p.len() >= 7 && &p[1..6] == b"NDATA" => {
            if p[6] == b'\r' {
                AudioPortKind::Info
            } else {
                AudioPortKind::Chat
            }
        }
        _ => AudioPortKind::Unknown,
    }
}

/// An RTP GSM packet: (sequence, frames). None for a short packet or another payload type.
pub fn parse_audio_packet(p: &[u8]) -> Option<(u16, Vec<[u8; FRAME_BYTES]>)> {
    if p.len() < RTP_HEADER_BYTES || p[0] != 0xC0 || p[1] != PT_GSM {
        return None;
    }
    let seq = u16::from_be_bytes([p[2], p[3]]);
    let frames: Vec<[u8; FRAME_BYTES]> = p[RTP_HEADER_BYTES..]
        .chunks_exact(FRAME_BYTES)
        .take(FRAMES_PER_PACKET)
        .map(|c| c.try_into().expect("33 bytes"))
        .collect();
    (!frames.is_empty()).then_some((seq, frames))
}

/// '\n' is sent as '\r'.
pub fn make_info_packet(info: &str) -> Vec<u8> {
    let mut v = format!("oNDATA\r{info}").replace('\n', "\r").into_bytes();
    v.push(0);
    v
}

pub fn make_chat_packet(call: &str, message: &str) -> Vec<u8> {
    let mut v = format!("oNDATA{call}>{}\r\n", no_crlf(message)).into_bytes();
    v.push(0);
    v
}

/// '\r' is returned as '\n'.
pub fn parse_info_packet(p: &[u8]) -> Option<String> {
    if classify_audio_port(p) != AudioPortKind::Info {
        return None;
    }
    let nul = p.iter().position(|&c| c == 0).filter(|&n| n >= 7)?;
    Some(String::from_utf8_lossy(&p[7..nul]).replace('\r', "\n"))
}

/// "CALL>message" ('\r' as '\n', the newline at the end removed).
pub fn parse_chat_packet(p: &[u8]) -> Option<String> {
    if classify_audio_port(p) != AudioPortKind::Chat {
        return None;
    }
    let nul = p.iter().position(|&c| c == 0).filter(|&n| n >= 6)?;
    let s = String::from_utf8_lossy(&p[6..nul]).replace('\r', "\n");
    Some(s.trim_end_matches('\n').to_string())
}

fn status_part(st: DirStatus, hhmm: &str) -> String {
    match st {
        DirStatus::Online => format!("ONLINE3.38({hhmm})"),
        DirStatus::Busy => format!("BUSY3.40({hhmm})"),
        DirStatus::Offline => "OFF-V3.40".into(),
    }
}

pub fn upper_call(s: &str) -> String {
    s.chars()
        .filter(|c| !c.is_whitespace())
        .map(|c| c.to_ascii_uppercase())
        .collect()
}

/// The log-in command (bytes: the separator is 0xAC 0xAC).
pub fn login_command(
    call: &str,
    password: &str,
    st: DirStatus,
    hhmm: &str,
    location: &str,
) -> Vec<u8> {
    let loc: String = no_crlf(location).chars().take(MAX_LOCATION).collect();
    let mut v = format!("l{}", upper_call(call)).into_bytes();
    v.extend_from_slice(&[0xAC, 0xAC]);
    v.extend_from_slice(no_crlf(password).as_bytes());
    v.extend_from_slice(format!("\r{}\r{loc}\r", status_part(st, hhmm)).as_bytes());
    v
}

/// The log-in command with the password replaced by "****", for logs.
pub fn login_command_redacted(call: &str, st: DirStatus, hhmm: &str, location: &str) -> String {
    format!(
        "l{} **** {} {}",
        upper_call(call),
        status_part(st, hhmm),
        no_crlf(location)
    )
}

/// EchoLink callsigns: letters and digits with a digit, optional -L / -R, or *CONFERENCE*; upper case.
pub fn valid_callsign(call: &str) -> bool {
    let b = call.as_bytes();
    if b.len() >= 3 && b[0] == b'*' && b[b.len() - 1] == b'*' {
        return b[1..b.len() - 1]
            .iter()
            .all(|&c| c.is_ascii_alphanumeric() || c == b'-' || c == b'_');
    }
    let base = if call.ends_with("-L") || call.ends_with("-R") {
        &call[..call.len() - 2]
    } else {
        call
    };
    if base.len() < 3 || base.len() > 10 {
        return false;
    }
    let mut digit = false;
    let mut alpha = false;
    for c in base.bytes() {
        if c.is_ascii_digit() {
            digit = true;
        } else if c.is_ascii_uppercase() {
            alpha = true;
        } else if c != b'/' {
            return false;
        }
    }
    digit && alpha
}

impl StationKind {
    pub fn name(self) -> &'static str {
        match self {
            StationKind::User => "Station",
            StationKind::Link => "Link",
            StationKind::Repeater => "Repeater",
            StationKind::Conference => "Conference",
        }
    }
}

pub fn station_kind(call: &str) -> StationKind {
    if call.starts_with('*') {
        StationKind::Conference
    } else if call.len() > 2 && call.ends_with("-L") {
        StationKind::Link
    } else if call.len() > 2 && call.ends_with("-R") {
        StationKind::Repeater
    } else {
        StationKind::User
    }
}

impl StationListParser {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn done(&self) -> bool {
        self.st == PState::Done
    }
    pub fn failed(&self) -> bool {
        self.st == PState::Failed
    }
    pub fn stations(&self) -> &[Station] {
        &self.out
    }
    /// Server text lines (callsign " "), for example "INCORRECT PASSWORD".
    pub fn message(&self) -> &str {
        &self.msg
    }
    pub fn bad_password(&self) -> bool {
        self.msg.starts_with("INCORRECT PASSWORD")
    }

    pub fn feed(&mut self, p: &[u8]) {
        if matches!(self.st, PState::Done | PState::Failed) {
            return;
        }
        self.buf.extend_from_slice(p);
        if self.buf.len() > 1 << 24 {
            self.st = PState::Failed;
            return;
        }
        loop {
            match self.st {
                PState::Start => {
                    if self.buf.len() < 4 {
                        return;
                    }
                    if &self.buf[..4] != b"@@@\n" {
                        self.st = PState::Failed;
                        return;
                    }
                    self.buf.drain(..4);
                    self.st = PState::Count;
                    continue;
                }
                PState::End => {
                    if self.buf.len() < 3 {
                        return;
                    }
                    self.st = if &self.buf[..3] == b"+++" {
                        PState::Done
                    } else {
                        PState::Failed
                    };
                    return;
                }
                PState::Done | PState::Failed => return,
                _ => {}
            }
            let Some(nl) = self.buf.iter().position(|&c| c == b'\n') else {
                return;
            };
            let mut l: String = self.buf[..nl].iter().map(|&c| c as char).collect();
            self.buf.drain(..=nl);
            if l.ends_with('\r') {
                l.pop();
            }
            self.line(l);
        }
    }

    pub(super) fn line(&mut self, l: String) {
        match self.st {
            PState::Count => {
                self.left = crate::util::atoi(&l);
                if !(0..=200_000).contains(&self.left) {
                    self.st = PState::Failed;
                    return;
                }
                self.st = if self.left > 0 {
                    PState::Call
                } else {
                    PState::End
                };
            }
            PState::Call => {
                self.cur = Station {
                    call: l,
                    id: -1,
                    ..Default::default()
                };
                self.st = PState::Data;
            }
            PState::Data => {
                if let Some(b) = l.rfind('[') {
                    let tail = &l[b + 1..];
                    self.cur.online = tail.contains("ON");
                    self.cur.busy = tail.contains("BUSY");
                    if let Some(sp) = tail.find(' ') {
                        self.cur.time = tail[sp + 1..].chars().take(5).collect();
                    }
                    self.cur.description = l[..b].to_string();
                } else {
                    self.cur.description = l;
                }
                self.cur
                    .description
                    .truncate(self.cur.description.trim_end_matches(' ').len());
                self.st = PState::Id;
            }
            PState::Id => {
                self.cur.id = crate::util::atoi(&l);
                self.st = PState::Ip;
            }
            PState::Ip => {
                self.cur.ip = l;
                if self.cur.call == "." {
                    self.st = PState::Call;
                    return;
                }
                let mut cur = std::mem::take(&mut self.cur);
                if cur.call == " " {
                    self.msg += &cur.description;
                    self.msg.push('\n');
                } else {
                    cur.call = sanitize_callsign(&cur.call);
                    cur.kind = station_kind(&cur.call);
                    if !cur.call.is_empty() {
                        self.out.push(cur);
                    }
                }
                self.left -= 1;
                self.st = if self.left <= 0 {
                    PState::End
                } else {
                    PState::Call
                };
            }
            _ => {}
        }
    }
}

/// Search: a substring (not case-sensitive) of the callsign, description or node number. `kinds`: bit mask of 1 << StationKind
/// (0 = all).
pub fn search_stations<'a>(all: &'a [Station], query: &str, kinds: u32) -> Vec<&'a Station> {
    let q = query.to_lowercase();
    all.iter()
        .filter(|s| kinds == 0 || kinds & (1 << s.kind as u32) != 0)
        .filter(|s| {
            q.is_empty()
                || s.call.to_lowercase().contains(&q)
                || s.description.to_lowercase().contains(&q)
                || s.id.to_string().contains(&q)
        })
        .collect()
}
