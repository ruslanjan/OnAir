// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One EchoLink connection (QSO), without sockets: the caller gives received packets and the clock, and takes the packets to send.
//! Ported from `Session` in the C++ `core/src/echolink/el_client.cpp` (protocol after SvxLink's echolib, see THIRD_PARTY.md).

use super::gsm610::FRAME_BYTES;
use super::proto::*;
use std::net::{IpAddr, SocketAddr};

/// The state of the connection.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum QsoState {
    #[default]
    Idle,
    Connecting,
    Connected,
}

impl QsoState {
    pub fn name(self) -> &'static str {
        match self {
            QsoState::Idle => "not connected",
            QsoState::Connecting => "connecting",
            QsoState::Connected => "connected",
        }
    }
}

/// A packet to send. `ctrl`: to the control port (else the audio port).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OutPacket {
    pub ctrl: bool,
    pub to: SocketAddr,
    pub data: Vec<u8>,
}

/// An audio packet from the peer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RxPacket {
    pub seq: u16,
    pub frames: Vec<[u8; FRAME_BYTES]>,
}

const MAX_RX: usize = 64;
const MAX_CHAT: usize = 256;

/// One connection.
#[derive(Debug, Default)]
pub struct Session {
    call: String,
    name: String,
    info: String,
    pub accept_incoming: bool,
    state: QsoState,
    peer_ip: Option<IpAddr>,
    peer_call: String,
    peer_name: String,
    peer_info: String,
    peer_ctrl: u16,
    peer_audio: u16,
    last_sdes_out: i64,
    last_heard: i64,
    last_audio: Option<i64>,
    retries: u32,
    tx_seq: u16,
    rx_seq: Option<u16>,
    pub packets_in: u64,
    pub packets_out: u64,
    /// Gaps in the sequence numbers of the peer.
    pub lost: u64,
    /// Duplicates and packets out of order (dropped).
    pub late: u64,
    /// Packets dropped because the receive queue was full.
    pub dropped: u64,
    rx: Vec<RxPacket>,
    chat: Vec<String>,
    events: Vec<String>,
    out: Vec<OutPacket>,
}

impl Session {
    pub fn new(call: &str, name: &str, info: &str) -> Self {
        let mut s = Session {
            accept_incoming: true,
            ..Default::default()
        };
        s.set_local(call, name, info);
        s
    }

    pub fn set_local(&mut self, call: &str, name: &str, info: &str) {
        self.call = upper_call(call);
        self.name = name.to_string();
        self.info = if info.is_empty() {
            "Running RustyAirSDR".into()
        } else {
            info.to_string()
        };
    }

    /// A new info text, sent at once when connected.
    pub fn set_info(&mut self, info: &str) {
        self.info = if info.is_empty() {
            "Running RustyAirSDR".into()
        } else {
            info.to_string()
        };
        if self.state == QsoState::Connected {
            let d = make_info_packet(&self.info);
            self.push(false, d);
        }
    }

    pub fn state(&self) -> QsoState {
        self.state
    }
    pub fn peer_call(&self) -> &str {
        &self.peer_call
    }
    pub fn peer_name(&self) -> &str {
        &self.peer_name
    }
    pub fn peer_info(&self) -> &str {
        &self.peer_info
    }
    pub fn peer_ip(&self) -> Option<IpAddr> {
        self.peer_ip
    }
    /// Audio came in the last 300 ms.
    pub fn rx_active(&self, now: i64) -> bool {
        self.state == QsoState::Connected && self.last_audio.is_some_and(|t| now - t < 300)
    }

    fn peer_label(&self) -> String {
        if self.peer_call.is_empty() {
            self.peer_ip.map(|i| i.to_string()).unwrap_or_default()
        } else {
            self.peer_call.clone()
        }
    }

    fn push(&mut self, ctrl: bool, data: Vec<u8>) {
        if let Some(ip) = self.peer_ip {
            let port = if ctrl {
                self.peer_ctrl
            } else {
                self.peer_audio
            };
            self.out.push(OutPacket {
                ctrl,
                to: SocketAddr::new(ip, port),
                data,
            });
        }
    }

    fn send_sdes(&mut self) {
        let d = make_sdes(&self.call, &self.name, "");
        self.push(true, d);
    }

    /// Starts a connection: SDES to the control port (audio port + 1), repeated every 10 s, given up after 5 tries.
    pub fn connect(&mut self, ip: IpAddr, remote_audio_port: u16, now: i64) -> bool {
        if self.state != QsoState::Idle || self.call.is_empty() {
            return false;
        }
        self.peer_ip = Some(ip);
        self.peer_audio = remote_audio_port;
        self.peer_ctrl = remote_audio_port.wrapping_add(1);
        self.peer_call.clear();
        self.peer_name.clear();
        self.peer_info.clear();
        self.state = QsoState::Connecting;
        self.retries = 0;
        self.rx_seq = None;
        self.last_audio = None;
        self.last_sdes_out = now;
        self.last_heard = now;
        self.send_sdes();
        self.events.push(format!("connecting to {ip}"));
        true
    }

    fn set_connected(&mut self, now: i64) {
        self.state = QsoState::Connected;
        self.last_heard = now;
        self.events
            .push(format!("connected to {}", self.peer_label()));
        let d = make_info_packet(&self.info);
        self.push(false, d);
    }

    fn go_idle(&mut self, why: String) {
        if self.state != QsoState::Idle && !why.is_empty() {
            self.events.push(why);
        }
        self.state = QsoState::Idle;
        self.peer_ip = None;
        self.peer_ctrl = 0;
        self.peer_audio = 0;
        self.last_audio = None;
    }

    /// BYE, then Idle.
    pub fn disconnect(&mut self) {
        if self.state == QsoState::Idle {
            return;
        }
        self.push(true, make_bye());
        let why = format!("disconnected from {}", self.peer_label());
        self.go_idle(why);
    }

    /// A packet on the control port.
    pub fn on_ctrl(&mut self, from: SocketAddr, p: &[u8], now: i64) {
        let ip = from.ip();
        let src = from.port();
        let from_peer = self.state != QsoState::Idle
            && Some(ip) == self.peer_ip
            && (self.state == QsoState::Connecting || src == self.peer_ctrl);
        if is_rtcp_bye(p) {
            if from_peer {
                let why = format!("{} disconnected", self.peer_label());
                self.go_idle(why);
            }
            return;
        }
        if !is_rtcp_sdes(p) {
            return;
        }
        let named = sdes_item(p, 2).and_then(|n| split_sdes_name(&n));
        if !from_peer {
            match named {
                Some((call, name)) if self.state == QsoState::Idle && self.accept_incoming => {
                    self.peer_ip = Some(ip);
                    self.peer_ctrl = src;
                    self.peer_audio = src.wrapping_sub(1);
                    self.peer_call = call.clone();
                    self.peer_name = name;
                    self.peer_info.clear();
                    self.rx_seq = None;
                    self.last_audio = None;
                    self.retries = 0;
                    self.events.push(format!("incoming call from {call}"));
                    self.last_sdes_out = now;
                    self.send_sdes();
                    self.set_connected(now);
                }
                _ => {
                    // busy, or not taking calls: tell the caller
                    self.out.push(OutPacket {
                        ctrl: true,
                        to: from,
                        data: make_bye(),
                    });
                    if let Some((call, _)) = named {
                        self.events.push(format!("refused a call from {call}"));
                    }
                }
            }
            return;
        }
        if let Some((call, name)) = named {
            self.peer_call = call;
            self.peer_name = name;
        }
        self.peer_ctrl = src;
        self.last_heard = now;
        if self.state == QsoState::Connecting {
            self.set_connected(now);
        }
    }

    /// A packet on the audio port.
    pub fn on_audio(&mut self, from: SocketAddr, p: &[u8], now: i64) {
        if self.state == QsoState::Idle || Some(from.ip()) != self.peer_ip {
            return;
        }
        let kind = classify_audio_port(p);
        if self.state != QsoState::Connected && kind == AudioPortKind::Audio {
            return;
        }
        if self.state == QsoState::Connected {
            self.peer_audio = from.port();
        }
        match kind {
            AudioPortKind::Audio => {
                let Some((seq, frames)) = parse_audio_packet(p) else {
                    return;
                };
                self.packets_in += 1;
                if let Some(prev) = self.rx_seq {
                    let d = seq.wrapping_sub(prev) as i16;
                    if d <= 0 {
                        self.late += 1;
                        return;
                    }
                    if d > 1 {
                        self.lost += (d - 1) as u64;
                    }
                }
                self.rx_seq = Some(seq);
                self.last_audio = Some(now);
                if self.rx.len() < MAX_RX {
                    self.rx.push(RxPacket { seq, frames });
                } else {
                    self.dropped += 1;
                }
            }
            AudioPortKind::Info => {
                if let Some(s) = parse_info_packet(p) {
                    self.peer_info = s.chars().take(4096).collect();
                }
            }
            AudioPortKind::Chat => {
                if let Some(s) = parse_chat_packet(p) {
                    if self.chat.len() < MAX_CHAT {
                        self.chat.push(s.chars().take(1024).collect());
                    } else {
                        self.dropped += 1;
                    }
                }
            }
            AudioPortKind::Unknown => {}
        }
    }

    /// Keep-alive, connect retries, time-out.
    pub fn tick(&mut self, now: i64) {
        if self.state == QsoState::Idle {
            return;
        }
        if self.state == QsoState::Connected && now - self.last_heard >= CONNECT_TIMEOUT_MS {
            self.push(true, make_bye());
            let why = format!("connection to {} timed out", self.peer_label());
            self.go_idle(why);
            return;
        }
        if now - self.last_sdes_out >= KEEP_ALIVE_MS {
            if self.state == QsoState::Connecting {
                self.retries += 1;
                if self.retries >= CONNECT_RETRIES {
                    let why = format!("no answer from {}", self.peer_label());
                    self.go_idle(why);
                    return;
                }
            }
            self.last_sdes_out = now;
            self.send_sdes();
        }
    }

    pub fn send_audio(&mut self, frames: &[[u8; FRAME_BYTES]; FRAMES_PER_PACKET]) -> bool {
        if self.state != QsoState::Connected {
            return false;
        }
        let d = make_audio_packet(self.tx_seq, frames);
        self.tx_seq = self.tx_seq.wrapping_add(1);
        self.push(false, d);
        self.packets_out += 1;
        true
    }

    pub fn send_chat(&mut self, message: &str) -> bool {
        if self.state != QsoState::Connected || message.is_empty() {
            return false;
        }
        let d = make_chat_packet(&self.call, message);
        self.push(false, d);
        true
    }

    pub fn take_out(&mut self) -> Vec<OutPacket> {
        std::mem::take(&mut self.out)
    }
    pub fn take_audio(&mut self) -> Vec<RxPacket> {
        std::mem::take(&mut self.rx)
    }
    pub fn take_chat(&mut self) -> Vec<String> {
        std::mem::take(&mut self.chat)
    }
    pub fn take_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.events)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::Ipv4Addr;

    const A: IpAddr = IpAddr::V4(Ipv4Addr::new(10, 0, 0, 1));
    const B: IpAddr = IpAddr::V4(Ipv4Addr::new(10, 0, 0, 2));

    /// Moves the packets of each session to the other one (A on ports 5198/5199, B on 6198/6199).
    fn pump(a: &mut Session, b: &mut Session, now: i64) {
        for _ in 0..10 {
            let (oa, ob) = (a.take_out(), b.take_out());
            if oa.is_empty() && ob.is_empty() {
                return;
            }
            for p in oa {
                let from = SocketAddr::new(A, if p.ctrl { 5199 } else { 5198 });
                if p.to.ip() == B {
                    if p.ctrl {
                        b.on_ctrl(from, &p.data, now)
                    } else {
                        b.on_audio(from, &p.data, now)
                    }
                }
            }
            for p in ob {
                let from = SocketAddr::new(B, if p.ctrl { 6199 } else { 6198 });
                if p.to.ip() == A {
                    if p.ctrl {
                        a.on_ctrl(from, &p.data, now)
                    } else {
                        a.on_audio(from, &p.data, now)
                    }
                }
            }
        }
    }

    #[test]
    fn connect_talk_chat_and_bye() {
        let mut a = Session::new("ly1abc", "Kris", "");
        let mut b = Session::new("LY2XYZ", "Jonas", "Node info");
        assert!(a.connect(B, 6198, 0));
        pump(&mut a, &mut b, 0);
        assert_eq!(a.state(), QsoState::Connected);
        assert_eq!(b.state(), QsoState::Connected);
        assert_eq!((a.peer_call(), a.peer_name()), ("LY2XYZ", "Jonas"));
        assert_eq!(b.peer_call(), "LY1ABC");
        assert_eq!(a.peer_info(), "Node info");
        assert_eq!(b.peer_info(), "Running RustyAirSDR");
        let fr = [[0xD0u8; FRAME_BYTES]; FRAMES_PER_PACKET];
        for _ in 0..3 {
            assert!(a.send_audio(&fr));
        }
        a.tx_seq = a.tx_seq.wrapping_add(2); // two packets lost
        a.send_audio(&fr);
        pump(&mut a, &mut b, 100);
        assert_eq!(b.take_audio().len(), 4);
        assert_eq!(b.lost, 2);
        assert!(b.rx_active(200) && !b.rx_active(500));
        assert!(b.send_chat("hello"));
        pump(&mut a, &mut b, 100);
        assert_eq!(a.take_chat(), vec!["LY2XYZ>hello".to_string()]);
        // a third station is refused while busy
        let mut c = Session::new("LY3Q", "", "");
        c.connect(A, 5198, 0);
        let o = c.take_out();
        a.on_ctrl(
            SocketAddr::new(IpAddr::V4(Ipv4Addr::new(10, 0, 0, 3)), 7199),
            &o[0].data,
            100,
        );
        let r = a.take_out();
        assert!(is_rtcp_bye(&r[0].data));
        a.disconnect();
        pump(&mut a, &mut b, 200);
        assert_eq!(a.state(), QsoState::Idle);
        assert_eq!(b.state(), QsoState::Idle);
        assert!(b.take_events().iter().any(|e| e == "LY1ABC disconnected"));
    }

    #[test]
    fn retries_and_time_out() {
        let mut a = Session::new("LY1ABC", "", "");
        a.connect(B, 5198, 0);
        assert_eq!(a.take_out().len(), 1);
        for k in 1..=5 {
            a.tick(k * KEEP_ALIVE_MS);
        }
        assert_eq!(a.state(), QsoState::Idle);
        assert!(a.take_events().iter().any(|e| e.starts_with("no answer")));
        let mut a = Session::new("LY1ABC", "", "");
        let mut b = Session::new("LY2XYZ", "", "");
        a.connect(B, 6198, 0);
        pump(&mut a, &mut b, 0);
        a.tick(CONNECT_TIMEOUT_MS);
        assert_eq!(a.state(), QsoState::Idle);
        let mut n = Session::new("LY2XYZ", "", "");
        n.accept_incoming = false;
        n.on_ctrl(SocketAddr::new(A, 5199), &make_sdes("LY1ABC", "", ""), 0);
        assert_eq!(n.state(), QsoState::Idle);
        assert!(is_rtcp_bye(&n.take_out()[0].data));
    }
}
