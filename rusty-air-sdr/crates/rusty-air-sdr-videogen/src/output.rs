// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Where the transport stream goes: a `.ts` file, or UDP or RTP datagrams of 7 packets each (RTP: a 12 byte header
//! with payload type 33, RFC 2250, in front).
use std::fs::File;
use std::io::{BufWriter, Write};
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    File,
    Udp,
    Rtp,
}

/// 224.0.0.0 to 239.255.255.255.
pub fn is_multicast(host: &str) -> bool {
    let first: String = host
        .trim()
        .chars()
        .take_while(|c| c.is_ascii_digit())
        .collect();
    first.parse::<u32>().is_ok_and(|a| (224..=239).contains(&a))
}

/// "rtp://192.168.1.20:5000" / "udp://..."; empty for a file.
pub fn stream_url(o: Output, host: &str, port: u16) -> String {
    match o {
        Output::File => String::new(),
        Output::Udp => format!("udp://{host}:{port}"),
        Output::Rtp => format!("rtp://{host}:{port}"),
    }
}

/// What to open in VLC on the receiving computer: rtp://@:5000 (unicast) or rtp://@239.1.1.1:5000 (multicast).
pub fn vlc_open_url(o: Output, host: &str, port: u16) -> String {
    let group = if is_multicast(host) { host } else { "" };
    match o {
        Output::File => String::new(),
        Output::Udp => format!("udp://@{group}:{port}"),
        Output::Rtp => format!("rtp://@{group}:{port}"),
    }
}

/// Transport stream packets in one datagram.
const PER_DATAGRAM: usize = 7;

pub struct Sink {
    file: Option<BufWriter<File>>,
    net: Option<(UdpSocket, SocketAddr)>,
    rtp: bool,
    seq: u16,
    ssrc: u32,
    part: Vec<u8>,
    /// Bytes of transport stream taken.
    pub bytes: u64,
    /// The file could not be written.
    pub failed: Option<String>,
}

impl Sink {
    /// A sink that keeps nothing (for the tests and the preview).
    pub fn null() -> Sink {
        Sink {
            file: None,
            net: None,
            rtp: false,
            seq: 0,
            ssrc: 0,
            part: Vec::new(),
            bytes: 0,
            failed: None,
        }
    }

    pub fn file(path: &str) -> Result<Sink, String> {
        if path.trim().is_empty() {
            return Err("Choose a file for the transport stream.".into());
        }
        let f = File::create(path).map_err(|e| format!("Cannot write {path}: {e}"))?;
        Ok(Sink {
            file: Some(BufWriter::with_capacity(1 << 16, f)),
            ..Sink::null()
        })
    }

    /// UDP or RTP to `host`:`port`. `ttl` is for a multicast group.
    pub fn network(rtp: bool, host: &str, port: u16, ttl: u32) -> Result<Sink, String> {
        let addr = (host.trim(), port)
            .to_socket_addrs()
            .ok()
            .and_then(|mut a| a.next())
            .ok_or_else(|| format!("Cannot find the address {host}."))?;
        let bind = if addr.is_ipv4() {
            "0.0.0.0:0"
        } else {
            "[::]:0"
        };
        let sock = UdpSocket::bind(bind).map_err(|e| format!("Cannot open a UDP socket: {e}"))?;
        if addr.ip().is_multicast() && addr.is_ipv4() {
            let _ = sock.set_multicast_ttl_v4(ttl.clamp(1, 255));
        }
        // a simple identifier of this stream; it does not have to be secret
        let ssrc = std::process::id().wrapping_mul(2654435761) ^ port as u32;
        Ok(Sink {
            net: Some((sock, addr)),
            rtp,
            ssrc,
            ..Sink::null()
        })
    }

    fn datagram(&mut self, payload: &[u8], t: f64) {
        let Some((sock, addr)) = &self.net else {
            return;
        };
        // a send that fails (nobody listens, the network is away) must not stop the stream
        if self.rtp {
            let ts = (t.max(0.0) * 90000.0) as u64 as u32;
            let mut d = Vec::with_capacity(12 + payload.len());
            d.extend_from_slice(&[0x80, 33]);
            d.extend_from_slice(&self.seq.to_be_bytes());
            d.extend_from_slice(&ts.to_be_bytes());
            d.extend_from_slice(&self.ssrc.to_be_bytes());
            d.extend_from_slice(payload);
            self.seq = self.seq.wrapping_add(1);
            let _ = sock.send_to(&d, addr);
        } else {
            let _ = sock.send_to(payload, addr);
        }
    }

    /// Whole 188 byte packets; `t` is the time of the stream at the first of them.
    pub fn write(&mut self, packets: &[u8], t: f64) {
        self.bytes += packets.len() as u64;
        if let Some(f) = &mut self.file
            && self.failed.is_none()
            && let Err(e) = f.write_all(packets)
        {
            self.failed = Some(format!("Cannot write the file: {e}"));
        }
        if self.net.is_some() {
            self.part.extend_from_slice(packets);
            let size = PER_DATAGRAM * 188;
            let whole = self.part.len() / size * size;
            let part = std::mem::take(&mut self.part);
            for d in part[..whole].chunks(size) {
                self.datagram(d, t);
            }
            self.part = part[whole..].to_vec();
        }
    }

    /// Sends what is left and closes the file.
    pub fn finish(&mut self) {
        if !self.part.is_empty() {
            let part = std::mem::take(&mut self.part);
            self.datagram(&part, 0.0);
        }
        if let Some(mut f) = self.file.take()
            && let Err(e) = f.flush()
            && self.failed.is_none()
        {
            self.failed = Some(format!("Cannot write the file: {e}"));
        }
    }
}
