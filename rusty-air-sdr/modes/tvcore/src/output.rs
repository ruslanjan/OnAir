// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Transport stream outputs (port of `TsWriter` in `core/src/tv/ts_record.cpp` and the UDP / RTP part of
//! `OutputManager` in `tsout.cpp`): a recorder that writes on its own thread behind a bounded queue (the receiver
//! never waits for the disk), and UDP or RTP streaming of 7 packets per datagram, optionally one service only.

use crate::demux::TsSnapshot;
use crate::ts::{NULL_PID, ServiceFilter, TS_PACKET, pid_of};
use std::io::Write;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

const CHUNK: usize = 188 * 348; // 64 KiB of packets

/// Counters shared with the writer thread.
#[derive(Default, Debug)]
struct RecShared {
    written: AtomicU64,
    failed: AtomicBool,
    error: Mutex<String>,
}

/// Records packets to a `.ts` file. `write` never blocks: when the queue (bounded) is full, the chunk is dropped and
/// counted.
pub struct TsRecorder {
    path: String,
    tx: Option<SyncSender<Vec<u8>>>,
    th: Option<JoinHandle<()>>,
    buf: Vec<u8>,
    shared: Arc<RecShared>,
    dropped: u64,
    filter: ServiceFilter,
}

impl TsRecorder {
    /// Create (truncate) the file; `max_queue_bytes` bounds what may wait for the disk. `service`: record one
    /// service only (its own PIDs and a one-programme PAT).
    pub fn open(
        path: &str,
        max_queue_bytes: usize,
        service: Option<u16>,
    ) -> std::io::Result<TsRecorder> {
        let f = std::fs::File::create(path)?;
        let slots = (max_queue_bytes / CHUNK).max(2);
        let (tx, rx) = sync_channel::<Vec<u8>>(slots);
        let shared = Arc::new(RecShared::default());
        let sh = shared.clone();
        let th = std::thread::Builder::new()
            .name("rusty-air-sdr-ts-record".into())
            .spawn(move || {
                let mut w = std::io::BufWriter::new(f);
                for chunk in rx {
                    if sh.failed.load(Ordering::Relaxed) {
                        continue;
                    }
                    match w.write_all(&chunk) {
                        Ok(()) => {
                            sh.written.fetch_add(chunk.len() as u64, Ordering::Relaxed);
                        }
                        Err(e) => {
                            sh.failed.store(true, Ordering::Relaxed);
                            if let Ok(mut s) = sh.error.lock() {
                                *s = e.to_string();
                            }
                        }
                    }
                }
                if let Err(e) = w.flush() {
                    sh.failed.store(true, Ordering::Relaxed);
                    if let Ok(mut s) = sh.error.lock() {
                        *s = e.to_string();
                    }
                }
            })?;
        Ok(TsRecorder {
            path: path.to_owned(),
            tx: Some(tx),
            th: Some(th),
            buf: Vec::with_capacity(CHUNK),
            shared,
            dropped: 0,
            filter: ServiceFilter::new(service, true),
        })
    }

    pub fn path(&self) -> &str {
        &self.path
    }

    /// Tell the service filter about the PIDs (call when the service list changes).
    pub fn update(&mut self, snap: &TsSnapshot) {
        self.filter.update(snap);
    }

    /// One packet.
    pub fn write(&mut self, p: &[u8; TS_PACKET]) {
        let Some(p) = self.filter.process(p) else {
            return;
        };
        self.buf.extend_from_slice(&p);
        if self.buf.len() >= CHUNK {
            self.send();
        }
    }

    fn send(&mut self) {
        if self.buf.is_empty() {
            return;
        }
        let chunk = std::mem::replace(&mut self.buf, Vec::with_capacity(CHUNK));
        if let Some(tx) = &self.tx {
            match tx.try_send(chunk) {
                Ok(()) => {}
                Err(TrySendError::Full(c)) | Err(TrySendError::Disconnected(c)) => {
                    self.dropped += (c.len() / TS_PACKET) as u64
                }
            }
        }
    }

    /// Bytes on the disk.
    pub fn bytes(&self) -> u64 {
        self.shared.written.load(Ordering::Relaxed)
    }

    /// Packets dropped because the disk was too slow.
    pub fn dropped_packets(&self) -> u64 {
        self.dropped
    }

    /// A write failed (the message).
    pub fn error(&self) -> Option<String> {
        if self.shared.failed.load(Ordering::Relaxed) {
            Some(
                self.shared
                    .error
                    .lock()
                    .map(|s| s.clone())
                    .unwrap_or_default(),
            )
        } else {
            None
        }
    }

    /// Write what is queued and close the file.
    pub fn close(&mut self) {
        self.send();
        self.tx = None;
        if let Some(th) = self.th.take() {
            let _ = th.join();
        }
    }
}

impl Drop for TsRecorder {
    fn drop(&mut self) {
        self.close();
    }
}

/// Where a stream goes: `udp://host:port` or `rtp://host:port` (unicast, multicast or broadcast).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StreamTarget {
    pub rtp: bool,
    pub host: String,
    pub port: u16,
}

/// Parse an output address; the error says what is wrong.
pub fn parse_stream_url(url: &str) -> Result<StreamTarget, String> {
    let url = url.trim();
    let (rtp, rest) = if let Some(r) = url.strip_prefix("udp://") {
        (false, r)
    } else if let Some(r) = url.strip_prefix("rtp://") {
        (true, r)
    } else {
        return Err(format!(
            "\"{url}\" is not udp://host:port or rtp://host:port"
        ));
    };
    let rest = rest.trim_start_matches('@').trim_end_matches('/');
    let (host, port) = if let Some(r) = rest.strip_prefix('[') {
        let Some(e) = r.find(']') else {
            return Err("missing ]".into());
        };
        (r[..e].to_owned(), r[e + 1..].trim_start_matches(':'))
    } else {
        match rest.rfind(':') {
            Some(c) => (rest[..c].to_owned(), &rest[c + 1..]),
            None => return Err("the port is missing".into()),
        }
    };
    let port: u16 = port.parse().map_err(|_| format!("bad port \"{port}\""))?;
    if port == 0 {
        return Err("the port must be 1..65535".into());
    }
    Ok(StreamTarget {
        rtp,
        host: if host.is_empty() {
            "127.0.0.1".into()
        } else {
            host
        },
        port,
    })
}

/// Sends the stream over UDP (7 packets per datagram), with an RTP header (payload type 33) when asked.
pub struct UdpOut {
    sock: UdpSocket,
    dst: SocketAddr,
    rtp: bool,
    seq: u16,
    ssrc: u32,
    building: Vec<u8>,
    filter: ServiceFilter,
    drop_null: bool,
    start: std::time::Instant,
    pub datagrams: u64,
    pub send_errors: u64,
}

impl UdpOut {
    /// `service`: one service only; `drop_null`: leave null packets out.
    pub fn open(
        target: &StreamTarget,
        service: Option<u16>,
        drop_null: bool,
    ) -> std::io::Result<UdpOut> {
        let dst = (target.host.as_str(), target.port)
            .to_socket_addrs()?
            .next()
            .ok_or_else(|| std::io::Error::other("the address has no IP"))?;
        let sock = if dst.is_ipv4() {
            UdpSocket::bind("0.0.0.0:0")?
        } else {
            UdpSocket::bind("[::]:0")?
        };
        sock.set_nonblocking(true)?;
        if let SocketAddr::V4(a) = dst {
            if a.ip().is_multicast() {
                let _ = sock.set_multicast_ttl_v4(8);
            }
            if a.ip().is_broadcast() {
                let _ = sock.set_broadcast(true);
            }
        }
        let ssrc = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.subsec_nanos())
            .unwrap_or(1);
        Ok(UdpOut {
            sock,
            dst,
            rtp: target.rtp,
            seq: 0,
            ssrc,
            building: Vec::with_capacity(12 + 7 * TS_PACKET),
            filter: ServiceFilter::new(service, false),
            drop_null,
            start: std::time::Instant::now(),
            datagrams: 0,
            send_errors: 0,
        })
    }

    pub fn update(&mut self, snap: &TsSnapshot) {
        self.filter.update(snap);
    }

    pub fn write(&mut self, p: &[u8; TS_PACKET]) {
        if self.drop_null && pid_of(p) == NULL_PID {
            return;
        }
        let Some(p) = self.filter.process(p) else {
            return;
        };
        if self.building.is_empty() && self.rtp {
            let ts = (self.start.elapsed().as_secs_f64() * 90000.0) as u64 as u32;
            self.building.extend_from_slice(&[0x80, 33]);
            self.building.extend_from_slice(&self.seq.to_be_bytes());
            self.building.extend_from_slice(&ts.to_be_bytes());
            self.building.extend_from_slice(&self.ssrc.to_be_bytes());
            self.seq = self.seq.wrapping_add(1);
        }
        self.building.extend_from_slice(&p);
        let hdr = if self.rtp { 12 } else { 0 };
        if self.building.len() >= hdr + 7 * TS_PACKET {
            self.flush();
        }
    }

    /// Send a partly filled datagram.
    pub fn flush(&mut self) {
        if self.building.is_empty() {
            return;
        }
        match self.sock.send_to(&self.building, self.dst) {
            Ok(_) => self.datagrams += 1,
            Err(_) => self.send_errors += 1,
        }
        self.building.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn urls() {
        assert_eq!(
            parse_stream_url("udp://239.1.1.1:5000").unwrap(),
            StreamTarget {
                rtp: false,
                host: "239.1.1.1".into(),
                port: 5000
            }
        );
        assert!(parse_stream_url("rtp://@:1234").unwrap().rtp);
        assert!(parse_stream_url("http://x:1").is_err());
        assert!(parse_stream_url("udp://x:0").is_err());
        assert!(parse_stream_url("udp://x").is_err());
    }

    #[test]
    fn udp_and_record() {
        let rx = UdpSocket::bind("127.0.0.1:0").unwrap();
        rx.set_read_timeout(Some(std::time::Duration::from_secs(2)))
            .unwrap();
        let port = rx.local_addr().unwrap().port();
        let mut out = UdpOut::open(
            &parse_stream_url(&format!("rtp://127.0.0.1:{port}")).unwrap(),
            None,
            false,
        )
        .unwrap();
        let mut p = [0xFFu8; 188];
        p[0] = 0x47;
        p[1] = 0x01;
        for _ in 0..7 {
            out.write(&p);
        }
        let mut b = [0u8; 2048];
        let n = rx.recv(&mut b).unwrap();
        assert_eq!(n, 12 + 7 * 188);
        let (pl, _) = crate::ts::rtp_payload(&b[..n]).unwrap();
        assert_eq!(pl.len(), 7 * 188);

        let dir = std::env::temp_dir().join(format!("rusty-air-sdr-tvcore-rec-{}.ts", std::process::id()));
        let path = dir.to_string_lossy().into_owned();
        let mut r = TsRecorder::open(&path, 1 << 20, None).unwrap();
        for _ in 0..1000 {
            r.write(&p);
        }
        r.close();
        assert_eq!(r.bytes(), 188_000);
        assert_eq!(std::fs::metadata(&path).unwrap().len(), 188_000);
        let _ = std::fs::remove_file(&path);
    }
}
