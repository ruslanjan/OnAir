// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What the network radios share: a TCP connect with a time limit, reads
//! that notice a stop request and a stalled server, a writer that the
//! control calls share with the reader thread, a reconnect loop, and a small
//! WebSocket client (RFC 6455; the handshake key check uses `onair_net`).

use crate::feed::{Feed, lock};
use std::io::{ErrorKind, Read, Write};
use std::net::{Shutdown, TcpStream, ToSocketAddrs};
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// Time to connect and to finish a handshake.
pub const CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
/// No data for this long: the server is taken as gone.
pub const STALL: Duration = Duration::from_secs(5);
/// How often a blocked read looks at the stop flag.
const POLL: Duration = Duration::from_millis(100);

/// Connects to `host:port`, trying each address, within `timeout`.
pub fn connect(host: &str, port: u16, timeout: Duration) -> Result<TcpStream, String> {
    let addrs: Vec<_> = (host, port)
        .to_socket_addrs()
        .map_err(|e| format!("cannot resolve {host}: {e}"))?
        .collect();
    let mut last = format!("{host} has no address");
    for a in addrs {
        match TcpStream::connect_timeout(&a, timeout) {
            Ok(s) => {
                let _ = s.set_nodelay(true);
                let _ = s.set_read_timeout(Some(POLL));
                let _ = s.set_write_timeout(Some(Duration::from_secs(2)));
                return Ok(s);
            }
            Err(e) => last = format!("cannot connect to {host}:{port}: {e}"),
        }
    }
    Err(last)
}

/// Reads exactly `buf.len()` bytes; stops on a stop request, a closed
/// connection or `stall` without data.
pub fn read_full(
    s: &mut TcpStream,
    buf: &mut [u8],
    feed: &Feed,
    stall: Duration,
) -> Result<(), String> {
    let mut got = 0;
    let mut last = Instant::now();
    while got < buf.len() {
        if feed.stopping() {
            return Err("stopped".into());
        }
        match s.read(&mut buf[got..]) {
            Ok(0) => return Err("the server closed the connection".into()),
            Ok(n) => {
                got += n;
                last = Instant::now();
            }
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                if last.elapsed() > stall {
                    return Err(format!("no data for {:.0} s", stall.as_secs_f32()));
                }
            }
            Err(e) => return Err(format!("connection failed: {e}")),
        }
    }
    Ok(())
}

/// Reads what is there (at least one byte), as [`read_full`] waits.
pub fn read_some(
    s: &mut TcpStream,
    buf: &mut [u8],
    feed: &Feed,
    stall: Duration,
) -> Result<usize, String> {
    let last = Instant::now();
    loop {
        if feed.stopping() {
            return Err("stopped".into());
        }
        match s.read(buf) {
            Ok(0) => return Err("the server closed the connection".into()),
            Ok(n) => return Ok(n),
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                if last.elapsed() > stall {
                    return Err(format!("no data for {:.0} s", stall.as_secs_f32()));
                }
            }
            Err(e) => return Err(format!("connection failed: {e}")),
        }
    }
}

/// The write side of the connection, shared by the control calls and the
/// reader thread (which puts a new one in after a reconnect).
#[derive(Default)]
pub struct Writer {
    s: Mutex<Option<TcpStream>>,
}

impl Writer {
    pub fn set(&self, s: Option<TcpStream>) {
        let mut g = lock(&self.s);
        if let Some(old) = g.take() {
            let _ = old.shutdown(Shutdown::Both);
        }
        *g = s;
    }

    /// Sends `b`; false when there is no connection (the setting goes out at
    /// the next connect) or the send failed.
    pub fn send(&self, b: &[u8]) -> bool {
        match lock(&self.s).as_mut() {
            Some(s) => s.write_all(b).is_ok(),
            None => false,
        }
    }

    pub fn is_connected(&self) -> bool {
        lock(&self.s).is_some()
    }

    pub fn close(&self) {
        self.set(None);
    }
}

/// Runs `session` again after it ends, up to `tries` times in a row
/// (waiting 0.5, 1, 2 ... s between); a session that streamed (returns
/// `Err((reason, true))`) resets the count. Fails the feed at the end.
pub fn reconnect_loop(
    feed: &Feed,
    tries: u32,
    mut session: impl FnMut(&Feed) -> Result<(), (String, bool)>,
) {
    let mut failures = 0u32;
    loop {
        if feed.stopping() {
            return;
        }
        match session(feed) {
            Ok(()) => return,
            Err((why, streamed)) => {
                if feed.stopping() {
                    return;
                }
                if streamed {
                    failures = 0;
                }
                failures += 1;
                if failures > tries {
                    feed.fail(why);
                    return;
                }
                log::warn!(
                    "{}: {why}; connecting again ({failures} of {tries})",
                    feed.name
                );
                let wait = Duration::from_millis(500 << (failures - 1).min(4));
                let until = Instant::now() + wait;
                while Instant::now() < until {
                    if feed.stopping() {
                        return;
                    }
                    std::thread::sleep(Duration::from_millis(20));
                }
            }
        }
    }
}

// ---- WebSocket client ---------------------------------------------------------------------------------------------------------------

/// A WebSocket message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WsMsg {
    Text(String),
    Binary(Vec<u8>),
}

/// Largest message accepted (bytes).
pub const WS_MAX: usize = 4 << 20;

/// One masked client frame with the mask `m`.
pub fn ws_frame(opcode: u8, payload: &[u8], m: [u8; 4]) -> Vec<u8> {
    let mut f = vec![0x80 | (opcode & 0x0f)];
    let n = payload.len();
    if n < 126 {
        f.push(0x80 | n as u8);
    } else if n <= 0xffff {
        f.push(0x80 | 126);
        f.extend_from_slice(&(n as u16).to_be_bytes());
    } else {
        f.push(0x80 | 127);
        f.extend_from_slice(&(n as u64).to_be_bytes());
    }
    f.extend_from_slice(&m);
    f.extend(payload.iter().enumerate().map(|(i, b)| b ^ m[i % 4]));
    f
}

/// The text side of a WebSocket, shared by the control calls and the
/// reader thread (which puts a new socket in after a reconnect).
#[derive(Default)]
pub struct WsWriter {
    s: Mutex<Option<(TcpStream, u32)>>,
}

impl WsWriter {
    pub fn set(&self, s: Option<TcpStream>) {
        let mut g = lock(&self.s);
        if let Some((old, _)) = g.take() {
            let _ = old.shutdown(Shutdown::Both);
        }
        *g = s.map(|s| (s, 0x2545_f491));
    }

    /// Sends a text frame; false when not connected or the send failed.
    pub fn send_text(&self, t: &str) -> bool {
        let mut g = lock(&self.s);
        let Some((s, rng)) = g.as_mut() else {
            return false;
        };
        *rng ^= *rng << 13;
        *rng ^= *rng >> 17;
        *rng ^= *rng << 5;
        let f = ws_frame(1, t.as_bytes(), rng.to_be_bytes());
        s.write_all(&f).is_ok()
    }

    pub fn close(&self) {
        self.set(None);
    }
}

/// A WebSocket client connection.
pub struct WsClient {
    pub s: TcpStream,
    rng: u32,
}

fn b64(d: &[u8]) -> String {
    let mut out = vec![0u8; d.len().div_ceil(3) * 4];
    let n = onair_net::hash::base64(d, &mut out);
    String::from_utf8_lossy(&out[..n.min(out.len())]).into_owned()
}

impl WsClient {
    /// Connects and does the HTTP upgrade for `path` ("/kiwi/123/SND").
    pub fn connect(host: &str, port: u16, path: &str, feed: &Feed) -> Result<WsClient, String> {
        let mut s = connect(host, port, CONNECT_TIMEOUT)?;
        let seed = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.subsec_nanos())
            .unwrap_or(1)
            ^ (u32::from(port) << 16)
            ^ 0x9e37_79b9;
        let mut c = WsClient {
            s: s.try_clone().map_err(|e| e.to_string())?,
            rng: seed | 1,
        };
        let mut key = [0u8; 16];
        for k in key.iter_mut() {
            *k = c.next() as u8;
        }
        let key = b64(&key);
        let req = format!(
            "GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\nUser-Agent: OnAir\r\n\r\n"
        );
        s.write_all(req.as_bytes()).map_err(|e| e.to_string())?;
        // the answer head, byte by byte up to the empty line
        let mut head = Vec::new();
        let mut b = [0u8; 1];
        while !head.ends_with(b"\r\n\r\n") {
            if head.len() > 8192 {
                return Err("the server's answer head is too long".into());
            }
            read_full(&mut s, &mut b, feed, CONNECT_TIMEOUT)?;
            head.push(b[0]);
        }
        let text = String::from_utf8_lossy(&head);
        let first = text.lines().next().unwrap_or("");
        if !first.contains(" 101") {
            return Err(format!("the server refused the WebSocket: {first}"));
        }
        let mut want = [0u8; 28];
        onair_net::hash::ws_accept_key(key.as_bytes(), &mut want);
        let ok = text.lines().any(|l| {
            l.split_once(':').is_some_and(|(k, v)| {
                k.trim().eq_ignore_ascii_case("sec-websocket-accept") && v.trim().as_bytes() == want
            })
        });
        if !ok {
            return Err("the server's Sec-WebSocket-Accept is wrong".into());
        }
        Ok(c)
    }

    fn next(&mut self) -> u32 {
        // xorshift32 (mask keys need not be secret here: no proxy cache to poison)
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        self.rng
    }

    /// Encodes one masked client frame.
    pub fn frame(&mut self, opcode: u8, payload: &[u8]) -> Vec<u8> {
        let m = self.next().to_be_bytes();
        ws_frame(opcode, payload, m)
    }

    /// The text frames of the control calls go through a [`WsWriter`] on a clone of the socket.
    pub fn writer_socket(&self) -> Option<TcpStream> {
        self.s.try_clone().ok()
    }

    pub fn send_text(&mut self, t: &str) -> Result<(), String> {
        let f = self.frame(1, t.as_bytes());
        self.s.write_all(&f).map_err(|e| e.to_string())
    }

    /// The next data message (pings are answered, fragments joined).
    pub fn recv(&mut self, feed: &Feed, stall: Duration) -> Result<WsMsg, String> {
        let mut msg: Vec<u8> = Vec::new();
        let mut msg_op = 0u8;
        loop {
            let mut h = [0u8; 2];
            read_full(&mut self.s, &mut h, feed, stall)?;
            let fin = h[0] & 0x80 != 0;
            let op = h[0] & 0x0f;
            let masked = h[1] & 0x80 != 0;
            let mut len = u64::from(h[1] & 0x7f);
            if len == 126 {
                let mut e = [0u8; 2];
                read_full(&mut self.s, &mut e, feed, stall)?;
                len = u64::from(u16::from_be_bytes(e));
            } else if len == 127 {
                let mut e = [0u8; 8];
                read_full(&mut self.s, &mut e, feed, stall)?;
                len = u64::from_be_bytes(e);
            }
            if len as usize > WS_MAX || msg.len() + len as usize > WS_MAX {
                return Err(format!("a WebSocket message of {len} bytes is too large"));
            }
            let mut mask = [0u8; 4];
            if masked {
                read_full(&mut self.s, &mut mask, feed, stall)?;
            }
            let mut p = vec![0u8; len as usize];
            read_full(&mut self.s, &mut p, feed, stall)?;
            if masked {
                for (i, b) in p.iter_mut().enumerate() {
                    *b ^= mask[i % 4];
                }
            }
            match op {
                0x8 => return Err("the server closed the WebSocket".into()),
                0x9 => {
                    let f = self.frame(0xa, &p);
                    self.s.write_all(&f).map_err(|e| e.to_string())?;
                }
                0xa => {}
                0x0..=0x2 => {
                    if op != 0 {
                        msg_op = op;
                    }
                    msg.extend_from_slice(&p);
                    if fin {
                        return Ok(if msg_op == 1 {
                            WsMsg::Text(String::from_utf8_lossy(&msg).into_owned())
                        } else {
                            WsMsg::Binary(msg)
                        });
                    }
                }
                _ => return Err(format!("WebSocket opcode {op} is not known")),
            }
        }
    }
}

/// A server-side WebSocket for the loopback test servers.
#[cfg(test)]
pub mod testws {
    use std::io::{Read, Write};
    use std::net::TcpStream;

    /// Reads the client's upgrade request and answers 101; returns the request path.
    pub fn accept(s: &mut TcpStream) -> String {
        let mut head = Vec::new();
        let mut b = [0u8; 1];
        while !head.ends_with(b"\r\n\r\n") {
            s.read_exact(&mut b).unwrap();
            head.push(b[0]);
        }
        let text = String::from_utf8_lossy(&head).into_owned();
        let key = text
            .lines()
            .find_map(|l| l.strip_prefix("Sec-WebSocket-Key: "))
            .unwrap()
            .trim()
            .to_owned();
        let mut acc = [0u8; 28];
        onair_net::hash::ws_accept_key(key.as_bytes(), &mut acc);
        let r = format!(
            "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n\r\n",
            String::from_utf8_lossy(&acc)
        );
        s.write_all(r.as_bytes()).unwrap();
        text.split_whitespace().nth(1).unwrap_or("").to_owned()
    }

    /// Sends an unmasked server frame.
    pub fn send(s: &mut TcpStream, opcode: u8, p: &[u8]) -> std::io::Result<()> {
        let mut out = vec![0u8; p.len() + 14];
        let n = onair_net::ws::frame(opcode, p, &mut out);
        s.write_all(&out[..n])
    }

    /// Reads one masked client frame: (opcode, payload).
    pub fn recv(s: &mut TcpStream) -> std::io::Result<(u8, Vec<u8>)> {
        let mut h = [0u8; 2];
        s.read_exact(&mut h)?;
        let mut len = u64::from(h[1] & 0x7f);
        if len == 126 {
            let mut e = [0u8; 2];
            s.read_exact(&mut e)?;
            len = u64::from(u16::from_be_bytes(e));
        } else if len == 127 {
            let mut e = [0u8; 8];
            s.read_exact(&mut e)?;
            len = u64::from_be_bytes(e);
        }
        let mut m = [0u8; 4];
        s.read_exact(&mut m)?;
        let mut p = vec![0u8; len as usize];
        s.read_exact(&mut p)?;
        for (i, b) in p.iter_mut().enumerate() {
            *b ^= m[i % 4];
        }
        Ok((h[0] & 0x0f, p))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    #[test]
    fn websocket_round_trip_on_loopback() {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let t = std::thread::spawn(move || {
            let (mut s, _) = l.accept().unwrap();
            let path = testws::accept(&mut s);
            assert_eq!(path, "/x/y");
            let (op, p) = testws::recv(&mut s).unwrap();
            assert_eq!((op, p.as_slice()), (1, b"hello".as_slice()));
            testws::send(&mut s, 0x9, b"p").unwrap();
            testws::send(&mut s, 2, &vec![7u8; 70_000]).unwrap();
            testws::send(&mut s, 1, b"text").unwrap();
            let (op, p) = testws::recv(&mut s).unwrap();
            assert_eq!((op, p.as_slice()), (0xa, b"p".as_slice()));
            testws::send(&mut s, 8, b"").unwrap();
        });
        let feed = Feed::new("ws", 16);
        let mut c = WsClient::connect("127.0.0.1", port, "/x/y", &feed).unwrap();
        c.send_text("hello").unwrap();
        assert_eq!(
            c.recv(&feed, STALL).unwrap(),
            WsMsg::Binary(vec![7u8; 70_000])
        );
        assert_eq!(c.recv(&feed, STALL).unwrap(), WsMsg::Text("text".into()));
        assert!(c.recv(&feed, STALL).unwrap_err().contains("closed"));
        t.join().unwrap();
    }

    #[test]
    fn connect_errors_and_stall() {
        assert!(connect("no-such-host.invalid", 1, Duration::from_millis(300)).is_err());
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        let mut s = connect("127.0.0.1", port, CONNECT_TIMEOUT).unwrap();
        let _held = l.accept().unwrap();
        let feed = Feed::new("t", 16);
        let mut b = [0u8; 4];
        let e = read_full(&mut s, &mut b, &feed, Duration::from_millis(300)).unwrap_err();
        assert!(e.contains("no data"), "{e}");
        feed.request_stop();
        assert_eq!(
            read_full(&mut s, &mut b, &feed, STALL).unwrap_err(),
            "stopped"
        );
    }

    #[test]
    fn reconnect_loop_gives_up_and_resets() {
        let feed = Feed::new("t", 16);
        let mut n = 0;
        reconnect_loop(&feed, 2, |_| {
            n += 1;
            Err(("down".into(), false))
        });
        assert_eq!(n, 3);
        assert_eq!(feed.down().as_deref(), Some("down"));
        let feed = Feed::new("t", 16);
        let mut n = 0;
        reconnect_loop(&feed, 1, |_| {
            n += 1;
            if n < 4 {
                Err(("x".into(), true))
            } else {
                Ok(())
            }
        });
        assert_eq!(n, 4);
        assert!(feed.down().is_none());
    }
}
