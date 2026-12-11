// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sockets: a TCP listener with one thread per connection and a connection
//! limit, and the HTTP/1.1 request reader and answer writer of the remote API
//! (over the pure parser of `rusty_air_sdr_net::http`).
//!
//! Every listener binds to 127.0.0.1 unless the caller asks for the LAN.

use std::io::{self, Read, Write};
use std::net::{Ipv4Addr, Shutdown, SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// The function that serves one connection. It must return soon after
/// `quit` turns true (use read timeouts of at most about 100 ms).
pub type Handler = Arc<dyn Fn(TcpStream, SocketAddr, &AtomicBool) + Send + Sync>;

/// A listening TCP socket with its accept thread.
pub struct TcpServer {
    port: u16,
    quit: Arc<AtomicBool>,
    conns: Arc<AtomicUsize>,
    thread: Option<JoinHandle<()>>,
}

/// The address to bind: loopback, or every IPv4 address with `lan`.
pub fn bind_addr(lan: bool, port: u16) -> SocketAddr {
    let ip = if lan {
        Ipv4Addr::UNSPECIFIED
    } else {
        Ipv4Addr::LOCALHOST
    };
    SocketAddr::from((ip, port))
}

/// True for a loopback peer.
pub fn is_loopback(a: &SocketAddr) -> bool {
    match a {
        SocketAddr::V4(v) => v.ip().is_loopback(),
        SocketAddr::V6(v) => {
            v.ip().is_loopback() || v.ip().to_ipv4_mapped().is_some_and(|x| x.is_loopback())
        }
    }
}

impl TcpServer {
    /// Listen on `port` (0: any free port) and serve each connection on its
    /// own thread, at most `max_conns` at a time. A connection over the limit
    /// gets `on_full` (if any) and is closed.
    pub fn start(
        name: &str,
        lan: bool,
        port: u16,
        max_conns: usize,
        on_full: Option<&'static [u8]>,
        handler: Handler,
    ) -> io::Result<TcpServer> {
        let l = TcpListener::bind(bind_addr(lan, port)).map_err(|e| {
            io::Error::new(
                e.kind(),
                format!("cannot listen on TCP port {port} (in use by another program?): {e}"),
            )
        })?;
        l.set_nonblocking(true)?;
        let port = l.local_addr()?.port();
        let quit = Arc::new(AtomicBool::new(false));
        let conns = Arc::new(AtomicUsize::new(0));
        let (q, c) = (quit.clone(), conns.clone());
        let thread = std::thread::Builder::new()
            .name(format!("rusty-air-sdr-{name}"))
            .spawn(move || accept_loop(l, q, c, max_conns.max(1), on_full, handler))?;
        Ok(TcpServer {
            port,
            quit,
            conns,
            thread: Some(thread),
        })
    }

    /// The port it listens on.
    pub fn port(&self) -> u16 {
        self.port
    }

    /// Connections open now.
    pub fn clients(&self) -> usize {
        self.conns.load(Ordering::Relaxed)
    }

    /// Stop listening and end every connection (waits for their threads).
    pub fn stop(&mut self) {
        self.quit.store(true, Ordering::Release);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for TcpServer {
    fn drop(&mut self) {
        self.stop();
    }
}

struct CountGuard(Arc<AtomicUsize>);
impl Drop for CountGuard {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::AcqRel);
    }
}

fn accept_loop(
    l: TcpListener,
    quit: Arc<AtomicBool>,
    conns: Arc<AtomicUsize>,
    max: usize,
    on_full: Option<&'static [u8]>,
    handler: Handler,
) {
    let threads: Mutex<Vec<JoinHandle<()>>> = Mutex::new(Vec::new());
    while !quit.load(Ordering::Acquire) {
        match l.accept() {
            Ok((s, peer)) => {
                let _ = s.set_nonblocking(false);
                let _ = s.set_nodelay(true);
                if conns.load(Ordering::Acquire) >= max {
                    refuse(s, on_full);
                    continue;
                }
                conns.fetch_add(1, Ordering::AcqRel);
                let guard = CountGuard(conns.clone());
                let (h, q) = (handler.clone(), quit.clone());
                let t = std::thread::Builder::new()
                    .name("rusty-air-sdr-net-conn".into())
                    .spawn(move || {
                        let _g = guard;
                        h(s, peer, &q);
                    });
                let mut ts = threads.lock().unwrap_or_else(|e| e.into_inner());
                ts.retain(|t| !t.is_finished());
                if let Ok(t) = t {
                    ts.push(t);
                }
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                std::thread::sleep(Duration::from_millis(20));
            }
            Err(_) => std::thread::sleep(Duration::from_millis(50)),
        }
    }
    let ts = std::mem::take(&mut *threads.lock().unwrap_or_else(|e| e.into_inner()));
    for t in ts {
        let _ = t.join();
    }
}

/// Answer, end our side, read what the client still sends (briefly), close:
/// closing with unread data resets the connection and loses the answer.
pub fn refuse(mut s: TcpStream, answer: Option<&[u8]>) {
    let _ = s.set_write_timeout(Some(Duration::from_millis(500)));
    if let Some(a) = answer {
        let _ = s.write_all(a);
    }
    linger_close(s);
}

/// End our side and drain briefly before closing.
pub fn linger_close(mut s: TcpStream) {
    let _ = s.shutdown(Shutdown::Write);
    let _ = s.set_read_timeout(Some(Duration::from_millis(200)));
    let mut b = [0u8; 2048];
    for _ in 0..8 {
        match s.read(&mut b) {
            Ok(n) if n > 0 => {}
            _ => break,
        }
    }
}

// ------------------------------------------------------------------ HTTP

/// Time a client has to send a whole request.
pub const REQUEST_TIME: Duration = Duration::from_secs(5);

/// One HTTP request.
#[derive(Debug, Clone, Default)]
pub struct Request {
    pub method: String,
    pub path: String,
    pub query: String,
    pub body: Vec<u8>,
    /// Lower-case names.
    pub headers: Vec<(String, String)>,
    pub loopback: bool,
    pub peer: String,
}

impl Request {
    /// A header value ("" when missing). `k` is lower case.
    pub fn hdr(&self, k: &str) -> &str {
        self.headers
            .iter()
            .find(|(n, _)| n == k)
            .map_or("", |(_, v)| v.as_str())
    }

    /// The decoded value of a query parameter.
    pub fn query_param(&self, key: &str) -> Option<String> {
        let mut out = vec![0u8; self.query.len()];
        let (found, n) =
            rusty_air_sdr_net::url::query_param(self.query.as_bytes(), key.as_bytes(), &mut out);
        found.then(|| String::from_utf8_lossy(&out[..n.min(out.len())]).into_owned())
    }
}

/// Why a request could not be read.
#[derive(Debug, PartialEq, Eq)]
pub enum ReadErr {
    /// Answer with this status and message.
    Answer(u16, String),
    /// The connection is gone (or the server stops): close without answer.
    Dead,
}

fn is_timeout(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
    )
}

/// Read one request (head and body). Limits: 8 KB head, 4 KB body, 512 byte
/// target, 5 s for the whole request.
pub fn read_request(s: &mut TcpStream, quit: &AtomicBool) -> Result<Request, ReadErr> {
    let _ = s.set_read_timeout(Some(Duration::from_millis(100)));
    let t0 = Instant::now();
    let mut buf: Vec<u8> = Vec::with_capacity(2048);
    let mut b = [0u8; 2048];
    let head_end = loop {
        if quit.load(Ordering::Relaxed) {
            return Err(ReadErr::Dead);
        }
        if t0.elapsed() > REQUEST_TIME {
            return Err(ReadErr::Answer(408, "request timeout".into()));
        }
        match s.read(&mut b) {
            Ok(0) => return Err(ReadErr::Dead),
            Ok(n) => buf.extend_from_slice(&b[..n]),
            Err(e) if is_timeout(&e) => continue,
            Err(_) => return Err(ReadErr::Dead),
        }
        match rusty_air_sdr_net::http::scan(&buf) {
            (rusty_air_sdr_net::http::SCAN_FOUND, p) => break p,
            (rusty_air_sdr_net::http::SCAN_TOO_BIG, _) => {
                return Err(ReadErr::Answer(431, "headers too large".into()));
            }
            _ => {}
        }
    };
    let head = &buf[..head_end];
    let mut fields = [rusty_air_sdr_net::http::Field::default(); rusty_air_sdr_net::http::MAX_HEADERS];
    let h = rusty_air_sdr_net::http::parse(head, &mut fields);
    if h.err != rusty_air_sdr_net::http::OK {
        let (st, msg) = rusty_air_sdr_net::http::error(h.err);
        return Err(ReadErr::Answer(st as u16, msg.into()));
    }
    let span = |sp: rusty_air_sdr_net::Span| {
        let a = (sp.off as usize).min(head.len());
        let e = (sp.off as usize + sp.len as usize).min(head.len());
        String::from_utf8_lossy(&head[a..e]).into_owned()
    };
    let mut rq = Request {
        method: span(h.method),
        path: span(h.path),
        query: span(h.query),
        ..Request::default()
    };
    for f in &fields[..h.n_fields as usize] {
        rq.headers
            .push((span(f.name).to_ascii_lowercase(), span(f.value)));
    }
    let want = h.content_length as usize;
    let mut rest = buf[head_end + 4..].to_vec();
    while rest.len() < want {
        if quit.load(Ordering::Relaxed) {
            return Err(ReadErr::Dead);
        }
        if t0.elapsed() > REQUEST_TIME {
            return Err(ReadErr::Answer(408, "request timeout".into()));
        }
        match s.read(&mut b) {
            Ok(0) => return Err(ReadErr::Dead),
            Ok(n) => rest.extend_from_slice(&b[..n]),
            Err(e) if is_timeout(&e) => continue,
            Err(_) => return Err(ReadErr::Dead),
        }
    }
    rest.truncate(want);
    rq.body = rest;
    Ok(rq)
}

/// The reason phrase of a status code.
pub fn status_text(code: u16) -> &'static str {
    match code {
        202 => "Accepted",
        302 => "Found",
        429 => "Too Many Requests",
        500 => "Internal Server Error",
        c => rusty_air_sdr_net::url::status_text(i32::from(c)),
    }
}

/// A whole answer (the connection closes after it).
pub fn response(code: u16, body: &[u8], ctype: &str, extra: &str) -> Vec<u8> {
    let mut r = format!(
        "HTTP/1.1 {code} {}\r\nContent-Type: {ctype}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\n{extra}\r\n",
        status_text(code),
        body.len()
    )
    .into_bytes();
    r.extend_from_slice(body);
    r
}

/// An error answer `{"error":"..."}`.
pub fn error_response(code: u16, msg: &str, extra: &str) -> Vec<u8> {
    let body = format!("{{\"error\":{}}}", crate::policy::json_string(msg));
    response(code, body.as_bytes(), "application/json", extra)
}

/// A minimal HTTP client for the tests and the fake servers: send `req`
/// (whole) and read the answer until the server closes. Returns (status,
/// head, body).
pub fn http_roundtrip(port: u16, req: &[u8]) -> io::Result<(u16, String, Vec<u8>)> {
    let mut s = TcpStream::connect(("127.0.0.1", port))?;
    s.set_read_timeout(Some(Duration::from_secs(5)))?;
    s.write_all(req)?;
    let mut all = Vec::new();
    let _ = s.read_to_end(&mut all);
    let p = all
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "no head"))?;
    let head = String::from_utf8_lossy(&all[..p]).into_owned();
    let code = head
        .split(' ')
        .nth(1)
        .and_then(|c| c.parse().ok())
        .unwrap_or(0);
    Ok((code, head, all[p + 4..].to_vec()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn server_limits_and_reads() {
        let h: Handler = Arc::new(|mut s, peer, q| {
            assert!(is_loopback(&peer));
            match read_request(&mut s, q) {
                Ok(r) => {
                    let body = format!(
                        "{} {} {} {} {}",
                        r.method,
                        r.path,
                        r.query_param("a").unwrap_or_default(),
                        r.hdr("x-y"),
                        String::from_utf8_lossy(&r.body)
                    );
                    let _ = s.write_all(&response(200, body.as_bytes(), "text/plain", ""));
                }
                Err(ReadErr::Answer(c, m)) => {
                    let _ = s.write_all(&error_response(c, &m, ""));
                }
                Err(ReadErr::Dead) => {}
            }
            linger_close(s);
        });
        let srv = TcpServer::start(
            "test",
            false,
            0,
            2,
            Some(b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n"),
            h,
        )
        .unwrap();
        let port = srv.port();
        let (c, _, b) = http_roundtrip(
            port,
            b"POST /p?a=x%20y HTTP/1.1\r\nHost: h\r\nX-Y: 1\r\nContent-Length: 3\r\n\r\nabc",
        )
        .unwrap();
        assert_eq!((c, b.as_slice()), (200, &b"POST /p x y 1 abc"[..]));
        let (c, _, b) = http_roundtrip(
            port,
            b"GET / HTTP/1.1\r\nTransfer-Encoding: chunked\r\n\r\n",
        )
        .unwrap();
        assert_eq!(c, 501, "{}", String::from_utf8_lossy(&b));
        let big = format!("GET / HTTP/1.1\r\nX: {}\r\n\r\n", "a".repeat(9000));
        assert_eq!(http_roundtrip(port, big.as_bytes()).unwrap().0, 431);
        let (c, _, _) =
            http_roundtrip(port, b"POST / HTTP/1.1\r\nContent-Length: 5000\r\n\r\n").unwrap();
        assert_eq!(c, 413);
        // two silent connections fill the server; the third is refused
        let a = TcpStream::connect(("127.0.0.1", port)).unwrap();
        let b2 = TcpStream::connect(("127.0.0.1", port)).unwrap();
        let t0 = Instant::now();
        while srv.clients() < 2 && t0.elapsed() < Duration::from_secs(2) {
            std::thread::sleep(Duration::from_millis(5));
        }
        let (c, _, _) = http_roundtrip(port, b"GET / HTTP/1.1\r\n\r\n").unwrap();
        assert_eq!(c, 503);
        drop((a, b2));
        drop(srv); // stops within the read timeout
    }
}
