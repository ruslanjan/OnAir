// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The TCP side of the swarm: the server of a node (pairing and the control
//! channel) and the client that talks to another node. Nothing listens until
//! [`SwarmCtlServer::start`].

use super::discovery::private_interfaces;
use super::host::{SwarmHost, run_command};
use super::pair::{
    PairInitiator, PairResponder, RateLimiter, TokenBook, key_id_of, new_pairing_code,
    normalise_pairing_code, system_random,
};
use super::session::{ControlSession, MAX_PLAIN, frame_length_ok, frame_with_length};
use super::{is_hex_lower, is_private_ipv4, on_local_subnet, to_hex};
use std::io::{Read, Write};
use std::net::{IpAddr, Ipv4Addr, Shutdown, SocketAddr, TcpListener, TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// The usual control port (any free port when it is taken).
pub const CTL_PORT: u16 = 47832;
/// Most control sessions at one time.
const MAX_SESSIONS: usize = 8;

fn read_line(s: &mut TcpStream, max_len: usize) -> Option<String> {
    let mut line = Vec::new();
    let mut c = [0u8; 1];
    loop {
        if s.read(&mut c).ok()? == 0 {
            return None;
        }
        if c[0] == b'\n' {
            return String::from_utf8(line).ok();
        }
        if line.len() >= max_len {
            return None;
        }
        line.push(c[0]);
    }
}

fn read_frame(s: &mut TcpStream) -> Option<Vec<u8>> {
    let mut h = [0u8; 4];
    s.read_exact(&mut h).ok()?;
    let n = u32::from_be_bytes(h);
    if !frame_length_ok(n) {
        return None;
    }
    let mut f = vec![0u8; n as usize];
    s.read_exact(&mut f).ok()?;
    Some(f)
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// What the server did so far.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct CtlServerStatus {
    pub listening: bool,
    pub port: u16,
    pub sessions: usize,
    pub requests: u64,
    pub rejected: u64,
    pub paired: u64,
    pub last_error: String,
}

type OnPaired = Box<dyn Fn(&str, &str) + Send + Sync>;

struct State {
    book: TokenBook,
    pair: PairResponder,
    st: CtlServerStatus,
    conns: Vec<(u64, TcpStream)>,
    next_conn: u64,
}

struct Inner {
    host: Arc<dyn SwarmHost>,
    /// Token book, pairing, counters, open connections.
    mu: Mutex<State>,
    on_paired: Mutex<Option<Arc<OnPaired>>>,
    /// One command at a time into the host.
    host_mu: Mutex<()>,
    stop: AtomicBool,
    active: AtomicUsize,
    allow_loop: AtomicBool,
    t0: Instant,
}

impl Inner {
    fn now_ms(&self) -> i64 {
        self.t0.elapsed().as_millis() as i64
    }

    fn peer_allowed(&self, ip: IpAddr) -> bool {
        let IpAddr::V4(v4) = ip else {
            return false;
        };
        let ip = u32::from(v4);
        if (ip >> 24) == 127 {
            return self.allow_loop.load(Ordering::SeqCst);
        }
        is_private_ipv4(ip)
            && private_interfaces()
                .iter()
                .any(|f| on_local_subnet(ip, f.ip, f.mask))
    }

    fn reject(&self) {
        lock(&self.mu).st.rejected += 1;
    }

    /// The pairing handshake of a connection: at most four lines.
    fn pairing(&self, s: &mut TcpStream, peer: &str, mut line: String) {
        for _ in 0..4 {
            let reply = {
                let now = self.now_ms();
                lock(&self.mu).pair.handle(&line, peer, now)
            };
            if s.write_all(format!("{reply}\n").as_bytes()).is_err() {
                return;
            }
            if reply.starts_with("OAPAIR1 OK ") {
                let host_part = peer.split(':').next().unwrap_or(peer);
                let token = {
                    let mut g = lock(&self.mu);
                    let t = g.pair.take_paired();
                    if let Some((token, _)) = &t {
                        g.book.add(token, &format!("paired {host_part}"));
                        g.st.paired += 1;
                    }
                    t
                };
                let cb = lock(&self.on_paired).clone();
                if let (Some((token, _)), Some(cb)) = (token, cb) {
                    cb(&token, peer);
                }
                return;
            }
            if !reply.starts_with("OAPAIR1 CHAL") {
                self.reject();
                return;
            }
            match read_line(s, 300) {
                Some(l) => line = l,
                None => return,
            }
        }
    }

    fn handle(&self, mut s: TcpStream, peer: String) {
        let _ = s.set_read_timeout(Some(Duration::from_secs(5)));
        let _ = s.set_write_timeout(Some(Duration::from_secs(10)));
        let Some(line) = read_line(&mut s, 300) else {
            return;
        };
        if line.starts_with("OAPAIR1 ") {
            return self.pairing(&mut s, &peer, line);
        }
        // OACTL1 HELLO <keyId> <nonceC>
        let w: Vec<&str> = line.split(' ').collect();
        if w.len() != 4
            || w[0] != "OACTL1"
            || w[1] != "HELLO"
            || !is_hex_lower(w[2], 16)
            || !is_hex_lower(w[3], 32)
        {
            return self.reject();
        }
        let key_id = w[2];
        let token = lock(&self.mu)
            .book
            .find_by_key_id(key_id)
            .map(|(t, _)| t.to_string());
        let Some(token) = token else {
            self.reject();
            let _ = s.write_all(b"OACTL1 ERR unknown\n");
            return;
        };
        let mut nsb = [0u8; 16];
        system_random()(&mut nsb);
        let ns = to_hex(&nsb);
        if s.write_all(format!("OACTL1 CHAL {ns}\n").as_bytes())
            .is_err()
        {
            return;
        }
        let mut sess = ControlSession::new(&token, w[3], &ns, false);
        let mut rl = RateLimiter::new(20.0, 40.0);
        let _ = s.set_read_timeout(Some(Duration::from_secs(60)));
        lock(&self.mu).st.sessions += 1;
        while !self.stop.load(Ordering::SeqCst) {
            let Some(plain) = read_frame(&mut s).and_then(|f| sess.open(&f)) else {
                break;
            };
            {
                // A token that was revoked while connected ends the session.
                let mut g = lock(&self.mu);
                if g.book.find_by_key_id(key_id).is_none() {
                    break;
                }
                g.st.requests += 1;
            }
            let mut reply = if !rl.allow(self.now_ms()) {
                "ERR rate limited".to_string()
            } else {
                let _g = lock(&self.host_mu);
                match std::str::from_utf8(&plain) {
                    Ok(p) => run_command(self.host.as_ref(), p),
                    Err(_) => "ERR bad request".into(),
                }
            };
            if reply.len() > MAX_PLAIN {
                reply = "ERR reply too large".into();
            }
            let Some(f) = sess.seal(reply.as_bytes()) else {
                break;
            };
            if s.write_all(&frame_with_length(&f)).is_err() {
                break;
            }
        }
        let mut g = lock(&self.mu);
        g.st.sessions = g.st.sessions.saturating_sub(1);
    }

    fn accept_loop(self: &Arc<Self>, ls: TcpListener) {
        while !self.stop.load(Ordering::SeqCst) {
            let (c, sa) = match ls.accept() {
                Ok(x) => x,
                Err(_) => {
                    std::thread::sleep(Duration::from_millis(100));
                    continue;
                }
            };
            let _ = c.set_nonblocking(false);
            if !self.peer_allowed(sa.ip()) || self.active.load(Ordering::SeqCst) >= MAX_SESSIONS {
                self.reject();
                continue;
            }
            let id = {
                let mut g = lock(&self.mu);
                g.next_conn += 1;
                if let Ok(clone) = c.try_clone() {
                    let id = g.next_conn;
                    g.conns.push((id, clone));
                }
                g.next_conn
            };
            self.active.fetch_add(1, Ordering::SeqCst);
            let me = self.clone();
            let spawned = std::thread::Builder::new()
                .name("swarm-session".into())
                .spawn(move || {
                    me.handle(c, sa.to_string());
                    lock(&me.mu).conns.retain(|(i, _)| *i != id);
                    me.active.fetch_sub(1, Ordering::SeqCst);
                });
            if spawned.is_err() {
                lock(&self.mu).conns.retain(|(i, _)| *i != id);
                self.active.fetch_sub(1, Ordering::SeqCst);
            }
        }
    }
}

/// The server of a node: pairing and the control channel on one TCP port.
pub struct SwarmCtlServer {
    p: Arc<Inner>,
    acceptor: Option<JoinHandle<()>>,
}

impl SwarmCtlServer {
    pub fn new(host: Arc<dyn SwarmHost>) -> SwarmCtlServer {
        let state = State {
            book: TokenBook::default(),
            pair: PairResponder::default(),
            st: CtlServerStatus::default(),
            conns: Vec::new(),
            next_conn: 0,
        };
        let p = Inner {
            host,
            mu: Mutex::new(state),
            on_paired: Mutex::new(None),
            host_mu: Mutex::new(()),
            stop: AtomicBool::new(false),
            active: AtomicUsize::new(0),
            allow_loop: AtomicBool::new(false),
            t0: Instant::now(),
        };
        SwarmCtlServer {
            p: Arc::new(p),
            acceptor: None,
        }
    }

    /// Listen on all interfaces (port 0: any free port). A peer must have a
    /// private address on the subnet of one of this computer's interfaces
    /// (loopback too when `allow_loopback`, for tests).
    pub fn start(&mut self, port: u16, allow_loopback: bool) -> Result<(), String> {
        self.stop();
        let ls = TcpListener::bind((Ipv4Addr::UNSPECIFIED, port))
            .map_err(|_| format!("cannot listen on port {port}"))?;
        ls.set_nonblocking(true)
            .map_err(|e| format!("cannot listen on port {port}: {e}"))?;
        let bound = ls.local_addr().map(|a| a.port()).unwrap_or(port);
        self.p.allow_loop.store(allow_loopback, Ordering::SeqCst);
        self.p.stop.store(false, Ordering::SeqCst);
        lock(&self.p.mu).st = CtlServerStatus {
            listening: true,
            port: bound,
            ..Default::default()
        };
        let p = self.p.clone();
        let th = std::thread::Builder::new()
            .name("swarm-control".into())
            .spawn(move || p.accept_loop(ls));
        self.acceptor = Some(th.map_err(|e| format!("cannot start the control thread: {e}"))?);
        Ok(())
    }

    pub fn stop(&mut self) {
        self.p.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.acceptor.take() {
            let _ = t.join();
        }
        for (_, c) in lock(&self.p.mu).conns.iter() {
            let _ = c.shutdown(Shutdown::Both);
        }
        for _ in 0..100 {
            if self.p.active.load(Ordering::SeqCst) == 0 {
                break;
            }
            std::thread::sleep(Duration::from_millis(30));
        }
        lock(&self.p.mu).st.listening = false;
    }

    pub fn port(&self) -> u16 {
        lock(&self.p.mu).st.port
    }

    pub fn status(&self) -> CtlServerStatus {
        lock(&self.p.mu).st.clone()
    }

    /// A new pairing code to show. It expires after 2 minutes, works once,
    /// and three wrong proofs lock it.
    pub fn start_pairing(&self) -> String {
        let code = new_pairing_code(&mut system_random());
        let now = self.p.now_ms();
        lock(&self.p.mu).pair.offer(&code, now, 120_000);
        code
    }

    pub fn cancel_pairing(&self) {
        lock(&self.p.mu).pair.cancel();
    }

    /// Called from a server thread with the token and the peer address.
    pub fn set_on_paired(&self, f: impl Fn(&str, &str) + Send + Sync + 'static) {
        *lock(&self.p.on_paired) = Some(Arc::new(Box::new(f)));
    }

    pub fn add_token(&self, token: &str, label: &str) {
        lock(&self.p.mu).book.add(token, label);
    }

    pub fn revoke(&self, label: &str) -> bool {
        lock(&self.p.mu).book.revoke(label)
    }

    /// (token, label) pairs.
    pub fn tokens(&self) -> Vec<(String, String)> {
        lock(&self.p.mu).book.entries().to_vec()
    }
}

impl Drop for SwarmCtlServer {
    fn drop(&mut self) {
        self.stop();
    }
}

fn connect(host: &str, port: u16) -> Result<TcpStream, String> {
    let addr: SocketAddr = (host, port)
        .to_socket_addrs()
        .ok()
        .and_then(|mut a| a.next())
        .ok_or("bad address")?;
    let s = TcpStream::connect_timeout(&addr, Duration::from_secs(5))
        .map_err(|e| format!("cannot connect: {e}"))?;
    let _ = s.set_read_timeout(Some(Duration::from_secs(5)));
    let _ = s.set_write_timeout(Some(Duration::from_secs(10)));
    let _ = s.set_nodelay(true);
    Ok(s)
}

/// Pair with the node at `host:port` with the code that it shows. The result
/// is the shared token: store it with the node's id.
pub fn swarm_pair(host: &str, port: u16, typed_code: &str) -> Result<String, String> {
    let code = normalise_pairing_code(typed_code);
    if code.is_empty() {
        return Err("the pairing code must be 32 letters and digits (A-Z, 2-7)".into());
    }
    let mut s = connect(host, port)?;
    let mut init = PairInitiator::default();
    let mut step = || -> Option<()> {
        s.write_all(format!("{}\n", init.hello()).as_bytes()).ok()?;
        let proof = init.handle(&read_line(&mut s, 300)?, &code);
        if proof.is_empty() {
            return None;
        }
        s.write_all(format!("{proof}\n").as_bytes()).ok()?;
        init.handle(&read_line(&mut s, 400)?, &code);
        Some(())
    };
    let _ = step();
    if !init.paired() {
        return Err(
            "pairing failed (wrong code, the code expired, or that node is not offering pairing)"
                .into(),
        );
    }
    Ok(init.token().to_string())
}

/// A control connection to a paired node.
pub struct SwarmClient {
    s: Option<TcpStream>,
    sess: Option<ControlSession>,
    timeout: Duration,
}

impl Default for SwarmClient {
    fn default() -> Self {
        SwarmClient {
            s: None,
            sess: None,
            timeout: Duration::from_secs(20),
        }
    }
}

impl SwarmClient {
    pub fn new() -> SwarmClient {
        SwarmClient::default()
    }

    pub fn close(&mut self) {
        self.s = None;
        self.sess = None;
    }

    pub fn connected(&self) -> bool {
        self.s.is_some() && self.sess.is_some()
    }

    /// How long a reply may take (20 s at the start; a scan needs minutes).
    pub fn set_timeout_ms(&mut self, ms: u64) {
        self.timeout = Duration::from_millis(ms.max(1000));
        if let Some(s) = &self.s {
            let _ = s.set_read_timeout(Some(self.timeout));
        }
    }

    pub fn connect(&mut self, host: &str, port: u16, token: &str) -> Result<(), String> {
        self.close();
        let mut s = connect(host, port)?;
        let mut ncb = [0u8; 16];
        system_random()(&mut ncb);
        let nc = to_hex(&ncb);
        let hello = format!("OACTL1 HELLO {} {nc}\n", key_id_of(token));
        let chal = s
            .write_all(hello.as_bytes())
            .ok()
            .and_then(|_| read_line(&mut s, 100))
            .ok_or("no answer from the node")?;
        let ns = chal
            .strip_prefix("OACTL1 CHAL ")
            .ok_or("the node does not know this pairing (pair again)")?;
        if !is_hex_lower(ns, 32) {
            return Err("bad answer from the node".into());
        }
        self.sess = Some(ControlSession::new(token, &nc, ns, true));
        let _ = s.set_read_timeout(Some(self.timeout));
        self.s = Some(s);
        Ok(())
    }

    /// One request, one reply.
    pub fn request(&mut self, plain: &str) -> Result<String, String> {
        let (Some(s), Some(sess)) = (self.s.as_mut(), self.sess.as_mut()) else {
            return Err("not connected".into());
        };
        let f = sess.seal(plain.as_bytes()).ok_or("request too large")?;
        let frame = s
            .write_all(&frame_with_length(&f))
            .ok()
            .and_then(|_| read_frame(s));
        let Some(frame) = frame else {
            self.close();
            return Err("the node did not answer".into());
        };
        match sess.open(&frame).and_then(|p| String::from_utf8(p).ok()) {
            Some(reply) => Ok(reply),
            None => {
                self.close();
                Err("the answer failed its check (wrong key or tampered)".into())
            }
        }
    }
}
