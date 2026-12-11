// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A DX cluster / RBN telnet client on a worker thread: it logs in with the call sign at the "login:" or "call:" prompt, reads
//! lines, and sends the spots it can read into a bounded queue (the drops are counted). Off until the user starts it: nothing here
//! runs on its own.

use crate::spots::{ExtSpot, parse_cluster_line};
use std::io::{ErrorKind, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// What the cluster thread sends.
#[derive(Clone, Debug, PartialEq)]
pub enum ClusterEvent {
    Connected,
    Spot(ExtSpot),
    Closed(String),
}

/// A running cluster connection. Drop stops it.
pub struct ClusterClient {
    pub events: Receiver<ClusterEvent>,
    stop: Arc<AtomicBool>,
    /// Events dropped because the queue was full.
    pub dropped: Arc<AtomicU64>,
    /// The last lines that were not spots (server text), at most 50.
    pub text: Arc<Mutex<Vec<String>>>,
    thread: Option<std::thread::JoinHandle<()>>,
}

fn unix_now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

impl ClusterClient {
    /// Starts the connection to `host:port`, logged in as `call`.
    pub fn start(host: &str, port: u16, call: &str) -> Result<ClusterClient, String> {
        if call.trim().is_empty() {
            return Err("enter your call sign".into());
        }
        let addr = (host.trim(), port)
            .to_socket_addrs()
            .map_err(|e| format!("cannot find {host}: {e}"))?
            .next()
            .ok_or_else(|| format!("cannot find {host}"))?;
        let (tx, rx) = sync_channel(1024);
        let stop = Arc::new(AtomicBool::new(false));
        let dropped = Arc::new(AtomicU64::new(0));
        let text = Arc::new(Mutex::new(Vec::new()));
        let (s2, d2, t2) = (stop.clone(), dropped.clone(), text.clone());
        let call = call.trim().to_ascii_uppercase();
        let thread = std::thread::Builder::new()
            .name("dx-cluster".into())
            .spawn(move || {
                let why = match run(addr, &call, &tx, &s2, &d2, &t2) {
                    Ok(()) => "closed".to_string(),
                    Err(e) => e,
                };
                let _ = tx.try_send(ClusterEvent::Closed(why));
            })
            .map_err(|e| e.to_string())?;
        Ok(ClusterClient {
            events: rx,
            stop,
            dropped,
            text,
            thread: Some(thread),
        })
    }
}

impl Drop for ClusterClient {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn send(tx: &SyncSender<ClusterEvent>, dropped: &AtomicU64, e: ClusterEvent) {
    if let Err(TrySendError::Full(_)) = tx.try_send(e) {
        dropped.fetch_add(1, Ordering::Relaxed);
    }
}

fn run(
    addr: std::net::SocketAddr,
    call: &str,
    tx: &SyncSender<ClusterEvent>,
    stop: &AtomicBool,
    dropped: &AtomicU64,
    text: &Mutex<Vec<String>>,
) -> Result<(), String> {
    let mut s = TcpStream::connect_timeout(&addr, Duration::from_secs(10))
        .map_err(|e| format!("cannot connect: {e}"))?;
    s.set_read_timeout(Some(Duration::from_millis(200)))
        .map_err(|e| e.to_string())?;
    send(tx, dropped, ClusterEvent::Connected);
    let mut buf = [0u8; 4096];
    let mut line = Vec::<u8>::new();
    let mut logged_in = false;
    while !stop.load(Ordering::Relaxed) {
        let n = match s.read(&mut buf) {
            Ok(0) => return Ok(()),
            Ok(n) => n,
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(e) => return Err(e.to_string()),
        };
        for &b in &buf[..n] {
            if b == b'\n' || b == b'\r' {
                if !line.is_empty() {
                    let l = String::from_utf8_lossy(&line).into_owned();
                    match parse_cluster_line(&l, unix_now()) {
                        Some(sp) => send(tx, dropped, ClusterEvent::Spot(sp)),
                        None => {
                            let mut t = text.lock().expect("lock");
                            if t.len() >= 50 {
                                t.remove(0);
                            }
                            t.push(l);
                        }
                    }
                }
                line.clear();
            } else if line.len() < 1024 {
                line.push(b);
            }
        }
        // a prompt has no line end
        let pending = String::from_utf8_lossy(&line).to_ascii_lowercase();
        if !logged_in
            && (pending.contains("login:")
                || pending.contains("call:")
                || pending.contains("callsign:"))
        {
            s.write_all(format!("{call}\r\n").as_bytes())
                .map_err(|e| e.to_string())?;
            logged_in = true;
            line.clear();
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    #[test]
    fn fake_cluster_on_loopback() {
        let ls = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = ls.local_addr().unwrap().port();
        let srv = std::thread::spawn(move || {
            let (mut c, _) = ls.accept().unwrap();
            c.write_all(b"Welcome to the test cluster\r\nPlease enter your call: ")
                .unwrap();
            let mut b = [0u8; 64];
            let n = c.read(&mut b).unwrap();
            c.write_all(
                b"Hello\r\nDX de OH2BH:     14025.0  K1ABC        CW 599                 1234Z\r\n",
            )
            .unwrap();
            std::thread::sleep(Duration::from_millis(300));
            String::from_utf8_lossy(&b[..n]).into_owned()
        });
        let c = ClusterClient::start("127.0.0.1", port, "ly1abc").unwrap();
        let mut spots = Vec::new();
        for _ in 0..100 {
            match c.events.recv_timeout(Duration::from_millis(50)) {
                Ok(ClusterEvent::Spot(s)) => spots.push(s),
                Ok(ClusterEvent::Closed(_)) => break,
                _ => {}
            }
            if !spots.is_empty() {
                break;
            }
        }
        assert_eq!(srv.join().unwrap(), "LY1ABC\r\n");
        assert_eq!(spots.len(), 1);
        assert_eq!(spots[0].call, "K1ABC");
        assert!(c.text.lock().unwrap().iter().any(|l| l == "Hello"));
    }
}
