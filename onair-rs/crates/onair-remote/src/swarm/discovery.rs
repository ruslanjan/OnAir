// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LAN swarm discovery over UDP multicast. Nothing is opened until
//! [`SwarmNet::start`]. The announces go to 239.255.77.31:47831 with TTL 1 (a
//! router never forwards them), only on private IPv4 interfaces. A received
//! packet is accepted only from a private address on the subnet of one of
//! this computer's interfaces. The packet carries the announce text only.

use super::announce::{
    Announce, MAX_ANNOUNCE_BYTES, Node, NodeTable, TableResult, encode_announce, is_private_ipv4,
    on_local_subnet, parse_announce,
};
use socket2::{Domain, Protocol, Socket, Type};
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// The multicast group of the announces.
pub const GROUP: Ipv4Addr = Ipv4Addr::new(239, 255, 77, 31);
/// The UDP port of the announces.
pub const PORT: u16 = 47831;

/// An interface address and its mask (host order).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IfaceAddr {
    pub ip: u32,
    pub mask: u32,
}

/// The IPv4 interfaces that are up, not loopback, not point-to-point, and
/// have a private address. Never a public address.
pub fn private_interfaces() -> Vec<IfaceAddr> {
    let mut v = Vec::new();
    for i in if_addrs::get_if_addrs().unwrap_or_default() {
        if i.is_loopback() || i.is_p2p() || !i.is_oper_up() {
            continue;
        }
        if let if_addrs::IfAddr::V4(a) = &i.addr {
            let f = IfaceAddr {
                ip: u32::from(a.ip),
                mask: u32::from(a.netmask),
            };
            if is_private_ipv4(f.ip)
                && (f.ip >> 24) != 127
                && on_local_subnet(f.ip, f.ip, f.mask)
                && !v.contains(&f)
            {
                v.push(f);
            }
        }
    }
    v
}

/// Counters of the discovery.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct NetStats {
    pub running: bool,
    pub sent: u64,
    pub received: u64,
    pub rejected: u64,
    pub last_error: String,
    /// Private IPv4 interfaces in use.
    pub interfaces: usize,
}

/// Gives the announce to send (called about each 5 s on the worker thread).
pub type AnnounceFn = Box<dyn Fn() -> Announce + Send>;

struct Shared {
    table: NodeTable,
    st: NetStats,
}

/// The discovery service.
pub struct SwarmNet {
    shared: Arc<Mutex<Shared>>,
    stop: Arc<AtomicBool>,
    th: Option<JoinHandle<()>>,
}

impl Default for SwarmNet {
    fn default() -> Self {
        SwarmNet::new()
    }
}

fn lock(m: &Mutex<Shared>) -> std::sync::MutexGuard<'_, Shared> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

fn open_rx(ifs: &[IfaceAddr]) -> Result<UdpSocket, String> {
    let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))
        .map_err(|_| "cannot open sockets")?;
    let _ = s.set_reuse_address(true);
    #[cfg(all(unix, not(any(target_os = "solaris", target_os = "illumos"))))]
    let _ = s.set_reuse_port(true);
    s.bind(&SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, PORT)).into())
        .map_err(|_| "cannot listen on the swarm port")?;
    let joined = ifs
        .iter()
        .filter(|f| s.join_multicast_v4(&GROUP, &Ipv4Addr::from(f.ip)).is_ok())
        .count();
    if joined == 0 {
        return Err("cannot join the multicast group".into());
    }
    let _ = s.set_read_timeout(Some(Duration::from_millis(500)));
    Ok(s.into())
}

fn open_tx() -> Result<Socket, String> {
    let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))
        .map_err(|_| "cannot open sockets")?;
    // TTL 1: the packet never leaves the local network.
    s.set_multicast_ttl_v4(1)
        .map_err(|_| "cannot set the multicast TTL")?;
    let _ = s.set_multicast_loop_v4(false);
    Ok(s)
}

impl SwarmNet {
    pub fn new() -> SwarmNet {
        SwarmNet {
            shared: Arc::new(Mutex::new(Shared {
                table: NodeTable::new(""),
                st: NetStats::default(),
            })),
            stop: Arc::new(AtomicBool::new(false)),
            th: None,
        }
    }

    /// Start announcing and listening. An error when no private interface
    /// exists or the sockets fail. A second call starts again.
    pub fn start(&mut self, own_id: &str, announce: AnnounceFn) -> Result<(), String> {
        self.stop();
        let ifs = private_interfaces();
        if ifs.is_empty() {
            return Err("no private network interface found (LAN swarm stays off)".into());
        }
        let rx = open_rx(&ifs)?;
        let tx = open_tx()?;
        {
            let mut g = lock(&self.shared);
            g.table = NodeTable::new(own_id);
            g.st = NetStats {
                running: true,
                interfaces: ifs.len(),
                ..Default::default()
            };
        }
        self.stop = Arc::new(AtomicBool::new(false));
        let (shared, stop) = (self.shared.clone(), self.stop.clone());
        let th = std::thread::Builder::new()
            .name("swarm-discovery".into())
            .spawn(move || run(rx, tx, ifs, announce, shared, stop));
        self.th = Some(th.map_err(|e| format!("cannot start the discovery thread: {e}"))?);
        Ok(())
    }

    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.th.take() {
            let _ = t.join();
        }
        lock(&self.shared).st.running = false;
    }

    /// The swarm view. An entry expires 30 s after its last announce.
    pub fn nodes(&self) -> Vec<Node> {
        lock(&self.shared).table.list()
    }

    pub fn stats(&self) -> NetStats {
        lock(&self.shared).st.clone()
    }
}

impl Drop for SwarmNet {
    fn drop(&mut self) {
        self.stop();
    }
}

fn run(
    rx: UdpSocket,
    tx: Socket,
    ifs: Vec<IfaceAddr>,
    announce: AnnounceFn,
    shared: Arc<Mutex<Shared>>,
    stop: Arc<AtomicBool>,
) {
    let t0 = Instant::now();
    let now_ms = || t0.elapsed().as_millis() as i64;
    let to: socket2::SockAddr = SocketAddr::V4(SocketAddrV4::new(GROUP, PORT)).into();
    let mut next_send = 0i64;
    let mut buf = [0u8; MAX_ANNOUNCE_BYTES + 64];
    while !stop.load(Ordering::SeqCst) {
        let now = now_ms();
        if now >= next_send {
            next_send = now + 5000;
            let pkt = encode_announce(&announce());
            let mut sent = 0;
            for f in &ifs {
                if tx.set_multicast_if_v4(&Ipv4Addr::from(f.ip)).is_ok()
                    && tx.send_to(pkt.as_bytes(), &to).is_ok()
                {
                    sent += 1;
                }
            }
            let mut g = lock(&shared);
            g.st.sent += sent;
            g.table.expire(now);
        }
        let Ok((n, from)) = rx.recv_from(&mut buf) else {
            continue;
        };
        let SocketAddr::V4(from) = from else {
            continue;
        };
        let src = u32::from(*from.ip());
        let parsed = if n <= MAX_ANNOUNCE_BYTES {
            parse_announce(&buf[..n]).ok()
        } else {
            None
        };
        let mut g = lock(&shared);
        let Some(a) = parsed else {
            g.st.rejected += 1;
            continue;
        };
        if ifs.iter().any(|f| f.ip == src) {
            continue; // our own packet came back
        }
        let mut took = false;
        for f in &ifs {
            match g.table.update(&a, src, f.ip, f.mask, now_ms()) {
                TableResult::WrongSubnet => continue, // try the next interface
                r => {
                    took = r == TableResult::Accepted;
                    break;
                }
            }
        }
        if took {
            g.st.received += 1;
        } else {
            g.st.rejected += 1;
        }
    }
}
