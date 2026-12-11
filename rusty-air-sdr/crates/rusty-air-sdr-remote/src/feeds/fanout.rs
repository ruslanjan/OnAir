// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl FeedId {
    pub fn name(self) -> &'static str {
        match self {
            FeedId::Sbs => "SBS-1 (ADS-B)",
            FeedId::Beast => "Beast (ADS-B)",
            FeedId::Kiss => "KISS (APRS)",
            FeedId::Ais => "AIVDM (AIS)",
            FeedId::Acars => "ACARS JSON",
            FeedId::Gnss => "GNSS NMEA",
            FeedId::Ble => "BLE JSON",
            FeedId::Lora => "LoRa JSON",
            FeedId::AprsIs => "APRS-IS IGate",
        }
    }
}

impl Default for FeedConfig {
    fn default() -> Self {
        FeedConfig {
            sbs: false,
            beast: false,
            kiss: false,
            ais: false,
            acars: false,
            gnss: false,
            ble: false,
            lora: false,
            aprs_is: false,
            lan: false,
            sbs_port: 30003,
            beast_port: 30005,
            kiss_port: 8001,
            ais_to: "127.0.0.1:10110".into(),
            acars_to: "127.0.0.1:5550".into(),
            gnss_to: "127.0.0.1:10111".into(),
            ble_to: "127.0.0.1:5620".into(),
            lora_to: "127.0.0.1:5621".into(),
            aprs_server: "rotate.aprs2.net:14580".into(),
            aprs_call: String::new(),
            aprs_pass: String::new(),
            station: "rustyairsdr".into(),
        }
    }
}

impl Fanout {
    pub(super) fn send(&self, data: Vec<u8>) {
        let data = Arc::new(data);
        let mut cs = self.clients.lock().unwrap_or_else(|e| e.into_inner());
        cs.retain(|c| match c.try_send(data.clone()) {
            Ok(()) => true,
            Err(crossbeam_channel::TrySendError::Full(_)) => {
                self.dropped.fetch_add(1, Ordering::Relaxed);
                true
            }
            Err(_) => false,
        });
    }

    fn handler(self: &Arc<Self>) -> Handler {
        let f = self.clone();
        Arc::new(move |s, _peer, quit| {
            let (tx, rx) = bounded(CLIENT_QUEUE);
            f.clients.lock().unwrap_or_else(|e| e.into_inner()).push(tx);
            serve_fanout(&f, s, rx, quit);
        })
    }
}

/// Send what comes to one client until it goes or the server stops. What the
/// client sends is read and thrown away (a closed socket ends it).
pub(crate) fn serve_fanout_stream(
    mut s: TcpStream,
    rx: Receiver<Arc<Vec<u8>>>,
    quit: &AtomicBool,
    sent: &AtomicU64,
) {
    let _ = s.set_write_timeout(Some(Duration::from_secs(3)));
    let mut sink = [0u8; 512];
    while !quit.load(Ordering::Relaxed) {
        match rx.recv_timeout(Duration::from_millis(50)) {
            Ok(d) => {
                if s.write_all(&d).is_err() {
                    return;
                }
                sent.fetch_add(1, Ordering::Relaxed);
                continue;
            }
            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => return,
            Err(_) => {}
        }
        // a client that closed: read gives 0
        if s.set_nonblocking(true).is_ok() {
            let r = s.read(&mut sink);
            let _ = s.set_nonblocking(false);
            match r {
                Ok(0) => return,
                Err(e) if e.kind() != std::io::ErrorKind::WouldBlock => return,
                _ => {}
            }
        }
    }
}

fn serve_fanout(f: &Fanout, s: TcpStream, rx: Receiver<Arc<Vec<u8>>>, quit: &AtomicBool) {
    serve_fanout_stream(s, rx, quit, &f.sent);
}

impl Udp {
    fn open(to: &str) -> Result<Udp, String> {
        let addr = to
            .to_socket_addrs()
            .map_err(|e| format!("bad address {to}: {e}"))?
            .find(SocketAddr::is_ipv4)
            .ok_or_else(|| format!("bad address {to}"))?;
        let local = if addr.ip().is_loopback() {
            "127.0.0.1:0"
        } else {
            "0.0.0.0:0"
        };
        let sock = UdpSocket::bind(local).map_err(|e| e.to_string())?;
        let _ = sock.set_broadcast(true);
        Ok(Udp {
            sock,
            to: addr,
            sent: AtomicU64::new(0),
            err: Mutex::new(String::new()),
        })
    }

    pub(super) fn send(&self, d: &[u8]) {
        match self.sock.send_to(d, self.to) {
            Ok(_) => {
                self.sent.fetch_add(1, Ordering::Relaxed);
            }
            Err(e) => *self.err.lock().unwrap_or_else(|e| e.into_inner()) = e.to_string(),
        }
    }
}

impl Default for Feeds {
    fn default() -> Self {
        Feeds {
            tx: Mutex::new(None),
            run: Arc::new(Mutex::new(None)),
            worker: Mutex::new(None),
            dropped: AtomicU64::new(0),
        }
    }
}

impl DecodeSink for Feeds {
    fn event(&self, e: &Arc<Event>, _d: &Decode) {
        let tx = self.tx.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(t) = tx.as_ref()
            && t.try_send(e.clone()).is_err()
        {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
}

fn want(cfg: &FeedConfig, id: FeedId) -> bool {
    match id {
        FeedId::Sbs => cfg.sbs,
        FeedId::Beast => cfg.beast,
        FeedId::Kiss => cfg.kiss,
        FeedId::Ais => cfg.ais,
        FeedId::Acars => cfg.acars,
        FeedId::Gnss => cfg.gnss,
        FeedId::Ble => cfg.ble,
        FeedId::Lora => cfg.lora,
        FeedId::AprsIs => cfg.aprs_is,
    }
}

impl Feeds {
    pub fn new() -> Feeds {
        Feeds::default()
    }

    /// Apply the settings: open what is on, close what is off.
    pub fn configure(&self, cfg: &FeedConfig) {
        self.stop();
        let any = FEEDS.iter().any(|f| want(cfg, *f));
        if !any {
            return;
        }
        let mut outs = Vec::new();
        for id in FEEDS {
            let out = if !want(cfg, id) {
                Out::Off
            } else {
                match id {
                    FeedId::Sbs | FeedId::Beast | FeedId::Kiss => {
                        let port = match id {
                            FeedId::Sbs => cfg.sbs_port,
                            FeedId::Beast => cfg.beast_port,
                            _ => cfg.kiss_port,
                        };
                        let f = Arc::new(Fanout::default());
                        match TcpServer::start("feed", cfg.lan, port, 16, None, f.handler()) {
                            Ok(s) => Out::Tcp(s, f),
                            Err(e) => Out::Failed(e.to_string()),
                        }
                    }
                    FeedId::AprsIs => {
                        if cfg.aprs_call.trim().is_empty() {
                            Out::Failed("needs a callsign".into())
                        } else {
                            Out::Client(AprsIs::start(cfg))
                        }
                    }
                    _ => {
                        let to = match id {
                            FeedId::Ais => &cfg.ais_to,
                            FeedId::Acars => &cfg.acars_to,
                            FeedId::Gnss => &cfg.gnss_to,
                            FeedId::Ble => &cfg.ble_to,
                            _ => &cfg.lora_to,
                        };
                        match Udp::open(to) {
                            Ok(u) => Out::Udp(u),
                            Err(e) => Out::Failed(e),
                        }
                    }
                }
            };
            outs.push((id, out));
        }
        *self.run.lock().unwrap_or_else(|e| e.into_inner()) = Some(Running {
            cfg: cfg.clone(),
            outs,
        });
        let (tx, rx) = bounded::<Arc<Event>>(FEED_QUEUE);
        let run = self.run.clone();
        let w = std::thread::Builder::new()
            .name("rusty-air-sdr-feeds".into())
            .spawn(move || {
                for e in rx.iter() {
                    let g = run.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(r) = g.as_ref() {
                        deliver(r, &e);
                    }
                }
            });
        *self.worker.lock().unwrap_or_else(|e| e.into_inner()) = w.ok();
        *self.tx.lock().unwrap_or_else(|e| e.into_inner()) = Some(tx);
    }

    /// Close every feed.
    pub fn stop(&self) {
        self.tx.lock().unwrap_or_else(|e| e.into_inner()).take();
        if let Some(w) = self.worker.lock().unwrap_or_else(|e| e.into_inner()).take() {
            let _ = w.join();
        }
        self.run.lock().unwrap_or_else(|e| e.into_inner()).take();
    }

    /// The state of a feed.
    pub fn status(&self, id: FeedId) -> FeedStatus {
        let g = self.run.lock().unwrap_or_else(|e| e.into_inner());
        let Some(r) = g.as_ref() else {
            return FeedStatus {
                state: "off".into(),
                ..FeedStatus::default()
            };
        };
        let Some((_, out)) = r.outs.iter().find(|(i, _)| *i == id) else {
            return FeedStatus::default();
        };
        match out {
            Out::Off => FeedStatus {
                state: "off".into(),
                ..FeedStatus::default()
            },
            Out::Failed(e) => FeedStatus {
                state: e.clone(),
                ..FeedStatus::default()
            },
            Out::Tcp(s, f) => FeedStatus {
                active: true,
                state: format!("listening on {}", s.port()),
                clients: s.clients(),
                sent: f.sent.load(Ordering::Relaxed),
                dropped: f.dropped.load(Ordering::Relaxed),
            },
            Out::Udp(u) => {
                let e = u.err.lock().unwrap_or_else(|e| e.into_inner()).clone();
                FeedStatus {
                    active: true,
                    state: if e.is_empty() {
                        format!("sending to {}", u.to)
                    } else {
                        e
                    },
                    sent: u.sent.load(Ordering::Relaxed),
                    ..FeedStatus::default()
                }
            }
            Out::Client(a) => FeedStatus {
                active: true,
                state: a.state(),
                sent: a.sent.load(Ordering::Relaxed),
                dropped: a.dropped.load(Ordering::Relaxed),
                clients: 0,
            },
        }
    }

    /// The port a TCP feed listens on.
    pub fn port(&self, id: FeedId) -> Option<u16> {
        let g = self.run.lock().unwrap_or_else(|e| e.into_inner());
        g.as_ref()?.outs.iter().find_map(|(i, o)| match o {
            Out::Tcp(s, _) if *i == id => Some(s.port()),
            _ => None,
        })
    }

    /// Messages lost because the feed thread was slow.
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}
