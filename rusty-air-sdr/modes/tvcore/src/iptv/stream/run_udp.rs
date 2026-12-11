// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Ctx {
    pub(super) fn stopped(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    pub(super) fn set(&self, state: StreamState, msg: &str) {
        let mut i = lock(&self.info);
        i.state = state;
        i.message = msg.to_owned();
    }

    pub(super) fn set_kind(&self, k: &str) {
        lock(&self.info).kind = k.to_owned();
    }

    /// Wait in small steps; false when stopping.
    pub(super) fn sleep(&self, d: Duration) -> bool {
        let end = Instant::now() + d;
        while Instant::now() < end {
            if self.stopped() {
                return false;
            }
            std::thread::sleep(
                Duration::from_millis(20).min(end.saturating_duration_since(Instant::now())),
            );
        }
        !self.stopped()
    }

    /// Send, waiting while the channel is full; false when stopping or the receiver is gone.
    pub(super) fn send(&self, mut m: StreamMsg) -> bool {
        loop {
            if self.stopped() {
                return false;
            }
            match self.tx.try_send(m) {
                Ok(()) => return true,
                Err(TrySendError::Full(back)) => {
                    m = back;
                    std::thread::sleep(Duration::from_millis(10));
                }
                Err(TrySendError::Disconnected(_)) => {
                    self.stop.store(true, Ordering::Relaxed);
                    return false;
                }
            }
        }
    }

    /// Send packets in chunks; `dur` spread over them.
    pub(super) fn send_packets(&self, data: &[u8], dur: f64, mut disc: bool) -> bool {
        let n = data.len() / TS_PACKET;
        if n == 0 {
            return true;
        }
        lock(&self.info).bytes += data.len() as u64;
        for c in data.chunks(CHUNK_PACKETS * TS_PACKET) {
            let k = c.len() / TS_PACKET;
            let chunk = Chunk {
                data: c[..k * TS_PACKET].to_vec(),
                dur: dur * k as f64 / n as f64,
                discontinuity: disc,
            };
            disc = false;
            if !self.send(StreamMsg::Data(chunk)) {
                return false;
            }
        }
        true
    }

    pub(super) fn run(self) {
        let mut back = self.opt.retry_base;
        let mut tries = 0u32;
        while !self.stopped() {
            let started = Instant::now();
            let r = self.once();
            if self.stopped() {
                break;
            }
            let why = match r {
                Ok(End::Stopped) => break,
                Ok(End::Playlist) => {
                    self.set(StreamState::Playlist, "");
                    return;
                }
                Ok(End::Ended(m)) => {
                    self.set(StreamState::Ended, &m);
                    return;
                }
                Err(f) if f.fatal => {
                    self.set(StreamState::Error, &f.msg);
                    return;
                }
                Err(f) => f.msg,
            };
            if started.elapsed() > Duration::from_secs(30) {
                back = self.opt.retry_base;
                tries = 0;
            }
            tries += 1;
            if self.opt.max_retries.is_some_and(|m| tries > m) {
                self.set(StreamState::Error, &why);
                return;
            }
            lock(&self.info).reconnects += 1;
            let why = if why.is_empty() {
                "the connection was lost".to_owned()
            } else {
                why
            };
            self.set(
                StreamState::Reconnecting,
                &format!(
                    "{why}. Trying again in {:.0} s (attempt {tries})",
                    back.as_secs_f64()
                ),
            );
            if !self.sleep(back) {
                break;
            }
            back = back.mul_f64(1.8).min(self.opt.retry_max);
        }
        self.set(StreamState::Stopped, "");
    }

    pub(super) fn once(&self) -> Attempt {
        self.set(StreamState::Connecting, "connecting");
        let url = self.url.as_str();
        if url.starts_with("demo:") {
            return self.run_demo();
        }
        if let Some(path) = local_path(url) {
            return self.run_file(&path);
        }
        let Some(u) = parse_url(url) else {
            return Err(fatal(format!(
                "this is not a valid address: {} (use http://, https://, udp:// or rtp://)",
                redact_url(url)
            )));
        };
        match u.scheme.as_str() {
            "udp" | "rtp" => self.run_udp(&u.host, u.port, u.scheme == "rtp"),
            "http" | "https" => self.run_http(url),
            "rtsp" | "rtsps" => Err(fatal("RTSP streams are not supported in this version")),
            s => Err(fatal(format!(
                "RustyAirSDR cannot open {s}:// streams (http, https, udp and rtp work)"
            ))),
        }
    }

    // ---- the built-in test multiplex ----
    pub(super) fn run_demo(&self) -> Attempt {
        self.set_kind("test multiplex");
        self.set(StreamState::Playing, "");
        let mut g = TsGen::new(TsGenConfig::default());
        let step = 0.1;
        loop {
            let pk = g.packets_for(step);
            let data: Vec<u8> = pk.iter().flatten().copied().collect();
            if !self.send_packets(&data, step, false) {
                return Ok(End::Stopped);
            }
        }
    }

    // ---- a local file ----
    pub(super) fn run_file(&self, path: &std::path::Path) -> Attempt {
        let mut f = std::fs::File::open(path)
            .map_err(|e| fatal(format!("cannot open {}: {e}", path.display())))?;
        let mut head = vec![0u8; 4096];
        let n = read_some(&mut f, &mut head)
            .map_err(|e| fatal(format!("cannot read {}: {e}", path.display())))?;
        head.truncate(n);
        if starts_m3u(&head) {
            let mut all = head;
            (&mut f)
                .take(MAX_TEXT as u64)
                .read_to_end(&mut all)
                .map_err(|e| fatal(e.to_string()))?;
            let text = String::from_utf8_lossy(&all);
            let pl = parse_m3u(&text, "");
            if pl.is_hls_stream {
                return Err(fatal(
                    "an HLS playlist is opened over http:// or https://, not from a file",
                ));
            }
            self.send(StreamMsg::Playlist(pl));
            return Ok(End::Playlist);
        }
        sniff(&head, "")?;
        self.set_kind("MPEG-TS file");
        self.set(StreamState::Playing, "");
        let mut pacer = PcrPacer::new();
        let mut al = TsAligner::new();
        let mut out = Vec::new();
        al.feed(&head, &mut out);
        let d = pacer.dur(&out);
        if !self.send_packets(&out, d, false) {
            return Ok(End::Stopped);
        }
        let mut buf = vec![0u8; 64 * 1024];
        loop {
            let k = match f.read(&mut buf) {
                Ok(0) => return Ok(End::Ended("the file has ended".into())),
                Ok(k) => k,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(fatal(format!("cannot read {}: {e}", path.display()))),
            };
            al.feed(&buf[..k], &mut out);
            let d = pacer.dur(&out);
            if !self.send_packets(&out, d, false) {
                return Ok(End::Stopped);
            }
        }
    }

    // ---- UDP / RTP ----
    pub(super) fn run_udp(&self, host: &str, port: u16, rtp: bool) -> Attempt {
        if port == 0 {
            return Err(fatal(
                "give the UDP port, for example udp://@239.0.0.1:1234",
            ));
        }
        let host = host.trim();
        let addr: Option<Ipv4Addr> = if host.is_empty() || host == "@" {
            None
        } else if let Ok(a) = host.parse::<Ipv4Addr>() {
            Some(a)
        } else {
            let a = (host, port).to_socket_addrs().ok().and_then(|mut it| {
                it.find_map(|s| {
                    if let SocketAddr::V4(v) = s {
                        Some(*v.ip())
                    } else {
                        None
                    }
                })
            });
            Some(a.ok_or_else(|| retry(format!("cannot find the address {host}")))?)
        };
        let multicast = addr.is_some_and(|a| a.is_multicast());
        let bind_ip = match addr {
            Some(a) if !multicast && !a.is_unspecified() => a,
            _ => Ipv4Addr::UNSPECIFIED,
        };
        let sock = UdpSocket::bind((bind_ip, port))
            .or_else(|_| UdpSocket::bind((Ipv4Addr::UNSPECIFIED, port)))
            .map_err(|e| {
                retry(format!(
                    "cannot listen on UDP port {port} (is another program using it?): {e}"
                ))
            })?;
        if let (true, Some(g)) = (multicast, addr) {
            let iface = self.opt.multicast_iface.unwrap_or(Ipv4Addr::UNSPECIFIED);
            sock.join_multicast_v4(&g, &iface).map_err(|e| {
                retry(format!(
                    "could not join the multicast group {g}: {e} (check the network adapter)"
                ))
            })?;
        }
        sock.set_read_timeout(Some(Duration::from_millis(200)))
            .map_err(|e| retry(e.to_string()))?;
        self.set_kind(&format!(
            "{}{}",
            if rtp { "RTP" } else { "UDP" },
            if multicast { " multicast" } else { "" }
        ));
        self.set(
            StreamState::Buffering,
            &format!("waiting for data on port {port}"),
        );
        let mut al = TsAligner::new();
        let mut out = Vec::new();
        let mut buf = vec![0u8; 65536];
        let mut last_data = Instant::now();
        let mut first = true;
        let mut last_seq: Option<u16> = None;
        let r = loop {
            if self.stopped() {
                break Ok(End::Stopped);
            }
            let k = match sock.recv(&mut buf) {
                Ok(k) if k > 0 => k,
                _ => {
                    if last_data.elapsed() > self.opt.udp_timeout {
                        break Err(retry(format!(
                            "no data arrived for {} seconds on port {port}",
                            self.opt.udp_timeout.as_secs()
                        )));
                    }
                    continue;
                }
            };
            last_data = Instant::now();
            let mut p = &buf[..k];
            let mut disc = false;
            if p[0] != 0x47
                && let Some((pl, seq)) = rtp_payload(p)
            {
                disc = last_seq.is_some_and(|l| seq != l.wrapping_add(1));
                last_seq = Some(seq);
                p = pl;
            }
            if first {
                first = false;
                self.set(StreamState::Playing, "");
            }
            al.feed(p, &mut out);
            if !self.send_packets(&out, 0.0, disc) {
                break Ok(End::Stopped);
            }
        };
        if let (true, Some(g)) = (multicast, addr) {
            let _ = sock.leave_multicast_v4(
                &g,
                &self.opt.multicast_iface.unwrap_or(Ipv4Addr::UNSPECIFIED),
            );
        }
        r
    }

    // ---- HTTP ----
    pub(super) fn run_http(&self, url: &str) -> Attempt {
        let mut body = self.client.open(url, &self.opt.http).map_err(classify)?;
        let mut head = vec![0u8; 4096];
        let n = read_some(&mut body.reader, &mut head)
            .map_err(|e| retry(format!("network error: {e}")))?;
        if n == 0 {
            return Err(retry("the server sent no data"));
        }
        head.truncate(n);
        let base = if body.final_url.is_empty() {
            url.to_owned()
        } else {
            body.final_url.clone()
        };
        if starts_m3u(&head) {
            let mut all = head;
            (&mut body.reader)
                .take(MAX_TEXT as u64)
                .read_to_end(&mut all)
                .map_err(|e| retry(format!("network error: {e}")))?;
            let text = String::from_utf8_lossy(&all).into_owned();
            let pl = parse_m3u(&text, &base);
            if pl.is_hls_stream {
                return self.run_hls(&base, &text);
            }
            self.send(StreamMsg::Playlist(pl));
            return Ok(End::Playlist);
        }
        sniff(&head, &body.content_type)?;
        let file = body.content_length.is_some();
        self.set_kind(if file {
            "MPEG-TS file over HTTP"
        } else {
            "MPEG-TS over HTTP"
        });
        self.set(StreamState::Playing, "");
        let mut pacer = PcrPacer::new();
        let mut al = TsAligner::new();
        let mut out = Vec::new();
        let mut data = head;
        let mut buf = vec![0u8; 64 * 1024];
        loop {
            al.feed(&data, &mut out);
            let d = if file { pacer.dur(&out) } else { 0.0 };
            if !self.send_packets(&out, d, false) {
                return Ok(End::Stopped);
            }
            let k = match body.reader.read(&mut buf) {
                Ok(0) if file => return Ok(End::Ended("the stream has ended".into())),
                Ok(0) => return Err(retry("the server ended the stream")),
                Ok(k) => k,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => 0,
                Err(e) => return Err(retry(format!("network error: {e}"))),
            };
            data.clear();
            data.extend_from_slice(&buf[..k]);
        }
    }

    pub(super) fn fetch(
        &self,
        url: &str,
        extra: Option<(String, String)>,
        max: usize,
    ) -> Result<Vec<u8>, String> {
        let mut o = self.opt.http.clone();
        o.headers.extend(extra);
        self.client.get_all(url, &o, max).map(|(v, _)| v)
    }

    pub(super) fn fetch_text(&self, url: &str) -> Result<String, String> {
        self.fetch(url, None, MAX_TEXT)
            .map(|v| String::from_utf8_lossy(&v).into_owned())
    }
}
