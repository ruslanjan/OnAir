// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for WireConfig {
    fn default() -> Self {
        WireConfig {
            modes: BTreeSet::new(),
            files: true,
            folder: PathBuf::from("wireshark"),
            live: true,
            live_port: DEFAULT_LIVE_PORT,
        }
    }
}

impl DecodeSink for WireCap {
    fn event(&self, e: &Arc<Event>, _d: &Decode) {
        let g = self.run.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(r) = g.as_ref()
            && r.tx.try_send(e.clone()).is_err()
        {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
}

fn stamp(t: f64) -> String {
    let (y, mo, d, h, mi, s, _) = crate::feeds_fmt::utc_parts((t * 1000.0) as i64);
    format!("{y:04}{mo:02}{d:02}-{h:02}{mi:02}{s:02}")
}

impl WireCap {
    pub fn new() -> WireCap {
        WireCap::default()
    }

    /// Apply the settings (closes the files and opens new ones as packets come).
    pub fn configure(&self, c: &WireConfig) -> Result<(), String> {
        self.stop();
        self.error.lock().unwrap_or_else(|e| e.into_inner()).clear();
        if c.modes.is_empty() || (!c.files && !c.live) {
            return Ok(());
        }
        let live = Arc::new(Live::default());
        let srv = if c.live {
            let (l2, modes) = (live.clone(), c.modes.clone());
            let h: crate::net::Handler = Arc::new(move |s, _p, q| serve_live(&l2, &modes, s, q));
            match TcpServer::start("wire", false, c.live_port, 8, None, h) {
                Ok(s) => Some(s),
                Err(e) => {
                    *self.error.lock().unwrap_or_else(|e| e.into_inner()) = e.to_string();
                    None
                }
            }
        } else {
            None
        };
        let (tx, rx) = bounded::<Arc<Event>>(4096);
        let (cfg, files, packets, error) = (
            c.clone(),
            self.files.clone(),
            self.packets.clone(),
            self.error.clone(),
        );
        let th = std::thread::Builder::new()
            .name("rusty-air-sdr-wirecap".into())
            .spawn(move || {
                let mut open: HashMap<String, Option<OpenFile>> = HashMap::new();
                for e in rx.iter() {
                    if !cfg.modes.contains(&e.mode_id) {
                        continue;
                    }
                    let pk = packets_of(&e);
                    if pk.is_empty() {
                        continue;
                    }
                    let t = (e.time * 1e6) as i64;
                    let lt = link_type(&e.mode_id);
                    if cfg.files {
                        let slot = open.entry(e.mode_id.clone()).or_insert_with(|| {
                            let _ = std::fs::create_dir_all(&cfg.folder);
                            let path =
                                cfg.folder
                                    .join(format!("{}-{}.pcapng", e.mode_id, stamp(e.time)));
                            match File::create(&path) {
                                Ok(mut f) => {
                                    let mut h = pcapng_section_header(&format!(
                                        "RustyAirSDR {}",
                                        env!("CARGO_PKG_VERSION")
                                    ));
                                    h.extend(pcapng_interface(
                                        lt,
                                        &format!("rusty-air-sdr-{}", e.mode_id),
                                        &format!("RustyAirSDR: {}", e.mode),
                                        SNAPLEN,
                                    ));
                                    let ok = f.write_all(&h).is_ok();
                                    ok.then_some(OpenFile {
                                        f,
                                        path,
                                        bytes: h.len() as u64,
                                    })
                                }
                                Err(err) => {
                                    *error.lock().unwrap_or_else(|e| e.into_inner()) =
                                        format!("{}: {err}", path.display());
                                    None
                                }
                            }
                        });
                        if let Some(of) = slot.as_mut() {
                            for p in &pk {
                                let b = pcapng_packet(0, t, &p[..p.len().min(SNAPLEN as usize)]);
                                if of.bytes + b.len() as u64 > MAX_FILE {
                                    break;
                                }
                                if of.f.write_all(&b).is_ok() {
                                    of.bytes += b.len() as u64;
                                }
                            }
                            let _ = of.f.flush();
                            let mut fl = files.lock().unwrap_or_else(|e| e.into_inner());
                            match fl.iter_mut().find(|x| x.1 == of.path) {
                                Some(x) => x.2 = of.bytes,
                                None => fl.push((e.mode_id.clone(), of.path.clone(), of.bytes)),
                            }
                        }
                    }
                    let mut cl = live.clients.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(v) = cl.get_mut(&e.mode_id) {
                        let mut rec = Vec::new();
                        for p in &pk {
                            pcap_record(&mut rec, t, p);
                        }
                        let rec = Arc::new(rec);
                        v.retain(|s| {
                            !matches!(
                                s.try_send(rec.clone()),
                                Err(crossbeam_channel::TrySendError::Disconnected(_))
                            )
                        });
                        live.sent.fetch_add(1, Ordering::Relaxed);
                    }
                    packets.fetch_add(pk.len() as u64, Ordering::Relaxed);
                }
            })
            .map_err(|e| e.to_string())?;
        *self.run.lock().unwrap_or_else(|e| e.into_inner()) = Some(Running {
            tx,
            th: Some(th),
            srv,
        });
        let e = self.error.lock().unwrap_or_else(|e| e.into_inner()).clone();
        if e.is_empty() { Ok(()) } else { Err(e) }
    }

    /// Close the files and the live socket.
    pub fn stop(&self) {
        if let Some(mut r) = self.run.lock().unwrap_or_else(|e| e.into_inner()).take() {
            drop(r.tx);
            if let Some(t) = r.th.take() {
                let _ = t.join();
            }
            r.srv = None;
        }
    }

    /// The live socket's port (None when off).
    pub fn live_port(&self) -> Option<u16> {
        self.run
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .as_ref()
            .and_then(|r| r.srv.as_ref().map(|s| s.port()))
    }

    /// The files written: (mode, path, bytes).
    pub fn files(&self) -> Vec<(String, PathBuf, u64)> {
        self.files.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    pub fn packets(&self) -> u64 {
        self.packets.load(Ordering::Relaxed)
    }

    pub fn last_error(&self) -> String {
        self.error.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

impl Drop for WireCap {
    fn drop(&mut self) {
        self.stop();
    }
}

/// The extcap protocol: the client sends `RUSTYAIRSDR-WIRE 1 <mode>\n`; the
/// answer is `OK <link type>\n` and then pcap records, or `OFF\n`.
fn serve_live(live: &Live, modes: &BTreeSet<String>, s: std::net::TcpStream, quit: &AtomicBool) {
    let _ = s.set_read_timeout(Some(Duration::from_millis(100)));
    let mut r = BufReader::new(match s.try_clone() {
        Ok(c) => c,
        Err(_) => return,
    });
    let mut line = String::new();
    let t0 = std::time::Instant::now();
    loop {
        if quit.load(Ordering::Relaxed) || t0.elapsed() > Duration::from_secs(5) || line.len() > 200
        {
            return;
        }
        match r.read_line(&mut line) {
            Ok(0) => return,
            Ok(_) if line.ends_with('\n') => break,
            Ok(_) => {}
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(_) => return,
        }
    }
    let mut w = s;
    let _ = w.set_write_timeout(Some(Duration::from_secs(3)));
    let parts: Vec<&str> = line.split_whitespace().collect();
    let mode = match parts.as_slice() {
        ["RUSTYAIRSDR-WIRE", "1", m] if modes.contains(*m) => (*m).to_owned(),
        _ => {
            let _ = w.write_all(b"OFF\n");
            return;
        }
    };
    if w.write_all(format!("OK {}\n", link_type(&mode)).as_bytes())
        .is_err()
    {
        return;
    }
    let (tx, rx) = bounded::<Arc<Vec<u8>>>(1024);
    live.clients
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .entry(mode)
        .or_default()
        .push(tx);
    crate::feeds::serve_fanout_stream(w, rx, quit, &live.sent);
}
