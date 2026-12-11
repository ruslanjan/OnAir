// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for PskConfig {
    fn default() -> Self {
        PskConfig {
            on: false,
            call: String::new(),
            locator: String::new(),
            antenna: String::new(),
            host: "report.pskreporter.info".into(),
            port: 4739,
        }
    }
}

impl PskConfig {
    fn creds_ok(&self) -> bool {
        valid_callsign(&self.call) && valid_locator(&self.locator)
    }
}

fn now_s() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() as i64)
}

impl Inner {
    fn send(&mut self, pkt: &[u8]) -> bool {
        if let Some(f) = self.test_send.as_mut() {
            return f(pkt);
        }
        let to = format!("{}:{}", self.cfg.host, self.cfg.port);
        if self.sock.as_ref().is_none_or(|(_, t)| *t != to) {
            self.sock = None;
            match UdpSocket::bind("0.0.0.0:0") {
                Ok(s) => self.sock = Some((s, to.clone())),
                Err(e) => {
                    self.st.last_error = format!("cannot open a socket: {e}");
                    return false;
                }
            }
        }
        match self.sock.as_ref().map(|(s, _)| s.send_to(pkt, to.as_str())) {
            Some(Ok(_)) => true,
            Some(Err(e)) => {
                self.st.last_error = format!("send to {to}: {e}");
                false
            }
            None => false,
        }
    }

    fn flush(&mut self, now: i64) {
        let sp = self.bat.take(now);
        if !self.cfg.creds_ok() {
            self.st.active = false;
            return;
        }
        let rx = Receiver {
            call: self.cfg.call.clone(),
            locator: self.cfg.locator.clone(),
            software: format!("RustyAirSDR {}", env!("CARGO_PKG_VERSION")),
            antenna: self.cfg.antenna.clone(),
        };
        let mut at = 0;
        let mut pkt = Vec::new();
        while at < sp.len() {
            // The first packets, then every 10 minutes.
            let tpl = self.with_templates < 3 || now - self.last_templates >= 600;
            let n = encode_packet(&mut pkt, &rx, &sp, at, now, self.seq, self.stream_id, tpl);
            if n == 0 {
                break;
            }
            if !self.send(&pkt) {
                if self.st.last_error.is_empty() {
                    self.st.last_error = "send failed".into();
                }
                self.st.active = false;
                return;
            }
            self.st.last_error.clear();
            self.st.active = true;
            self.st.packets += 1;
            self.st.spots_sent += n as u64;
            self.st.last_send = now;
            self.seq = self.seq.wrapping_add(n as u32);
            at += n;
            if tpl {
                self.with_templates += 1;
                self.last_templates = now;
            }
        }
    }
}

impl Default for PskReporter {
    fn default() -> Self {
        PskReporter::new()
    }
}

pub(super) fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// The ADIF mode name of a decode (from its "mode" field or its mode id).
fn adif_mode(e: &Event) -> String {
    let m = e.field("mode").unwrap_or(&e.mode_id);
    let u = m.to_ascii_uppercase();
    u.split([' ', '-', '_']).next().unwrap_or("").to_owned()
}

/// The spot of a decode that names its sender ("call" field), or None.
pub fn spot_of(e: &Event) -> Option<Spot> {
    let mut call = e.field("call")?.trim().to_ascii_uppercase();
    if call.len() > 2 && call.starts_with('<') && call.ends_with('>') {
        call = call[1..call.len() - 1].to_owned();
    }
    if !valid_callsign(&call) {
        return None;
    }
    let rf = e
        .field("rf_hz")
        .and_then(|v| v.parse::<f64>().ok())
        .or_else(|| {
            let a = e.field("audio_hz")?.parse::<f64>().ok()?;
            Some(e.freq_hz + a)
        })
        .unwrap_or(e.freq_hz);
    if !(1e5..4.0e9).contains(&rf) {
        return None;
    }
    let snr = e
        .field("snr_db")
        .or_else(|| e.field("snr"))
        .and_then(|v| v.parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .map_or(0, |v| v.round() as i32);
    let grid = e.field("grid").unwrap_or("");
    Some(Spot {
        call,
        locator: if valid_locator(grid) {
            grid.to_owned()
        } else {
            String::new()
        },
        mode: adif_mode(e),
        freq_hz: (rf + 0.5) as u32,
        snr,
        time: e.time as i64,
    })
}

impl PskReporter {
    pub fn new() -> PskReporter {
        let stream_id = {
            use std::hash::{BuildHasher, Hasher};
            let mut h = std::collections::hash_map::RandomState::new().build_hasher();
            h.write_i64(now_s());
            h.finish() as u32
        };
        PskReporter {
            sh: Arc::new(Shared {
                m: Mutex::new(Inner {
                    cfg: PskConfig::default(),
                    st: PskStatus::default(),
                    bat: Batcher::default(),
                    quit: false,
                    seq: 0,
                    stream_id,
                    with_templates: 0,
                    last_templates: 0,
                    sock: None,
                    test_send: None,
                }),
                cv: Condvar::new(),
                want: AtomicBool::new(false),
            }),
            th: Mutex::new(None),
        }
    }

    /// Apply the settings. The call sign is made upper case.
    pub fn configure(&self, c: &PskConfig) {
        let mut c = c.clone();
        c.call = c.call.trim().to_ascii_uppercase();
        let start;
        {
            let mut g = lock(&self.sh.m);
            g.cfg = c.clone();
            self.sh.want.store(c.on && c.creds_ok(), Ordering::Relaxed);
            if !c.on {
                g.bat.take(0);
                g.sock = None;
                g.st.active = false;
            }
            start = c.on && lock(&self.th).is_none();
            g.quit = false;
        }
        if start {
            let sh = self.sh.clone();
            *lock(&self.th) = std::thread::Builder::new()
                .name("rusty-air-sdr-psk".into())
                .spawn(move || run(&sh))
                .ok();
        }
        self.sh.cv.notify_all();
    }

    pub fn config(&self) -> PskConfig {
        lock(&self.sh.m).cfg.clone()
    }

    pub fn status(&self) -> PskStatus {
        let g = lock(&self.sh.m);
        let mut s = g.st.clone();
        s.state = if !g.cfg.on {
            "off".into()
        } else if !valid_callsign(&g.cfg.call) {
            "needs a valid callsign".into()
        } else if !valid_locator(&g.cfg.locator) {
            "needs a valid locator (for example KO24ab)".into()
        } else {
            format!("on, {} spots waiting", g.bat.pending())
        };
        s
    }

    /// True when it collects spots.
    pub fn want(&self) -> bool {
        self.sh.want.load(Ordering::Relaxed)
    }

    /// Add a spot (when on).
    pub fn spot(&self, s: &Spot) {
        if !self.want() {
            return;
        }
        let mut g = lock(&self.sh.m);
        if !g.bat.add(s, s.time) {
            g.st.duplicates += 1;
        }
    }

    pub fn stop(&self) {
        lock(&self.sh.m).quit = true;
        self.sh.cv.notify_all();
        if let Some(t) = lock(&self.th).take() {
            let _ = t.join();
        }
        lock(&self.sh.m).sock = None;
        self.sh.want.store(false, Ordering::Relaxed);
    }

    /// For the tests: send through `f` and not the network.
    pub fn set_sender_for_test(&self, f: Option<SendFn>) {
        lock(&self.sh.m).test_send = f;
    }

    /// For the tests: send what waits now.
    pub fn flush_now(&self, now: i64) {
        lock(&self.sh.m).flush(now);
    }
}

fn run(sh: &Shared) {
    let mut g = lock(&sh.m);
    loop {
        g = sh
            .cv
            .wait_timeout(g, Duration::from_secs(2))
            .map(|(g, _)| g)
            .unwrap_or_else(|e| e.into_inner().0);
        if g.quit {
            break;
        }
        if !g.cfg.on {
            continue;
        }
        let now = now_s();
        if g.bat.due(now) {
            g.flush(now);
        }
    }
}

impl DecodeSink for PskReporter {
    fn event(&self, e: &Arc<Event>, _d: &Decode) {
        if self.want()
            && let Some(s) = spot_of(e)
        {
            self.spot(&s);
        }
    }
}

impl Drop for PskReporter {
    fn drop(&mut self) {
        self.stop();
    }
}
