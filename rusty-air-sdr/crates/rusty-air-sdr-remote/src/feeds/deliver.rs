// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Drop for Feeds {
    fn drop(&mut self) {
        self.stop();
    }
}

fn out_of(r: &Running, id: FeedId) -> Option<&Out> {
    r.outs.iter().find(|(i, _)| *i == id).map(|(_, o)| o)
}

fn tcp(r: &Running, id: FeedId, data: Vec<u8>) {
    if let Some(Out::Tcp(_, f)) = out_of(r, id) {
        f.send(data);
    }
}

fn udp(r: &Running, id: FeedId, data: &[u8]) {
    if let Some(Out::Udp(u)) = out_of(r, id) {
        u.send(data);
    }
}

/// The Mode S message of an ADS-B decode.
pub fn mode_s_of(e: &Event) -> Option<fmt::ModeS> {
    let num = |k: &str| e.field(k).and_then(|v| v.trim().parse::<f64>().ok());
    let mut icao_txt = e.field("icao")?.trim();
    let non_icao = icao_txt.starts_with('~');
    icao_txt = icao_txt.trim_start_matches('~');
    Some(fmt::ModeS {
        df: num("df")? as i32,
        tc: num("tc").map_or(-1, |v| v as i32),
        icao: u32::from_str_radix(icao_txt, 16).ok()?,
        non_icao,
        callsign: e.field("callsign").map(str::to_owned),
        altitude_ft: num("altitude_ft").map(|v| v as i64),
        speed_kt: num("speed_kt"),
        track_deg: num("track_deg"),
        vrate_fpm: num("vrate_fpm").map(|v| v as i64),
        squawk: e.field("squawk").and_then(|v| v.trim().parse().ok()),
        position: e.position.or_else(|| Some((num("lat")?, num("lon")?))),
        ground: e.field("ground").is_some_and(|v| v == "true"),
        alert: false,
        spi: false,
    })
}

/// The raw bytes a decode carries (`hex`, `raw_hex`, `frame_hex`).
pub fn raw_bytes(e: &Event, keys: &[&str]) -> Option<Vec<u8>> {
    keys.iter()
        .filter_map(|k| e.field(k))
        .find_map(fmt::from_hex)
}

/// The TNC2 parts of an APRS decode: (from, to, path, info, is UI with PID F0).
pub fn aprs_of(e: &Event) -> Option<(String, String, String, String, bool)> {
    let from = e.field("from")?.to_owned();
    let to = e.field("to")?.to_owned();
    let path = e.field("path").unwrap_or("").to_owned();
    let (_, info) = e.summary.split_once(':')?;
    let ui = e.field("frame") == Some("UI") && e.field("pid").is_none();
    Some((from, to, path, info.to_owned(), ui))
}

/// The ACARS message of a decode.
pub fn acars_of(e: &Event) -> Option<fmt::Acars> {
    let label = e.field("label")?.to_owned();
    let ch = |k: &str| e.field(k).and_then(|v| v.chars().next());
    Some(fmt::Acars {
        wall_time: e.time,
        freq_hz: e.freq_hz,
        level_db: e
            .field("level_db")
            .and_then(|v| v.parse().ok())
            .unwrap_or(0.0),
        errors: e
            .field("repaired_bits")
            .and_then(|v| v.parse().ok())
            .unwrap_or(0),
        mode: ch("mode"),
        label,
        block_id: ch("block_id"),
        ack: ch("ack"),
        reg: e
            .field("reg")
            .unwrap_or("")
            .trim_start_matches('.')
            .to_owned(),
        downlink: e.field("direction") == Some("downlink"),
        flight: e.field("flight").unwrap_or("").to_owned(),
        msg_num: e.field("msg_num").unwrap_or("").to_owned(),
        text: e.field("text").unwrap_or("").to_owned(),
        final_block: e.field("final") == Some("true"),
    })
}

/// The GNSS fix of a decode with `lat`, `lon` (and `height_m`, `sats`, `hdop`, `pdop`).
pub fn gnss_of(e: &Event) -> Option<fmt::GnssFix> {
    let num = |k: &str| e.field(k).and_then(|v| v.trim().parse::<f64>().ok());
    let (lat, lon) = e.position.or_else(|| Some((num("lat")?, num("lon")?)))?;
    let (y, mo, d, h, mi, s, ms) = fmt::utc_parts((e.time * 1000.0) as i64);
    Some(fmt::GnssFix {
        valid: true,
        lat,
        lon,
        height_m: num("height_m").unwrap_or(0.0),
        n_sats: num("sats").map_or(0, |v| v as i32),
        hdop: num("hdop").map_or(0.0, |v| v as f32),
        pdop: num("pdop").map_or(0.0, |v| v as f32),
        time: Some((
            y as i32,
            mo,
            d,
            h,
            mi,
            f64::from(s) + f64::from(ms) / 1000.0,
        )),
        ..fmt::GnssFix::default()
    })
}

pub(super) fn deliver(r: &Running, e: &Event) {
    let id = e.mode_id.as_str();
    if id == "adsb" || id.starts_with("adsb") || id == "modes" {
        if let Some(m) = mode_s_of(e) {
            let l = fmt::sbs_line(&m, (e.time * 1000.0) as i64);
            if !l.is_empty() {
                tcp(r, FeedId::Sbs, l.into_bytes());
            }
        }
        if let Some(b) =
            raw_bytes(e, &["hex", "raw_hex", "frame_hex"]).filter(|b| b.len() == 7 || b.len() == 14)
        {
            let ts12 = ((e.time.rem_euclid(86400.0)) * 12e6) as u64 & 0xFFFF_FFFF_FFFF;
            let sig = e
                .field("level_dbfs")
                .and_then(|v| v.parse::<f32>().ok())
                .map_or(0x80, fmt::beast_signal);
            tcp(r, FeedId::Beast, fmt::beast_frame(&b, ts12, sig));
        }
    }
    if let Some((from, to, path, info, ui)) = aprs_of(e) {
        if let Some(f) = fmt::ax25_ui(&from, &to, &path, info.as_bytes()).filter(|_| ui) {
            tcp(r, FeedId::Kiss, fmt::kiss_frame(&f));
        }
        if let Some(Out::Client(a)) = out_of(r, FeedId::AprsIs) {
            let l = fmt::aprs_is_line(&from, &to, &path, &info, &r.cfg.aprs_call, ui);
            if !l.is_empty() {
                a.send(l);
            }
        }
    }
    for (k, v) in &e.fields {
        if k == "nmea" && v.starts_with('!') {
            udp(r, FeedId::Ais, format!("{v}\r\n").as_bytes());
        }
    }
    if id == "acars"
        && let Some(m) = acars_of(e)
    {
        udp(
            r,
            FeedId::Acars,
            fmt::acars_json(&m, &r.cfg.station).as_bytes(),
        );
    }
    if id == "gnss"
        && let Some(f) = gnss_of(e)
    {
        let s = fmt::gnss_rmc(&f) + &fmt::gnss_gga(&f);
        udp(r, FeedId::Gnss, s.as_bytes());
    }
    if (id.contains("ble") || id == "bluetooth_le")
        && let Some(mac) = e.field("address").or(e.field("mac"))
    {
        let rssi = e
            .field("rssi_dbfs")
            .or(e.field("rssi"))
            .and_then(|v| v.parse().ok())
            .unwrap_or(0.0);
        let j = fmt::ble_json(mac, e.field("name").unwrap_or(""), rssi);
        udp(r, FeedId::Ble, j.as_bytes());
    }
    if LORA_MODES.contains(&id) {
        let hex = ["hex", "payload_hex", "raw_hex"]
            .iter()
            .find_map(|k| e.field(k))
            .unwrap_or("");
        let num = |k: &str| e.field(k).and_then(|v| v.parse::<f64>().ok());
        let extra = e
            .field("from")
            .map(|f| format!("\"from\":{}", crate::policy::json_string(f)))
            .unwrap_or_default();
        let j = fmt::lora_json(
            id,
            hex,
            num("snr_db").unwrap_or(0.0) as f32,
            e.freq_hz,
            num("sf").unwrap_or(0.0) as i32,
            &extra,
        );
        udp(r, FeedId::Lora, j.as_bytes());
    }
}

impl AprsIs {
    pub(super) fn start(cfg: &FeedConfig) -> AprsIs {
        let (tx, rx) = bounded::<String>(512);
        let quit = Arc::new(AtomicBool::new(false));
        let state = Arc::new(Mutex::new("connecting".to_owned()));
        let sent = Arc::new(AtomicU64::new(0));
        let (q, st, se) = (quit.clone(), state.clone(), sent.clone());
        let server = cfg.aprs_server.clone();
        let login = fmt::aprs_is_login(&cfg.aprs_call, &cfg.aprs_pass);
        let th = std::thread::Builder::new()
            .name("rusty-air-sdr-aprsis".into())
            .spawn(move || aprs_loop(&server, &login, &rx, &q, &st, &se))
            .ok();
        AprsIs {
            tx,
            quit,
            state,
            sent,
            dropped: Arc::new(AtomicU64::new(0)),
            th,
        }
    }

    pub(super) fn send(&self, l: String) {
        if self.tx.try_send(l).is_err() {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }

    pub(super) fn state(&self) -> String {
        self.state.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

impl Drop for AprsIs {
    fn drop(&mut self) {
        self.quit.store(true, Ordering::Release);
        if let Some(t) = self.th.take() {
            let _ = t.join();
        }
    }
}

fn aprs_loop(
    server: &str,
    login: &str,
    rx: &Receiver<String>,
    quit: &AtomicBool,
    state: &Mutex<String>,
    sent: &AtomicU64,
) {
    let set = |s: String| *state.lock().unwrap_or_else(|e| e.into_inner()) = s;
    let mut retry = Instant::now();
    while !quit.load(Ordering::Relaxed) {
        if Instant::now() < retry {
            std::thread::sleep(Duration::from_millis(100));
            continue;
        }
        let addr = server.to_socket_addrs().ok().and_then(|mut a| a.next());
        let conn = addr.and_then(|a| TcpStream::connect_timeout(&a, Duration::from_secs(10)).ok());
        let Some(mut s) = conn else {
            set(format!("cannot connect to {server}; retry in 30 s"));
            retry = Instant::now() + Duration::from_secs(30);
            continue;
        };
        let _ = s.set_write_timeout(Some(Duration::from_secs(5)));
        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
        if s.write_all(login.as_bytes()).is_err() {
            retry = Instant::now() + Duration::from_secs(30);
            continue;
        }
        set(format!("connected to {server}"));
        let mut b = [0u8; 1024];
        loop {
            if quit.load(Ordering::Relaxed) {
                return;
            }
            match s.read(&mut b) {
                Ok(0) => break,
                Ok(_) => {}
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) => {}
                Err(_) => break,
            }
            while let Ok(l) = rx.try_recv() {
                if s.write_all(l.as_bytes()).is_err() {
                    break;
                }
                sent.fetch_add(1, Ordering::Relaxed);
            }
        }
        set(format!("lost {server}; retry in 30 s"));
        retry = Instant::now() + Duration::from_secs(30);
    }
}
