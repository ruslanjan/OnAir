// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The JSON payload of a message.
pub fn event_json(e: &Event) -> String {
    let mut f: Vec<String> = vec![format!("\"summary\":{}", json_string(&e.summary))];
    for (k, v) in &e.fields {
        f.push(format!("{}:{}", json_string(k), json_string(v)));
    }
    if let Some((lat, lon)) = e.position {
        f.push(format!(
            "\"lat\":{},\"lon\":{}",
            json_num(lat),
            json_num(lon)
        ));
    }
    format!(
        "{{\"source\":\"RustyAirSDR\",\"type\":{},\"mode\":{},\"freq_hz\":{},\"time\":{},\"ident\":{},\"fields\":{{{}}}}}",
        json_string(&e.kind),
        json_string(&e.mode),
        json_num(e.freq_hz),
        crate::policy::json_time(e.time),
        json_string(&e.ident()),
        f.join(",")
    )
}

impl Default for MqttConfig {
    fn default() -> Self {
        MqttConfig {
            on: false,
            broker: String::new(),
            user: String::new(),
            password: String::new(),
            client_id: String::new(),
            topic: "rustyairsdr/{family}/{sub}/{ident}".into(),
            retain: false,
            qos: 0,
            max_per_second: 100,
        }
    }
}

impl DecodeSink for Mqtt {
    fn event(&self, e: &Arc<Event>, _d: &Decode) {
        let w = self.w.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(w) = w.as_ref()
            && w.tx.try_send(e.clone()).is_err()
        {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
}

impl Mqtt {
    pub fn new() -> Mqtt {
        Mqtt::default()
    }

    /// Apply the settings: (re)connect or stop. Err when they are not valid.
    pub fn configure(&self, c: &MqttConfig) -> Result<(), String> {
        self.stop();
        if !c.on {
            *self.state.lock().unwrap_or_else(|e| e.into_inner()) = "off".into();
            return Ok(());
        }
        let p = check_topic_template(&c.topic);
        if !p.is_empty() {
            *self.state.lock().unwrap_or_else(|e| e.into_inner()) = p.clone();
            return Err(p);
        }
        if c.broker.trim().is_empty() {
            return Err("give the broker's address".into());
        }
        let (tx, rx) = bounded(1024);
        let quit = Arc::new(AtomicBool::new(false));
        let (q, st, se, cfg) = (
            quit.clone(),
            self.state.clone(),
            self.sent.clone(),
            c.clone(),
        );
        let th = std::thread::Builder::new()
            .name("rusty-air-sdr-mqtt".into())
            .spawn(move || client_loop(&cfg, &rx, &q, &st, &se))
            .ok();
        *self.w.lock().unwrap_or_else(|e| e.into_inner()) = Some(Worker { tx, quit, th });
        Ok(())
    }

    pub fn stop(&self) {
        if let Some(mut w) = self.w.lock().unwrap_or_else(|e| e.into_inner()).take() {
            w.quit.store(true, Ordering::Release);
            if let Some(t) = w.th.take() {
                let _ = t.join();
            }
        }
    }

    pub fn state(&self) -> String {
        self.state.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    pub fn sent(&self) -> u64 {
        self.sent.load(Ordering::Relaxed)
    }

    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

impl Drop for Mqtt {
    fn drop(&mut self) {
        self.stop();
    }
}

pub(super) fn read_packet(
    s: &mut TcpStream,
    buf: &mut Vec<u8>,
    until: Instant,
    quit: &AtomicBool,
) -> Option<Packet> {
    let mut b = [0u8; 2048];
    loop {
        if let Ok(Some((p, n))) = parse_packet(buf) {
            buf.drain(..n);
            return Some(p);
        }
        if parse_packet(buf).is_err() || Instant::now() > until || quit.load(Ordering::Relaxed) {
            return None;
        }
        match s.read(&mut b) {
            Ok(0) => return None,
            Ok(n) => buf.extend_from_slice(&b[..n]),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(_) => return None,
        }
    }
}

fn client_loop(
    c: &MqttConfig,
    rx: &Receiver<Arc<Event>>,
    quit: &AtomicBool,
    state: &Mutex<String>,
    sent: &AtomicU64,
) {
    let set = |s: String| *state.lock().unwrap_or_else(|e| e.into_inner()) = s;
    let broker = if c.broker.contains(':') {
        c.broker.trim().to_owned()
    } else {
        format!("{}:1883", c.broker.trim())
    };
    let client_id = if c.client_id.is_empty() {
        format!("rustyairsdr-{}", &crate::policy::new_token()[..8])
    } else {
        c.client_id.clone()
    };
    let mut retry = Instant::now();
    let mut pid: u16 = 0;
    while !quit.load(Ordering::Relaxed) {
        if Instant::now() < retry {
            std::thread::sleep(Duration::from_millis(50));
            continue;
        }
        retry = Instant::now() + Duration::from_secs(30);
        set(format!("connecting to {broker}"));
        let addr = broker.to_socket_addrs().ok().and_then(|mut a| a.next());
        let Some(mut s) =
            addr.and_then(|a| TcpStream::connect_timeout(&a, Duration::from_secs(10)).ok())
        else {
            set(format!("cannot connect to {broker}; retry in 30 s"));
            continue;
        };
        let _ = s.set_read_timeout(Some(Duration::from_millis(50)));
        let _ = s.set_write_timeout(Some(Duration::from_secs(5)));
        let opts = ConnectOpts {
            client_id: client_id.clone(),
            user: c.user.clone(),
            password: c.password.clone(),
            keep_alive: 60,
            clean_session: true,
            ..ConnectOpts::default()
        };
        if s.write_all(&encode_connect(&opts)).is_err() {
            continue;
        }
        let mut buf = Vec::new();
        match read_packet(
            &mut s,
            &mut buf,
            Instant::now() + Duration::from_secs(10),
            quit,
        ) {
            Some(p) if p.kind == CONNACK && p.body.len() == 2 && p.body[1] == 0 => {}
            Some(p) if p.kind == CONNACK && p.body.len() == 2 => {
                set(format!(
                    "the broker refused the connection (code {}); retry in 30 s",
                    p.body[1]
                ));
                continue;
            }
            _ => {
                set(format!("no answer from {broker}; retry in 30 s"));
                continue;
            }
        }
        set(format!("connected to {broker}"));
        let mut last_out = Instant::now();
        let mut window = (Instant::now(), 0u32);
        let mut ok = true;
        while ok && !quit.load(Ordering::Relaxed) {
            match rx.recv_timeout(Duration::from_millis(50)) {
                Ok(e) => {
                    if window.0.elapsed() >= Duration::from_secs(1) {
                        window = (Instant::now(), 0);
                    }
                    window.1 += 1;
                    if c.max_per_second > 0 && window.1 > c.max_per_second {
                        continue;
                    }
                    let topic = expand_topic(&c.topic, &e);
                    if !topic_name_valid(&topic) {
                        continue;
                    }
                    pid = pid.wrapping_add(1).max(1);
                    ok = s
                        .write_all(&encode_publish(
                            &topic,
                            event_json(&e).as_bytes(),
                            c.qos,
                            c.retain,
                            pid,
                        ))
                        .is_ok();
                    if ok {
                        sent.fetch_add(1, Ordering::Relaxed);
                        last_out = Instant::now();
                    }
                }
                Err(crossbeam_channel::RecvTimeoutError::Disconnected) => return,
                Err(_) => {}
            }
            if last_out.elapsed() > Duration::from_secs(30) {
                ok = s.write_all(&frame(PINGREQ, 0, &[])).is_ok();
                last_out = Instant::now();
            }
            // drain what the broker sends (PUBACK, PINGRESP); a close ends it
            let mut b = [0u8; 512];
            match s.read(&mut b) {
                Ok(0) => ok = false,
                Ok(n) => {
                    buf.extend_from_slice(&b[..n]);
                    while let Ok(Some((_, n))) = parse_packet(&buf) {
                        buf.drain(..n);
                    }
                    if buf.len() > 1 << 16 {
                        buf.clear();
                    }
                }
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) => {}
                Err(_) => ok = false,
            }
        }
        if quit.load(Ordering::Relaxed) {
            let _ = s.write_all(&frame(DISCONNECT, 0, &[]));
            return;
        }
        set(format!("lost {broker}; retry in 30 s"));
    }
}
