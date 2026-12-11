// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The 5 bytes of a command.
pub fn command_bytes(cmd: u8, value: u32) -> [u8; 5] {
    let v = value.to_be_bytes();
    [cmd, v[0], v[1], v[2], v[3]]
}

impl Greeting {
    /// Parses the 12-byte greeting. The magic must be 4 printable ASCII letters or digits.
    pub fn parse(b: &[u8]) -> Option<Greeting> {
        let b: &[u8; 12] = b.get(..12)?.try_into().ok()?;
        if !b[..4].iter().all(u8::is_ascii_alphanumeric) {
            return None;
        }
        Some(Greeting {
            magic: String::from_utf8_lossy(&b[..4]).into_owned(),
            tuner: u32::from_be_bytes([b[4], b[5], b[6], b[7]]),
            gain_count: u32::from_be_bytes([b[8], b[9], b[10], b[11]]),
        })
    }

    pub fn tuner_name(&self) -> &'static str {
        match self.tuner {
            1 => "E4000",
            2 => "FC0012",
            3 => "FC0013",
            4 => "FC2580",
            5 => "R820T",
            6 => "R828D",
            _ => "unknown tuner",
        }
    }
}

impl Default for RtlTcpConfig {
    fn default() -> Self {
        RtlTcpConfig {
            sample_rate: 2_400_000,
            center: 100e6,
            gain: None,
            ppm: 0,
            buffer_samples: 1 << 21,
            connect_timeout: Duration::from_secs(5),
            stall_timeout: Duration::from_secs(5),
            max_backoff: Duration::from_secs(5),
        }
    }
}

impl Settings {
    pub(super) fn commands(&self) -> Vec<[u8; 5]> {
        let mut c = vec![
            command_bytes(cmd::SAMPLE_RATE, self.rate),
            command_bytes(cmd::FREQ, self.freq),
            command_bytes(cmd::PPM, self.ppm as u32),
            command_bytes(cmd::GAIN_MODE, u32::from(self.gain.is_some())),
        ];
        if let Some(g) = self.gain {
            c.push(command_bytes(cmd::GAIN, g));
        }
        c.push(command_bytes(cmd::AGC, u32::from(self.agc)));
        if self.bias_tee {
            c.push(command_bytes(cmd::BIAS_TEE, 1));
        }
        if let Some(d) = self.direct {
            c.push(command_bytes(cmd::DIRECT_SAMPLING, d));
        }
        if self.offset_tuning {
            c.push(command_bytes(cmd::OFFSET_TUNING, 1));
        }
        c
    }
}

impl Shared {
    fn set_down(&self, why: String) {
        log::warn!("rtl_tcp {}: {why}", self.addr);
        *lock(&self.link) = Link::Down(why);
        *lock(&self.ctrl) = None;
    }

    fn send_raw(&self, bytes: &[u8]) -> std::result::Result<(), String> {
        let mut g = lock(&self.ctrl);
        match g.as_mut() {
            Some(s) => s
                .write_all(bytes)
                .map_err(|e| format!("sending a command failed: {e}")),
            None => Err(match &*lock(&self.link) {
                Link::Down(w) => format!("not connected ({w})"),
                Link::Connected(_) => "not connected".into(),
            }),
        }
    }

    /// Sends a command; one more try after a short wait if it fails.
    fn send(&self, bytes: &[u8]) -> Result<()> {
        match self.send_raw(bytes) {
            Ok(()) => Ok(()),
            Err(first) => {
                log::debug!("rtl_tcp {}: {first}, trying once more", self.addr);
                std::thread::sleep(Duration::from_millis(100));
                self.send_raw(bytes)
                    .map_err(|e| Error::Device(format!("rtl_tcp {}: {e}", self.addr)))
            }
        }
    }

    /// Sends every setting (after a connect).
    fn replay(&self) -> std::result::Result<(), String> {
        let s = *lock(&self.settings);
        let bytes: Vec<u8> = s.commands().concat();
        self.send_raw(&bytes)
    }

    fn sleep_unless_stopped(&self, d: Duration) {
        let until = Instant::now() + d;
        while !self.stop.load(Ordering::Relaxed) {
            let now = Instant::now();
            if now >= until {
                break;
            }
            std::thread::sleep((until - now).min(Duration::from_millis(50)));
        }
    }
}

fn resolve(addr: &str) -> std::result::Result<Vec<SocketAddr>, String> {
    let v: Vec<SocketAddr> = addr
        .to_socket_addrs()
        .map_err(|e| format!("cannot resolve {addr}: {e}"))?
        .collect();
    if v.is_empty() {
        return Err(format!("cannot resolve {addr}"));
    }
    Ok(v)
}

/// Connects and reads the greeting.
fn connect_once(
    addr: &str,
    timeout: Duration,
) -> std::result::Result<(TcpStream, Greeting), String> {
    let mut last = String::from("no address");
    for sa in resolve(addr)? {
        match TcpStream::connect_timeout(&sa, timeout) {
            Ok(mut s) => {
                let _ = s.set_nodelay(true);
                s.set_read_timeout(Some(timeout))
                    .map_err(|e| e.to_string())?;
                let mut hdr = [0u8; 12];
                s.read_exact(&mut hdr).map_err(|e| {
                    format!(
                        "connected but no greeting came (another client may have the server): {e}"
                    )
                })?;
                let g = Greeting::parse(&hdr)
                    .ok_or_else(|| "the server did not greet like rtl_tcp".to_string())?;
                return Ok((s, g));
            }
            Err(e) => last = format!("cannot connect to {sa}: {e}"),
        }
    }
    Err(last)
}

/// Reads samples until the connection fails or `stop` is set. Returns why it ended.
fn stream_loop(sh: &Shared, mut s: TcpStream) -> String {
    if let Err(e) = s.set_read_timeout(Some(Duration::from_millis(100))) {
        return format!("socket error: {e}");
    }
    let mut buf = vec![0u8; 1 << 18];
    let mut conv = Cu8Converter::default();
    let mut last_data = Instant::now();
    while !sh.stop.load(Ordering::Relaxed) {
        match s.read(&mut buf) {
            Ok(0) => return "the server closed the connection".into(),
            Ok(n) => {
                last_data = Instant::now();
                sh.queue.push(conv.convert(&buf[..n]));
            }
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                if last_data.elapsed() > sh.cfg.stall_timeout {
                    return format!("no samples for {:.1} s", sh.cfg.stall_timeout.as_secs_f32());
                }
            }
            Err(e) => return format!("connection lost: {e}"),
        }
    }
    "stopped".into()
}

fn run(sh: Arc<Shared>, mut first: Option<TcpStream>) {
    let min_backoff = Duration::from_millis(250);
    let mut backoff = min_backoff;
    while !sh.stop.load(Ordering::Relaxed) {
        let stream = match first.take() {
            Some(s) => Some(s),
            None => match connect_once(&sh.addr, sh.cfg.connect_timeout) {
                Ok((s, g)) => match s.try_clone() {
                    Ok(c) => {
                        log::info!(
                            "rtl_tcp {}: reconnected ({}, {})",
                            sh.addr,
                            g.magic,
                            g.tuner_name()
                        );
                        *lock(&sh.ctrl) = Some(c);
                        *lock(&sh.link) = Link::Connected(g);
                        match sh.replay() {
                            Ok(()) => Some(s),
                            Err(e) => {
                                sh.set_down(e);
                                None
                            }
                        }
                    }
                    Err(e) => {
                        sh.set_down(format!("socket error: {e}"));
                        None
                    }
                },
                Err(e) => {
                    sh.set_down(e);
                    None
                }
            },
        };
        if let Some(s) = stream {
            backoff = min_backoff;
            let why = stream_loop(&sh, s);
            if sh.stop.load(Ordering::Relaxed) {
                break;
            }
            sh.set_down(why);
        }
        sh.sleep_unless_stopped(backoff);
        backoff = (backoff * 2).min(sh.cfg.max_backoff.max(min_backoff));
    }
}

impl RtlTcpSource {
    /// Connects to `host:port` with the default settings (2.4 Msps, 100 MHz, automatic gain).
    pub fn connect(host: &str, port: u16) -> Result<Self> {
        Self::connect_with(host, port, RtlTcpConfig::default())
    }

    /// Connects, sends the settings and starts the network thread. Fails if
    /// the first connection fails; later drops are handled by reconnecting.
    pub fn connect_with(host: &str, port: u16, cfg: RtlTcpConfig) -> Result<Self> {
        let addr = if host.contains(':') && !host.starts_with('[') {
            format!("[{host}]:{port}")
        } else {
            format!("{host}:{port}")
        };
        let (stream, greeting) = connect_once(&addr, cfg.connect_timeout)
            .map_err(|e| Error::Device(format!("rtl_tcp {addr}: {e}")))?;
        log::info!(
            "rtl_tcp {addr}: connected ({}, {}, {} gains)",
            greeting.magic,
            greeting.tuner_name(),
            greeting.gain_count
        );
        let settings = Settings {
            rate: cfg.sample_rate,
            freq: freq_u32(cfg.center),
            gain: cfg.gain.map(gain_tenths),
            ppm: cfg.ppm,
            agc: false,
            bias_tee: false,
            direct: None,
            offset_tuning: false,
        };
        let ctrl = stream.try_clone()?;
        let shared = Arc::new(Shared {
            addr,
            queue: SampleQueue::new(cfg.buffer_samples),
            cfg,
            link: Mutex::new(Link::Connected(greeting)),
            ctrl: Mutex::new(Some(ctrl)),
            settings: Mutex::new(settings),
            stop: AtomicBool::new(false),
        });
        shared
            .replay()
            .map_err(|e| Error::Device(format!("rtl_tcp {}: {e}", shared.addr)))?;
        let sh = Arc::clone(&shared);
        let thread = std::thread::Builder::new()
            .name("rtl_tcp".into())
            .spawn(move || run(sh, Some(stream)))?;
        Ok(RtlTcpSource {
            shared,
            thread: Some(thread),
        })
    }

    /// Samples dropped because `read` did not keep up.
    pub fn dropped_samples(&self) -> u64 {
        self.shared.queue.dropped()
    }

    pub fn is_connected(&self) -> bool {
        matches!(*lock(&self.shared.link), Link::Connected(_))
    }

    /// The greeting of the current connection.
    pub fn greeting(&self) -> Option<Greeting> {
        match &*lock(&self.shared.link) {
            Link::Connected(g) => Some(g.clone()),
            Link::Down(_) => None,
        }
    }

    /// Samples waiting in the queue.
    pub fn buffered(&self) -> usize {
        self.shared.queue.len()
    }

    fn update(&self, f: impl FnOnce(&mut Settings), bytes: &[u8]) -> Result<()> {
        f(&mut lock(&self.shared.settings));
        self.shared.send(bytes)
    }

    /// Asks for a new sample rate. Returns the rate asked for. The queue is
    /// emptied, so `read` gives no samples of the old rate.
    pub fn set_sample_rate(&mut self, rate: f64) -> Result<f64> {
        if !(rate.is_finite() && rate >= 1.0 && rate <= f64::from(u32::MAX)) {
            return Err(Error::Device(format!("rtl_tcp: bad sample rate {rate}")));
        }
        let r = rate.round() as u32;
        self.update(|s| s.rate = r, &command_bytes(cmd::SAMPLE_RATE, r))?;
        self.shared.queue.clear();
        Ok(f64::from(r))
    }

    pub fn set_ppm(&mut self, ppm: i32) -> Result<()> {
        self.update(|s| s.ppm = ppm, &command_bytes(cmd::PPM, ppm as u32))
    }

    /// The RTL2832's own digital AGC (RustyAirSDR runs its own; off by default).
    pub fn set_rtl_agc(&mut self, on: bool) -> Result<()> {
        self.update(|s| s.agc = on, &command_bytes(cmd::AGC, u32::from(on)))
    }

    /// Antenna power (RTL-SDR Blog servers; others ignore it).
    pub fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        self.update(
            |s| s.bias_tee = on,
            &command_bytes(cmd::BIAS_TEE, u32::from(on)),
        )
    }
}

pub(super) fn freq_u32(f: Hz) -> u32 {
    if f.is_finite() {
        f.round().clamp(0.0, f64::from(u32::MAX)) as u32
    } else {
        0
    }
}

pub(super) fn gain_tenths(db: f32) -> u32 {
    if db.is_finite() {
        (db * 10.0).round().clamp(0.0, 1000.0) as u32
    } else {
        0
    }
}

impl Source for RtlTcpSource {
    fn sample_rate(&self) -> f64 {
        f64::from(lock(&self.shared.settings).rate)
    }

    fn center_frequency(&self) -> Hz {
        f64::from(lock(&self.shared.settings).freq)
    }

    /// The protocol takes the frequency as u32 Hz: it is cut to 0 .. 4.29 GHz.
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let hz = freq_u32(f);
        self.update(|s| s.freq = hz, &command_bytes(cmd::FREQ, hz))?;
        Ok(f64::from(hz))
    }

    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        match db {
            None => self.update(|s| s.gain = None, &command_bytes(cmd::GAIN_MODE, 0)),
            Some(db) => {
                let t = gain_tenths(db);
                let mut b = command_bytes(cmd::GAIN_MODE, 1).to_vec();
                b.extend_from_slice(&command_bytes(cmd::GAIN, t));
                self.update(|s| s.gain = Some(t), &b)
            }
        }
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let n = self.shared.queue.pop_into(out);
        if n == 0
            && let Link::Down(why) = &*lock(&self.shared.link)
        {
            return Err(Error::Device(format!(
                "rtl_tcp {}: {why}; reconnecting",
                self.shared.addr
            )));
        }
        Ok(n)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn controls(&self) -> rusty_air_sdr_core::SourceControls {
        rusty_air_sdr_core::SourceControls {
            bias_tee: true,
            ppm: true,
            rtl: true,
            offset_tuning: true,
            amp: false,
        }
    }

    fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        RtlTcpSource::set_bias_tee(self, on)
    }

    /// RTL AGC, direct sampling (Auto leaves the server's choice; the others
    /// are sent as they are) and offset tuning.
    fn apply_radio_settings(&mut self, r: &rusty_air_sdr_core::RadioSettings) -> Result<()> {
        use rusty_air_sdr_core::DirectSampling as Ds;
        let direct = match r.direct_sampling {
            Ds::Auto => None,
            Ds::Off => Some(0),
            Ds::I => Some(1),
            Ds::Q => Some(2),
        };
        let old = *lock(&self.shared.settings);
        if old.agc != r.rtl_agc {
            self.set_rtl_agc(r.rtl_agc)?;
        }
        if old.direct != direct {
            let d = direct.unwrap_or(0);
            self.update(
                |s| s.direct = direct,
                &command_bytes(cmd::DIRECT_SAMPLING, d),
            )?;
        }
        if old.offset_tuning != r.offset_tuning {
            let on = r.offset_tuning;
            self.update(
                |s| s.offset_tuning = on,
                &command_bytes(cmd::OFFSET_TUNING, u32::from(on)),
            )?;
        }
        Ok(())
    }

    fn sample_rates(&self) -> Vec<f64> {
        crate::rtlusb::RTL_RATES.to_vec()
    }

    fn set_ppm(&mut self, ppm: f64) -> Result<()> {
        let p = if ppm.is_finite() {
            ppm.round().clamp(-1000.0, 1000.0) as i32
        } else {
            0
        };
        RtlTcpSource::set_ppm(self, p)
    }

    fn describe(&self) -> String {
        match &*lock(&self.shared.link) {
            Link::Connected(g) => format!(
                "rtl_tcp {} ({}, {})",
                self.shared.addr,
                g.magic,
                g.tuner_name()
            ),
            Link::Down(w) => format!("rtl_tcp {} (disconnected: {w})", self.shared.addr),
        }
    }
}

impl Drop for RtlTcpSource {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(s) = lock(&self.shared.ctrl).as_ref() {
            if lock(&self.shared.settings).bias_tee {
                let mut w = s;
                let _ = w.write_all(&command_bytes(cmd::BIAS_TEE, 0)); // antenna power off
            }
            let _ = s.shutdown(Shutdown::Both);
        }
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}
