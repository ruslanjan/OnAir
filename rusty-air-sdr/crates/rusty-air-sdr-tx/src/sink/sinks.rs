// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Pacer {
    pub fn new(rate: f64) -> Pacer {
        Pacer {
            rate: if rate.is_finite() && rate > 0.0 {
                rate
            } else {
                1e6
            },
            next: None,
        }
    }

    /// Wait until `n` more samples are due. No catching up after a stall of more than 200 ms.
    pub fn wait(&mut self, n: usize) {
        let now = Instant::now();
        let mut next = self.next.unwrap_or(now);
        if next + Duration::from_millis(200) < now {
            next = now;
        }
        next += Duration::from_secs_f64(n as f64 / self.rate);
        self.next = Some(next);
        if next > now {
            std::thread::sleep(next - now);
        }
    }
}

impl DummyLoad {
    pub fn new(rate: f64, paced: bool) -> DummyLoad {
        DummyLoad {
            rate,
            center: 0.0,
            pacer: paced.then(|| Pacer::new(rate)),
            counters: Arc::default(),
        }
    }
}

impl Sink for DummyLoad {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        self.center = f;
        Ok(f)
    }
    fn set_gain(&mut self, _db: f32) -> Result<()> {
        Ok(())
    }
    fn write(&mut self, iq: &[Complex32]) -> Result<usize> {
        if let Some(p) = &mut self.pacer {
            p.wait(iq.len());
        }
        self.counters
            .samples
            .fetch_add(iq.len() as u64, Ordering::Relaxed);
        Ok(iq.len())
    }
    fn finish(&mut self) -> Result<()> {
        Ok(())
    }
    fn describe(&self) -> String {
        "dummy load (no RF)".into()
    }
}

impl FileFormat {
    pub const ALL: [FileFormat; 5] = [
        FileFormat::SigmfCf32,
        FileFormat::SigmfCi16,
        FileFormat::SigmfCi8,
        FileFormat::RawCf32,
        FileFormat::WavIq16,
    ];

    pub fn name(self) -> &'static str {
        match self {
            FileFormat::SigmfCf32 => "SigMF cf32 (float)",
            FileFormat::SigmfCi16 => "SigMF ci16 (16-bit)",
            FileFormat::SigmfCi8 => "SigMF ci8 (8-bit)",
            FileFormat::RawCf32 => "Raw .cf32",
            FileFormat::WavIq16 => "WAV, 2 channels (I and Q)",
        }
    }

    fn iq(self) -> IqFormat {
        match self {
            FileFormat::SigmfCf32 | FileFormat::RawCf32 => IqFormat::CF32,
            FileFormat::SigmfCi16 | FileFormat::WavIq16 => IqFormat::CI16,
            FileFormat::SigmfCi8 => IqFormat::Cs8,
        }
    }

    pub(super) fn is_sigmf(self) -> bool {
        matches!(
            self,
            FileFormat::SigmfCf32 | FileFormat::SigmfCi16 | FileFormat::SigmfCi8
        )
    }

    pub fn extension(self) -> &'static str {
        match self {
            FileFormat::RawCf32 => ".cf32",
            FileFormat::WavIq16 => ".wav",
            _ => ".sigmf-data",
        }
    }
}

/// `rusty_air_sdr_tx_<mode>_<MHz>MHz_<rate>sps_<unix seconds>`, without an extension.
pub fn file_base_name(mode: &str, center_hz: f64, rate: f64) -> String {
    let t = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    let mode: String = mode
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
        .collect();
    format!(
        "rusty_air_sdr_tx_{mode}_{:.3}MHz_{:.0}sps_{t}",
        center_hz / 1e6,
        rate
    )
}

/// The data file path: a folder gets `base` added; the format's extension is added when the path has none
/// (`.sigmf-meta` and `.sigmf` become `.sigmf-data`).
pub fn file_path(folder_or_file: &Path, base: &str, f: FileFormat) -> PathBuf {
    let mut p = if folder_or_file.as_os_str().is_empty() {
        PathBuf::from(base)
    } else if folder_or_file.is_dir() {
        folder_or_file.join(base)
    } else {
        folder_or_file.to_path_buf()
    };
    let s = p.to_string_lossy().into_owned();
    if !s.ends_with(f.extension()) {
        let stem = s
            .strip_suffix(".sigmf-meta")
            .or_else(|| s.strip_suffix(".sigmf"))
            .filter(|_| f.is_sigmf())
            .unwrap_or(&s);
        p = PathBuf::from(format!("{stem}{}", f.extension()));
    }
    p
}

impl IqFileSink {
    /// Creates the file (and its folder). `paced`: write at the signal's own speed.
    pub fn create(
        path: &Path,
        format: FileFormat,
        rate: f64,
        center: Hz,
        description: &str,
        paced: bool,
    ) -> Result<IqFileSink> {
        if !(rate.is_finite() && rate > 0.0) {
            return Err(Error::Format("the IQ file needs a sample rate".into()));
        }
        if path.as_os_str().is_empty() {
            return Err(Error::Format(
                "no file name was chosen for the IQ file".into(),
            ));
        }
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?;
        }
        let mut writer = IqWriter::create(path, format.iq())?;
        let data_bytes = 0;
        if format == FileFormat::WavIq16 {
            let h = wav_header(rate, 0, center)?;
            // the header goes in front of the samples; it is written again with the length at the end
            writer = {
                let mut f = writer.finish()?;
                f.write_all(&h)?;
                IqWriter::new(f, format.iq())
            };
        }
        let s = IqFileSink {
            path: path.to_path_buf(),
            format,
            rate,
            center,
            description: description.to_owned(),
            writer: Some(writer),
            pacer: paced.then(|| Pacer::new(rate)),
            data_bytes,
            counters: Arc::default(),
        };
        s.write_meta()?;
        Ok(s)
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// The `.sigmf-meta` path next to the data file (SigMF formats).
    pub fn meta_path(&self) -> Option<PathBuf> {
        if !self.format.is_sigmf() {
            return None;
        }
        let s = self.path.to_string_lossy();
        let stem = s.strip_suffix(".sigmf-data").unwrap_or(&s);
        Some(PathBuf::from(format!("{stem}.sigmf-meta")))
    }

    fn write_meta(&self) -> Result<()> {
        if let Some(m) = self.meta_path() {
            let c = (self.center > 0.0 && self.center.is_finite()).then_some(self.center);
            write_sigmf_meta(m, self.format.iq(), self.rate, c, Some(&self.description))?;
        }
        Ok(())
    }

    pub fn samples_written(&self) -> u64 {
        self.counters.samples.load(Ordering::Relaxed)
    }
}

fn wav_header(rate: f64, samples: u64, center: Hz) -> Result<Vec<u8>> {
    let c = (center > 0.0 && center < u32::MAX as f64).then_some(center.round() as u32);
    rusty_air_sdr_source::wav::header(IqFormat::CI16, rate.round() as u32, samples, c)
}

impl Sink for IqFileSink {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        // a file has one centre: the one it started with is kept
        let _ = f;
        Ok(self.center)
    }
    fn set_gain(&mut self, _db: f32) -> Result<()> {
        Ok(())
    }
    fn write(&mut self, iq: &[Complex32]) -> Result<usize> {
        let bps = self.format.iq().bytes_per_sample() as u64;
        if self.format == FileFormat::WavIq16
            && self.data_bytes + iq.len() as u64 * bps > 0xFFFF_FFFF - 200
        {
            return Err(Error::Unsupported(
                "a WAV file cannot be larger than 4 GB: choose SigMF or raw for a longer transmission".into(),
            ));
        }
        let w = self
            .writer
            .as_mut()
            .ok_or_else(|| Error::Device("the IQ file is closed".into()))?;
        w.write(iq)?;
        self.data_bytes += iq.len() as u64 * bps;
        self.counters
            .samples
            .fetch_add(iq.len() as u64, Ordering::Relaxed);
        self.counters
            .bytes
            .store(self.data_bytes, Ordering::Relaxed);
        if let Some(p) = &mut self.pacer {
            p.wait(iq.len());
        }
        Ok(iq.len())
    }
    fn finish(&mut self) -> Result<()> {
        let Some(w) = self.writer.take() else {
            return Ok(());
        };
        let mut f = w
            .finish()?
            .into_inner()
            .map_err(|e| Error::Io(e.into_error()))?;
        if self.format == FileFormat::WavIq16 {
            let h = wav_header(self.rate, self.data_bytes / 4, self.center)?;
            f.seek(SeekFrom::Start(0))?;
            f.write_all(&h)?;
        }
        f.flush()?;
        self.write_meta()
    }
    fn describe(&self) -> String {
        format!("IQ file {} ({})", self.path.display(), self.format.name())
    }
}

impl Drop for IqFileSink {
    fn drop(&mut self) {
        let _ = self.finish();
    }
}

/// One RustyAirSDR IQ-stream packet (`docs/IQ-STREAM.md`): a 36-byte header and `x` as cf32, appended to `out`.
pub fn iq_packet(x: &[Complex32], seq: u32, rate: f64, center: Hz, out: &mut Vec<u8>) {
    let c = if center.is_finite() && center > 0.0 {
        center.round() as u64
    } else {
        0
    };
    let r = if rate.is_finite() && rate > 0.0 {
        rate.round().min(u32::MAX as f64) as u32
    } else {
        0
    };
    let ns = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0);
    out.extend_from_slice(&((36 + x.len() * 8) as u32).to_le_bytes());
    out.extend_from_slice(&seq.to_le_bytes());
    out.extend_from_slice(&r.to_le_bytes());
    out.extend_from_slice(&r.to_le_bytes());
    out.extend_from_slice(&((c & 0xFFFF_FFFF) as u32).to_le_bytes());
    out.extend_from_slice(&ns.to_le_bytes());
    out.extend_from_slice(&((((c >> 32) & 0xFFFF) << 16) as u32).to_le_bytes());
    out.extend_from_slice(&32u32.to_le_bytes());
    for v in x {
        let (re, im) = if v.re.is_finite() && v.im.is_finite() {
            (v.re, v.im)
        } else {
            (0.0, 0.0)
        };
        out.extend_from_slice(&re.to_le_bytes());
        out.extend_from_slice(&im.to_le_bytes());
    }
}

/// The header of an IQ-stream packet: (size, seq, rate, centre Hz).
pub fn parse_iq_packet_header(b: &[u8]) -> Option<(u32, u32, u32, u64)> {
    if b.len() < 36 {
        return None;
    }
    let u = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
    let center = u64::from(u(16)) | (u64::from(u(28) >> 16) << 32);
    Some((u(0), u(4), u(8), center))
}

impl NetSink {
    /// `addr` is "host:port".
    pub fn open(mode: NetMode, addr: &str, rate: f64, center: Hz) -> Result<NetSink> {
        let sa = addr
            .to_socket_addrs()
            .map_err(|e| Error::Device(format!("the address \"{addr}\" was not found: {e}")))?
            .find(|a| a.is_ipv4())
            .ok_or_else(|| Error::Device(format!("the address \"{addr}\" has no IPv4 address")))?;
        let (udp, tcp) = match mode {
            NetMode::Udp => {
                let s = UdpSocket::bind("0.0.0.0:0")?;
                (Some((s, sa)), None)
            }
            NetMode::Tcp => {
                let l = TcpListener::bind(sa)
                    .map_err(|e| Error::Device(format!("cannot serve on {sa}: {e}")))?;
                l.set_nonblocking(true)?;
                (None, Some((l, Vec::new())))
            }
        };
        Ok(NetSink {
            rate,
            center,
            udp,
            tcp,
            seq: 0,
            pkt: Vec::new(),
            pacer: Pacer::new(rate),
            max_pending: 32 << 20,
            counters: Arc::default(),
        })
    }

    /// The local address (TCP: the address served on, useful with port 0).
    pub fn local_addr(&self) -> Option<SocketAddr> {
        match (&self.udp, &self.tcp) {
            (Some((s, _)), _) => s.local_addr().ok(),
            (_, Some((l, _))) => l.local_addr().ok(),
            _ => None,
        }
    }

    pub(super) fn serve(&mut self) {
        let Some((l, clients)) = &mut self.tcp else {
            return;
        };
        while let Ok((s, _)) = l.accept() {
            if clients.len() < 16 && s.set_nonblocking(true).is_ok() {
                let _ = s.set_nodelay(true);
                clients.push(TcpClient { s, out: Vec::new() });
            }
        }
        let pkt = &self.pkt;
        let max = self.max_pending;
        let dropped = &self.counters.dropped;
        clients.retain_mut(|c| {
            if c.out.len() + pkt.len() <= max {
                c.out.extend_from_slice(pkt);
            } else {
                dropped.fetch_add(1, Ordering::Relaxed); // a client that cannot keep up loses whole blocks
            }
            while !c.out.is_empty() {
                match c.s.write(&c.out) {
                    Ok(0) => return false,
                    Ok(n) => {
                        c.out.drain(..n);
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                    Err(_) => return false,
                }
            }
            true
        });
        self.counters
            .clients
            .store(clients.len() as u64, Ordering::Relaxed);
    }
}

impl Sink for NetSink {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        if f.is_finite() && f >= 0.0 {
            self.center = f; // the next packets carry it
        }
        Ok(self.center)
    }
    fn set_gain(&mut self, _db: f32) -> Result<()> {
        Ok(())
    }
    fn write(&mut self, iq: &[Complex32]) -> Result<usize> {
        self.pkt.clear();
        for chunk in iq.chunks(NET_PAIRS_PER_PACKET) {
            if let Some((s, to)) = &self.udp {
                let mut p = Vec::with_capacity(36 + chunk.len() * 8);
                iq_packet(chunk, self.seq, self.rate, self.center, &mut p);
                let _ = s.send_to(&p, to); // a datagram that is not taken is lost, as on the air
            } else {
                iq_packet(chunk, self.seq, self.rate, self.center, &mut self.pkt);
            }
            self.seq = self.seq.wrapping_add(1);
        }
        self.serve();
        self.counters
            .samples
            .fetch_add(iq.len() as u64, Ordering::Relaxed);
        self.pacer.wait(iq.len());
        Ok(iq.len())
    }
    fn finish(&mut self) -> Result<()> {
        if let Some((_, clients)) = &mut self.tcp {
            // a short last try to hand over what waits
            let until = Instant::now() + Duration::from_millis(200);
            while Instant::now() < until && clients.iter().any(|c| !c.out.is_empty()) {
                for c in clients.iter_mut() {
                    if let Ok(n) = c.s.write(&c.out) {
                        c.out.drain(..n);
                    }
                }
                std::thread::sleep(Duration::from_millis(2));
            }
            clients.clear();
        }
        Ok(())
    }
    fn describe(&self) -> String {
        match (&self.udp, self.local_addr()) {
            (Some((_, to)), _) => format!("network (UDP to {to})"),
            (None, Some(a)) => format!("network (TCP on {a})"),
            _ => "network".into(),
        }
    }
}
