// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The places a transmission can go that are not a radio (ports of `tx_iqfile.cpp`, `tx_netsink.cpp` and the
//! packet of `tx_iqstream.cpp`): a dummy load (nothing goes out), an IQ file, and an IQ stream on the network.
//! Radios come from `onair_sdr::open_sink`. All of these are an `onair_core::Sink`.

use onair_core::{Complex32, Error, Hz, Result, Sink};
use onair_source::{IqFormat, IqWriter, write_sigmf_meta};
use std::fs::File;
use std::io::{BufWriter, Seek, SeekFrom, Write};
use std::net::{SocketAddr, TcpListener, TcpStream, ToSocketAddrs, UdpSocket};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

/// Writes at the pace of a sample rate (nothing in a file or a socket does it).
#[derive(Debug, Clone)]
pub struct Pacer {
    rate: f64,
    next: Option<Instant>,
}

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

/// Counters that the panel reads while the session owns the sink.
#[derive(Debug, Default)]
pub struct SinkCounters {
    pub samples: AtomicU64,
    pub bytes: AtomicU64,
    pub clients: AtomicU64,
    pub dropped: AtomicU64,
}

// ---- dummy load ---------------------------------------------------------------------------------------------------

/// Takes the samples and sends them nowhere: the dry run. Paced at the rate when `paced`.
pub struct DummyLoad {
    rate: f64,
    center: Hz,
    pacer: Option<Pacer>,
    pub counters: Arc<SinkCounters>,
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

// ---- IQ file ------------------------------------------------------------------------------------------------------

/// The formats of the IQ file sink.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum FileFormat {
    SigmfCf32,
    SigmfCi16,
    SigmfCi8,
    RawCf32,
    /// Two-channel 16-bit WAV (I left, Q right), with the centre in an `auxi` chunk.
    WavIq16,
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

    fn is_sigmf(self) -> bool {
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

/// `onair_tx_<mode>_<MHz>MHz_<rate>sps_<unix seconds>`, without an extension.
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
        "onair_tx_{mode}_{:.3}MHz_{:.0}sps_{t}",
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

/// Writes the transmission into an IQ file. No radio is opened.
pub struct IqFileSink {
    path: PathBuf,
    format: FileFormat,
    rate: f64,
    center: Hz,
    description: String,
    writer: Option<IqWriter<BufWriter<File>>>,
    pacer: Option<Pacer>,
    data_bytes: u64,
    pub counters: Arc<SinkCounters>,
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
    onair_source::wav::header(IqFormat::CI16, rate.round() as u32, samples, c)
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

// ---- network ------------------------------------------------------------------------------------------------------

/// IQ pairs in one packet: 8036 bytes, one UDP datagram that stays under a loopback's size limit.
pub const NET_PAIRS_PER_PACKET: usize = 1000;
/// The default port of the IQ stream.
pub const NET_PORT: u16 = 7355;

/// One OnAir IQ-stream packet (`docs/IQ-STREAM.md`): a 36-byte header and `x` as cf32, appended to `out`.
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

/// UDP: send datagrams to an address. TCP: serve on an address; each receiver that connects gets the packets.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum NetMode {
    Udp,
    Tcp,
}

struct TcpClient {
    s: TcpStream,
    out: Vec<u8>,
}

/// The transmission as OnAir IQ-stream packets over UDP or TCP. A receiver of OnAir with the "IQ stream" source
/// tunes and decodes it as if it were a radio. Paced at the rate. Loopback (127.0.0.1) by default.
pub struct NetSink {
    rate: f64,
    center: Hz,
    udp: Option<(UdpSocket, SocketAddr)>,
    tcp: Option<(TcpListener, Vec<TcpClient>)>,
    seq: u32,
    pkt: Vec<u8>,
    pacer: Pacer,
    max_pending: usize,
    pub counters: Arc<SinkCounters>,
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

    fn serve(&mut self) {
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

#[cfg(test)]
mod tests {
    use super::*;
    use onair_core::Source;
    use std::io::Read;

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("onair-tx-test-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d.join(name)
    }

    fn ramp(n: usize) -> Vec<Complex32> {
        (0..n)
            .map(|i| Complex32::new((i as f32 / n as f32) - 0.5, 0.25))
            .collect()
    }

    #[test]
    fn paths() {
        let d = std::env::temp_dir();
        let p = file_path(&d, "x", FileFormat::SigmfCf32);
        assert_eq!(p, d.join("x.sigmf-data"));
        assert_eq!(
            file_path(Path::new("/a/b.sigmf-meta"), "x", FileFormat::SigmfCi16),
            PathBuf::from("/a/b.sigmf-data")
        );
        assert_eq!(
            file_path(Path::new("/a/b.wav"), "x", FileFormat::WavIq16),
            PathBuf::from("/a/b.wav")
        );
        assert_eq!(
            file_path(Path::new("/a/b"), "x", FileFormat::RawCf32),
            PathBuf::from("/a/b.cf32")
        );
        assert!(
            file_base_name("p/q", 145.5e6, 48e3).starts_with("onair_tx_p_q_145.500MHz_48000sps_")
        );
    }

    #[test]
    fn each_file_format_reads_back() {
        let x = ramp(5000);
        for f in FileFormat::ALL {
            let p = tmp(&format!("fmt{}{}", f as u8, f.extension()));
            let mut s = IqFileSink::create(&p, f, 250_000.0, 145.5e6, "test", false).unwrap();
            assert_eq!(s.write(&x).unwrap(), 5000);
            s.finish().unwrap();
            let opts = onair_source::FileOptions {
                rate: Some(250_000.0),
                ..Default::default()
            };
            let mut src = onair_source::IqFileSource::open(&p, &opts).unwrap();
            assert_eq!(src.sample_rate(), 250_000.0, "{f:?}");
            if f != FileFormat::RawCf32 {
                assert_eq!(src.center_frequency(), 145.5e6, "{f:?}");
            }
            let mut back = vec![Complex32::default(); 6000];
            let mut got = 0;
            while got < 6000 {
                match src.read(&mut back[got..]) {
                    Ok(0) | Err(_) => break,
                    Ok(n) => got += n,
                }
            }
            assert_eq!(got, 5000, "{f:?}");
            let tol = if f == FileFormat::SigmfCi8 {
                0.01
            } else {
                1e-4
            };
            for (a, b) in x.iter().zip(&back) {
                assert!((a - b).norm() < tol, "{f:?} {a} {b}");
            }
            if f.is_sigmf() {
                let m = std::fs::read_to_string(s.meta_path().unwrap()).unwrap();
                assert!(m.contains("core:sample_rate") && m.contains("145500000"));
            }
        }
    }

    #[test]
    fn bad_file_settings() {
        assert!(
            IqFileSink::create(Path::new(""), FileFormat::RawCf32, 1e3, 0.0, "", false).is_err()
        );
        assert!(
            IqFileSink::create(
                &tmp("r.cf32"),
                FileFormat::RawCf32,
                f64::NAN,
                0.0,
                "",
                false
            )
            .is_err()
        );
    }

    #[test]
    fn packet_header() {
        let mut v = Vec::new();
        iq_packet(&ramp(3), 7, 2e6, 5.8e9, &mut v);
        assert_eq!(v.len(), 36 + 24);
        assert_eq!(
            parse_iq_packet_header(&v),
            Some((60, 7, 2_000_000, 5_800_000_000))
        );
        assert_eq!(&v[32..36], &32u32.to_le_bytes());
        assert_eq!(f32::from_le_bytes([v[36], v[37], v[38], v[39]]), -0.5);
    }

    #[test]
    fn udp_loopback() {
        let rx = UdpSocket::bind("127.0.0.1:0").unwrap();
        rx.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let addr = rx.local_addr().unwrap().to_string();
        let mut s = NetSink::open(NetMode::Udp, &addr, 1e6, 100e6).unwrap();
        s.write(&ramp(2500)).unwrap();
        let mut buf = vec![0u8; 9000];
        let mut seqs = Vec::new();
        let mut pairs = 0;
        for _ in 0..3 {
            let n = rx.recv(&mut buf).unwrap();
            let (size, seq, rate, c) = parse_iq_packet_header(&buf[..n]).unwrap();
            assert_eq!((size as usize, rate, c), (n, 1_000_000, 100_000_000));
            seqs.push(seq);
            pairs += (n - 36) / 8;
        }
        assert_eq!(seqs, vec![0, 1, 2]);
        assert_eq!(pairs, 2500);
    }

    #[test]
    fn tcp_loopback() {
        let mut s = NetSink::open(NetMode::Tcp, "127.0.0.1:0", 1e6, 100e6).unwrap();
        let a = s.local_addr().unwrap();
        let mut c = TcpStream::connect(a).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        // the client is taken at the next write
        s.write(&ramp(10)).unwrap();
        s.write(&ramp(20)).unwrap();
        s.finish().unwrap();
        let mut h = [0u8; 36];
        c.read_exact(&mut h).unwrap();
        let (size, _, rate, _) = parse_iq_packet_header(&h).unwrap();
        assert_eq!(rate, 1_000_000);
        assert!(size == 36 + 80 || size == 36 + 160);
        assert_eq!(s.counters.samples.load(Ordering::Relaxed), 30);
    }

    #[test]
    fn dummy_load_paces() {
        let mut d = DummyLoad::new(100_000.0, true);
        let t = Instant::now();
        for _ in 0..10 {
            d.write(&ramp(2000)).unwrap();
        }
        let e = t.elapsed().as_secs_f64();
        assert!(e > 0.15 && e < 1.0, "{e}");
        assert_eq!(d.counters.samples.load(Ordering::Relaxed), 20_000);
    }
}
