// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The EchoLink client: two UDP ports and a [`Session`] on a worker thread, GSM audio both ways, text chat; and the directory
//! (log-in and station list over TCP). Ported in part from the C++ `core/src/echolink/el_client.cpp`.
//!
//! Network use is off by default ([`ClientConfig::network_enabled`]). The password is never put in a log line, a status text or an
//! error message. Queues are bounded and the drops are counted.

use super::gsm610::{FRAME_BYTES, FRAME_SAMPLES, GsmDecoder, GsmEncoder};
use super::proto::*;
use super::session::{QsoState, Session};
use std::collections::VecDeque;
use std::io::{ErrorKind, Read, Write};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, TcpStream, ToSocketAddrs, UdpSocket};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The settings of the client.
#[derive(Clone, Debug)]
pub struct ClientConfig {
    pub call: String,
    pub name: String,
    pub info: String,
    /// Local UDP audio port (control = audio + 1). 0: the first free pair.
    pub audio_port: u16,
    pub bind: IpAddr,
    pub accept_incoming: bool,
    /// Off by default: no socket is opened until the user turns this on.
    pub network_enabled: bool,
}

impl Default for ClientConfig {
    fn default() -> Self {
        ClientConfig {
            call: String::new(),
            name: String::new(),
            info: String::new(),
            audio_port: DEFAULT_AUDIO_PORT,
            bind: IpAddr::V4(Ipv4Addr::UNSPECIFIED),
            accept_incoming: true,
            network_enabled: false,
        }
    }
}

/// What the client shows.
#[derive(Clone, Debug, Default)]
pub struct ClientStatus {
    pub qso: QsoState,
    pub peer_call: String,
    pub peer_name: String,
    pub peer_info: String,
    pub rx: bool,
    pub tx: bool,
    pub packets_in: u64,
    pub packets_out: u64,
    pub lost: u64,
    /// Received samples dropped because the audio queue was full, and packets dropped by the session.
    pub dropped: u64,
    pub local_audio_port: u16,
}

enum Cmd {
    Connect(SocketAddr),
    Disconnect,
    Chat(String),
    Transmit(bool),
    Audio(Vec<i16>),
    Stop,
}

const MAX_RX_SAMPLES: usize = 8000 * 2;
const MAX_TEXT: usize = 256;

#[derive(Default)]
struct Shared {
    status: ClientStatus,
    rx_pcm: VecDeque<i16>,
    chat: VecDeque<String>,
    log: VecDeque<String>,
}

fn push_bounded<T>(q: &mut VecDeque<T>, v: T) -> bool {
    if q.len() >= MAX_TEXT {
        q.pop_front();
        q.push_back(v);
        false
    } else {
        q.push_back(v);
        true
    }
}

/// The running client. Drop or [`Client::close`] sends BYE and stops the thread.
pub struct Client {
    cmd: SyncSender<Cmd>,
    shared: Arc<Mutex<Shared>>,
    thread: Option<std::thread::JoinHandle<()>>,
    /// Commands not sent because the command queue was full.
    pub cmd_dropped: u64,
}

fn bind_pair(bind: IpAddr, port: u16) -> std::io::Result<(UdpSocket, UdpSocket)> {
    if port != 0 {
        return Ok((
            UdpSocket::bind((bind, port))?,
            UdpSocket::bind((bind, port.wrapping_add(1)))?,
        ));
    }
    let mut last = None;
    for _ in 0..50 {
        let a = UdpSocket::bind((bind, 0))?;
        let p = a.local_addr()?.port();
        if p == u16::MAX {
            continue;
        }
        match UdpSocket::bind((bind, p + 1)) {
            Ok(c) => return Ok((a, c)),
            Err(e) => last = Some(e),
        }
    }
    Err(last.unwrap_or_else(|| std::io::Error::other("no free port pair")))
}

impl Client {
    /// Binds the UDP ports and starts the network thread.
    pub fn open(cfg: ClientConfig) -> Result<Client, String> {
        if !cfg.network_enabled {
            return Err("EchoLink network use is off: turn it on in the EchoLink settings".into());
        }
        if !valid_callsign(&upper_call(&cfg.call)) {
            return Err("enter a valid call sign".into());
        }
        let (audio, ctrl) = bind_pair(cfg.bind, cfg.audio_port)
            .map_err(|e| format!("cannot open the UDP ports: {e}"))?;
        audio.set_nonblocking(true).map_err(|e| e.to_string())?;
        ctrl.set_nonblocking(true).map_err(|e| e.to_string())?;
        let shared = Arc::new(Mutex::new(Shared::default()));
        shared.lock().expect("lock").status.local_audio_port =
            audio.local_addr().map(|a| a.port()).unwrap_or(0);
        let (tx, rx) = sync_channel(64);
        let sh = shared.clone();
        let thread = std::thread::Builder::new()
            .name("echolink".into())
            .spawn(move || run(cfg, audio, ctrl, rx, sh))
            .map_err(|e| e.to_string())?;
        Ok(Client {
            cmd: tx,
            shared,
            thread: Some(thread),
            cmd_dropped: 0,
        })
    }

    fn send(&mut self, c: Cmd) -> bool {
        match self.cmd.try_send(c) {
            Ok(()) => true,
            Err(TrySendError::Full(_)) => {
                self.cmd_dropped += 1;
                false
            }
            Err(TrySendError::Disconnected(_)) => false,
        }
    }

    pub fn connect(&mut self, addr: SocketAddr) -> bool {
        self.send(Cmd::Connect(addr))
    }
    pub fn disconnect(&mut self) -> bool {
        self.send(Cmd::Disconnect)
    }
    pub fn send_chat(&mut self, msg: &str) -> bool {
        self.send(Cmd::Chat(msg.to_string()))
    }
    /// On: what [`Client::push_tx`] gives is sent, 4 frames for each packet. Off: the rest is sent, filled with silence.
    pub fn set_transmit(&mut self, on: bool) -> bool {
        self.send(Cmd::Transmit(on))
    }
    /// Audio to send, 8 kHz.
    pub fn push_tx(&mut self, pcm: &[i16]) -> bool {
        self.send(Cmd::Audio(pcm.to_vec()))
    }
    /// Decoded audio from the peer (8 kHz), at most `n` samples.
    pub fn pull_rx(&self, n: usize) -> Vec<i16> {
        let mut s = self.shared.lock().expect("lock");
        let k = n.min(s.rx_pcm.len());
        s.rx_pcm.drain(..k).collect()
    }
    pub fn status(&self) -> ClientStatus {
        self.shared.lock().expect("lock").status.clone()
    }
    pub fn take_chat(&self) -> Vec<String> {
        self.shared.lock().expect("lock").chat.drain(..).collect()
    }
    pub fn take_log(&self) -> Vec<String> {
        self.shared.lock().expect("lock").log.drain(..).collect()
    }

    /// BYE, then the thread stops and the ports close.
    pub fn close(mut self) {
        self.stop();
    }

    fn stop(&mut self) {
        // a blocking send: Stop must arrive even when the queue is full
        let _ = self.cmd.send(Cmd::Stop);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for Client {
    fn drop(&mut self) {
        self.stop();
    }
}

fn run(
    cfg: ClientConfig,
    audio: UdpSocket,
    ctrl: UdpSocket,
    rx: Receiver<Cmd>,
    sh: Arc<Mutex<Shared>>,
) {
    let t0 = Instant::now();
    let now = || t0.elapsed().as_millis() as i64;
    let mut ses = Session::new(&cfg.call, &cfg.name, &cfg.info);
    ses.accept_incoming = cfg.accept_incoming;
    let mut enc = GsmEncoder::new();
    let mut dec = GsmDecoder::new();
    let mut tx_on = false;
    let mut tx_buf: Vec<i16> = Vec::new();
    let mut buf = [0u8; 2048];
    let mut rx_dropped = 0u64;
    loop {
        let mut busy = false;
        loop {
            match rx.try_recv() {
                Ok(Cmd::Stop) | Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    ses.disconnect();
                    for p in ses.take_out() {
                        let _ = if p.ctrl {
                            ctrl.send_to(&p.data, p.to)
                        } else {
                            audio.send_to(&p.data, p.to)
                        };
                    }
                    return;
                }
                Ok(Cmd::Connect(a)) => {
                    if !ses.connect(a.ip(), a.port(), now()) {
                        sh.lock()
                            .expect("lock")
                            .log
                            .push_back("cannot connect now: already in a QSO".into());
                    }
                }
                Ok(Cmd::Disconnect) => ses.disconnect(),
                Ok(Cmd::Chat(m)) => {
                    if ses.send_chat(&m) {
                        let s = format!("{}>{m}", upper_call(&cfg.call));
                        push_bounded(&mut sh.lock().expect("lock").chat, s);
                    }
                }
                Ok(Cmd::Transmit(on)) => {
                    if !on && !tx_buf.is_empty() {
                        let fill = (FRAME_SAMPLES * FRAMES_PER_PACKET
                            - tx_buf.len() % (FRAME_SAMPLES * FRAMES_PER_PACKET))
                            % (FRAME_SAMPLES * FRAMES_PER_PACKET);
                        tx_buf.extend(std::iter::repeat_n(0, fill));
                    }
                    tx_on = on || !tx_buf.is_empty();
                }
                Ok(Cmd::Audio(pcm)) => {
                    if tx_buf.len() < 8000 * 4 {
                        tx_buf.extend_from_slice(&pcm);
                    }
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => break,
            }
            busy = true;
        }
        // transmit whole packets
        while tx_on && tx_buf.len() >= FRAME_SAMPLES * FRAMES_PER_PACKET {
            let mut frames = [[0u8; FRAME_BYTES]; FRAMES_PER_PACKET];
            for (i, f) in frames.iter_mut().enumerate() {
                let pcm: &[i16; FRAME_SAMPLES] = tx_buf[i * FRAME_SAMPLES..(i + 1) * FRAME_SAMPLES]
                    .try_into()
                    .expect("160");
                *f = enc.encode(pcm);
            }
            tx_buf.drain(..FRAME_SAMPLES * FRAMES_PER_PACKET);
            ses.send_audio(&frames);
        }
        for (sock, is_ctrl) in [(&ctrl, true), (&audio, false)] {
            loop {
                match sock.recv_from(&mut buf) {
                    Ok((n, from)) => {
                        busy = true;
                        if is_ctrl {
                            ses.on_ctrl(from, &buf[..n], now());
                        } else {
                            ses.on_audio(from, &buf[..n], now());
                        }
                    }
                    Err(e)
                        if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::Interrupted) =>
                    {
                        break;
                    }
                    Err(_) => break, // ICMP port unreachable and similar: ignored
                }
            }
        }
        ses.tick(now());
        for p in ses.take_out() {
            let _ = if p.ctrl {
                ctrl.send_to(&p.data, p.to)
            } else {
                audio.send_to(&p.data, p.to)
            };
        }
        let pkts = ses.take_audio();
        let chat = ses.take_chat();
        let events = ses.take_events();
        {
            let mut s = sh.lock().expect("lock");
            for p in pkts {
                for f in &p.frames {
                    let pcm = dec.decode(f).unwrap_or([0; FRAME_SAMPLES]);
                    for x in pcm {
                        if s.rx_pcm.len() < MAX_RX_SAMPLES {
                            s.rx_pcm.push_back(x);
                        } else {
                            rx_dropped += 1;
                        }
                    }
                }
            }
            for c in chat {
                push_bounded(&mut s.chat, c);
            }
            for e in events {
                push_bounded(&mut s.log, e);
            }
            let n = now();
            let st = &mut s.status;
            st.qso = ses.state();
            st.peer_call = ses.peer_call().into();
            st.peer_name = ses.peer_name().into();
            st.peer_info = ses.peer_info().into();
            st.rx = ses.rx_active(n);
            st.tx = tx_on;
            st.packets_in = ses.packets_in;
            st.packets_out = ses.packets_out;
            st.lost = ses.lost;
            st.dropped = rx_dropped + ses.dropped;
        }
        if tx_on && tx_buf.is_empty() {
            tx_on = false;
        }
        if !busy {
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

fn hhmm_now() -> String {
    let t = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    format!("{:02}:{:02}", (t / 3600) % 24, (t / 60) % 60)
}

fn directory_exchange(
    server: &str,
    port: u16,
    cmd: &[u8],
    timeout: Duration,
    mut on: impl FnMut(&[u8]) -> bool,
) -> Result<(), String> {
    let addr = (server, port)
        .to_socket_addrs()
        .map_err(|e| format!("cannot find {server}: {e}"))?
        .next()
        .ok_or_else(|| format!("cannot find {server}"))?;
    let mut s = TcpStream::connect_timeout(&addr, timeout)
        .map_err(|e| format!("cannot reach {server}: {e}"))?;
    s.set_read_timeout(Some(timeout))
        .map_err(|e| e.to_string())?;
    s.write_all(cmd)
        .map_err(|e| format!("cannot send to {server}: {e}"))?;
    let mut buf = [0u8; 4096];
    let t0 = Instant::now();
    loop {
        if t0.elapsed() > timeout * 3 {
            return Err(format!("{server} is too slow"));
        }
        match s.read(&mut buf) {
            Ok(0) => return Ok(()),
            Ok(n) => {
                if on(&buf[..n]) {
                    return Ok(());
                }
            }
            Err(e) if e.kind() == ErrorKind::Interrupted => {}
            Err(e) => return Err(format!("{server}: {e}")),
        }
    }
}

/// Logs in to the directory (status Online / Busy / Offline). Ok with the server answer. Blocks: run it on a worker thread.
pub fn directory_login(
    server: &str,
    port: u16,
    call: &str,
    password: &str,
    st: DirStatus,
    location: &str,
    timeout: Duration,
) -> Result<String, String> {
    let cmd = login_command(call, password, st, &hhmm_now(), location);
    let mut ans = Vec::new();
    directory_exchange(server, port, &cmd, timeout, |d| {
        ans.extend_from_slice(d);
        ans.len() > 1024
    })?;
    let a = String::from_utf8_lossy(&ans).trim().to_string();
    if a.starts_with("OK") {
        Ok(a)
    } else if a.contains("PASSWORD") {
        Err("incorrect password".into())
    } else {
        Err(format!(
            "the directory refused the log-in: {}",
            a.chars().take(80).collect::<String>()
        ))
    }
}

/// The station list. Blocks: run it on a worker thread.
pub fn directory_list(server: &str, port: u16, timeout: Duration) -> Result<Vec<Station>, String> {
    let mut p = StationListParser::new();
    directory_exchange(server, port, b"s", timeout, |d| {
        p.feed(d);
        p.done() || p.failed()
    })?;
    if p.bad_password() {
        return Err("incorrect password".into());
    }
    if !p.done() {
        return Err("the station list is damaged".into());
    }
    Ok(p.stations().to_vec())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    fn wait(mut f: impl FnMut() -> bool, ms: u64) -> bool {
        for _ in 0..ms / 10 {
            if f() {
                return true;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        f()
    }

    fn cfg(call: &str) -> ClientConfig {
        ClientConfig {
            call: call.into(),
            name: "Test".into(),
            audio_port: 0,
            bind: IpAddr::V4(Ipv4Addr::LOCALHOST),
            network_enabled: true,
            ..Default::default()
        }
    }

    #[test]
    fn off_by_default() {
        assert!(!ClientConfig::default().network_enabled);
        assert!(
            Client::open(ClientConfig {
                call: "LY1ABC".into(),
                ..Default::default()
            })
            .is_err()
        );
    }

    #[test]
    fn two_clients_on_loopback() {
        let mut a = Client::open(cfg("LY1ABC")).unwrap();
        let b = Client::open(cfg("LY2XYZ")).unwrap();
        let bport = b.status().local_audio_port;
        assert!(a.connect(SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), bport)));
        assert!(wait(
            || a.status().qso == QsoState::Connected && b.status().qso == QsoState::Connected,
            3000
        ));
        assert_eq!(a.status().peer_call, "LY2XYZ");
        // one second of a 500 Hz tone
        let tone: Vec<i16> = (0..8000)
            .map(|i| {
                ((i as f64 * 2.0 * std::f64::consts::PI * 500.0 / 8000.0).sin() * 8000.0) as i16
            })
            .collect();
        a.set_transmit(true);
        for c in tone.chunks(640) {
            a.push_tx(c);
        }
        a.set_transmit(false);
        let mut got = Vec::new();
        assert!(wait(
            || {
                got.extend(b.pull_rx(100_000));
                got.len() >= 8000
            },
            3000
        ));
        let rms = (got[1000..8000]
            .iter()
            .map(|&x| (x as f64).powi(2))
            .sum::<f64>()
            / 7000.0)
            .sqrt();
        assert!(rms > 2000.0, "rms {rms}");
        assert!(a.status().packets_out >= 12);
        a.send_chat("73");
        assert!(wait(
            || b.take_chat().iter().any(|c| c == "LY1ABC>73"),
            2000
        ));
        a.close();
        assert!(wait(|| b.status().qso == QsoState::Idle, 2000));
    }

    #[test]
    fn directory_against_a_fake_server() {
        let ls = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = ls.local_addr().unwrap().port();
        let srv = std::thread::spawn(move || {
            let mut got = Vec::new();
            for answer in [
                &b"OK2.6"[..],
                b"@@@\n1\nLY1ABC\nKris [ON 08:30]\n12345\n127.0.0.1\n+++",
            ] {
                let (mut c, _) = ls.accept().unwrap();
                let mut b = [0u8; 256];
                let n = c.read(&mut b).unwrap();
                got.push(b[..n].to_vec());
                c.write_all(answer).unwrap();
            }
            got
        });
        let t = Duration::from_secs(2);
        assert_eq!(
            directory_login(
                "127.0.0.1",
                port,
                "ly1abc",
                "secret",
                DirStatus::Online,
                "Vilnius",
                t
            )
            .as_deref(),
            Ok("OK2.6")
        );
        let l = directory_list("127.0.0.1", port, t).unwrap();
        assert_eq!(l.len(), 1);
        assert_eq!(l[0].id, 12345);
        let got = srv.join().unwrap();
        assert!(got[0].starts_with(b"lLY1ABC\xAC\xACsecret\rONLINE3.38("));
        assert_eq!(got[1], b"s");
    }
}
