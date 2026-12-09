// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Hermes Lite 2 and Red Pitaya (openHPSDR protocol 1 over UDP, port 1024),
//! one receiver; port of the core of `core/src/source/source_hermeslite2.cpp`.
//!
//! Discovery: 63 bytes `EF FE 02`; the radio answers `EF FE 02` (idle) or
//! `03` (busy) with its MAC, gateware and board id (6 = HL2, 1 = Hermes /
//! Red Pitaya). Start / stop: 64 bytes `EF FE 04 01` / `00`. The radio sends
//! EP6 packets (`EF FE 01 06`, a sequence number, two 512-byte frames of
//! `7F 7F 7F`, C0..C4 and 504 bytes of 24-bit big-endian Q and I plus a
//! 16-bit microphone word per slot) and wants one 1032-byte EP2 packet back
//! for each (its watchdog). Each EP2 frame carries one register: 0x00 the
//! rate, the filter board relays and the receiver count; 0x01 the TX NCO;
//! 0x02 the RX1 NCO; 0x0a the LNA gain (-12..+48 dB, HL2 only). MOX is never
//! set: this driver only receives.
//!
//! Arguments: `host=name[:port]`, `gain=` (LNA dB), `swapiq=on`.

use crate::args::Args;
use crate::feed::{Feed, Reader, lock};
use onair_core::{Complex32, Error, Hz, Result, Source};
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub const PORT: u16 = 1024;
pub const FRAME: usize = 512;
pub const PACKET: usize = 8 + 2 * FRAME;
pub const RATES: [f64; 4] = [48_000.0, 96_000.0, 192_000.0, 384_000.0];
pub const BOARD_HL2: u8 = 6;
pub const BOARD_HERMES: u8 = 1;

/// The rate bits for `want`: the smallest rate at or above it (384 kHz when none is).
pub fn speed_for(want: f64) -> usize {
    (0..4).find(|&k| RATES[k] >= want * 0.9999).unwrap_or(3)
}

/// The N2ADR filter board relay for a frequency.
pub fn filter_bits(hz: f64) -> u8 {
    match hz {
        h if h < 2.0e6 => 0x02,
        h if h < 4.0e6 => 0x04,
        h if h < 8.0e6 => 0x08,
        h if h < 16.0e6 => 0x10,
        h if h < 24.0e6 => 0x20,
        h if h < 30.0e6 => 0x40,
        _ => 0,
    }
}

/// What the registers hold.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Regs {
    pub speed: usize,
    pub hz: u32,
    /// 0..60 = -12..+48 dB.
    pub lna: u8,
    pub hl2: bool,
}

impl Regs {
    pub fn value(&self, reg: u8) -> u32 {
        match reg {
            0x00 => {
                let oc = if self.hl2 {
                    filter_bits(f64::from(self.hz))
                } else {
                    0
                };
                ((self.speed as u32 & 3) << 24) | (u32::from(oc) << 16) | 0x04
            }
            0x01 | 0x02 => self.hz,
            0x0a => 0x40 | u32::from(self.lna & 0x3f),
            _ => 0,
        }
    }

    /// The registers sent in turn.
    pub fn cycle(&self) -> &'static [u8] {
        if self.hl2 {
            &[0x00, 0x01, 0x02, 0x0a]
        } else {
            &[0x00, 0x01, 0x02]
        }
    }
}

/// One EP2 packet with registers `r0` and `r1`.
pub fn ep2(seq: u32, regs: &Regs, r0: u8, r1: u8) -> Vec<u8> {
    let mut p = vec![0u8; PACKET];
    p[..4].copy_from_slice(&[0xef, 0xfe, 0x01, 0x02]);
    p[4..8].copy_from_slice(&seq.to_be_bytes());
    for (h, r) in [r0, r1].into_iter().enumerate() {
        let f = &mut p[8 + h * FRAME..];
        f[..3].copy_from_slice(&[0x7f; 3]);
        f[3] = r << 1;
        f[4..8].copy_from_slice(&regs.value(r).to_be_bytes());
    }
    p
}

pub fn start_stop(on: bool) -> [u8; 64] {
    let mut p = [0u8; 64];
    p[..4].copy_from_slice(&[0xef, 0xfe, 0x04, u8::from(on)]);
    p
}

/// The samples of an EP6 packet (one receiver: 63 slots per frame); None
/// when it is not one. The radio sends Q first.
pub fn ep6(b: &[u8], swap: bool, out: &mut Vec<Complex32>) -> Option<u32> {
    if b.len() < PACKET || b[..4] != [0xef, 0xfe, 0x01, 0x06] {
        return None;
    }
    let seq = u32::from_be_bytes([b[4], b[5], b[6], b[7]]);
    let k = 1.0 / 8_388_608.0;
    for h in 0..2 {
        let f = &b[8 + h * FRAME..8 + (h + 1) * FRAME];
        if f[..3] != [0x7f; 3] {
            return None;
        }
        for s in f[8..].chunks_exact(8).take(63) {
            let a = (i32::from_be_bytes([s[0], s[1], s[2], 0]) >> 8) as f32 * k;
            let c = (i32::from_be_bytes([s[3], s[4], s[5], 0]) >> 8) as f32 * k;
            out.push(if swap {
                Complex32::new(a, c)
            } else {
                Complex32::new(c, a)
            });
        }
    }
    Some(seq)
}

/// Asks `to` who it is: (board id, busy).
pub fn discover(sock: &UdpSocket, to: SocketAddr, wait: Duration) -> Option<(u8, bool)> {
    let mut q = [0u8; 63];
    q[..3].copy_from_slice(&[0xef, 0xfe, 0x02]);
    sock.send_to(&q, to).ok()?;
    let until = Instant::now() + wait;
    let mut b = [0u8; 256];
    while Instant::now() < until {
        if let Ok((n, from)) = sock.recv_from(&mut b)
            && from.ip() == to.ip()
            && n >= 11
            && b[..2] == [0xef, 0xfe]
            && (b[2] == 2 || b[2] == 3)
        {
            return Some((b[10], b[2] == 3));
        }
    }
    None
}

struct Shared {
    regs: Mutex<Regs>,
    seq_tx: AtomicU32,
    lost: AtomicU64,
}

/// A Hermes Lite 2 or Red Pitaya receiver.
pub struct HpsdrSource {
    sh: Arc<Shared>,
    reader: Reader,
}

impl HpsdrSource {
    pub fn open(args: &Args, rate: f64) -> Result<HpsdrSource> {
        let (host, port) = args.host_port(PORT)?;
        let to = (host.as_str(), port)
            .to_socket_addrs()
            .map_err(|e| Error::Device(format!("cannot resolve {host}: {e}")))?
            .find(SocketAddr::is_ipv4)
            .ok_or_else(|| Error::Device(format!("{host} has no IPv4 address")))?;
        let sock = UdpSocket::bind("0.0.0.0:0")?;
        sock.set_read_timeout(Some(Duration::from_millis(50)))?;
        let (board, busy) =
            discover(&sock, to, Duration::from_millis(1000)).unwrap_or((BOARD_HL2, false));
        if busy {
            return Err(Error::Device(format!(
                "the radio at {host} streams to another program"
            )));
        }
        let hl2 = board != BOARD_HERMES;
        let name = format!(
            "{} {host}",
            if hl2 { "Hermes Lite 2" } else { "Red Pitaya" }
        );
        let lna = (args.num_or("gain", 20.0)?.clamp(-12.0, 48.0).round() + 12.0) as u8;
        let swap = args.flag_or("swapiq", false)?;
        let sh = Arc::new(Shared {
            regs: Mutex::new(Regs {
                speed: speed_for(args.num_or("rate", rate)?),
                hz: args.num_or("freq", 7.1e6)?.clamp(0.0, 61.44e6) as u32,
                lna,
                hl2,
            }),
            seq_tx: AtomicU32::new(0),
            lost: AtomicU64::new(0),
        });
        // the registers before the start, so the first samples have the right rate
        for _ in 0..2 {
            Self::control(&sh, &sock, to, 0);
            Self::control(&sh, &sock, to, 2);
        }
        sock.send_to(&start_stop(true), to)?;
        let feed = Feed::new(name, 1 << 20);
        let s2 = Arc::clone(&sh);
        let reader = Reader::spawn(feed, "onair-hpsdr", move |feed| {
            Self::run(&s2, &feed, &sock, to, swap);
            let _ = sock.send_to(&start_stop(false), to);
        })?;
        Ok(HpsdrSource { sh, reader })
    }

    /// Sends one EP2 packet with the registers at position `k` of the cycle.
    fn control(sh: &Shared, sock: &UdpSocket, to: SocketAddr, k: usize) -> usize {
        let regs = *lock(&sh.regs);
        let c = regs.cycle();
        let p = ep2(
            sh.seq_tx.fetch_add(1, Ordering::Relaxed),
            &regs,
            c[k % c.len()],
            c[(k + 1) % c.len()],
        );
        let _ = sock.send_to(&p, to);
        (k + 2) % c.len()
    }

    fn run(sh: &Shared, feed: &Feed, sock: &UdpSocket, to: SocketAddr, swap: bool) {
        let mut b = [0u8; 1500];
        let mut out = Vec::with_capacity(126);
        let mut last = Instant::now();
        let mut last_start = Instant::now();
        let mut seq_rx: Option<u32> = None;
        let mut k = 0;
        while !feed.stopping() {
            let got = sock.recv_from(&mut b);
            let ok = match got {
                Ok((n, from)) if from.ip() == to.ip() => {
                    out.clear();
                    ep6(&b[..n], swap, &mut out)
                }
                _ => None,
            };
            let Some(seq) = ok else {
                if last.elapsed() > Duration::from_secs(3) {
                    feed.fail("the radio stopped sending");
                    return;
                }
                if last.elapsed() > Duration::from_millis(500)
                    && last_start.elapsed() > Duration::from_millis(500)
                {
                    let _ = sock.send_to(&start_stop(true), to);
                    last_start = Instant::now();
                }
                continue;
            };
            last = Instant::now();
            if let Some(p) = seq_rx {
                let gap = seq.wrapping_sub(p).wrapping_sub(1);
                if gap > 0 && gap < 100_000 {
                    sh.lost.fetch_add(u64::from(gap) * 126, Ordering::Relaxed);
                }
            }
            seq_rx = Some(seq);
            feed.push(&out);
            // one back for each one received: the radio's watchdog
            k = Self::control(sh, sock, to, k);
        }
    }

    /// Samples lost (sequence gaps).
    pub fn lost_samples(&self) -> u64 {
        self.sh.lost.load(Ordering::Relaxed)
    }
}

impl Source for HpsdrSource {
    fn sample_rate(&self) -> f64 {
        RATES[lock(&self.sh.regs).speed]
    }

    fn center_frequency(&self) -> Hz {
        f64::from(lock(&self.sh.regs).hz)
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let hz = if f.is_finite() {
            f.clamp(0.0, 61.44e6).round() as u32
        } else {
            0
        };
        lock(&self.sh.regs).hz = hz;
        Ok(f64::from(hz))
    }

    /// The LNA gain, -12..+48 dB (HL2); None keeps it.
    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        if let Some(d) = db.filter(|d| d.is_finite()) {
            lock(&self.sh.regs).lna = (d.clamp(-12.0, 48.0).round() + 12.0) as u8;
        }
        Ok(())
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.reader.feed.read(out)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        let r = *lock(&self.sh.regs);
        self.reader.feed.describe(&format!(
            "{} ksps, LNA {} dB",
            RATES[r.speed] / 1e3,
            i32::from(r.lna) - 12
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One EP6 packet whose slot i holds Q = i, I = -i (24 bit).
    fn packet(seq: u32) -> Vec<u8> {
        let mut p = vec![0u8; PACKET];
        p[..4].copy_from_slice(&[0xef, 0xfe, 0x01, 0x06]);
        p[4..8].copy_from_slice(&seq.to_be_bytes());
        for h in 0..2 {
            let f = &mut p[8 + h * FRAME..];
            f[..3].copy_from_slice(&[0x7f; 3]);
            for i in 0..63 {
                let q = (i as i32 * 1000).to_be_bytes();
                let ii = (-(i as i32) * 1000).to_be_bytes();
                f[8 + 8 * i..8 + 8 * i + 3].copy_from_slice(&q[1..]);
                f[8 + 8 * i + 3..8 + 8 * i + 6].copy_from_slice(&ii[1..]);
            }
        }
        p
    }

    #[test]
    fn packets() {
        let mut v = Vec::new();
        assert_eq!(ep6(&packet(9), false, &mut v), Some(9));
        assert_eq!(v.len(), 126);
        assert_eq!(
            v[1],
            Complex32::new(-1000.0 / 8_388_608.0, 1000.0 / 8_388_608.0)
        );
        assert!(ep6(&[0u8; 10], false, &mut v).is_none());
        let r = Regs {
            speed: 2,
            hz: 7_074_000,
            lna: 32,
            hl2: true,
        };
        assert_eq!(r.value(0), (2 << 24) | (0x08 << 16) | 4);
        assert_eq!(r.value(0x0a), 0x60);
        let p = ep2(5, &r, 0x02, 0x0a);
        assert_eq!(&p[..8], &[0xef, 0xfe, 1, 2, 0, 0, 0, 5]);
        assert_eq!(p[8 + 3], 0x04);
        assert_eq!(&p[8 + 4..8 + 8], &7_074_000u32.to_be_bytes());
        assert_eq!(p[8 + FRAME + 3], 0x14);
        assert_eq!(speed_for(100e3), 2);
        assert_eq!(speed_for(1e6), 3);
        assert_eq!(filter_bits(50e6), 0);
    }

    #[test]
    fn loopback_radio() {
        let radio = UdpSocket::bind("127.0.0.1:0").unwrap();
        let port = radio.local_addr().unwrap().port();
        radio
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let (tx, rx) = std::sync::mpsc::channel();
        let t = std::thread::spawn(move || {
            let mut b = [0u8; 2048];
            let mut regs = std::collections::HashMap::new();
            let mut started = false;
            let mut sent = 0u32;
            loop {
                let Ok((n, from)) = radio.recv_from(&mut b) else {
                    break;
                };
                match (n, b[2]) {
                    (63, 2) => {
                        let mut r = [0u8; 60];
                        r[..3].copy_from_slice(&[0xef, 0xfe, 2]);
                        r[10] = BOARD_HL2;
                        radio.send_to(&r, from).unwrap();
                    }
                    (64, 4) => {
                        if b[3] == 0 {
                            tx.send((regs.clone(), true)).unwrap();
                            break;
                        }
                        if !started {
                            started = true;
                            radio.send_to(&packet(0), from).unwrap();
                        }
                    }
                    (PACKET, 1) => {
                        for h in 0..2 {
                            let f = &b[8 + h * FRAME..];
                            regs.insert(f[3] >> 1, u32::from_be_bytes([f[4], f[5], f[6], f[7]]));
                        }
                        if !started {
                            continue;
                        }
                        // the next packet for each control packet (skipping seq 2)
                        sent += 1;
                        if sent < 6 {
                            radio
                                .send_to(&packet(if sent >= 2 { sent + 1 } else { sent }), from)
                                .unwrap();
                        } else if sent == 6 {
                            tx.send((regs.clone(), false)).unwrap();
                        }
                    }
                    _ => {}
                }
            }
        });
        let mut s = HpsdrSource::open(
            &Args::parse(&format!("127.0.0.1:{port},gain=20,freq=7.074M")),
            150e3,
        )
        .unwrap();
        assert_eq!(s.sample_rate(), 192e3);
        let (regs, _) = rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(regs[&0x02], 7_074_000);
        assert_eq!(regs[&0x00] >> 24, 2);
        assert_eq!(regs[&0x0a], 0x40 | 32);
        let mut got = 0;
        let mut buf = vec![Complex32::default(); 1000];
        let until = Instant::now() + Duration::from_secs(5);
        while got < 6 * 126 && Instant::now() < until {
            got += s.read(&mut buf).unwrap();
        }
        assert_eq!(got, 6 * 126);
        assert_eq!(s.lost_samples(), 126);
        drop(s);
        let (_, stopped) = rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert!(stopped);
        t.join().unwrap();
    }
}
