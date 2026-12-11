// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The firmware sweep of the HackRF (port of `core/src/fastscan/fwsweep.cpp`;
//! the requests of libhackrf's `hackrf_init_sweep` and
//! `hackrf_start_rx_sweep`, receive only).
//!
//! The firmware tunes by itself over a range in whole MHz: it tunes to
//! `start + k * step + offset` and sends `bytes` bytes for each step. Each
//! block of [`SWEEP_BLOCK_BYTES`] starts with 0x7F 0x7F and the start of
//! the step as a little-endian u64 (Hz); 16 bytes of header, then signed
//! 8-bit I/Q pairs. The centre of a block is that start plus the offset.
//! The sample rate is always [`SWEEP_RATE_HZ`].

use super::*;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc;
use std::thread::JoinHandle;

/// `HACKRF_VENDOR_REQUEST_INIT_SWEEP`.
pub const INIT_SWEEP: u8 = 26;
/// `HACKRF_TRANSCEIVER_MODE_RX_SWEEP`.
pub const MODE_RX_SWEEP: u16 = 5;
/// One block of the sweep (`BYTES_PER_BLOCK` of libhackrf).
pub const SWEEP_BLOCK_BYTES: usize = 16_384;
/// The header of a block.
pub const SWEEP_HEADER_BYTES: usize = 16;
/// Samples in one block.
pub const SWEEP_BLOCK_SAMPLES: usize = (SWEEP_BLOCK_BYTES - SWEEP_HEADER_BYTES) / 2;
/// The sample rate of the sweep.
pub const SWEEP_RATE_HZ: f64 = 20e6;
/// Blocks that wait for the reader; more are dropped (the oldest stay).
const QUEUE: usize = 4096;

/// The tuning order of the firmware (`sweep_style`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SweepStyle {
    Linear = 0,
    Interleaved = 1,
}

/// What the firmware sweeps.
#[derive(Debug, Clone, PartialEq)]
pub struct SweepConfig {
    /// The range in whole MHz, `lo < hi` (at most 7250).
    pub lo_mhz: u16,
    pub hi_mhz: u16,
    /// The step and the offset of the tuning over the step start (Hz).
    pub step_hz: u32,
    pub offset_hz: u32,
    pub style: SweepStyle,
    /// Bytes per step, a multiple of [`SWEEP_BLOCK_BYTES`].
    pub bytes_per_step: u32,
    pub gain: GainSetting,
    /// The baseband filter (Hz).
    pub filter_hz: u32,
}

impl SweepConfig {
    /// Steps of 15 MHz with the tuning 7.5 MHz over the step start (so the
    /// 15 MHz filter holds the step), one block per step.
    pub fn linear(lo_mhz: u16, hi_mhz: u16, gain: GainSetting) -> SweepConfig {
        SweepConfig {
            lo_mhz,
            hi_mhz,
            step_hz: 15_000_000,
            offset_hz: 7_500_000,
            style: SweepStyle::Linear,
            bytes_per_step: SWEEP_BLOCK_BYTES as u32,
            gain,
            filter_hz: 15_000_000,
        }
    }
}

/// The data of the `INIT_SWEEP` request (as `hackrf_init_sweep` makes it).
pub fn init_sweep_data(c: &SweepConfig) -> Vec<u8> {
    let mut d = Vec::with_capacity(13);
    d.extend_from_slice(&c.step_hz.to_le_bytes());
    d.extend_from_slice(&c.offset_hz.to_le_bytes());
    d.push(c.style as u8);
    d.extend_from_slice(&c.lo_mhz.to_le_bytes());
    d.extend_from_slice(&c.hi_mhz.to_le_bytes());
    d
}

/// Send `INIT_SWEEP` (value and index: the bytes per step).
pub fn init_sweep(ctl: &mut dyn Control, c: &SweepConfig) -> Result<()> {
    let bad = c.lo_mhz >= c.hi_mhz
        || c.hi_mhz > 7250
        || c.step_hz == 0
        || c.bytes_per_step == 0
        || !(c.bytes_per_step as usize).is_multiple_of(SWEEP_BLOCK_BYTES);
    if bad {
        return Err(Error::Device(format!("HackRF: bad sweep settings {c:?}")));
    }
    let n = c.bytes_per_step;
    out_req(
        ctl,
        "init sweep (firmware without sweep support?)",
        INIT_SWEEP,
        (n & 0xffff) as u16,
        (n >> 16) as u16,
        &init_sweep_data(c),
    )
}

/// Splits sweep bytes into blocks. Bytes are kept between calls; a block
/// that does not start with 0x7F 0x7F makes the parser look for the next
/// header.
#[derive(Debug, Default)]
pub struct SweepParser {
    carry: Vec<u8>,
    /// Bytes skipped to find a header.
    pub skipped: u64,
}

impl SweepParser {
    /// Give the blocks in `b` to `out` as (centre Hz, samples).
    pub fn push(&mut self, b: &[u8], offset_hz: f64, out: &mut dyn FnMut(f64, &[Complex32])) {
        self.carry.extend_from_slice(b);
        let mut tmp = Vec::with_capacity(SWEEP_BLOCK_SAMPLES);
        let mut at = 0;
        while self.carry.len() - at >= SWEEP_BLOCK_BYTES {
            let blk = &self.carry[at..at + SWEEP_BLOCK_BYTES];
            if blk[0] != 0x7F || blk[1] != 0x7F {
                let next = blk[1..]
                    .windows(2)
                    .position(|w| w == [0x7F, 0x7F])
                    .map_or(SWEEP_BLOCK_BYTES - 1, |p| p + 1);
                self.skipped += next as u64;
                at += next;
                continue;
            }
            let mut f = [0u8; 8];
            f.copy_from_slice(&blk[2..10]);
            let start = u64::from_le_bytes(f) as f64;
            tmp.clear();
            tmp.extend(
                blk[SWEEP_HEADER_BYTES..]
                    .chunks_exact(2)
                    .map(|p| Complex32::new(p[0] as i8 as f32 / 128.0, p[1] as i8 as f32 / 128.0)),
            );
            out(start + offset_hz, &tmp);
            at += SWEEP_BLOCK_BYTES;
        }
        self.carry.drain(..at);
    }
}

/// One block of the sweep: its centre (Hz) and its samples.
pub type SweepBlock = (f64, Vec<Complex32>);

/// A HackRF in the firmware sweep. Drop stops the radio.
pub struct HackRfSweep {
    ctl: Box<dyn Control>,
    rx: mpsc::Receiver<SweepBlock>,
    stop: Arc<AtomicBool>,
    dropped: Arc<AtomicU64>,
    thread: Option<JoinHandle<()>>,
    error: Arc<Mutex<String>>,
}

impl HackRfSweep {
    /// Open the HackRF that `args` names (`serial=`, `index=`) and start
    /// the sweep.
    pub fn open(args: &Args, c: &SweepConfig) -> Result<HackRfSweep> {
        let found = crate::usb::find(&IDS);
        let f = crate::usb::pick(
            &found,
            args.get("serial"),
            args.num_or("index", 0.0)? as usize,
            "HackRF",
        )?;
        let name = format!("HackRF {}", short_serial(&f.serial));
        let dev = UsbDev::open(f, 0, &name)?;
        let stream = dev.bulk_in(RX_ENDPOINT, TRANSFERS, TRANSFER_BYTES)?;
        Self::start(Box::new(dev), stream, c)
    }

    /// Set up the radio behind `ctl` and read the sweep from `stream`.
    pub fn start(
        mut ctl: Box<dyn Control>,
        mut stream: Box<dyn feed::ByteStream>,
        c: &SweepConfig,
    ) -> Result<HackRfSweep> {
        let k = ctl.as_mut();
        proto::set_rate(k, SWEEP_RATE_HZ)?;
        proto::set_filter(k, filter_below(c.filter_hz))?;
        proto::set_gains(k, c.gain)?;
        init_sweep(k, c)?;
        proto::set_mode(k, MODE_RX_SWEEP)?;
        let (tx, rx) = mpsc::sync_channel(QUEUE);
        let stop = Arc::new(AtomicBool::new(false));
        let dropped = Arc::new(AtomicU64::new(0));
        let error = Arc::new(Mutex::new(String::new()));
        let (st, dr, er) = (stop.clone(), dropped.clone(), error.clone());
        let offset = f64::from(c.offset_hz);
        let thread = std::thread::Builder::new()
            .name("rusty-air-sdr-hackrf-sweep".into())
            .spawn(move || {
                let mut p = SweepParser::default();
                while !st.load(Ordering::Relaxed) {
                    let mut gone = false;
                    let r = stream.next_block(&mut |b| {
                        p.push(b, offset, &mut |f, s| match tx.try_send((f, s.to_vec())) {
                            Ok(()) => {}
                            Err(mpsc::TrySendError::Full(_)) => {
                                dr.fetch_add(1, Ordering::Relaxed);
                            }
                            Err(mpsc::TrySendError::Disconnected(_)) => gone = true,
                        })
                    });
                    if let Err(e) = r {
                        *lock(&er) = e;
                        break;
                    }
                    if gone {
                        break;
                    }
                }
            })
            .map_err(|e| Error::Device(format!("HackRF: sweep thread: {e}")))?;
        Ok(HackRfSweep {
            ctl,
            rx,
            stop,
            dropped,
            thread: Some(thread),
            error,
        })
    }

    /// The next block; Ok(None) when none came in `wait`; Err when the
    /// radio is gone.
    pub fn next(&self, wait: Duration) -> Result<Option<SweepBlock>> {
        match self.rx.recv_timeout(wait) {
            Ok(b) => Ok(Some(b)),
            Err(mpsc::RecvTimeoutError::Timeout) => Ok(None),
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                let e = lock(&self.error).clone();
                Err(Error::Device(format!(
                    "HackRF sweep: {}",
                    if e.is_empty() {
                        "the reader stopped"
                    } else {
                        &e
                    }
                )))
            }
        }
    }

    /// Blocks dropped because `next` did not keep up.
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

impl Drop for HackRfSweep {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        let _ = proto::set_mode(self.ctl.as_mut(), MODE_OFF);
        // the reader waits at most about 100 ms for a block
        while let Ok(Some(_)) = self.next(Duration::ZERO) {}
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
#[path = "sweep_tests.rs"]
mod tests;
