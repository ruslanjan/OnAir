// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HackRF One / Jawbreaker / rad1o / HackRF Pro over USB, without libhackrf
//! (port of `core/src/source/hackrf_usb.cpp`).
//!
//! Everything except the samples is a vendor control request on endpoint 0
//! (the requests of the open-source HackRF firmware, `usb_request.h`). The
//! receive samples come on bulk IN 0x81, the transmit samples go on bulk OUT
//! 0x02, both as signed 8-bit I/Q pairs.
//!
//! Arguments: `serial=` (its end is enough), `index=`, `lna=` (0..40 dB),
//! `vga=` (0..62 dB), `amp=on`, `gain=` (a total that is split over the
//! stages), `bias=on` (antenna power), `bbfilter=` (Hz, else automatic),
//! `ppm=`. Transmit: `txvga=` (0..47 dB), `amp=on`.

use crate::args::Args;
use crate::feed::{self, Feed, Reader, lock};
use crate::gain::{AutoGainConfig, GainSetting, SoftAgc, gain_for_total};
use crate::usb::{ByteSink, Control, UsbDev};
use onair_core::{Complex32, Error, Hz, Result, Sink, Source};
use std::sync::{Arc, Mutex};
use std::time::Duration;

pub const VID: u16 = 0x1d50;
/// One and Pro, Jawbreaker, rad1o.
pub const IDS: [(u16, u16); 3] = [(VID, 0x6089), (VID, 0x604b), (VID, 0xcc15)];

pub mod req {
    pub const SET_TRANSCEIVER_MODE: u8 = 1;
    pub const SAMPLE_RATE_SET: u8 = 6;
    pub const BASEBAND_FILTER_SET: u8 = 7;
    pub const BOARD_ID_READ: u8 = 14;
    pub const VERSION_STRING_READ: u8 = 15;
    pub const SET_FREQ: u8 = 16;
    pub const AMP_ENABLE: u8 = 17;
    pub const SET_LNA_GAIN: u8 = 19;
    pub const SET_VGA_GAIN: u8 = 20;
    pub const SET_TXVGA_GAIN: u8 = 21;
    pub const ANTENNA_ENABLE: u8 = 23;
}

/// Transceiver modes.
pub const MODE_OFF: u16 = 0;
pub const MODE_RX: u16 = 1;
pub const MODE_TX: u16 = 2;

pub const RX_ENDPOINT: u8 = 0x81;
pub const TX_ENDPOINT: u8 = 0x02;
const TRANSFERS: usize = 8;
const TRANSFER_BYTES: usize = 262_144;

/// The widths of the MAX2837 baseband filter.
pub const FILTER_HZ: [u32; 16] = [
    1_750_000, 2_500_000, 3_500_000, 5_000_000, 5_500_000, 6_000_000, 7_000_000, 8_000_000,
    9_000_000, 10_000_000, 12_000_000, 14_000_000, 15_000_000, 20_000_000, 24_000_000, 28_000_000,
];

/// The largest filter at or below `wish` (the smallest when none is).
pub fn filter_below(wish: u32) -> u32 {
    FILTER_HZ
        .iter()
        .rev()
        .copied()
        .find(|&f| f <= wish)
        .unwrap_or(FILTER_HZ[0])
}

/// The smallest filter at or above `wish` (the widest when none is).
pub fn filter_above(wish: f64) -> u32 {
    FILTER_HZ
        .iter()
        .copied()
        .find(|&f| f64::from(f) >= wish)
        .unwrap_or(FILTER_HZ[15])
}

/// The automatic filter: the largest width at or below half the rate, but
/// at least 0.6 x the channel (when that stays within 0.75 x the rate).
pub fn auto_filter_hz(rate: f64, channel_mhz: f64) -> u32 {
    let mut bw = filter_below((rate * 0.5).clamp(0.0, 4e9) as u32);
    if channel_mhz > 0.0 {
        let want = filter_above(0.6 * channel_mhz * 1e6);
        if want > bw && f64::from(want) <= 0.75 * rate {
            bw = want;
        }
    }
    bw
}

/// A sample rate as the firmware takes it: a whole frequency and a divider.
pub fn rate_fraction(rate: f64) -> (u32, u32) {
    for i in 1..32u32 {
        let v = rate * f64::from(i);
        if (v - v.round()).abs() < 1e-6 {
            return (v.round().clamp(0.0, 4e9) as u32, i);
        }
    }
    (rate.round().clamp(0.0, 4e9) as u32, 1)
}

/// The frequency corrected for a clock error of `ppm`.
pub fn ppm_corrected(hz: f64, ppm: f64) -> f64 {
    if ppm == 0.0 {
        hz
    } else {
        hz / (1.0 + ppm * 1e-6)
    }
}

/// The board name of a board id.
pub fn board_name(id: i32) -> &'static str {
    match id {
        0 => "HackRF Jellybean",
        1 => "HackRF Jawbreaker",
        2 | 4 => "HackRF One",
        3 => "rad1o",
        5 => "HackRF Pro",
        _ => "HackRF",
    }
}

/// The tuning range of a board (0, 0 = not known).
pub fn board_range(id: i32) -> (f64, f64) {
    match id {
        1 => (10e6, 6e9),
        2 | 4 => (1e6, 6e9),
        3 => (50e6, 4e9),
        5 => (0.1e6, 6e9),
        _ => (0.0, 0.0),
    }
}

/// The One and the Pro have the antenna power circuit.
pub fn board_has_bias_tee(id: i32) -> bool {
    matches!(id, 2 | 4 | 5)
}

/// Float samples (full scale 1.0) to signed 8-bit pairs; clipped; NaN is 0.
pub fn tx_pack(x: &[Complex32], out: &mut Vec<u8>) {
    let q = |v: f32| -> u8 {
        if v.is_nan() {
            return 0;
        }
        ((v * 127.0).round().clamp(-127.0, 127.0) as i8) as u8
    };
    out.extend(x.iter().flat_map(|s| [q(s.re), q(s.im)]));
}

fn out_req(
    c: &mut dyn Control,
    what: &str,
    r: u8,
    value: u16,
    index: u16,
    data: &[u8],
) -> Result<()> {
    c.vendor_out(r, value, index, data)
        .map_err(|e| Error::Device(format!("HackRF: {what}: {e}")))
}

/// A gain request that answers one byte (non-zero = accepted).
fn gain_req(c: &mut dyn Control, what: &str, r: u8, value: u16) -> Result<()> {
    match c.vendor_in(r, 0, value, 1) {
        Ok(v) if v.first().copied().unwrap_or(0) != 0 => Ok(()),
        Ok(_) => Err(Error::Device(format!(
            "HackRF: {what}: the radio refused it"
        ))),
        Err(e) => Err(Error::Device(format!("HackRF: {what}: {e}"))),
    }
}

/// The protocol requests (shared by receive and transmit).
pub mod proto {
    use super::*;

    pub fn board_id(c: &mut dyn Control) -> i32 {
        match c.vendor_in(req::BOARD_ID_READ, 0, 0, 1) {
            Ok(v) if v.len() == 1 => i32::from(v[0]),
            _ => -1,
        }
    }

    pub fn version(c: &mut dyn Control) -> String {
        c.vendor_in(req::VERSION_STRING_READ, 0, 0, 255)
            .map(|v| {
                String::from_utf8_lossy(&v)
                    .trim_end_matches('\0')
                    .to_owned()
            })
            .unwrap_or_default()
    }

    pub fn set_mode(c: &mut dyn Control, mode: u16) -> Result<()> {
        out_req(
            c,
            "transceiver mode",
            req::SET_TRANSCEIVER_MODE,
            mode,
            0,
            &[],
        )
    }

    pub fn set_rate(c: &mut dyn Control, rate: f64) -> Result<()> {
        let (hz, div) = rate_fraction(rate);
        let mut d = [0u8; 8];
        d[..4].copy_from_slice(&hz.to_le_bytes());
        d[4..].copy_from_slice(&div.to_le_bytes());
        out_req(c, "set sample rate", req::SAMPLE_RATE_SET, 0, 0, &d)
    }

    pub fn set_filter(c: &mut dyn Control, bw: u32) -> Result<()> {
        out_req(
            c,
            "set baseband filter",
            req::BASEBAND_FILTER_SET,
            (bw & 0xffff) as u16,
            (bw >> 16) as u16,
            &[],
        )
    }

    /// Tunes to whole hertz (`hz` >= 0).
    pub fn set_freq(c: &mut dyn Control, hz: f64) -> Result<u64> {
        let f = if hz.is_finite() {
            hz.max(0.0) as u64
        } else {
            0
        };
        let mhz = u32::try_from(f / 1_000_000)
            .map_err(|_| Error::Device(format!("HackRF: {f} Hz is out of range")))?;
        let mut d = [0u8; 8];
        d[..4].copy_from_slice(&mhz.to_le_bytes());
        d[4..].copy_from_slice(&((f % 1_000_000) as u32).to_le_bytes());
        out_req(c, "set frequency", req::SET_FREQ, 0, 0, &d)?;
        Ok(f)
    }

    pub fn set_gains(c: &mut dyn Control, g: GainSetting) -> Result<()> {
        gain_req(
            c,
            "set LNA gain",
            req::SET_LNA_GAIN,
            (g.lna.clamp(0, 40) & !7) as u16,
        )?;
        gain_req(
            c,
            "set VGA gain",
            req::SET_VGA_GAIN,
            (g.vga.clamp(0, 62) & !1) as u16,
        )?;
        set_amp(c, g.amp)
    }

    pub fn set_amp(c: &mut dyn Control, on: bool) -> Result<()> {
        out_req(c, "set amplifier", req::AMP_ENABLE, u16::from(on), 0, &[])
    }

    pub fn set_antenna_power(c: &mut dyn Control, on: bool) -> Result<()> {
        out_req(
            c,
            "set antenna power",
            req::ANTENNA_ENABLE,
            u16::from(on),
            0,
            &[],
        )
    }

    pub fn set_txvga(c: &mut dyn Control, db: f32) -> Result<()> {
        let v = if db.is_finite() {
            db.round().clamp(0.0, 47.0) as u16
        } else {
            0
        };
        gain_req(c, "set TX gain", req::SET_TXVGA_GAIN, v)
    }
}

/// Receive settings read from the arguments.
#[derive(Debug, Clone, PartialEq)]
pub struct RxConfig {
    pub rate: f64,
    pub center: Hz,
    /// None: software automatic gain.
    pub gain: Option<GainSetting>,
    pub bias: bool,
    pub filter: Option<u32>,
    pub ppm: f64,
}

impl RxConfig {
    pub fn from_args(a: &Args, rate: f64) -> Result<RxConfig> {
        let rate = a.num_or("rate", rate)?;
        let rate = if rate.is_finite() {
            rate.clamp(2e6, 20e6)
        } else {
            10e6
        };
        let gain = match (a.num("gain")?, a.num("lna")?, a.num("vga")?) {
            (Some(t), _, _) => Some(gain_for_total(t.round() as i32)),
            (None, None, None) => None,
            (None, l, v) => Some(GainSetting {
                lna: l.unwrap_or(16.0).round() as i32,
                vga: v.unwrap_or(20.0).round() as i32,
                amp: a.flag_or("amp", false)?,
            }),
        };
        let gain = match (gain, a.flag("amp")?) {
            (Some(mut g), Some(amp)) => {
                g.amp = amp;
                Some(g)
            }
            (g, _) => g,
        };
        Ok(RxConfig {
            rate,
            center: a.num_or("freq", 100e6)?,
            gain,
            bias: a.flag_or("bias", false)?,
            filter: a.num("bbfilter")?.map(|f| f.clamp(0.0, 4e9) as u32),
            ppm: a.num_or("ppm", 0.0)?,
        })
    }
}

type SharedCtl = Arc<Mutex<Box<dyn Control>>>;

/// A HackRF receiving.
pub struct HackRfSource {
    ctl: SharedCtl,
    reader: Reader,
    board: i32,
    cfg: RxConfig,
    center: Hz,
    agc: Option<SoftAgc>,
    bias_on: bool,
}

impl HackRfSource {
    /// Opens the HackRF that `args` names.
    pub fn open(args: &Args, rate: f64) -> Result<HackRfSource> {
        let cfg = RxConfig::from_args(args, rate)?;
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
        Self::start(Box::new(dev), stream, name, cfg)
    }

    /// Sets up the radio behind `ctl` and starts the reader on `stream`.
    pub fn start(
        mut ctl: Box<dyn Control>,
        stream: Box<dyn feed::ByteStream>,
        name: String,
        cfg: RxConfig,
    ) -> Result<HackRfSource> {
        let board = proto::board_id(ctl.as_mut());
        let name = if name.starts_with("HackRF") && board >= 0 {
            name.replacen("HackRF", board_name(board), 1)
        } else {
            name
        };
        let agc = cfg.gain.is_none().then(|| {
            SoftAgc::new(
                AutoGainConfig::default(),
                gain_for_total(40),
                (cfg.rate / 20.0) as usize,
            )
        });
        let gain = cfg.gain.unwrap_or_else(|| gain_for_total(40));
        let c = ctl.as_mut();
        proto::set_rate(c, cfg.rate)?;
        proto::set_filter(
            c,
            cfg.filter.unwrap_or_else(|| auto_filter_hz(cfg.rate, 0.0)),
        )?;
        let center = proto::set_freq(c, ppm_corrected(cfg.center, cfg.ppm))? as f64;
        proto::set_gains(c, gain)?;
        let bias_on = cfg.bias && board_has_bias_tee(board);
        if bias_on {
            proto::set_antenna_power(c, true)?;
        }
        if let Err(e) = proto::set_mode(c, MODE_RX) {
            if bias_on {
                let _ = proto::set_antenna_power(c, false);
            }
            return Err(e);
        }
        let feed = Feed::new(name, feed::DEFAULT_QUEUE);
        let reader = Reader::bytes(
            feed,
            "onair-hackrf",
            stream,
            feed::cs8_converter(),
            Duration::from_secs(3),
        )?;
        let center = if cfg.ppm == 0.0 { center } else { cfg.center };
        Ok(HackRfSource {
            ctl: Arc::new(Mutex::new(ctl)),
            reader,
            board,
            cfg,
            center,
            agc,
            bias_on,
        })
    }

    /// The board id the radio reported (-1 = not known).
    pub fn board(&self) -> i32 {
        self.board
    }

    /// Samples dropped because `read` did not keep up.
    pub fn dropped_samples(&self) -> u64 {
        self.reader.feed.queue.dropped()
    }

    /// The gain stages in use.
    pub fn gains(&self) -> GainSetting {
        match &self.agc {
            Some(a) => a.gain,
            None => self.cfg.gain.unwrap_or_default(),
        }
    }

    /// Antenna power (One and Pro only).
    pub fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        if !board_has_bias_tee(self.board) {
            return Err(Error::Unsupported(format!(
                "{} has no antenna power",
                board_name(self.board)
            )));
        }
        proto::set_antenna_power(lock(&self.ctl).as_mut(), on)?;
        self.bias_on = on;
        Ok(())
    }

    /// The baseband filter in Hz; None = automatic.
    pub fn set_filter(&mut self, hz: Option<u32>) -> Result<()> {
        let bw = hz.unwrap_or_else(|| auto_filter_hz(self.cfg.rate, 0.0));
        proto::set_filter(lock(&self.ctl).as_mut(), bw)?;
        self.cfg.filter = hz;
        Ok(())
    }
}

fn short_serial(s: &str) -> &str {
    let s = s.trim_start_matches('0');
    &s[s.len().saturating_sub(4)..]
}

impl Source for HackRfSource {
    fn sample_rate(&self) -> f64 {
        self.cfg.rate
    }

    fn center_frequency(&self) -> Hz {
        self.center
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let hz = proto::set_freq(lock(&self.ctl).as_mut(), ppm_corrected(f, self.cfg.ppm))?;
        self.center = if self.cfg.ppm == 0.0 { hz as f64 } else { f };
        Ok(self.center)
    }

    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        match db {
            None => {
                let start = self.gains();
                self.agc = Some(SoftAgc::new(
                    AutoGainConfig::default(),
                    start,
                    (self.cfg.rate / 20.0) as usize,
                ));
                self.cfg.gain = None;
                Ok(())
            }
            Some(db) => {
                let g = gain_for_total(if db.is_finite() { db.round() as i32 } else { 0 });
                proto::set_gains(lock(&self.ctl).as_mut(), g)?;
                self.agc = None;
                self.cfg.gain = Some(g);
                Ok(())
            }
        }
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let n = self.reader.feed.read(out)?;
        if let Some(a) = self.agc.as_mut()
            && let Some(g) = a.feed(&out[..n])
            && let Err(e) = proto::set_gains(lock(&self.ctl).as_mut(), g)
        {
            log::warn!("{}: automatic gain: {e}", self.reader.feed.name);
        }
        Ok(n)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        let g = self.gains();
        self.reader.feed.describe(&format!(
            "{:.1} Msps, LNA {} VGA {}{}{}",
            self.cfg.rate / 1e6,
            g.lna,
            g.vga,
            if g.amp { " amp" } else { "" },
            if self.agc.is_some() { " auto" } else { "" }
        ))
    }
}

impl Drop for HackRfSource {
    fn drop(&mut self) {
        self.reader.stop();
        let mut c = lock(&self.ctl);
        let _ = proto::set_mode(c.as_mut(), MODE_OFF);
        if self.bias_on {
            // antenna power never stays on after OnAir stops using the radio
            let _ = proto::set_antenna_power(c.as_mut(), false);
        }
    }
}

// ---- transmit ---------------------------------------------------------------------------------------------------------------------

/// Transmit settings read from the arguments.
#[derive(Debug, Clone, PartialEq)]
pub struct TxConfig {
    pub rate: f64,
    pub center: Hz,
    pub txvga: f32,
    pub amp: bool,
    pub filter: Option<u32>,
    pub ppm: f64,
}

impl TxConfig {
    pub fn from_args(a: &Args, rate: f64) -> Result<TxConfig> {
        let rate = a.num_or("rate", rate)?;
        if !(2e6..=20e6).contains(&rate) {
            return Err(Error::Unsupported(format!(
                "HackRF transmits at 2 to 20 Msps, not {:.3} Msps",
                rate / 1e6
            )));
        }
        Ok(TxConfig {
            rate,
            center: a.num_or("freq", 0.0)?,
            txvga: a.num_or("txvga", 0.0)? as f32,
            amp: a.flag_or("amp", false)?,
            filter: a.num("bbfilter")?.map(|f| f.clamp(0.0, 4e9) as u32),
            ppm: a.num_or("ppm", 0.0)?,
        })
    }
}

/// A HackRF transmitting. Opened in transceiver mode 2 with the settings
/// given; `finish` and drop switch the transmitter and the amplifier off.
pub struct HackRfSink {
    ctl: Box<dyn Control>,
    out: Box<dyn ByteSink>,
    cfg: TxConfig,
    center: Hz,
    buf: Vec<u8>,
    on: bool,
    name: String,
}

/// Bytes per bulk OUT transfer.
const TX_CHUNK: usize = 65_536;

impl HackRfSink {
    pub fn open(args: &Args, rate: f64) -> Result<HackRfSink> {
        let cfg = TxConfig::from_args(args, rate)?;
        let found = crate::usb::find(&IDS);
        let f = crate::usb::pick(
            &found,
            args.get("serial"),
            args.num_or("index", 0.0)? as usize,
            "HackRF",
        )?;
        let name = format!("HackRF {} (TX)", short_serial(&f.serial));
        let dev = UsbDev::open(f, 0, &name)?;
        let out = dev.bulk_out(TX_ENDPOINT, 4)?;
        Self::start(Box::new(dev), out, name, cfg)
    }

    pub fn start(
        mut ctl: Box<dyn Control>,
        out: Box<dyn ByteSink>,
        name: String,
        cfg: TxConfig,
    ) -> Result<HackRfSink> {
        let c = ctl.as_mut();
        let r = (|| {
            proto::set_rate(c, cfg.rate)?;
            proto::set_filter(
                c,
                cfg.filter.unwrap_or_else(|| auto_filter_hz(cfg.rate, 0.0)),
            )?;
            let f = proto::set_freq(c, ppm_corrected(cfg.center, cfg.ppm).floor())?;
            proto::set_txvga(c, cfg.txvga)?;
            proto::set_amp(c, cfg.amp)?;
            proto::set_mode(c, MODE_TX)?;
            Ok::<u64, Error>(f)
        })();
        let f = match r {
            Ok(f) => f,
            Err(e) => {
                let _ = proto::set_mode(c, MODE_OFF);
                let _ = proto::set_amp(c, false);
                return Err(e);
            }
        };
        Ok(HackRfSink {
            ctl,
            out,
            center: if cfg.ppm == 0.0 { f as f64 } else { cfg.center },
            cfg,
            buf: Vec::with_capacity(TX_CHUNK),
            on: true,
            name,
        })
    }

    fn off(&mut self) {
        if self.on {
            let _ = proto::set_mode(self.ctl.as_mut(), MODE_OFF);
            let _ = proto::set_amp(self.ctl.as_mut(), false);
            self.on = false;
        }
    }
}

impl Sink for HackRfSink {
    fn sample_rate(&self) -> f64 {
        self.cfg.rate
    }

    fn center_frequency(&self) -> Hz {
        self.center
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let hz = proto::set_freq(self.ctl.as_mut(), ppm_corrected(f, self.cfg.ppm).floor())?;
        self.center = if self.cfg.ppm == 0.0 { hz as f64 } else { f };
        Ok(self.center)
    }

    fn set_gain(&mut self, db: f32) -> Result<()> {
        proto::set_txvga(self.ctl.as_mut(), db)?;
        self.cfg.txvga = db;
        Ok(())
    }

    fn write(&mut self, iq: &[Complex32]) -> Result<usize> {
        if !self.on {
            return Err(Error::Device(format!("{}: not transmitting", self.name)));
        }
        let mut taken = 0;
        for chunk in iq.chunks(TX_CHUNK / 2) {
            self.buf.clear();
            tx_pack(chunk, &mut self.buf);
            let mut sent = 0;
            while sent < self.buf.len() {
                let n = self
                    .out
                    .send(&self.buf[sent..])
                    .map_err(|e| Error::Device(format!("{}: {e}", self.name)))?;
                if n == 0 {
                    break;
                }
                sent += n;
            }
            // whole samples only: a partial pair is not counted as taken
            taken += sent / 2;
            if sent < self.buf.len() {
                break;
            }
        }
        Ok(taken)
    }

    fn finish(&mut self) -> Result<()> {
        let r = self
            .out
            .flush()
            .map_err(|e| Error::Device(format!("{}: {e}", self.name)));
        self.off();
        r
    }

    fn describe(&self) -> String {
        format!(
            "{}: {:.1} Msps, TX VGA {} dB{}",
            self.name,
            self.cfg.rate / 1e6,
            self.cfg.txvga,
            if self.cfg.amp { ", amp" } else { "" }
        )
    }
}

impl Drop for HackRfSink {
    fn drop(&mut self) {
        let _ = self.out.flush();
        self.off();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::usb::fake::{ChanStream, Log, Req, VecSink, log_of};
    use std::sync::mpsc;
    use std::time::Instant;

    /// A fake HackRF: answers the board id and gain requests, logs everything.
    pub struct FakeHackRf {
        pub log: Log,
        pub board: u8,
        pub refuse_gain: bool,
    }

    impl Control for FakeHackRf {
        fn vendor_in(
            &mut self,
            request: u8,
            value: u16,
            index: u16,
            len: usize,
        ) -> std::result::Result<Vec<u8>, String> {
            lock(&self.log).push(Req {
                dir_in: true,
                request,
                value,
                index,
                data: vec![],
            });
            Ok(match request {
                req::BOARD_ID_READ => vec![self.board],
                req::VERSION_STRING_READ => b"2024.02.1".to_vec(),
                req::SET_LNA_GAIN | req::SET_VGA_GAIN | req::SET_TXVGA_GAIN => {
                    vec![u8::from(!self.refuse_gain)]
                }
                _ => vec![0; len.min(1)],
            })
        }
        fn vendor_out(
            &mut self,
            request: u8,
            value: u16,
            index: u16,
            data: &[u8],
        ) -> std::result::Result<(), String> {
            lock(&self.log).push(Req {
                dir_in: false,
                request,
                value,
                index,
                data: data.to_vec(),
            });
            Ok(())
        }
    }

    fn fake(board: u8) -> (Box<FakeHackRf>, Log) {
        let log = Log::default();
        (
            Box::new(FakeHackRf {
                log: log.clone(),
                board,
                refuse_gain: false,
            }),
            log,
        )
    }

    fn find(log: &[Req], r: u8) -> Vec<&Req> {
        log.iter().filter(|x| x.request == r).collect()
    }

    #[test]
    fn filters_rates_and_packing() {
        assert_eq!(filter_below(5_000_000), 5_000_000);
        assert_eq!(filter_below(4_999_999), 3_500_000);
        assert_eq!(filter_below(1), 1_750_000);
        assert_eq!(filter_above(29e6), 28_000_000);
        assert_eq!(auto_filter_hz(10e6, 0.0), 5_000_000);
        assert_eq!(auto_filter_hz(8e6, 6.0), 5_000_000);
        assert_eq!(auto_filter_hz(8e6, 0.0), 3_500_000);
        assert_eq!(auto_filter_hz(2e6, 8.0), 1_750_000);
        assert_eq!(rate_fraction(10e6), (10_000_000, 1));
        assert_eq!(rate_fraction(8e6 / 3.0), (8_000_000, 3));
        assert_eq!(ppm_corrected(100e6, 0.0), 100e6);
        assert!((ppm_corrected(100e6, 10.0) - 99_999_000.01).abs() < 0.1);
        let mut v = Vec::new();
        tx_pack(
            &[
                Complex32::new(1.0, -1.0),
                Complex32::new(2.0, f32::NAN),
                Complex32::new(0.5, -0.003),
            ],
            &mut v,
        );
        assert_eq!(v, vec![127, 129, 127, 0, 64, 0]);
        assert_eq!(board_name(4), "HackRF One");
        assert_eq!(board_range(3), (50e6, 4e9));
        assert!(board_has_bias_tee(5) && !board_has_bias_tee(3));
    }

    #[test]
    fn args_to_config() {
        let c = RxConfig::from_args(
            &Args::parse("lna=24,vga=30,amp=on,bias=1,bbfilter=7e6"),
            2.4e6,
        )
        .unwrap();
        assert_eq!(
            c.gain,
            Some(GainSetting {
                lna: 24,
                vga: 30,
                amp: true
            })
        );
        assert!(c.bias);
        assert_eq!(c.filter, Some(7_000_000));
        assert_eq!(c.rate, 2.4e6);
        let c = RxConfig::from_args(&Args::parse("gain=70,amp=off"), 48e3).unwrap();
        assert_eq!(c.rate, 2e6);
        assert!(!c.gain.unwrap().amp);
        assert_eq!(
            RxConfig::from_args(&Args::parse(""), 30e6).unwrap().gain,
            None
        );
        assert!(TxConfig::from_args(&Args::parse(""), 1e6).is_err());
        let t = TxConfig::from_args(&Args::parse("txvga=20,amp=1,freq=433.92M"), 2e6).unwrap();
        assert_eq!((t.txvga, t.amp, t.center), (20.0, true, 433.92e6));
    }

    #[test]
    fn receive_setup_stream_and_shutdown() {
        let (dev, log) = fake(2);
        let (tx, rx) = mpsc::channel();
        let cfg =
            RxConfig::from_args(&Args::parse("lna=37,vga=33,bias=on,freq=433.92M"), 10e6).unwrap();
        let mut s =
            HackRfSource::start(dev, Box::new(ChanStream(rx)), "HackRF 925f".into(), cfg).unwrap();
        assert_eq!(s.board(), 2);
        assert!(
            s.describe()
                .starts_with("HackRF One 925f (10.0 Msps, LNA 37 VGA 33"),
            "{}",
            s.describe()
        );
        let l = log_of(&log);
        let rate = find(&l, req::SAMPLE_RATE_SET);
        assert_eq!(rate[0].data, [0x80, 0x96, 0x98, 0, 1, 0, 0, 0]);
        let filt = find(&l, req::BASEBAND_FILTER_SET);
        assert_eq!(
            (filt[0].value, filt[0].index),
            ((5_000_000u32 & 0xffff) as u16, (5_000_000u32 >> 16) as u16)
        );
        let f = find(&l, req::SET_FREQ);
        assert_eq!(f[0].data, [0xb1, 1, 0, 0, 192, 9, 14, 0]);
        assert_eq!(find(&l, req::SET_LNA_GAIN)[0].index, 32);
        assert_eq!(find(&l, req::SET_VGA_GAIN)[0].index, 32);
        assert_eq!(find(&l, req::ANTENNA_ENABLE)[0].value, 1);
        assert_eq!(
            find(&l, req::SET_TRANSCEIVER_MODE).last().unwrap().value,
            MODE_RX
        );

        tx.send(vec![0x7f, 0x80, 0x00, 0x40]).unwrap();
        let mut buf = vec![Complex32::default(); 16];
        let until = Instant::now() + Duration::from_secs(5);
        let mut got = Vec::new();
        while got.len() < 2 && Instant::now() < until {
            let n = s.read(&mut buf).unwrap();
            got.extend_from_slice(&buf[..n]);
        }
        assert_eq!(
            got,
            vec![
                Complex32::new(127.0 / 128.0, -1.0),
                Complex32::new(0.0, 0.5)
            ]
        );

        assert_eq!(
            s.set_center_frequency(1_090_000_000.5).unwrap(),
            1_090_000_000.0
        );
        s.set_gain(Some(70.0)).unwrap();
        assert_eq!(s.gains(), gain_for_total(70));
        s.set_gain(None).unwrap();
        assert!(s.describe().contains("auto"));
        drop(s);
        let l = log_of(&log);
        let modes = find(&l, req::SET_TRANSCEIVER_MODE);
        assert_eq!(modes.last().unwrap().value, MODE_OFF);
        assert_eq!(find(&l, req::ANTENNA_ENABLE).last().unwrap().value, 0);
    }

    #[test]
    fn rad1o_has_no_antenna_power_and_refused_gain_is_an_error() {
        let (dev, log) = fake(3);
        let (_tx, rx) = mpsc::channel();
        let cfg = RxConfig::from_args(&Args::parse("bias=on,gain=30"), 2e6).unwrap();
        let mut s =
            HackRfSource::start(dev, Box::new(ChanStream(rx)), "HackRF x".into(), cfg).unwrap();
        assert!(find(&log_of(&log), req::ANTENNA_ENABLE).is_empty());
        assert!(matches!(s.set_bias_tee(true), Err(Error::Unsupported(_))));
        drop(s);
        let (mut dev, _log) = fake(2);
        dev.refuse_gain = true;
        let (_tx, rx) = mpsc::channel();
        let cfg = RxConfig::from_args(&Args::parse("gain=30"), 2e6).unwrap();
        assert!(HackRfSource::start(dev, Box::new(ChanStream(rx)), "HackRF".into(), cfg).is_err());
    }

    #[test]
    fn unplug_is_a_device_error() {
        let (dev, _log) = fake(2);
        let (tx, rx) = mpsc::channel::<Vec<u8>>();
        let cfg = RxConfig::from_args(&Args::parse("gain=30"), 2e6).unwrap();
        let mut s =
            HackRfSource::start(dev, Box::new(ChanStream(rx)), "HackRF".into(), cfg).unwrap();
        drop(tx);
        let mut buf = vec![Complex32::default(); 16];
        let until = Instant::now() + Duration::from_secs(5);
        loop {
            match s.read(&mut buf) {
                Err(Error::Device(m)) => {
                    assert!(m.contains("unplugged"));
                    break;
                }
                _ if Instant::now() > until => panic!("no error"),
                _ => std::thread::sleep(Duration::from_millis(5)),
            }
        }
    }

    #[test]
    fn transmit_through_sink() {
        let (dev, log) = fake(2);
        let got = Arc::new(Mutex::new(Vec::new()));
        let out = VecSink {
            got: got.clone(),
            cap: 10,
        };
        let cfg = TxConfig::from_args(&Args::parse("txvga=30,amp=on,freq=433.92M"), 2e6).unwrap();
        let mut s = HackRfSink::start(dev, Box::new(out), "HackRF (TX)".into(), cfg).unwrap();
        let l = log_of(&log);
        assert_eq!(find(&l, req::SET_TXVGA_GAIN)[0].index, 30);
        assert_eq!(find(&l, req::AMP_ENABLE)[0].value, 1);
        assert_eq!(find(&l, req::SET_TRANSCEIVER_MODE)[0].value, MODE_TX);
        assert_eq!(s.center_frequency(), 433.92e6);
        // the fake takes 10 bytes: 5 samples, then nothing
        let x = vec![Complex32::new(0.5, -0.5); 8];
        assert_eq!(s.write(&x).unwrap(), 5);
        assert_eq!(s.write(&x).unwrap(), 0);
        assert_eq!(lock(&got).len(), 10);
        assert_eq!(lock(&got)[..2], [64, 192]);
        s.set_gain(40.0).unwrap();
        s.finish().unwrap();
        assert!(s.write(&x).is_err());
        let l = log_of(&log);
        assert_eq!(
            find(&l, req::SET_TRANSCEIVER_MODE).last().unwrap().value,
            MODE_OFF
        );
        assert_eq!(find(&l, req::AMP_ENABLE).last().unwrap().value, 0);
    }
}
