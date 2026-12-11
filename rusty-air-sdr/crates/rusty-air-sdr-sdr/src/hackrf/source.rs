// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

pub(super) fn out_req(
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
pub(super) fn gain_req(c: &mut dyn Control, what: &str, r: u8, value: u16) -> Result<()> {
    match c.vendor_in(r, 0, value, 1) {
        Ok(v) if v.first().copied().unwrap_or(0) != 0 => Ok(()),
        Ok(_) => Err(Error::Device(format!(
            "HackRF: {what}: the radio refused it"
        ))),
        Err(e) => Err(Error::Device(format!("HackRF: {what}: {e}"))),
    }
}

impl RxConfig {
    pub fn from_args(a: &Args, rate: f64) -> Result<RxConfig> {
        let rate = a.num_or("rate", rate)?;
        let rate = if rate.is_finite() {
            rate.clamp(2e6, 20e6)
        } else {
            10e6
        };
        // the amplifier is on only when the user wrote `amp=on`
        let amp = a.flag_or("amp", false)?;
        let gain = match (a.num("gain")?, a.num("lna")?, a.num("vga")?) {
            (Some(t), _, _) => Some(gain_for_total(t.round() as i32, amp)),
            (None, None, None) => None,
            (None, l, v) => Some(GainSetting {
                lna: l.unwrap_or(16.0).round() as i32,
                vga: v.unwrap_or(20.0).round() as i32,
                amp,
            }),
        };
        Ok(RxConfig {
            rate,
            center: a.num_or("freq", 100e6)?,
            gain,
            amp,
            bias: a.flag_or("bias", false)?,
            filter: a.num("bbfilter")?.map(|f| f.clamp(0.0, 4e9) as u32),
            ppm: a.num_or("ppm", 0.0)?,
        })
    }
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
                gain_for_total(40, cfg.amp),
                (cfg.rate / 20.0) as usize,
            )
        });
        let gain = GainSetting {
            amp: cfg.amp,
            ..cfg.gain.unwrap_or_else(|| gain_for_total(40, cfg.amp))
        };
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
            "rusty-air-sdr-hackrf",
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
            None => GainSetting {
                amp: self.cfg.amp,
                ..self.cfg.gain.unwrap_or_default()
            },
        }
    }

    /// The RF amplifier (+14 dB). Only the user's own switch calls this.
    pub fn set_amp(&mut self, on: bool) -> Result<()> {
        proto::set_amp(lock(&self.ctl).as_mut(), on)?;
        self.cfg.amp = on;
        if let Some(g) = self.cfg.gain.as_mut() {
            g.amp = on;
        }
        if let Some(a) = self.agc.as_mut() {
            a.gain.amp = on;
        }
        Ok(())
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
