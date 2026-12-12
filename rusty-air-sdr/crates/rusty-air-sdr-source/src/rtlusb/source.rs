// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::usbhost::{self, OpenError, UsbInfo};

impl RtlUsbSource {
    /// Opens dongle number `index` (see [`list_rtl_devices`]) with the default settings (2.4 Msps, 100 MHz, automatic gain).
    pub fn open(index: u32) -> Result<Self> {
        Self::open_with(index, RtlUsbConfig::default())
    }

    /// Opens dongle number `index`, sets it up and starts streaming.
    pub fn open_with(index: u32, cfg: RtlUsbConfig) -> Result<Self> {
        let (dev, stream, name) = open_device(index, &cfg)?;
        Self::start(dev, Box::new(stream), name, &cfg)
    }

    /// Sets up an opened driver and starts the reader thread on `stream`.
    pub(super) fn start(
        mut dev: Dev,
        stream: Box<dyn ByteStream>,
        name: String,
        cfg: &RtlUsbConfig,
    ) -> Result<Self> {
        let rate = cfg.sample_rate;
        let r = dev.set_sample_rate(rate);
        if r == -22 {
            return Err(Error::Unsupported(format!(
                "{name}: sample rate {rate} is not supported; use 225001..300000 or 900001..3200000"
            )));
        }
        if r < 0 {
            retry_once(&mut dev, "set sample rate", |d| d.set_sample_rate(rate))?;
        }
        if cfg.ppm != 0 {
            retry_once(&mut dev, "frequency correction", |d| {
                match d.set_freq_correction(cfg.ppm) {
                    -2 => 0,
                    r => r,
                }
            })?;
        }
        let freq = freq_u32(cfg.center);
        let tuner = dev.get_tuner_type();
        let (vendor, product) = {
            let (v, p) = dev.usb_strings();
            (
                String::from_utf8_lossy(v).trim().to_owned(),
                String::from_utf8_lossy(p).trim().to_owned(),
            )
        };
        let mut radio = RtlRadio {
            base: model::model_from_strings(&vendor, &product),
            settings: cfg.radio.clone(),
            ds: 0,
            agc: true, // written once at open: the chip may start either way
            offset: false,
            notes: Vec::new(),
        };
        apply_radio(&mut dev, &mut radio, tuner, f64::from(freq))?;
        retry_once(&mut dev, "tune", |d| d.set_center_freq(freq))?;
        apply_gain(&mut dev, cfg.gain)?;
        dev.reset_buffer();
        log::info!(
            "{name}: opened ({}), {} S/s, {:.3} MHz",
            tuner_name(tuner),
            dev.get_sample_rate(),
            f64::from(freq) / 1e6
        );
        let settings = Settings {
            rate,
            real_rate: dev.get_sample_rate(),
            freq: dev.get_center_freq(),
        };
        let shared = Arc::new(Shared {
            name,
            tuner,
            queue: SampleQueue::new(cfg.buffer_samples),
            dev: Mutex::new(Some(dev)),
            settings: Mutex::new(settings),
            radio: Mutex::new(radio),
            down: Mutex::new(None),
            stop: AtomicBool::new(false),
            stall_timeout: cfg.stall_timeout,
        });
        let sh = Arc::clone(&shared);
        let thread = std::thread::Builder::new()
            .name("rusty-air-sdr-rtlusb".into())
            .spawn(move || reader(sh, stream))?;
        Ok(RtlUsbSource {
            shared,
            thread: Some(thread),
        })
    }

    /// Runs `f` on the driver (never while the reader waits: it does not take this lock).
    fn with_dev<R>(&self, f: impl FnOnce(&mut Dev) -> Result<R>) -> Result<R> {
        let mut g = lock(&self.shared.dev);
        match g.as_mut() {
            Some(d) => f(d),
            None => Err(Error::Device(format!("{}: closed", self.shared.name))),
        }
    }

    /// Samples dropped because `read` did not keep up.
    pub fn dropped_samples(&self) -> u64 {
        self.shared.queue.dropped()
    }

    /// Samples waiting in the queue.
    pub fn buffered(&self) -> usize {
        self.shared.queue.len()
    }

    /// The tuner chip found at open.
    pub fn tuner(&self) -> Tuner {
        self.shared.tuner
    }

    /// Asks for a new sample rate; returns the rate in use. The queue is emptied.
    pub fn set_sample_rate(&mut self, rate: f64) -> Result<f64> {
        if !(rate.is_finite() && rate >= 1.0 && rate <= f64::from(u32::MAX)) {
            return Err(Error::Device(format!("RTL-SDR: bad sample rate {rate}")));
        }
        let r = rate.round() as u32;
        let real = self.with_dev(|d| {
            retry_once(d, "set sample rate", |d| d.set_sample_rate(r))?;
            d.reset_buffer();
            Ok(d.get_sample_rate())
        })?;
        let s = {
            let mut s = lock(&self.shared.settings);
            s.rate = r;
            s.real_rate = real;
            *s
        };
        self.shared.queue.clear();
        Ok(reported_rate(&s))
    }

    /// Frequency correction in ppm.
    pub fn set_ppm(&mut self, ppm: i32) -> Result<()> {
        // librtlsdr answers -2 when the value is already set: that is not an error.
        self.with_dev(|d| {
            retry_once(d, "frequency correction", |d| {
                match d.set_freq_correction(ppm) {
                    -2 => 0,
                    r => r,
                }
            })
        })
        .map(|_| ())
    }

    /// Antenna power (bias-T on GPIO 0; RTL-SDR Blog V3 / V4).
    pub fn set_bias_tee(&mut self, on: bool) -> Result<()> {
        self.with_dev(|d| retry_once(d, "bias tee", |d| d.set_bias_tee(on)))
            .map(|_| ())
    }
}

/// Direct sampling, offset tuning and the RTL AGC for frequency `f` (port
/// of the C++ `RtlSource::configure`). Only what changed is written.
fn apply_radio(d: &mut Dev, r: &mut RtlRadio, tuner: Tuner, f: f64) -> Result<()> {
    let m = model::effective_model(r.base, tuner, &r.settings);
    let ds = model::direct_mode(m, tuner, r.settings.direct_sampling, f);
    if ds != r.ds {
        retry_once(d, "direct sampling", |d| d.set_direct_sampling(ds))?;
        log::info!(
            "RTL-SDR: direct sampling {} at {:.3} MHz",
            ["off", "on (I input)", "on (Q input)"][ds.clamp(0, 2) as usize],
            f / 1e6
        );
        r.ds = ds;
        if ds != 0 {
            r.offset = false; // refused while direct sampling is on
        }
    }
    let want_offset = r.settings.offset_tuning && model::offset_capable(tuner) && ds == 0;
    if want_offset != r.offset {
        retry_once(d, "offset tuning", |d| d.set_offset_tuning(want_offset))?;
        r.offset = want_offset;
    }
    if r.settings.rtl_agc != r.agc {
        let on = r.settings.rtl_agc;
        retry_once(d, "RTL AGC", |d| d.set_agc_mode(on))?;
        r.agc = on;
    }
    r.notes = model::notes(tuner, m, ds, f);
    Ok(())
}

/// A ppm value for the RTL2832 (whole ppm, -1000..=1000).
fn ppm_i32(ppm: f64) -> i32 {
    if ppm.is_finite() {
        ppm.round().clamp(-1000.0, 1000.0) as i32
    } else {
        0
    }
}

impl Source for RtlUsbSource {
    fn sample_rate(&self) -> f64 {
        reported_rate(&lock(&self.shared.settings))
    }

    fn center_frequency(&self) -> Hz {
        f64::from(lock(&self.shared.settings).freq)
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        let hz = freq_u32(f);
        let tuner = self.shared.tuner;
        let mut radio = lock(&self.shared.radio);
        let used = self.with_dev(|d| {
            apply_radio(d, &mut radio, tuner, f64::from(hz))?;
            retry_once(d, "tune", |d| d.set_center_freq(hz))?;
            Ok(d.get_center_freq())
        })?;
        lock(&self.shared.settings).freq = used;
        // the samples that wait are from the old frequency: the spectrum
        // must show the new one at once
        self.shared.queue.clear();
        Ok(f64::from(used))
    }

    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        self.with_dev(|d| apply_gain(d, db))
    }

    /// The LNA, the mixer and the VGA of an R820T / R828D by their steps
    /// (0..15); another tuner has only the one gain.
    fn gain_stages(&self) -> Vec<rusty_air_sdr_core::GainStage> {
        let Ok(Some((l, m, v))) = self.with_dev(|d| Ok(d.get_tuner_stage_gains())) else {
            return Vec::new();
        };
        [
            ("rtl.lna", "LNA", l),
            ("rtl.mixer", "Mixer", m),
            ("rtl.vga", "VGA", v),
        ]
        .into_iter()
        .map(|(key, label, x)| {
            rusty_air_sdr_core::GainStage::new(key, label, (0.0, 15.0), 1.0, "", f32::from(x))
        })
        .collect()
    }

    fn set_gain_stage(&mut self, key: &str, value: f32) -> Result<()> {
        let x = if value.is_finite() {
            value.round().clamp(0.0, 15.0) as u8
        } else {
            0
        };
        self.with_dev(|d| {
            let (mut l, mut m, mut v) = match (key, d.get_tuner_stage_gains()) {
                ("rtl.lna" | "rtl.mixer" | "rtl.vga", Some(g)) => g,
                _ => return Err(Error::Unsupported(format!("RTL-SDR: gain stage {key}"))),
            };
            match key {
                "rtl.lna" => l = x,
                "rtl.mixer" => m = x,
                _ => v = x,
            }
            retry_once(d, "set gain stage", |d| d.set_tuner_stage_gains(l, m, v)).map(|_| ())
        })
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let n = self.shared.queue.pop_into(out);
        if n == 0
            && let Some(why) = lock(&self.shared.down).as_ref()
        {
            return Err(Error::Device(format!("{}: {why}", self.shared.name)));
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
        RtlUsbSource::set_bias_tee(self, on)
    }

    fn set_ppm(&mut self, ppm: f64) -> Result<()> {
        RtlUsbSource::set_ppm(self, ppm_i32(ppm))
    }

    fn apply_radio_settings(&mut self, s: &rusty_air_sdr_core::RadioSettings) -> Result<()> {
        let tuner = self.shared.tuner;
        let f = f64::from(lock(&self.shared.settings).freq);
        let mut radio = lock(&self.shared.radio);
        radio.settings = s.clone();
        self.with_dev(|d| apply_radio(d, &mut radio, tuner, f))
    }

    fn sample_rates(&self) -> Vec<f64> {
        RTL_RATES.to_vec()
    }

    fn notes(&self) -> Vec<String> {
        lock(&self.shared.radio).notes.clone()
    }

    fn describe(&self) -> String {
        let t = tuner_name(self.shared.tuner);
        let t = {
            let r = lock(&self.shared.radio);
            match model::effective_model(r.base, self.shared.tuner, &r.settings) {
                RtlModel::Generic => t.to_owned(),
                m => format!("{t}, {}", m.label()),
            }
        };
        match lock(&self.shared.down).as_ref() {
            None => format!("{} ({t})", self.shared.name),
            Some(w) => format!("{} ({t}, stopped: {w})", self.shared.name),
        }
    }
}

impl Drop for RtlUsbSource {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
        // the stream (and its endpoint) is gone; power the dongle down
        if let Some(d) = lock(&self.shared.dev).take() {
            drop(d.close());
        }
    }
}

// ---- enumeration and open --------------------------------------------------------------------------------------------------------------

/// The RTL2832U dongles, in a stable order (bus, then port).
fn rtl_device_infos() -> std::result::Result<Vec<(UsbInfo, &'static str)>, String> {
    Ok(usbhost::list()?
        .into_iter()
        .filter_map(|d| known_device(d.vendor_id, d.product_id).map(|n| (d, n)))
        .collect())
}

fn info_name(d: &UsbInfo, known: &str) -> String {
    device_name(
        known,
        d.manufacturer.as_deref(),
        d.product.as_deref(),
        d.serial.as_deref(),
    )
}

/// The RTL-SDR dongles connected now: index (for [`SourceKind::RtlUsb`](rusty_air_sdr_core::SourceKind)) and a name
/// such as "RTL-SDR Blog V4 (SN 00000001)". Empty when there are none or USB cannot be read.
pub fn list_rtl_devices() -> Vec<(u32, String)> {
    match rtl_device_infos() {
        Ok(v) => v
            .iter()
            .enumerate()
            .map(|(i, (d, n))| (i as u32, info_name(d, n)))
            .collect(),
        Err(e) => {
            log::warn!("{e}");
            Vec::new()
        }
    }
}

fn open_error(name: &str, what: &str, e: &OpenError) -> Error {
    let hint = if cfg!(windows) && e.kind != Some(nusb::ErrorKind::Busy) {
        "no access or wrong driver: install the WinUSB driver with Zadig (Options > List All Devices, pick \"Bulk-In, Interface (Interface 0)\" of the dongle)".to_owned()
    } else {
        usbhost::access_hint(e, "dongle")
    };
    Error::Device(format!("{name}: {what}: {e}; {hint}"))
}

/// Opens, claims interface 0 and runs the driver's open.
fn open_device(index: u32, cfg: &RtlUsbConfig) -> Result<(Dev, NusbStream, String)> {
    let mut tries = 0;
    loop {
        tries += 1;
        let infos = rtl_device_infos().map_err(Error::Device)?;
        let Some((info, known)) = infos.get(index as usize) else {
            return Err(Error::Device(if infos.is_empty() {
                "no RTL-SDR found on USB".to_owned()
            } else {
                format!(
                    "no RTL-SDR number {index} on USB ({} found, numbered from 0)",
                    infos.len()
                )
            }));
        };
        let name = info_name(info, known);
        let device = info
            .open()
            .map_err(|e| open_error(&name, "cannot open", &e))?;
        let iface = usbhost::claim(&device, 0)
            .map_err(|e| open_error(&name, "cannot claim interface 0", &e))?;
        let reset_requested = Arc::new(AtomicBool::new(false));
        let usb = NusbTransfer {
            device,
            iface: iface.clone(),
            reset_requested: Arc::clone(&reset_requested),
        };
        let dev = match RtlSdr::open(AnyUsb(Box::new(usb))) {
            Ok(d) => d,
            Err((-95, _)) => {
                return Err(Error::Unsupported(format!(
                    "{name}: its tuner (FC0012 or FC2580) is not supported"
                )));
            }
            Err((r, _)) => {
                return Err(Error::Device(format!(
                    "{name}: initialisation failed ({r})"
                )));
            }
        };
        // The driver reset the dongle: this handle is dead, the dongle comes back after re-enumeration.
        if reset_requested.load(Ordering::Relaxed) && tries < 3 {
            log::warn!("{name}: reset after its first register write failed; opening it again");
            drop(dev);
            std::thread::sleep(Duration::from_millis(500));
            continue;
        }
        let ep = iface
            .endpoint::<nusb::transfer::Bulk, nusb::transfer::In>(BULK_ENDPOINT)
            .map_err(|e| open_error(&name, "cannot open the sample endpoint 0x81", &e.into()))?;
        let (transfers, size) = transfer_plan(cfg);
        let stream = NusbStream { ep, transfers, size };
        return Ok((dev, stream, name));
    }
}

/// Bytes per bulk transfer and transfers kept queued for `cfg`. A transfer
/// is at most `cfg.transfer_size` and at most about 11 ms of samples: at a
/// low rate a full-size transfer would hold 100 ms or more (49 152 bytes
/// are 102 ms at 240 kS/s), so the samples came in lumps and the spectrum,
/// the waterfall and the sound jerked. The queue holds at least as much
/// time as `cfg.transfers` full-size transfers at 2.4 MS/s (150 ms).
pub(super) fn transfer_plan(cfg: &RtlUsbConfig) -> (usize, usize) {
    let most = (cfg.transfer_size.max(512) / 512) * 512;
    let rate = f64::from(cfg.sample_rate.max(1));
    // two bytes (I and Q) per sample, rounded up to whole USB packets
    let short = ((rate * 2.0 * 0.011 / 512.0).ceil() as usize).max(1) * 512;
    let size = most.min(short);
    let queued_s = cfg.transfers.clamp(1, 64) as f64 * most as f64 / (2.0 * 2_400_000.0);
    let need = (queued_s * rate * 2.0 / size as f64).ceil() as usize;
    (need.max(cfg.transfers).clamp(1, 64), size)
}
