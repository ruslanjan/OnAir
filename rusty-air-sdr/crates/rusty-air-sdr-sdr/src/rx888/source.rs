// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// The RX888 protocol is that of the MIT-licensed SDDC_Driver (ik1xpv's
// ExtIO_sddc / libsddc).

use super::*;

impl Rx888Source {
    pub fn open(args: &Args, rate: f64) -> Result<Rx888Source> {
        let cfg = Config::from_args(args, rate)?;
        let serial = args.get("serial");
        let index = args.num_or("index", 0.0)? as usize;
        let found = list();
        let mut f = crate::usb::pick(&found, serial, index, "RX888 MkII")?.clone();
        if f.pid == PID_BOOT {
            f = upload(&f, args)?;
        }
        let name = format!(
            "RX888 MkII {}",
            &f.serial[f.serial.len().saturating_sub(4)..]
        );
        let dev = UsbDev::open(&f, 0, &name)?;
        let stream = dev.bulk_in(BULK_EP, 32, TRANSFER_BYTES)?;
        Self::start(Box::new(dev), stream, name, cfg)
    }

    /// Sets up the radio behind `ctl` and starts the reader on `stream`.
    pub fn start(
        mut ctl: Box<dyn Control>,
        stream: Box<dyn feed::ByteStream>,
        name: String,
        cfg: Config,
    ) -> Result<Rx888Source> {
        let c = ctl.as_mut();
        // a stream left running by another program is stopped
        let _ = c.vendor_out(req::STOP_FX3, 0, 0, &[0]);
        let info = c
            .vendor_in(req::TEST_FX3, 0, 0, 4)
            .map_err(|e| Error::Device(format!("RX888 MkII: the radio did not answer ({e})")))?;
        let model = info.first().copied().unwrap_or(0);
        if model != MODEL_MK2 {
            return Err(Error::Unsupported(format!(
                "RX888: the radio reports SDDC model {model} (an RX888 MkII is 4): RustyAirSDR drives the RX888 MkII only"
            )));
        }
        let firmware = (
            info.get(1).copied().unwrap_or(0),
            info.get(2).copied().unwrap_or(0),
        );
        let ddc = Arc::new(Mutex::new(Ddc {
            ddc: RealDdc::default(),
            conj: false,
            rand: cfg.rand,
            carry: None,
            buf: Vec::new(),
        }));
        let p = cfg.plan;
        lock(&ddc).ddc.design(p.decim);
        let mut set = Set::default();
        // SDDC RadioHandler::Open: the HF path before START_ADC
        switch_input(c, &cfg, &mut set, false)?;
        out(
            c,
            req::START_ADC,
            0,
            0,
            &p.adc_hz.to_le_bytes(),
            "the ADC clock was refused",
        )?;
        let feed = Feed::new(name, (p.out_hz / 4.0).max(65536.0) as usize);
        let d2 = Arc::clone(&ddc);
        let conv: feed::Converter = Box::new(move |b: &[u8], o: &mut Vec<Complex32>| {
            let mut g = lock(&d2);
            let Ddc {
                ddc,
                conj,
                rand,
                carry,
                buf,
            } = &mut *g;
            buf.clear();
            let mut b = b;
            if let Some(lo) = carry.take() {
                if let Some((&hi, rest)) = b.split_first() {
                    buf.push(i16::from_le_bytes([lo, hi]));
                    b = rest;
                } else {
                    *carry = Some(lo);
                }
            }
            let pairs = b.chunks_exact(2);
            if let [lo] = pairs.remainder() {
                *carry = Some(*lo);
            }
            buf.extend(pairs.map(|p| i16::from_le_bytes([p[0], p[1]])));
            ddc.process_s16(buf, *rand, o);
            if *conj {
                o.iter_mut().for_each(|c| *c = c.conj());
            }
        });
        let reader = Reader::bytes(feed, "rusty-air-sdr-rx888", stream, conv, Duration::from_secs(3))?;
        let mut s = Rx888Source {
            ctl,
            reader,
            ddc,
            center: cfg.center,
            cfg,
            set,
            firmware,
            stages: None,
        };
        s.apply()?;
        out(
            s.ctl.as_mut(),
            req::START_FX3,
            0,
            0,
            &[0],
            "the stream did not start",
        )?;
        Ok(s)
    }

    /// The SDDC firmware version (major, minor).
    pub fn firmware(&self) -> (u8, u8) {
        self.firmware
    }

    /// The input, the switches, the tuning and the gains for `self.center`.
    pub(super) fn apply(&mut self) -> Result<()> {
        let f = self.center.max(0.0);
        let vhf = self.cfg.vhf_for(f);
        let g = self.gains_in_use();
        let c = self.ctl.as_mut();
        if self.set.vhf != Some(vhf) {
            switch_input(c, &self.cfg, &mut self.set, vhf)?;
        }
        let w = self.cfg.gpio(vhf);
        if self.set.gpio != Some(w) {
            out(
                c,
                req::GPIO_FX3,
                0,
                0,
                &w.to_le_bytes(),
                "the switches could not be set",
            )?;
            self.set.gpio = Some(w);
        }
        let tune = crate::hackrf::ppm_corrected(f, self.cfg.ppm).max(0.0);
        {
            let mut d = lock(&self.ddc);
            let adc = f64::from(self.cfg.plan.adc_hz);
            d.conj = vhf;
            d.ddc
                .tune(adc, if vhf { IF_HZ } else { tune }, 1.0 / 32768.0);
        }
        if vhf {
            let hz = tune.round() as u64;
            if self.set.tune != Some(hz) {
                out(
                    c,
                    req::TUNER_TUNE,
                    0,
                    0,
                    &hz.to_le_bytes(),
                    "the tuner did not take the frequency",
                )?;
                self.set.tune = Some(hz);
            }
        }
        let mut set_arg = |a: u16, v: u16, have: &mut Option<u16>| -> Result<()> {
            if *have != Some(v) {
                out(
                    c,
                    req::SET_ARG,
                    v,
                    a,
                    &[0],
                    "a gain setting was not accepted",
                )?;
                *have = Some(v);
            }
            Ok(())
        };
        if vhf {
            set_arg(arg::R82XX_LNA, g.lna, &mut self.set.lna)?;
            set_arg(arg::R82XX_VGA, g.vga, &mut self.set.vga)?;
        } else {
            set_arg(arg::DAT31, g.dat31, &mut self.set.dat31)?;
            set_arg(arg::AD8340, g.ad8340, &mut self.set.ad8340)?;
        }
        Ok(())
    }
}

/// The HF <-> VHF switch in the order of SDDC (`RX888R2Radio::SetRFMode`).
fn switch_input(c: &mut dyn Control, cfg: &Config, set: &mut Set, vhf: bool) -> Result<()> {
    if vhf {
        out(
            c,
            req::SET_ARG,
            63,
            arg::DAT31,
            &[0],
            "VHF input: HF attenuator",
        )?;
        out(
            c,
            req::SET_ARG,
            1,
            arg::AD8340,
            &[0],
            "VHF input: HF IF gain",
        )?;
        let w = cfg.gpio(true);
        out(
            c,
            req::GPIO_FX3,
            0,
            0,
            &w.to_le_bytes(),
            "VHF input: antenna switch",
        )?;
        out(
            c,
            req::SET_ARG,
            0x83,
            arg::AD8340,
            &[0],
            "VHF input: HF VGA",
        )?;
        out(
            c,
            req::TUNER_INIT,
            0,
            0,
            &R828D_REF.to_le_bytes(),
            "VHF input: R828D reference clock",
        )?;
        *set = Set {
            gpio: Some(w),
            vhf: Some(true),
            dat31: Some(63),
            ad8340: Some(0x83),
            ..Set::default()
        };
    } else {
        // a cold radio may stall the first standby: the tuner is in standby then anyway
        if let Err(e) = c.vendor_out(req::TUNER_STANDBY, 0, 0, &[0])
            && set.vhf.is_some()
        {
            return Err(Error::Device(format!(
                "RX888 MkII: HF input: tuner standby ({e})"
            )));
        }
        let w = cfg.gpio(false);
        out(
            c,
            req::GPIO_FX3,
            0,
            0,
            &w.to_le_bytes(),
            "HF input: antenna switch",
        )?;
        *set = Set {
            gpio: Some(w),
            vhf: Some(false),
            ..Set::default()
        };
    }
    Ok(())
}

impl Drop for Rx888Source {
    fn drop(&mut self) {
        let _ = self.ctl.vendor_out(req::STOP_FX3, 0, 0, &[0]);
        self.reader.stop();
    }
}

impl Source for Rx888Source {
    fn sample_rate(&self) -> f64 {
        self.cfg.plan.out_hz
    }

    fn center_frequency(&self) -> Hz {
        self.center
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        if !(0.0..=1.75e9).contains(&f) {
            return Err(Error::Unsupported(format!(
                "RX888 MkII tunes {:.2} MHz to 1750 MHz",
                HF_MIN / 1e6
            )));
        }
        self.center = f;
        self.apply()?;
        Ok(f)
    }

    /// dB; None = 30 dB (the radio has no automatic gain).
    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        self.cfg.gain = db.map_or(30.0, f64::from);
        self.stages = None;
        self.apply()
    }

    fn gain_stages(&self) -> Vec<GainStage> {
        self.stage_list()
    }

    fn set_gain_stage(&mut self, key: &str, value: f32) -> Result<()> {
        self.set_stage(key, value)
    }

    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.reader.feed.read(out)
    }

    fn is_realtime(&self) -> bool {
        true
    }

    fn describe(&self) -> String {
        let p = self.cfg.plan;
        self.reader.feed.describe(&format!(
            "{} input, ADC {:.0} MHz / {}, firmware {}.{}",
            if self.set.vhf == Some(true) {
                "VHF"
            } else {
                "HF"
            },
            f64::from(p.adc_hz) / 1e6,
            p.decim,
            self.firmware.0,
            self.firmware.1
        ))
    }
}

/// The FX3s that are RX888 MkII radios or boot loaders. An app-mode
/// 04b4:00f1 whose name is not "RX888mk2" (a LimeSDR-USB) is left out.
pub fn list() -> Vec<Found> {
    crate::usb::find(&IDS)
        .into_iter()
        .filter(|f| f.pid == PID_BOOT || product_is_mk2(&f.product))
        .collect()
}

/// Loads the image into the boot loader `f` and waits for the radio to come
/// back as an RX888 MkII.
fn upload(f: &Found, args: &Args) -> Result<Found> {
    let path = args
        .get("firmware")
        .map(str::to_owned)
        .or_else(|| {
            ["RUSTYAIRSDR_RX888_FIRMWARE", "ONAIR_RX888_FIRMWARE"]
                .iter()
                .find_map(|k| std::env::var(k).ok().filter(|p| !p.is_empty()))
        })
        .ok_or_else(|| {
            Error::Device(
                "RX888 MkII: the radio needs its FX3 firmware (SDDC_FX3.img) each time it is plugged in; give its path with firmware=".into(),
            )
        })?;
    let image = std::fs::read(&path)
        .map_err(|e| Error::Device(format!("RX888 MkII: cannot read the firmware {path}: {e}")))?;
    let before: Vec<String> = list()
        .iter()
        .filter(|d| d.pid == PID_APP)
        .map(|d| format!("{:?}", d.info.place))
        .collect();
    {
        let mut dev = UsbDev::open(f, 0, "RX888 MkII boot loader")?;
        load_firmware(&mut dev, &image)?;
        log::info!("RX888 MkII: firmware loaded from {path}");
    }
    let deadline = Instant::now() + Duration::from_secs(8);
    while Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(200));
        if let Some(d) = list()
            .into_iter()
            .find(|d| d.pid == PID_APP && !before.contains(&format!("{:?}", d.info.place)))
        {
            return Ok(d);
        }
    }
    Err(Error::Device(
        "RX888 MkII: the firmware was loaded but the radio did not come back in time. Unplug it, plug it in again and try once more".into(),
    ))
}
