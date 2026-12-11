// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn short_serial(s: &str) -> &str {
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
                let db = if db.is_finite() { db.round() as i32 } else { 0 };
                let g = gain_for_total(db, self.cfg.amp);
                proto::set_gains(lock(&self.ctl).as_mut(), g)?;
                self.agc = None;
                self.cfg.gain = Some(g);
                Ok(())
            }
        }
    }

    /// The LNA and the VGA; the amplifier is not a stage (it stays as it is).
    fn gain_stages(&self) -> Vec<GainStage> {
        let g = self.gains();
        vec![
            GainStage::new("hackrf.lna", "LNA", (0.0, 40.0), 8.0, "dB", g.lna as f32),
            GainStage::new("hackrf.vga", "VGA", (0.0, 62.0), 2.0, "dB", g.vga as f32),
        ]
    }

    fn set_gain_stage(&mut self, key: &str, value: f32) -> Result<()> {
        let stages = self.gain_stages();
        let Some(st) = stages.iter().find(|s| s.key == key) else {
            return Err(Error::Unsupported(format!("HackRF: gain stage {key}")));
        };
        let v = st.snap(value) as i32;
        let mut g = self.gains();
        if key == "hackrf.lna" {
            proto::set_lna(lock(&self.ctl).as_mut(), v)?;
            g.lna = v;
        } else {
            proto::set_vga(lock(&self.ctl).as_mut(), v)?;
            g.vga = v;
        }
        self.agc = None;
        self.cfg.gain = Some(g);
        Ok(())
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

    fn controls(&self) -> rusty_air_sdr_core::SourceControls {
        rusty_air_sdr_core::SourceControls {
            amp: true,
            ..Default::default()
        }
    }

    fn set_amp(&mut self, on: bool) -> Result<()> {
        HackRfSource::set_amp(self, on)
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
            // antenna power never stays on after RustyAirSDR stops using the radio
            let _ = proto::set_antenna_power(c.as_mut(), false);
        }
    }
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

    pub(super) fn off(&mut self) {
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
