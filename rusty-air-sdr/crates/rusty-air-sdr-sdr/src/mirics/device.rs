// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn ids() -> Vec<(u16, u16)> {
    MODELS.iter().map(|m| (m.0, m.1)).collect()
}

/// The name of an SDRplay product id that this driver cannot run.
pub fn unsupported_name(vid: u16, pid: u16) -> Option<&'static str> {
    if vid != SDRPLAY_VID || MODELS.iter().any(|m| (m.0, m.1) == (vid, pid)) {
        return None;
    }
    Some(
        UNSUPPORTED_SDRPLAY
            .iter()
            .find(|m| m.0 == pid)
            .map_or("SDRplay radio of an unknown model", |m| m.1),
    )
}

/// The connected SDRplay radios that this driver cannot run.
pub fn unsupported_sdrplay() -> Vec<&'static str> {
    rusty_air_sdr_source::usbhost::list()
        .unwrap_or_default()
        .iter()
        .filter_map(|d| unsupported_name(d.vendor_id, d.product_id))
        .collect()
}

/// What to tell the owner of such a radio.
pub fn unsupported_note(name: &str) -> String {
    format!(
        "{name} is connected, but the built-in Mirics driver runs only the SDRplay RSP1 and its clones (USB id 1df7:2500). \
         The newer SDRplay models need SDRplay's own API: run SDR++ with its SDRplay source in server mode \
         (sdrpp --server) and choose the driver \"sdrpp\" with host=127.0.0.1:5259"
    )
}

pub(super) const fn w(reg: u8, value: u32) -> Write {
    Write { reg, value }
}

/// wValue and wIndex of a register write.
pub fn write_setup(x: Write) -> (u16, u16) {
    (
        (((x.value & 0xff) << 8) | u32::from(x.reg)) as u16,
        ((x.value >> 8) & 0xffff) as u16,
    )
}

fn finfo(f: Format) -> (Format, &'static str, usize, f64, u32, u32) {
    FORMATS[f as usize]
}

/// The user's format when the rate fits it, else the finest that carries the rate.
pub fn format_for(rate: f64, wish: &str) -> Format {
    let fits = |m: f64| rate <= m * (1.0 + 1e-9);
    FORMATS
        .iter()
        .find(|x| x.1 == wish && fits(x.3))
        .or_else(|| FORMATS.iter().find(|x| fits(x.3)))
        .map_or(Format::S8, |x| x.0)
}

pub fn rate_regs(rate: f64, f: Format) -> RateRegs {
    let rate = rate.clamp(MIN_RATE, MAX_RATE).round() as u64;
    let div = (4..=14u64)
        .step_by(2)
        .find(|d| rate * d * 12 >= 202_000_000)
        .unwrap_or(14);
    let vco = rate * div * 12;
    const REF: u64 = 48_000_000;
    let n = (vco / REF) as u32;
    let frac21 = ((0x20_0000 * (vco % REF)) / REF) as u32;
    RateRegs {
        reg4: frac21 & 0xfffff,
        reg3: 3
            | ((div / 2 - 1) as u32 & 7) << 2
            | ((frac21 >> 20) & 1) << 7
            | (n & 0xf) << 8
            | (finfo(f).5 & 0xf) << 12
            | 1 << 16,
        rate_hz: (f64::from(n) + f64::from(frac21) / 2_097_152.0) * REF as f64
            / (div as f64 * 12.0),
    }
}

fn band_for(hz: f64, fl: Flavour) -> BandPlan {
    let plan = if fl == Flavour::Rsp1 { &RSP1 } else { &GENERIC };
    *plan
        .iter()
        .rev()
        .find(|b| hz >= b.0 * 1e6)
        .unwrap_or(&plan[0])
}

/// The user's width when it is one of them, else the widest not wider than the rate.
pub fn filter_for(rate: f64, wish: u32) -> u32 {
    if FILTERS.contains(&wish) {
        return wish;
    }
    FILTERS
        .iter()
        .copied()
        .rfind(|&x| f64::from(x) <= rate * (1.0 + 1e-9))
        .unwrap_or(FILTERS[0])
}

fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        (a, b) = (b, a % b);
    }
    a
}

pub fn tune_regs(hz: f64, filter: u32, fl: Flavour) -> TuneRegs {
    const SYNTH: u64 = 96_000_000;
    let (_, band, mode, lo_div, up, gpio) = band_for(hz, fl);
    let offset = if up { 120_000_000 } else { 0 };
    let vco = (hz.max(0.0).round() as u64 + offset) * lo_div;
    let rem = vco % SYNTH;
    let n = (vco / SYNTH) as u32;
    let mut thresh = SYNTH / lo_div;
    let g = gcd(thresh, rem / lo_div);
    if let Some(t) = thresh.checked_div(g) {
        thresh = t;
    }
    let a = thresh.div_ceil(4095);
    let thresh = ((thresh + a / 2) / a).max(1);
    let units = rem * thresh * 4096 / SYNTH;
    let (frac, afc) = ((units >> 12) as u32, (units & 4095) as u32);
    let bw = FILTERS
        .iter()
        .position(|&x| x == filter_for(1e12, filter))
        .unwrap_or(7) as u32;
    let mut reg0 = mode << 4;
    if band == Band::Am {
        reg0 |= u32::from(up) << 9 | 1 << 11;
    }
    reg0 |= 1 << 10 | 3 << 12 | (bw & 7) << 14 | 2 << 17;
    let reg5 = 5 | (thresh as u32 & 0xfff) << 4 | 0x28 << 16;
    let reg2 = 2 | (frac & 0xfff) << 4 | (n & 0x3f) << 16;
    let reg3 = 3 | (afc & 0xfff) << 4;
    TuneRegs {
        writes: vec![
            w(8, gpio),
            w(9, 0x0e),
            w(9, reg3),
            w(9, reg0),
            w(9, reg5),
            w(9, reg2),
        ],
        tuned_hz: SYNTH as f64 * (f64::from(n) + units as f64 / (thresh as f64 * 4096.0))
            / lo_div as f64
            - offset as f64,
        band,
    }
}

/// The stages for an overall gain; `lna` / `mixer`: "auto", "on" or "off".
pub fn gain_for(total: f64, lna: &str, mixer: &str) -> Gain {
    let g = total.clamp(0.0, MAX_GAIN_DB).round() as i32;
    let (la, ma) = (lna != "on" && lna != "off", mixer != "on" && mixer != "off");
    let (l, m) = match (la, ma) {
        (true, true) => (g >= 43, g >= 19),
        (true, false) => {
            let m = mixer == "on";
            (g - if m { 19 } else { 0 } >= 24, m)
        }
        (false, true) => {
            let l = lna == "on";
            (l, g - if l { 24 } else { 0 } >= 19)
        }
        (false, false) => (lna == "on", mixer == "on"),
    };
    Gain {
        lna: l,
        mixer: m,
        if_db: (g - if l { 24 } else { 0 } - if m { 19 } else { 0 }).clamp(0, 59),
    }
}

pub fn gain_regs(g: Gain, band: Band) -> [Write; 2] {
    let mut r1 = 1 | ((59 - g.if_db.clamp(0, 59)) as u32) << 4;
    if band == Band::Am {
        r1 |= if g.lna { 0 } else { 3 } << 10;
    } else {
        r1 |= u32::from(!g.lna) << 13;
    }
    r1 |= u32::from(!g.mixer) << 12 | 2 << 14;
    [w(9, r1), w(9, 6 | 0x1f << 4 | 0x800 << 10)]
}

fn le32(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

/// One block's samples.
pub fn unpack_block(f: Format, b: &[u8], out: &mut Vec<Complex32>) {
    let s = &b[16..];
    const K: f32 = 1.0 / 32768.0;
    let v16 = |x: u16| f32::from(x as i16) * K;
    match f {
        Format::S14 => out.extend(s.chunks_exact(4).take(252).map(|p| {
            Complex32::new(
                v16(u16::from(p[0]) << 2 | u16::from(p[1]) << 10),
                v16(u16::from(p[2]) << 2 | u16::from(p[3]) << 10),
            )
        })),
        Format::S12 => out.extend(s.chunks_exact(3).take(336).map(|p| {
            Complex32::new(
                v16(u16::from(p[0]) << 4 | u16::from(p[1] & 0x0f) << 12),
                v16(u16::from(p[1] & 0xf0) | u16::from(p[2]) << 8),
            )
        })),
        Format::S10 => {
            for grp in 0..6 {
                let gp = &s[grp * 164..];
                let range = le32(&gp[160..]);
                for k in 0..16 {
                    let p = &gp[k * 10..];
                    let mut v = [0u16; 8];
                    for h in 0..2 {
                        let q = &p[5 * h..];
                        let (q0, q1, q2, q3, q4) = (
                            u16::from(q[0]),
                            u16::from(q[1]),
                            u16::from(q[2]),
                            u16::from(q[3]),
                            u16::from(q[4]),
                        );
                        v[4 * h] = q0 << 6 | (q1 & 0x03) << 14;
                        v[4 * h + 1] = (q1 & 0xfc) << 4 | (q2 & 0x0f) << 12;
                        v[4 * h + 2] = (q2 & 0xf0) << 2 | (q3 & 0x3f) << 10;
                        v[4 * h + 3] = (q3 & 0xc0) | q4 << 8;
                    }
                    let sc = match (range >> (2 * k)) & 3 {
                        0 => 0.25,
                        1 => 0.5,
                        _ => 1.0,
                    };
                    for j in 0..4 {
                        out.push(Complex32::new(v16(v[2 * j]) * sc, v16(v[2 * j + 1]) * sc));
                    }
                }
            }
        }
        Format::S8 => {
            out.extend(s.chunks_exact(2).take(504).map(|p| {
                Complex32::new(f32::from(p[0] as i8) / 128.0, f32::from(p[1] as i8) / 128.0)
            }))
        }
    }
}

impl Unpacker {
    pub fn new(format: Format) -> Unpacker {
        Unpacker {
            format,
            carry: Vec::new(),
            expect: None,
            lost: 0,
        }
    }

    pub fn feed(&mut self, mut p: &[u8], out: &mut Vec<Complex32>) {
        if !self.carry.is_empty() {
            let m = (BLOCK - self.carry.len()).min(p.len());
            self.carry.extend_from_slice(&p[..m]);
            p = &p[m..];
            if self.carry.len() < BLOCK {
                return;
            }
            let b = std::mem::take(&mut self.carry);
            self.take(&b, out);
        }
        let mut blocks = p.chunks_exact(BLOCK);
        for b in &mut blocks {
            self.take(b, out);
        }
        self.carry.extend_from_slice(blocks.remainder());
    }

    fn take(&mut self, b: &[u8], out: &mut Vec<Complex32>) {
        let ctr = le32(b);
        if let Some(e) = self.expect {
            let gap = ctr.wrapping_sub(e);
            if gap < 0x8000_0000 {
                self.lost += u64::from(gap);
            }
        }
        self.expect = Some(ctr.wrapping_add(finfo(self.format).2 as u32));
        unpack_block(self.format, b, out);
    }
}

impl Config {
    pub fn from_args(a: &Args, rate: f64, flavour: Flavour) -> Result<Config> {
        let r = a.num_or("rate", rate)?.clamp(MIN_RATE, MAX_RATE);
        let flavour = match a.str_or("frontend", "") {
            "rsp1" => Flavour::Rsp1,
            "generic" => Flavour::Generic,
            _ => flavour,
        };
        Ok(Config {
            rate: r,
            format: format_for(r, a.str_or("format", "auto")),
            filter: a.num_or("bbfilter", 0.0)? as u32,
            gain: a.num_or("gain", 40.0)?,
            lna: a.str_or("lna", "auto").to_owned(),
            mixer: a.str_or("mixer", "auto").to_owned(),
            flavour,
            ppm: a.num_or("ppm", 0.0)?,
            center: a.num_or("freq", 100e6)?,
        })
    }
}

fn send(c: &mut dyn Control, x: Write, what: &str) -> Result<()> {
    let (v, i) = write_setup(x);
    c.vendor_out(REQ_WRITE_REG, v, i, &[]).map_err(|e| {
        Error::Device(format!(
            "Mirics: could not write the {what} registers: {e}"
        ))
    })
}

impl MiricsSource {
    pub fn open(args: &Args, rate: f64) -> Result<MiricsSource> {
        let found = crate::usb::find(&ids());
        if found.is_empty()
            && let Some(name) = unsupported_sdrplay().first()
        {
            return Err(Error::Unsupported(unsupported_note(name)));
        }
        let f = crate::usb::pick(
            &found,
            args.get("serial"),
            args.num_or("index", 0.0)? as usize,
            "Mirics MSi2500",
        )?;
        let (_, _, model, flavour) = MODELS
            .iter()
            .find(|m| m.0 == f.vid && m.1 == f.pid)
            .copied()
            .unwrap_or(MODELS[0]);
        let cfg = Config::from_args(args, rate, flavour)?;
        let dev = UsbDev::open(f, 0, model)?;
        let mut ctl = dev.clone();
        // the radio may still stream for a program that ended without stopping it
        let _ = ctl.vendor_out(REQ_STOP, 0, 0, &[]);
        dev.set_alt(0)?;
        dev.set_alt(ALT_BULK)?;
        let stream = dev.bulk_in(ENDPOINT, 32, 16_384)?;
        Self::start(Box::new(ctl), stream, model.to_owned(), cfg)
    }

    pub fn start(
        mut ctl: Box<dyn Control>,
        stream: Box<dyn feed::ByteStream>,
        name: String,
        cfg: Config,
    ) -> Result<MiricsSource> {
        let c = ctl.as_mut();
        send(c, ADC_STOP, "stop")?;
        for x in INIT_REGS {
            send(c, x, "start")?;
        }
        let rr = rate_regs(cfg.rate, cfg.format);
        send(c, w(7, finfo(cfg.format).4), "sample rate")?;
        send(c, w(4, rr.reg4), "sample rate")?;
        send(c, w(3, rr.reg3), "sample rate")?;
        let feed = Feed::new(name, (rr.rate_hz / 2.0) as usize);
        let f2 = Arc::clone(&feed);
        let mut unp = Unpacker::new(cfg.format);
        let conv: feed::Converter = Box::new(move |b: &[u8], o: &mut Vec<Complex32>| {
            let before = unp.lost;
            unp.feed(b, o);
            if unp.lost > before {
                f2.lost.fetch_add(unp.lost - before, Ordering::Relaxed);
            }
        });
        let reader = Reader::bytes(feed, "rusty-air-sdr-mirics", stream, conv, Duration::from_secs(3))?;
        let mut s = MiricsSource {
            ctl,
            reader,
            rate: rr.rate_hz,
            center: cfg.center,
            cfg,
            stages: None,
        };
        s.program()?;
        s.ctl.vendor_out(REQ_START, 0, 0, &[]).map_err(|e| {
            Error::Device(format!(
                "Mirics: could not start the samples: {e}"
            ))
        })?;
        Ok(s)
    }

    /// The tuner and the gain for `self.center`.
    pub(super) fn program(&mut self) -> Result<()> {
        let gain = self.gain();
        let c = self.ctl.as_mut();
        let filt = filter_for(self.rate, self.cfg.filter);
        let hz = crate::hackrf::ppm_corrected(self.center, self.cfg.ppm).max(0.0);
        let t = tune_regs(hz, filt, self.cfg.flavour);
        for x in t.writes {
            send(c, x, "tuning")?;
        }
        // the gain follows every retune: the band decides what the LNA bit means
        for x in gain_regs(gain, t.band) {
            send(c, x, "gain")?;
        }
        Ok(())
    }
}

impl Drop for MiricsSource {
    fn drop(&mut self) {
        let _ = self.ctl.vendor_out(REQ_STOP, 0, 0, &[]);
        self.reader.stop();
        let _ = send(self.ctl.as_mut(), ADC_STOP, "stop");
    }
}

impl Source for MiricsSource {
    fn sample_rate(&self) -> f64 {
        self.rate
    }

    fn center_frequency(&self) -> Hz {
        self.center
    }

    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        if !(100e3..=2e9).contains(&f) {
            return Err(Error::Unsupported(
                "the Mirics tuner covers 0.1 MHz to 2000 MHz".into(),
            ));
        }
        self.center = f;
        self.program()?;
        Ok(f)
    }

    /// dB, 0..102; None = 40 dB (the tuner has no automatic gain).
    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        self.cfg.gain = db.map_or(40.0, f64::from);
        self.stages = None;
        self.program()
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
        self.reader.feed.describe(&format!(
            "{:?}, {:.3} Msps",
            self.cfg.format,
            self.rate / 1e6
        ))
    }
}
