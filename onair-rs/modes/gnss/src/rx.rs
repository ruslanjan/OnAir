// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The GPS L1 C/A receiver: acquisition, channels, navigation data base,
//! measurements once a second, the fix and the outputs.

use crate::acq::{ACQ_MS, Acquirer, FS, N};
use crate::nav::{C, EphAssembler, Ephemeris, Iono, Utc, WEEK_S, decode_page18};
use crate::sky::{self, SkySat};
use crate::solve::{Fix, Obs, solve};
use crate::track::{Channel, Stage};
use onair_core::{Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus, TableOut};

/// Most satellites tracked at once.
const MAX_CHANNELS: usize = 12;
/// Milliseconds between two PRN searches (keeps the search at about a quarter of the work).
const SEARCH_EVERY_MS: u64 = 4;
/// PRNs searched in one captured block.
const SEARCHES_PER_BLOCK: u32 = 4;
/// Seconds between two searches of the whole sky once four or more satellites are tracked.
const SWEEP_PAUSE_S: u64 = 5;
/// Samples per second (an integer at 2.048 MS/s).
const SECOND: u64 = 2_048_000;

pub struct GpsRx {
    acq: Acquirer,
    buf: Vec<Complex32>,
    capture: Vec<Complex32>,
    /// Sample index where the captured block began, when it is full.
    captured_at: Option<u64>,
    searches_left: u32,
    next_search: u64,
    next_prn: u8,
    channels: Vec<Channel>,
    /// Samples processed.
    n: u64,
    noise_var: f64,
    ms_pow: f64,
    eph: Vec<Option<Ephemeris>>,
    asm: Vec<EphAssembler>,
    iono: Option<Iono>,
    utc: Option<Utc>,
    /// Receiver time of week at sample 0 (set by the first fix).
    time_offset: Option<f64>,
    fix: Option<Fix>,
    last_fix_decode: Option<u64>,
    fixes: u64,
    decodes: u64,
    // settings
    mask: f64,
    fix_every: u64,
    week_ref: u32,
}

impl Default for GpsRx {
    fn default() -> Self {
        Self::new()
    }
}

/// A GPS week near today, from the computer's clock (2448 when it is not set).
fn week_now() -> u32 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .ok()
        .map(|d| ((d.as_secs_f64() - 315_964_800.0) / WEEK_S) as u32)
        .filter(|&w| (2000..10_000).contains(&w))
        .unwrap_or(2448)
}

/// The full week number of a 10 bit one, nearest to `reference`.
pub fn full_week(week10: u16, reference: u32) -> u32 {
    let w = u32::from(week10 & 0x3FF);
    let base = reference.saturating_sub(512);
    let k = (base.saturating_sub(w)).div_ceil(1024);
    w + 1024 * k
}

/// Civil date and time of GPS week and seconds, less `leap` seconds.
fn utc_text(week: u32, tow: f64, leap: f64) -> String {
    let secs = 315_964_800.0 + f64::from(week) * WEEK_S + tow - leap;
    if !secs.is_finite() || secs < 0.0 {
        return String::new();
    }
    let days = (secs / 86_400.0).floor() as i64;
    let sod = secs - days as f64 * 86_400.0;
    // days since 1970-01-01 to y-m-d (H. Hinnant's algorithm)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    let (h, mi, s) = (
        (sod / 3600.0) as u32,
        ((sod / 60.0) as u32) % 60,
        sod % 60.0,
    );
    format!("{y:04}-{m:02}-{d:02} {h:02}:{mi:02}:{s:04.1} UTC")
}

impl GpsRx {
    pub fn new() -> Self {
        GpsRx {
            acq: Acquirer::new(),
            buf: Vec::with_capacity(N),
            capture: Vec::with_capacity(ACQ_MS * N),
            captured_at: None,
            searches_left: 0,
            next_search: 0,
            next_prn: 1,
            channels: Vec::new(),
            n: 0,
            noise_var: 0.0,
            ms_pow: 0.0,
            eph: vec![None; 33],
            asm: vec![EphAssembler::default(); 33],
            iono: None,
            utc: None,
            time_offset: None,
            fix: None,
            last_fix_decode: None,
            fixes: 0,
            decodes: 0,
            mask: 5.0,
            fix_every: 10,
            week_ref: week_now(),
        }
    }

    /// The latest fix.
    pub fn fix(&self) -> Option<&Fix> {
        self.fix.as_ref()
    }

    /// The ephemeris of a PRN, when complete.
    pub fn ephemeris(&self, prn: u8) -> Option<&Ephemeris> {
        self.eph.get(usize::from(prn))?.as_ref()
    }

    pub fn iono(&self) -> Option<&Iono> {
        self.iono.as_ref()
    }

    /// (PRN, C/N0, Doppler, stage) of every channel.
    pub fn channels(&self) -> Vec<(u8, f64, f64, Stage)> {
        self.channels
            .iter()
            .map(|c| (c.prn, c.cn0, c.doppler(), c.stage()))
            .collect()
    }

    /// One chunk that never crosses a millisecond boundary.
    fn chunk(&mut self, x: &[Complex32], out: &mut RxOutput) {
        for s in x {
            self.ms_pow += f64::from(s.norm_sqr());
        }
        let nv = self.noise_var;
        for ch in self.channels.iter_mut() {
            ch.noise_var = nv;
            ch.process(x);
        }
        if self.captured_at.is_none()
            && self.n >= self.next_search
            && self.channels.len() < MAX_CHANNELS
        {
            if self.capture.is_empty() && !self.n.is_multiple_of(N as u64) {
                // start on a millisecond boundary
            } else {
                self.capture.extend_from_slice(x);
                if self.capture.len() >= ACQ_MS * N {
                    self.capture.truncate(ACQ_MS * N);
                    self.acq.prepare(&self.capture);
                    self.captured_at = Some(self.n + x.len() as u64 - (ACQ_MS * N) as u64);
                    self.capture.clear();
                    self.searches_left = SEARCHES_PER_BLOCK;
                }
            }
        }
        self.n += x.len() as u64;
        if self.n.is_multiple_of(N as u64) {
            self.collect(out);
            self.millisecond();
            if self.n.is_multiple_of(SECOND) {
                self.epoch(out);
            }
        }
    }

    /// Take the channels' subframes, drop lost channels.
    fn collect(&mut self, out: &mut RxOutput) {
        for k in 0..self.channels.len() {
            let prn = self.channels[k].prn;
            let sfs = std::mem::take(&mut self.channels[k].subframes);
            for sf in sfs {
                if let Some((io, u)) = decode_page18(&sf) {
                    self.iono = Some(io);
                    self.utc = Some(u);
                }
                let Some(e) = self.asm[usize::from(prn)].push(prn, &sf) else {
                    continue;
                };
                let old = &self.eph[usize::from(prn)];
                if old.as_ref().map(|o| (o.iode, o.toe)) != Some((e.iode, e.toe)) {
                    let week = full_week(e.week10, self.week_ref);
                    out.decodes.push(
                        Decode::new(
                            crate::ID,
                            format!("PRN {prn:02} ephemeris IODE {} (week {week})", e.iode),
                        )
                        .field("prn", prn)
                        .field("iode", e.iode)
                        .field("week", week)
                        .field("toe", e.toe)
                        .field("health", e.health)
                        .field("sqrt_a", format!("{:.4}", e.sqrt_a))
                        .field("e", format!("{:.6}", e.e))
                        .field("i0_deg", format!("{:.4}", e.i0.to_degrees()))
                        .field("af0_us", format!("{:.3}", e.af0 * 1e6)),
                    );
                    self.decodes += 1;
                }
                self.eph[usize::from(prn)] = Some(e);
            }
        }
        self.channels.retain(|c| !c.dead);
    }

    fn millisecond(&mut self) {
        let p = self.ms_pow / N as f64;
        self.ms_pow = 0.0;
        if p.is_finite() && p > 0.0 {
            self.noise_var = if self.noise_var > 0.0 {
                0.98 * self.noise_var + 0.02 * p
            } else {
                p
            };
        }
        let Some(at) = self.captured_at else {
            return;
        };
        if self.n < self.next_search {
            return;
        }
        // the next PRN that no channel has
        let mut prn = None;
        let mut pause = false;
        for _ in 0..32 {
            let p = self.next_prn;
            self.next_prn = if p >= 32 { 1 } else { p + 1 };
            if p == 32 && self.channels.len() >= 4 {
                // a whole sweep done with a fix possible: look again later
                pause = true;
            }
            if !self.channels.iter().any(|c| c.prn == p) {
                prn = Some(p);
                break;
            }
        }
        self.next_search = self.n + SEARCH_EVERY_MS * N as u64;
        if let Some(prn) = prn
            && let Some(hit) = self.acq.search(prn)
            && let Some(ch) = Channel::new(&hit, self.n - at)
        {
            log::debug!(
                "gnss: PRN {prn} found, {:.0} Hz, ratio {:.1}",
                hit.doppler_hz,
                hit.ratio
            );
            self.channels.push(ch);
        }
        self.searches_left = self.searches_left.saturating_sub(1);
        if pause {
            self.next_search = self.n + SWEEP_PAUSE_S * SECOND;
        }
        if pause || self.searches_left == 0 || self.channels.len() >= MAX_CHANNELS {
            self.captured_at = None;
        }
    }

    /// Once a second: measurements, the fix and the outputs.
    fn epoch(&mut self, out: &mut RxOutput) {
        let obs: Vec<Obs> = self
            .channels
            .iter()
            .filter_map(|c| {
                let tx = c.tx_time()?;
                let eph = self.eph.get(usize::from(c.prn))?.clone()?;
                Some(Obs {
                    prn: c.prn,
                    tx,
                    doppler: c.doppler(),
                    eph,
                })
            })
            .collect();
        let t_samp = self.n as f64 / FS;
        if self.time_offset.is_none() && obs.len() >= 4 {
            let max_tx = obs.iter().map(|o| o.tx).fold(f64::MIN, f64::max);
            self.time_offset = Some(max_tx + 0.075 - t_samp);
        }
        let mut fix = None;
        if let Some(off) = self.time_offset {
            let rx_time = (off + t_samp).rem_euclid(WEEK_S);
            fix = solve(&obs, rx_time, self.iono.as_ref(), self.mask);
            if let Some(f) = &fix {
                // steer the receiver clock to GPS time
                self.time_offset = Some(off - f.bias_m / C);
            }
        }
        if let Some(f) = fix {
            self.fixes += 1;
            let due = self
                .last_fix_decode
                .is_none_or(|t| self.n >= t + self.fix_every * SECOND);
            if due {
                self.last_fix_decode = Some(self.n);
                out.decodes.push(self.fix_decode(&f));
                self.decodes += 1;
            }
            self.fix = Some(f);
        } else if obs.len() < 4 {
            self.fix = None;
        }
        out.tables.push(self.table());
        let sky: Vec<SkySat> = self
            .fix
            .iter()
            .flat_map(|f| f.sats.iter())
            .map(|s| SkySat {
                prn: s.prn,
                az: s.az,
                el: s.el,
                cn0: self
                    .channels
                    .iter()
                    .find(|c| c.prn == s.prn)
                    .map_or(f64::NAN, |c| c.cn0),
                used: s.used,
            })
            .collect();
        out.images.push(sky::draw(&sky));
    }

    fn fix_decode(&self, f: &Fix) -> Decode {
        let week = self
            .eph
            .iter()
            .flatten()
            .next()
            .map(|e| full_week(e.week10, self.week_ref))
            .unwrap_or(self.week_ref);
        let leap = self.utc.map_or(18.0, |u| f64::from(u.dt_ls));
        let speed = (f.vel[0].powi(2) + f.vel[1].powi(2) + f.vel[2].powi(2)).sqrt();
        let when = utc_text(week, f.tow, leap);
        Decode::new(
            crate::ID,
            format!(
                "Fix {:.6}, {:.6}, {:.0} m, {} sats, PDOP {:.1}",
                f.lat, f.lon, f.height, f.used, f.pdop
            ),
        )
        .at(f.lat, f.lon)
        .field("lat", format!("{:.7}", f.lat))
        .field("lon", format!("{:.7}", f.lon))
        .field("height_m", format!("{:.1}", f.height))
        .field("sats", f.used)
        .field("pdop", format!("{:.2}", f.pdop))
        .field("hdop", format!("{:.2}", f.hdop))
        .field("speed_mps", format!("{speed:.2}"))
        .field("clock_drift_mps", format!("{:.1}", f.drift_mps))
        .field("gps_week", week)
        .field("gps_tow", format!("{:.3}", f.tow))
        .field("utc", when)
        .field(
            "iono",
            if self.iono.is_some() {
                "Klobuchar"
            } else {
                "none"
            },
        )
    }

    fn table(&self) -> TableOut {
        let mut rows: Vec<Vec<String>> = self
            .channels
            .iter()
            .map(|c| {
                let s = self
                    .fix
                    .as_ref()
                    .and_then(|f| f.sats.iter().find(|s| s.prn == c.prn));
                let opt = |v: Option<f64>, d: usize| {
                    v.filter(|x| x.is_finite())
                        .map_or(String::new(), |x| format!("{x:.d$}"))
                };
                vec![
                    format!("{:02}", c.prn),
                    c.stage().name().to_string(),
                    format!("{:.0}", c.doppler()),
                    opt(Some(c.cn0), 1),
                    opt(s.map(|s| s.el), 1),
                    opt(s.map(|s| s.az), 1),
                    if self.eph[usize::from(c.prn)].is_some() {
                        "yes".into()
                    } else {
                        String::new()
                    },
                    if s.is_some_and(|s| s.used) {
                        "yes".into()
                    } else {
                        String::new()
                    },
                    opt(s.map(|s| s.residual), 1),
                ]
            })
            .collect();
        rows.sort();
        TableOut {
            key: "gnss_sats".into(),
            title: "GNSS satellites".into(),
            columns: [
                "PRN",
                "State",
                "Doppler Hz",
                "C/N0 dB-Hz",
                "Elev deg",
                "Azim deg",
                "Ephemeris",
                "In fix",
                "Residual m",
            ]
            .iter()
            .map(|s| (*s).to_string())
            .collect(),
            rows,
        }
    }
}

impl Receiver for GpsRx {
    fn mode(&self) -> onair_core::ModeId {
        crate::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            let room = N - (self.n % N as u64) as usize;
            let len = room.min(iq.len() - i);
            self.buf.clear();
            self.buf.extend(iq[i..i + len].iter().map(|s| {
                if s.re.is_finite() && s.im.is_finite() && s.re.abs() < 1e6 && s.im.abs() < 1e6 {
                    *s
                } else {
                    Complex32::new(0.0, 0.0)
                }
            }));
            let buf = std::mem::take(&mut self.buf);
            self.chunk(&buf, out);
            self.buf = buf;
            i += len;
        }
    }

    fn status(&self) -> RxStatus {
        let tracked = self
            .channels
            .iter()
            .filter(|c| c.stage() >= Stage::Tracking)
            .count();
        let cn0: Vec<f64> = self
            .channels
            .iter()
            .map(|c| c.cn0)
            .filter(|v| v.is_finite())
            .collect();
        let text = match &self.fix {
            Some(f) => format!(
                "{tracked} tracked, {} in fix: {:.5} {:.5} {:.0} m, PDOP {:.1}",
                f.used, f.lat, f.lon, f.height, f.pdop
            ),
            None => format!(
                "{tracked} tracked, {} with ephemeris, no fix",
                self.channels
                    .iter()
                    .filter(|c| self.eph[usize::from(c.prn)].is_some())
                    .count()
            ),
        };
        RxStatus {
            locked: self.fix.is_some(),
            level_db: if self.noise_var > 0.0 {
                (10.0 * self.noise_var.log10()) as f32
            } else {
                -120.0
            },
            snr_db: (!cn0.is_empty())
                .then(|| (cn0.iter().fold(f64::MIN, |a, &b| a.max(b)) - 63.1) as f32),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let (mask, every, week, range) =
            (self.mask, self.fix_every, self.week_ref, self.acq.range_hz);
        *self = GpsRx::new();
        self.mask = mask;
        self.fix_every = every;
        self.week_ref = week;
        self.acq.range_hz = range;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float("mask", "Elevation mask (deg)", self.mask, 0.0, 45.0),
            Param::int(
                "fix_every",
                "Fix decode every (s)",
                self.fix_every as i64,
                1,
                3600,
            ),
            Param::float(
                "search_hz",
                "Doppler search half width (Hz)",
                self.acq.range_hz,
                1000.0,
                20_000.0,
            ),
            Param::int(
                "week",
                "A GPS week near today (for the 10 bit week)",
                i64::from(self.week_ref),
                2000,
                9999,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| Error::Format(value.into()))?;
        match key {
            "mask" => self.mask = v,
            "fix_every" => self.fix_every = v as u64,
            "search_hz" => self.acq.range_hz = v,
            "week" => self.week_ref = v as u32,
            _ => {}
        }
        Ok(())
    }
}
