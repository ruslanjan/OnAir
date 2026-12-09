// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Lightning position: one station's processing (time the sferics, discipline the sample clock, pick the best
//! timing source, produce detections and common-view readings) and the server's (check and decode packets, keep
//! the station table, correct the common-view clocks, match and locate). Both are pure: no sockets, no clock.
//! Port of core/src/sferics/ltpos_core.cpp.

use super::net::{
    DetRec, Guard, Packet, PktErr, PktType, RefRec, ReplayGuard, StationHdr, decode_packet,
    network_key,
};
use super::solve::{MatchOpts, MatchStats, Matcher, PropModel, SolveOpts, Strike, great_circle};
use super::time::{
    CommonViewAligner, MskRefTimer, Pulse, PulseTimer, RefObs, RefTx, SampleClock, TimeMark,
    TimeSrc, fine_timing, system_clock_mark,
};
use crate::util::Cd;
use onair_core::Complex32;
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Stations kept in the server's table.
pub const STATIONS_MAX: usize = 64;

/// Well-known MSK stations for the common-view reference (positions rounded from public listings).
pub fn builtin_refs() -> Vec<RefTx> {
    let r = |id, name: &str, f, lat, lon| RefTx {
        id,
        name: name.into(),
        freq_hz: f,
        baud: 200.0,
        lat,
        lon,
    };
    vec![
        r(1, "NAA 24.0 kHz (Cutler, US)", 24000.0, 44.6464, -67.2810),
        r(
            2,
            "NLK 24.8 kHz (Jim Creek, US)",
            24800.0,
            48.2036,
            -121.9171,
        ),
        r(3, "NML 25.2 kHz (LaMoure, US)", 25200.0, 46.3661, -98.3355),
        r(
            4,
            "NPM 21.4 kHz (Lualualei, US)",
            21400.0,
            21.4202,
            -158.1511,
        ),
        r(5, "NAU 40.75 kHz (Aguada, PR)", 40750.0, 18.3988, -67.1776),
        r(6, "GBZ 19.58 kHz (Anthorn, UK)", 19580.0, 54.9117, -3.2786),
        r(7, "GQD 22.1 kHz (Anthorn, UK)", 22100.0, 54.9117, -3.2786),
        r(
            8,
            "DHO38 23.4 kHz (Rhauderfehn, DE)",
            23400.0,
            53.0789,
            7.6150,
        ),
        r(9, "ICV 20.27 kHz (Tavolara, IT)", 20270.0, 40.9230, 9.7310),
        r(10, "HWU 18.3 kHz (Rosnay, FR)", 18300.0, 46.7130, 1.2450),
        r(11, "NSY 45.9 kHz (Niscemi, IT)", 45900.0, 37.1260, 14.4360),
        r(12, "TBB 26.7 kHz (Bafa, TR)", 26700.0, 37.4120, 27.3230),
        r(13, "JXN 16.4 kHz (Novik, NO)", 16400.0, 66.9824, 13.8730),
        r(
            14,
            "VTX 18.2 kHz (Vijayanarayanam, IN)",
            18200.0,
            8.3864,
            77.7528,
        ),
        r(
            15,
            "NWC 19.8 kHz (Exmouth, AU)",
            19800.0,
            -21.8163,
            114.1658,
        ),
        r(16, "JJI 22.2 kHz (Ebino, JP)", 22200.0, 32.0920, 130.8290),
    ]
}

pub fn ref_by_id(id: i32) -> Option<RefTx> {
    builtin_refs().into_iter().find(|r| r.id == id)
}

#[derive(Clone, Debug)]
pub struct StationCfg {
    pub threshold_db: f64,
    /// Pulses within this of a detection are its ringing / sky wave.
    pub merge_s: f64,
    /// The computer's clock: 0 not synchronised, 1 NTP, 2 PTP.
    pub sys_kind: i32,
    pub sys_sigma_us: f64,
    pub ref_on: bool,
    pub reference: RefTx,
    pub ref_offset_hz: f64,
    pub max_mark_age_s: f64,
}

impl Default for StationCfg {
    fn default() -> Self {
        StationCfg {
            threshold_db: 12.0,
            merge_s: 0.001,
            sys_kind: 1,
            sys_sigma_us: 0.0,
            ref_on: false,
            reference: RefTx::default(),
            ref_offset_hz: 0.0,
            max_mark_age_s: 5.0,
        }
    }
}

/// One station: times the sferics of its radio and stamps them with the best clock it has.
pub struct StationCore {
    rate: f64,
    n: u64,
    c: StationCfg,
    pt: PulseTimer,
    msk: MskRefTimer,
    hw: SampleClock,
    gnss: SampleClock,
    cv: SampleClock,
    sys: SampleClock,
    cv_anchor: i64,
    cv_anchored: bool,
    cv_restarts: u64,
    ref_pending: Option<RefRec>,
    nz1: Cd,
    nz2: Cd,
    nw: Cd,
    nr: f64,
    nbuf: Vec<Complex32>,
    pbuf: Vec<Pulse>,
    rbuf: Vec<RefObs>,
    out: Vec<DetRec>,
    /// Sample times of the detections in `out` (for the local display).
    out_s: Vec<(f64, Pulse)>,
    out_src: TimeSrc,
    out_sigma: f64,
    last_pulse_s: f64,
    pulses: u64,
    last_peak: f32,
}

impl StationCore {
    pub fn new(rate: f64, c: StationCfg) -> StationCore {
        let mut pt = PulseTimer::new(rate);
        pt.set_threshold_db(c.threshold_db);
        let msk = if c.ref_on && c.reference.baud > 0.0 {
            MskRefTimer::new(rate, c.ref_offset_hz, c.reference.baud, c.reference.id, 1.0)
        } else {
            MskRefTimer::default()
        };
        let nr = if rate > 0.0 {
            (-2.0 * PI * 300.0 / rate).exp()
        } else {
            0.0
        };
        let nw = if rate > 0.0 {
            Cd::from_polar(1.0, 2.0 * PI * c.ref_offset_hz / rate)
        } else {
            Cd::new(1.0, 0.0)
        };
        StationCore {
            rate,
            n: 0,
            c,
            pt,
            msk,
            hw: SampleClock::new(60.0),
            gnss: SampleClock::new(60.0),
            cv: SampleClock::new(300.0),
            sys: SampleClock::new(120.0),
            cv_anchor: 0,
            cv_anchored: false,
            cv_restarts: 0,
            ref_pending: None,
            nz1: Cd::default(),
            nz2: Cd::default(),
            nw,
            nr,
            nbuf: Vec::new(),
            pbuf: Vec::new(),
            rbuf: Vec::new(),
            out: Vec::new(),
            out_s: Vec::new(),
            out_src: TimeSrc::None,
            out_sigma: 0.0,
            last_pulse_s: -1e9,
            pulses: 0,
            last_peak: 0.0,
        }
    }
    pub fn cfg(&self) -> &StationCfg {
        &self.c
    }
    pub fn sample_s(&self) -> f64 {
        if self.rate > 0.0 {
            self.n as f64 / self.rate
        } else {
            0.0
        }
    }
    pub fn pulses(&self) -> &PulseTimer {
        &self.pt
    }
    pub fn ref_timer(&self) -> &MskRefTimer {
        &self.msk
    }
    pub fn pulse_count(&self) -> u64 {
        self.pulses
    }
    pub fn last_peak_db(&self) -> f32 {
        self.last_peak
    }

    /// Marks from the radio's hardware time (GPS) or OnAir's GNSS receiver; the system clock is marked by feed().
    pub fn add_mark(&mut self, m: &TimeMark) {
        match m.src {
            TimeSrc::GpsHw => {
                self.hw.add(m);
            }
            TimeSrc::Gnss => {
                self.gnss.add(m);
            }
            TimeSrc::Ntp | TimeSrc::Ptp | TimeSrc::System => {
                self.sys.add(m);
            }
            _ => {}
        }
    }

    fn fresh(&self, c: &SampleClock) -> bool {
        c.valid() && self.sample_s() - c.last_mark_s() <= self.c.max_mark_age_s
    }

    fn clock_for(&self, s: TimeSrc) -> Option<&SampleClock> {
        match s {
            TimeSrc::GpsHw => self.fresh(&self.hw).then_some(&self.hw),
            TimeSrc::Gnss => self.fresh(&self.gnss).then_some(&self.gnss),
            TimeSrc::CommonView => {
                (self.c.ref_on && self.cv_anchored && self.fresh(&self.cv)).then_some(&self.cv)
            }
            TimeSrc::Ptp | TimeSrc::Ntp | TimeSrc::System => {
                (self.sys.valid() && self.sys.source() == s).then_some(&self.sys)
            }
            TimeSrc::None => None,
        }
    }

    /// The error a source gives now, ns; None when it is not available.
    pub fn source_sigma_ns(&self, s: TimeSrc) -> Option<f64> {
        self.clock_for(s)?.stamp(self.sample_s()).map(|x| x.1)
    }

    /// (source, sigma ns, ppm, ppm sigma) of the clock in use now.
    pub fn active_source(&self) -> (TimeSrc, f64, f64, f64) {
        for s in TimeSrc::RANKED {
            if let Some(c) = self.clock_for(s) {
                let sg = c.stamp(self.sample_s()).map(|x| x.1).unwrap_or(-1.0);
                return (s, sg, c.ppm(), c.ppm_sigma());
            }
        }
        (TimeSrc::None, -1.0, 0.0, 0.0)
    }

    /// Samples; now_ns > 0: the system clock when this block arrived (it marks the end of the block).
    pub fn feed(&mut self, x: &[Complex32], now_ns: i64) {
        if self.rate <= 0.0 || x.is_empty() {
            return;
        }
        self.pbuf.clear();
        self.rbuf.clear();
        if self.c.ref_on {
            self.msk.feed(x, &mut self.rbuf);
            self.nbuf.clear();
            for &v in x {
                let v = crate::util::clean(v);
                let v = Cd::new(v.re as f64, v.im as f64);
                self.nz1 = (1.0 - self.nr) * v + self.nr * self.nw * self.nz1;
                let a = v - self.nz1;
                self.nz2 = (1.0 - self.nr) * a + self.nr * self.nw * self.nz2;
                let o = a - self.nz2;
                self.nbuf.push(Complex32::new(o.re as f32, o.im as f32));
            }
            self.pt.feed(&self.nbuf, &mut self.pbuf);
        } else {
            self.pt.feed(x, &mut self.pbuf);
        }
        self.n += x.len() as u64;
        if now_ns > 0 {
            let m = system_clock_mark(
                self.c.sys_kind,
                self.sample_s(),
                now_ns,
                self.c.sys_sigma_us,
                x.len() as f64 / self.rate,
            );
            self.sys.add(&m);
        }
        let rbuf = std::mem::take(&mut self.rbuf);
        for o in &rbuf {
            self.common_view(o);
        }
        self.rbuf = rbuf;
        let pbuf = std::mem::take(&mut self.pbuf);
        for p in &pbuf {
            if p.sample_s - self.last_pulse_s < self.c.merge_s {
                continue;
            }
            self.last_pulse_s = p.sample_s;
            self.pulses += 1;
            self.last_peak = p.peak_db;
            let (s, sg, _, _) = self.active_source();
            let Some((utc, cs)) = self.clock_for(s).and_then(|c| c.stamp(p.sample_s)) else {
                continue;
            };
            if !self.out.is_empty() && s != self.out_src {
                continue;
            }
            self.out_src = s;
            self.out_sigma = sg;
            self.out.push(DetRec {
                utc_ns: utc,
                sigma_ns: cs.hypot(p.sigma_s * 1e9),
                peak_db: p.peak_db,
                amp: p.amp,
                width_us: p.width_us,
                rise_us: p.rise_us,
                freq_hz: p.freq_hz,
            });
            self.out_s.push((p.sample_s, *p));
        }
        self.pbuf = pbuf;
    }

    fn common_view(&mut self, o: &RefObs) {
        let abs = self
            .clock_for(TimeSrc::GpsHw)
            .or_else(|| self.clock_for(TimeSrc::Gnss))
            .cloned();
        let coarse = abs
            .clone()
            .or_else(|| self.sys.valid().then(|| self.sys.clone()));
        let Some(coarse) = coarse else { return };
        let Some((cu, _)) = coarse.stamp(o.sample_s) else {
            return;
        };
        let t = 1e9 / self.c.reference.baud;
        if !self.cv_anchored {
            self.cv_anchor = cu;
            self.cv_anchored = true;
            self.cv.reset();
            self.cv_restarts = self.cv.restarts();
        }
        let k = (cu.wrapping_sub(self.cv_anchor) as f64 / t).round();
        let mut m = TimeMark {
            src: TimeSrc::CommonView,
            sample_s: o.sample_s,
            utc_ns: self.cv_anchor.saturating_add((k * t).round() as i64),
            sigma_ns: o.sigma_s * 1e9,
            bias_ns: 0.0,
        };
        self.cv.add(&m);
        if self.cv.restarts() != self.cv_restarts {
            self.cv_anchor = cu;
            self.cv.reset();
            self.cv_restarts = self.cv.restarts();
            m.utc_ns = self.cv_anchor;
            self.cv.add(&m);
        }
        let (anchor, sigma) = match &abs {
            Some(a) => {
                let (au, asg) = a.stamp(o.sample_s).unwrap_or((cu, 0.0));
                (au, asg.hypot(o.sigma_s * 1e9))
            }
            None => self.cv.stamp(o.sample_s).unwrap_or((cu, o.sigma_s * 1e9)),
        };
        self.ref_pending = Some(RefRec {
            ref_id: self.c.reference.id,
            anchor_ns: anchor,
            sigma_ns: sigma,
            snr_db: o.snr_db,
            baud: self.c.reference.baud,
        });
    }

    /// What feed() produced since the last call: the detections, their source and the clock's sigma.
    pub fn take_detections(&mut self) -> (Vec<DetRec>, TimeSrc, f64) {
        self.out_s.clear();
        (std::mem::take(&mut self.out), self.out_src, self.out_sigma)
    }
    /// The detections with their sample times and pulse features (for the local display), then cleared.
    pub fn take_detections_full(&mut self) -> (Vec<(DetRec, f64, Pulse)>, TimeSrc, f64) {
        let d = std::mem::take(&mut self.out);
        let s = std::mem::take(&mut self.out_s);
        (
            d.into_iter().zip(s).map(|(d, (t, p))| (d, t, p)).collect(),
            self.out_src,
            self.out_sigma,
        )
    }
    pub fn take_ref(&mut self) -> Option<RefRec> {
        self.ref_pending.take()
    }
}

#[derive(Clone, Debug, Default)]
pub struct ServerStation {
    pub id: u32,
    pub name: String,
    pub hdr: StationHdr,
    pub last_ns: i64,
    pub dets: u64,
    pub used: u64,
    pub has_ref: bool,
    pub corr_ns: f64,
    pub corr_sigma_ns: f64,
    pub tied: bool,
    pub sigma_ns: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum In {
    Ok,
    Auth,
    Replay,
    Malformed,
    NotAllowed,
    Full,
}

/// The server: checks and decodes packets, keeps the station table, corrects common-view clocks, matches and locates.
pub struct ServerCore {
    key: [u8; 32],
    pm: PropModel,
    m: Matcher,
    guard: ReplayGuard,
    cv: BTreeMap<i32, CommonViewAligner>,
    st: BTreeMap<u32, ServerStation>,
    st_ref: BTreeMap<u32, i32>,
    allowed: Vec<u32>,
    ok: u64,
    auth: u64,
    replay: u64,
    bad: u64,
}

impl ServerCore {
    pub fn new(key: &str, mo: MatchOpts, pm: PropModel) -> ServerCore {
        let mut s = ServerCore {
            key: network_key(key),
            pm,
            m: Matcher::new(mo, pm, SolveOpts::default()),
            guard: ReplayGuard::default(),
            cv: BTreeMap::new(),
            st: BTreeMap::new(),
            st_ref: BTreeMap::new(),
            allowed: Vec::new(),
            ok: 0,
            auth: 0,
            replay: 0,
            bad: 0,
        };
        s.set_refs(&builtin_refs());
        s
    }
    pub fn set_refs(&mut self, refs: &[RefTx]) {
        for r in refs {
            self.cv.entry(r.id).or_default().set_ref(r.clone());
        }
    }
    pub fn set_allowed(&mut self, ids: Vec<u32>) {
        self.allowed = ids;
    }
    pub fn stations(&self) -> &BTreeMap<u32, ServerStation> {
        &self.st
    }
    pub fn stats(&self) -> &MatchStats {
        self.m.stats()
    }
    pub fn counts(&self) -> (u64, u64, u64, u64) {
        (self.ok, self.auth, self.replay, self.bad)
    }

    /// One datagram.
    pub fn ingest(&mut self, d: &[u8], now_ns: i64) -> In {
        let p = match decode_packet(d, &self.key) {
            Ok(p) => p,
            Err(PktErr::Auth) => {
                self.auth += 1;
                return In::Auth;
            }
            Err(_) => {
                self.bad += 1;
                return In::Malformed;
            }
        };
        if !self.allowed.is_empty() && !self.allowed.contains(&p.station) {
            self.auth += 1;
            return In::NotAllowed;
        }
        if self.st.len() >= STATIONS_MAX && !self.st.contains_key(&p.station) {
            self.bad += 1;
            return In::Full;
        }
        match self.guard.check(p.station, p.seq, p.send_ns, now_ns) {
            Guard::Fresh => {}
            Guard::Full => {
                self.bad += 1;
                return In::Full;
            }
            _ => {
                self.replay += 1;
                return In::Replay;
            }
        }
        self.ok += 1;
        self.apply(&p, now_ns);
        In::Ok
    }

    /// The server's own station, no encoding.
    pub fn local(&mut self, p: &Packet, now_ns: i64) {
        self.apply(p, now_ns);
    }

    fn apply(&mut self, p: &Packet, now_ns: i64) {
        let s = self.st.entry(p.station).or_default();
        s.id = p.station;
        s.hdr = p.hdr;
        s.last_ns = now_ns;
        if p.kind == PktType::Hello {
            s.name = p.name.clone();
            return;
        }
        let absolute = matches!(p.hdr.src, TimeSrc::GpsHw | TimeSrc::Gnss);
        if p.kind == PktType::Reference {
            let Some(cv) = self.cv.get_mut(&p.reference.ref_id) else {
                return;
            };
            if (cv.reference().baud - p.reference.baud).abs() > 1e-3 {
                return;
            }
            cv.report(
                p.station,
                p.reference.anchor_ns,
                p.reference.sigma_ns,
                p.hdr.lat,
                p.hdr.lon,
                absolute,
                &self.pm,
            );
            self.st_ref.insert(p.station, p.reference.ref_id);
            s.has_ref = true;
            return;
        }
        for r in &p.dets {
            let mut d = super::solve::Det {
                station: p.station,
                lat: p.hdr.lat,
                lon: p.hdr.lon,
                peak_db: r.peak_db,
                amp: r.amp,
                width_us: r.width_us,
                rise_us: r.rise_us,
                freq_hz: r.freq_hz,
                src: p.hdr.src,
                t_ns: r.utc_ns,
                sigma_ns: r.sigma_ns,
                ..Default::default()
            };
            if p.hdr.src == TimeSrc::CommonView {
                let corr = self
                    .st_ref
                    .get(&p.station)
                    .and_then(|rf| self.cv.get(rf).map(|cv| (*rf, cv)))
                    .and_then(|(rf, cv)| cv.correction(p.station).map(|c| (rf, cv.period_ns(), c)));
                if let Some((rf, period, (corr, cs, tied))) = corr {
                    d.t_ns = r.utc_ns.saturating_add(corr.round() as i64);
                    d.sigma_ns = r.sigma_ns.hypot(cs);
                    d.group = if tied { 0 } else { 100 + rf };
                    d.amb_ns = period;
                    s.corr_ns = corr;
                    s.corr_sigma_ns = cs;
                    s.tied = tied;
                } else {
                    d.sigma_ns = r.sigma_ns.max(TimeSrc::Ntp.typical_ns());
                    s.tied = true;
                }
            } else {
                s.tied = true;
            }
            d.fine = fine_timing(d.src, d.sigma_ns);
            s.dets += 1;
            s.sigma_ns = d.sigma_ns;
            self.m.add(d);
        }
    }

    pub fn process(&mut self, now_ns: i64) -> Vec<Strike> {
        let v = self.m.process(now_ns);
        for k in &v {
            for id in &k.stations {
                if let Some(s) = self.st.get_mut(id) {
                    s.used += 1;
                }
            }
        }
        v
    }
}

/// One strike as the alarm sees it; a strike with no fix never fires.
#[derive(Clone, Copy, Debug, Default)]
pub struct AlarmStrike {
    pub utc_ns: i64,
    pub lat: f64,
    pub lon: f64,
    pub fixed: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AlarmHit {
    pub fire: bool,
    pub dist_km: f64,
    pub bearing_deg: f64,
    pub utc_ns: i64,
}

/// The strike distance alarm: the nearest new fixed strike within max km fires, at most one per rate seconds.
#[derive(Clone, Debug)]
pub struct StrikeAlarm {
    seen_ns: i64,
    last_s: f64,
}

impl Default for StrikeAlarm {
    fn default() -> Self {
        StrikeAlarm {
            seen_ns: i64::MIN,
            last_s: -1e300,
        }
    }
}

impl StrikeAlarm {
    pub fn feed(
        &mut self,
        strikes: &[AlarmStrike],
        on: bool,
        station: Option<(f64, f64)>,
        max_km: f64,
        now_s: f64,
        rate_s: f64,
    ) -> AlarmHit {
        let mut best = AlarmHit::default();
        let mut newest = self.seen_ns;
        for s in strikes {
            if s.utc_ns <= self.seen_ns {
                continue;
            }
            newest = newest.max(s.utc_ns);
            let Some((la, lo)) = station else { continue };
            if !on || !s.fixed {
                continue;
            }
            let (d, b) = great_circle(la, lo, s.lat, s.lon);
            if d > max_km {
                continue;
            }
            if !best.fire || d < best.dist_km {
                best = AlarmHit {
                    fire: true,
                    dist_km: d,
                    bearing_deg: b,
                    utc_ns: s.utc_ns,
                };
            }
        }
        self.seen_ns = newest;
        if !best.fire || now_s - self.last_s < rate_s {
            return AlarmHit::default();
        }
        self.last_s = now_s;
        best
    }
}
