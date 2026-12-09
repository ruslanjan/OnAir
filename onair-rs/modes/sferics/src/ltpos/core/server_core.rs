// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn apply(&mut self, p: &Packet, now_ns: i64) {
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
            let mut d = super::super::solve::Det {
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
    pub(super) seen_ns: i64,
    pub(super) last_s: f64,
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
