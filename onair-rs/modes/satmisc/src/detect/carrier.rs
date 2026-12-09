// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Four methods, one per kind of system (see [`crate::systems`]):
// * carriers: a [`LineTracker`] follows narrow lines; each is named from the system's channel list and, with orbital
//   elements and a location loaded, matched to a satellite by its Doppler curve ([`crate::orbit::identify`]);
// * channels: averaged spectra every 20 ms, the bins grouped into channels, a channel is active after two hits in a row;
// * frame gap: the spectrum of the power envelope has lines at the frame rate and its harmonics (Starlink, 750 Hz);
// * repeated sequence: the product of the signal and itself one frame earlier, folded over the frame (OneWeb, 1 ms).

use super::*;

pub(super) fn log2_for(rate: f64, bin_hz: f64, lo: u32, hi: u32) -> u32 {
    let mut l = lo;
    while l < hi && rate / f64::from(1u32 << l) > bin_hz {
        l += 1;
    }
    l
}

impl SatDetectRx {
    pub fn new(sys: &'static SatSystem) -> SatDetectRx {
        let mut r = SatDetectRx {
            sys,
            rate: sys.rate,
            centre: sys.def_mhz * 1e6,
            thr_req: 0.0,
            start_utc: 0.0,
            base_utc: None,
            sats: Vec::new(),
            observer: None,
            lat: 0.0,
            lon: 0.0,
            alt_m: 0.0,
            tle_file: String::new(),
            tle_note: String::new(),
            n_in: 0,
            next_pub: 0,
            ok: 0,
            level: 0.0,
            note_sent: false,
            lines: LineTracker::default(),
            ended: Vec::new(),
            reported: Vec::new(),
            idents: Vec::new(),
            last_id_sec: 0.0,
            chans: Vec::new(),
            ch_n: 0,
            ch_m: 1,
            ch_count: 0,
            ch_fill: 0,
            ch_per_bin: 1,
            ch_buf: Vec::new(),
            ch_work: Vec::new(),
            ch_win: Vec::new(),
            ch_acc: Vec::new(),
            ch_fft: None,
            env: Vec::new(),
            env_fill: 0,
            env_decim: 1,
            env_acc: 0,
            env_sum: 0.0,
            env_rate: 0.0,
            env_avg: Vec::new(),
            env_count: 0,
            env_fft: None,
            env_work: Vec::new(),
            env_win: Vec::new(),
            frame: SdFrame::default(),
            dly: Vec::new(),
            dly_pos: 0,
            dly_len: 1,
            fold_bins: 64,
            fold_pos: 0,
            fold_n: 0,
            fold_acc: [Complex32::new(0.0, 0.0); LAGS],
            fold_pow: 0.0,
            fold: [Vec::new(), Vec::new(), Vec::new()],
            fold_count: 0,
        };
        r.setup();
        r
    }

    /// The same receiver at another input rate (tests).
    pub fn with_rate(sys: &'static SatSystem, rate: f64) -> SatDetectRx {
        let mut r = SatDetectRx::new(sys);
        if rate.is_finite() && rate >= 1000.0 {
            r.rate = rate;
            r.setup();
        }
        r
    }

    /// Orbital elements and the receiving place, for the Doppler match.
    pub fn set_satellites(&mut self, sats: Vec<Sat>, obs: Observer) {
        self.sats = sats;
        self.lat = obs.lat_deg;
        self.lon = obs.lon_deg;
        self.alt_m = obs.alt_km * 1000.0;
        self.observer = Some(obs);
    }

    /// Unix time of the first sample (0: the clock at the first sample).
    pub fn set_start_utc(&mut self, t: f64) {
        self.start_utc = if t.is_finite() && t > 0.0 { t } else { 0.0 };
        self.base_utc = (self.start_utc > 0.0).then_some(self.start_utc);
    }

    pub fn frame_state(&self) -> &SdFrame {
        &self.frame
    }

    pub(super) fn thr(&self) -> f64 {
        if self.thr_req > 0.0 {
            self.thr_req
        } else {
            self.sys.threshold_db
        }
    }

    pub(super) fn setup(&mut self) {
        self.n_in = 0;
        self.next_pub = 0;
        self.ok = 0;
        self.ended.clear();
        self.reported.clear();
        self.idents.clear();
        self.last_id_sec = 0.0;
        self.base_utc = (self.start_utc > 0.0).then_some(self.start_utc);
        let rate = self.rate;
        match self.sys.method {
            Method::Carrier => {
                let l2 = log2_for(rate, self.sys.bin_hz, 8, 20);
                let n = f64::from(1u32 << l2);
                let bin = rate / n;
                let c = LineTrackerConfig {
                    rate,
                    fft_log2: l2,
                    average: ((0.25 * rate / (n / 2.0)).round() as usize).max(1),
                    threshold_db: self.thr(),
                    min_dur_sec: 5.0,
                    min_points: 8,
                    gap_sec: 5.0,
                    max_slope_hz_s: 8e-6 * self.sys.def_mhz * 1e3 * 4.0 + 20.0 * bin,
                    ..LineTrackerConfig::default()
                };
                self.lines.configure(c);
            }
            Method::Channel => {
                let n = 1usize << log2_for(rate, self.sys.bin_hz, 8, 18);
                self.ch_n = n;
                self.ch_fill = 0;
                self.ch_buf = vec![Complex32::new(0.0, 0.0); n];
                self.ch_work = vec![Complex32::new(0.0, 0.0); n];
                self.ch_win = hann(n);
                self.ch_acc = vec![0.0; n];
                self.ch_count = 0;
                self.ch_m = ((0.02 * rate / n as f64) as usize).max(2);
                self.ch_per_bin =
                    ((self.sys.channel_hz / (rate / n as f64)).round() as usize).max(1);
                self.chans = vec![ChanState::default(); n / self.ch_per_bin + 1];
                self.ch_fft = Some(FwdFft::new(n));
            }
            Method::FrameGap => {
                self.frame = SdFrame {
                    measured_hz: 0.0,
                    ..SdFrame::default()
                };
                self.env_decim = ((rate / 200e3) as usize).max(1);
                self.env_rate = rate / self.env_decim as f64;
                let n = 1usize << 16;
                self.env = vec![0.0; n];
                self.env_avg = vec![0.0; n];
                self.env_work = vec![Complex32::new(0.0, 0.0); n];
                self.env_win = hann(n);
                self.env_fft = Some(FwdFft::new(n));
                self.env_fill = 0;
                self.env_acc = 0;
                self.env_sum = 0.0;
                self.env_count = 0;
            }
            Method::RepeatSeq => {
                self.frame = SdFrame::default();
                self.dly_len = ((rate / self.sys.frame_hz).round() as usize).max(4);
                self.dly = vec![Complex32::new(0.0, 0.0); self.dly_len + 1];
                self.dly_pos = 0;
                self.fold_bins = 64;
                for f in self.fold.iter_mut() {
                    *f = vec![0.0; self.fold_bins];
                }
                self.fold_n = 0;
                self.fold_pos = 0;
                self.fold_acc = [Complex32::new(0.0, 0.0); LAGS];
                self.fold_pow = 0.0;
                self.fold_count = 0;
            }
        }
    }

    pub(super) fn now_sec(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    pub(super) fn channel_name(&self, offset_hz: f64) -> String {
        if self.centre <= 0.0 {
            return String::new();
        }
        let mhz = (self.centre + offset_hz) / 1e6;
        // a low orbit's Doppler keeps a carrier within about 25 ppm of its channel
        let mut bd = 0.0035f64.max(3e-5 * mhz);
        let mut best = "";
        for c in self.sys.channels {
            let d = (c.mhz - mhz).abs();
            if d < bd {
                bd = d;
                best = c.name;
            }
        }
        best.to_owned()
    }

    pub(super) fn mhz_of(&self, offset_hz: f64) -> f64 {
        if self.centre > 0.0 {
            (self.centre + offset_hz) / 1e6
        } else {
            0.0
        }
    }

    pub(super) fn line_of(&self, tr: &LineTrack, active: bool) -> SdLine {
        let mut l = SdLine {
            id: tr.id,
            offset_hz: tr.last_hz(),
            snr_db: tr.peak_snr_db,
            dur_sec: tr.duration_sec(),
            active,
            ..SdLine::default()
        };
        l.mhz = self.mhz_of(l.offset_hz);
        l.channel = self.channel_name(l.offset_hz);
        if tr.pts.len() >= 2 {
            let m = tr.pts.len().min(16);
            let a = tr.pts[tr.pts.len() - m];
            let b = tr.pts[tr.pts.len() - 1];
            if b.t > a.t {
                l.drift_hz_s = (b.hz - a.hz) / (b.t - a.t);
            }
        }
        if let Some(id) = self.idents.iter().find(|i| i.track == tr.id) {
            l.sat = id.sat.clone();
            l.norad = id.norad;
            l.rms_hz = id.rms;
            l.ambiguous = id.ambiguous;
        }
        l
    }

    /// Match a track to a satellite; Some when one fits.
    pub(super) fn match_track(&self, tr: &LineTrack) -> Option<Ident> {
        if !self.sys.tle_match
            || tr.duration_sec() < 30.0
            || self.centre <= 0.0
            || self.sats.is_empty()
        {
            return None;
        }
        let obs = self.observer?;
        let base = self.base_utc?;
        let v: Vec<DopplerSample> = tr
            .pts
            .iter()
            .map(|q| DopplerSample {
                t: base + q.t,
                hz: q.hz,
            })
            .collect();
        let first = tr.pts.first()?.hz;
        let o = IdOptions {
            ref_hz: self.centre + first,
            fit_offset: true,
            good_rms_hz: 60.0,
            ..IdOptions::default()
        };
        let r = identify(&self.sats, &obs, &v, &o);
        let b = r.ranked.first().filter(|_| r.ok)?;
        Some(Ident {
            track: tr.id,
            sat: b.name.clone(),
            norad: b.norad,
            rms: b.rms_hz,
            ambiguous: r.ambiguous,
            at_sec: tr.end_sec,
        })
    }

    pub(super) fn id_decode(&self, l: &SdLine) -> Decode {
        let mut d = Decode::new(
            ModeId(self.sys.id),
            format!(
                "{:.4} MHz is {} (NORAD {}), fit {:.0} Hz rms{}",
                l.mhz,
                l.sat,
                l.norad,
                l.rms_hz,
                if l.ambiguous { ", ambiguous" } else { "" }
            ),
        )
        .field("satellite", &l.sat)
        .field("norad", l.norad)
        .field("rms_hz", format!("{:.1}", l.rms_hz))
        .field("ambiguous", l.ambiguous);
        if l.mhz > 0.0 {
            d = d.field("mhz", format!("{:.5}", l.mhz));
        }
        d
    }

    pub(super) fn line_decode(&self, l: &SdLine) -> Decode {
        let place = if l.mhz > 0.0 {
            format!("{:.5} MHz", l.mhz)
        } else {
            format!("{:+.0} Hz", l.offset_hz)
        };
        let ch = if l.channel.is_empty() {
            String::new()
        } else {
            format!(" ({})", l.channel)
        };
        Decode::new(
            ModeId(self.sys.id),
            format!(
                "Carrier at {place}{ch}, SNR {:.0} dB, drift {:+.1} Hz/s",
                l.snr_db, l.drift_hz_s
            ),
        )
        .field("offset_hz", format!("{:.1}", l.offset_hz))
        .field("mhz", format!("{:.5}", l.mhz))
        .field("snr_db", format!("{:.1}", l.snr_db))
        .field("drift_hz_s", format!("{:.2}", l.drift_hz_s))
        .field("channel", &l.channel)
    }

    pub(super) fn carrier(&mut self, x: &[Complex32], out: &mut RxOutput) {
        self.lines.push(x);
        for tr in self.lines.take_finished() {
            let had = self.idents.iter().any(|i| i.track == tr.id);
            if let Some(id) = self.match_track(&tr) {
                self.idents.retain(|i| i.track != tr.id);
                self.idents.push(id);
            }
            let l = self.line_of(&tr, false);
            if !self.reported.contains(&tr.id) {
                out.decodes.push(self.line_decode(&l));
            }
            if !had && !l.sat.is_empty() {
                out.decodes.push(self.id_decode(&l));
            }
            self.reported.retain(|&i| i != tr.id);
            self.idents.retain(|i| i.track != tr.id);
            self.ok += 1;
            self.ended.insert(0, l);
            self.ended.truncate(MAX_LINES / 2);
        }
        // confirmed carriers: one decode each
        let fresh: Vec<SdLine> = self
            .lines
            .active()
            .iter()
            .filter(|t| {
                t.duration_sec() >= 5.0 && t.pts.len() >= 8 && !self.reported.contains(&t.id)
            })
            .map(|t| self.line_of(t, true))
            .collect();
        for l in fresh {
            if self.reported.len() >= 256 {
                self.reported.remove(0);
            }
            self.reported.push(l.id);
            out.decodes.push(self.line_decode(&l));
        }
        // active carriers: the two strongest long ones are matched every 10 s of signal
        let t = self.lines.time_sec();
        if self.sys.tle_match && !self.sats.is_empty() && t - self.last_id_sec >= 10.0 {
            self.last_id_sec = t;
            let mut cand: Vec<&LineTrack> = self
                .lines
                .active()
                .iter()
                .filter(|t| t.duration_sec() >= 30.0)
                .collect();
            cand.sort_by(|a, b| b.peak_snr_db.total_cmp(&a.peak_snr_db));
            let found: Vec<Ident> = cand
                .iter()
                .take(2)
                .filter_map(|t| self.match_track(t))
                .collect();
            for id in found {
                let prev = self.idents.iter().position(|i| i.track == id.track);
                let changed = prev.is_none_or(|p| self.idents[p].norad != id.norad);
                if let Some(p) = prev {
                    self.idents.remove(p);
                }
                let track = id.track;
                self.idents.push(id);
                if let Some(tr) = self
                    .lines
                    .active()
                    .iter()
                    .find(|t| t.id == track)
                    .filter(|_| changed)
                {
                    let l = self.line_of(tr, true);
                    out.decodes.push(self.id_decode(&l));
                }
            }
            let live: Vec<u32> = self.lines.active().iter().map(|t| t.id).collect();
            self.idents
                .retain(|i| live.contains(&i.track) || t - i.at_sec < 30.0);
            self.idents.truncate(64);
        }
    }
}
