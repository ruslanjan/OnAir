// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HD Radio receiver. Port of `core/src/hdr/hdr_rx.cpp`: the FM and AM Layer 1 receivers, Layer 2 and the data services, and what the
//! screen shows. FM or AM is found by itself: both receivers search until one of them has block sync. A mirrored spectrum (I and Q
//! swapped) is found and turned round. The sample clock error that the AM receiver measures is taken out by an interpolator (FM copes
//! with its pilots). The analog host is demodulated for the sound (FM with 75 us de-emphasis, AM by its envelope): the digital audio is
//! HDC, a patented codec that is not decoded; its packets are counted.

use super::ID;
use super::fec::RATE_FM;
use super::l2::*;
use super::phy::{AmRx, FmRx, L1Sink, L1Stats};
use crate::util::{clean, push_audio};
use onair_core::{
    Complex32, Decode, Error, ImageOut, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use onair_dsp::demod::{AmDemod, Deemphasis, FmDemod};
use onair_dsp::resample::{AudioResampler, Resampler};

type C = Complex32;

/// Input rate of the receiver.
pub const RATE: f64 = RATE_FM;
/// Samples handed to the receivers at a time (10 ms): fixed, so that any block size of the caller gives the same result.
const PIECE: usize = 7442;
const REPORT_SEC: f64 = 0.25;
const MIRROR_WAIT: f64 = 12.0;

struct Sink<'a> {
    l2: &'a mut L2Decoder,
    now: f64,
    last_p1: &'a mut f64,
    bad_p1: &'a mut u32,
}

impl L1Sink for Sink<'_> {
    fn pids(&mut self, bits80: &[u8]) {
        self.l2.push_pids(bits80);
    }
    fn transfer(&mut self, bits: &[u8], channel: usize) -> bool {
        let ok = self.l2.push_transfer(bits, channel);
        if channel == 0 {
            if ok {
                *self.last_p1 = self.now;
            } else {
                *self.bad_p1 += 1;
            }
        }
        ok
    }
    fn block_sync(&mut self) {
        self.l2.reset_transport();
    }
}

/// Cubic (Catmull-Rom) interpolator with an adjustable step, for the AM sample clock.
struct Interp {
    step: f64,
    mu: f64,
    hist: [C; 4],
}

impl Interp {
    fn new() -> Self {
        Interp {
            step: 1.0,
            mu: 0.0,
            hist: [C::new(0.0, 0.0); 4],
        }
    }
    fn process(&mut self, x: &[C], out: &mut Vec<C>) {
        for &v in x {
            self.hist = [self.hist[1], self.hist[2], self.hist[3], v];
            while self.mu < 1.0 {
                let t = self.mu as f32;
                let [p0, p1, p2, p3] = self.hist;
                let a = (p3 - p0) * 0.5 + (p1 - p2) * 1.5;
                let b = p0 - p1 * 2.5 + p2 * 2.0 - p3 * 0.5;
                let c = (p2 - p0) * 0.5;
                out.push(((a * t + b) * t + c) * t + p1);
                self.mu += self.step;
            }
            self.mu -= 1.0;
        }
    }
}

/// The analog host for the sound.
struct Analog {
    fm_rs: Resampler,
    fm: FmDemod,
    deemph: Deemphasis,
    fm_out: AudioResampler,
    am_rs: Resampler,
    am: AmDemod,
    bb: Vec<C>,
    a: Vec<f32>,
    b: Vec<f32>,
}

impl Analog {
    fn new() -> Self {
        Analog {
            fm_rs: Resampler::new(RATE, 192_000.0),
            fm: FmDemod::new(192_000.0, 75_000.0),
            deemph: Deemphasis::new(192_000.0, 75e-6),
            fm_out: AudioResampler::new(192_000.0, 48_000.0),
            am_rs: Resampler::with_passband(RATE, 48_000.0, 0.25),
            am: AmDemod::new(48_000.0),
            bb: Vec::new(),
            a: Vec::new(),
            b: Vec::new(),
        }
    }
    fn process(&mut self, x: &[C], am: bool, pcm: &mut Vec<f32>) {
        if am {
            self.am_rs.process(x, &mut self.bb);
            self.am.process(&self.bb, &mut self.a);
            pcm.extend(self.a.iter().map(|v| (v * 0.8).clamp(-1.0, 1.0)));
        } else {
            self.fm_rs.process(x, &mut self.bb);
            self.fm.process(&self.bb, &mut self.a);
            self.deemph.process_in_place(&mut self.a);
            self.fm_out.process(&self.a, &mut self.b);
            pcm.extend(self.b.iter().map(|v| (v * 0.8).clamp(-1.0, 1.0)));
        }
    }
}

/// The receiver's view of the signal (the C++ HdrTelemetry, the L1 half; the station half is `L2View`).
#[derive(Debug, Clone, Default)]
pub struct HdrTelemetry {
    /// 0 searching, 1 signal found, 2 locked (block sync), 3 decoding (L1 frames).
    pub state: i32,
    pub band: i32,
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub level_db: f32,
    pub mer_lower: f32,
    pub mer_upper: f32,
    pub ber: f64,
    pub mode: i32,
    pub mode_name: String,
    pub block_count: i32,
    pub syncs: u64,
    pub p1_ok: u64,
    pub p1_bad: u64,
    pub p3_ok: u64,
    pub p3_bad: u64,
    pub mirrored: bool,
    pub time_sec: f64,
}

pub fn summary(t: &HdrTelemetry, v: &L2View) -> String {
    if t.state < 2 {
        return format!("HD Radio: searching, level {:.1} dBFS", t.level_db);
    }
    let n = v.programs.len();
    format!(
        "HD Radio {} {}, MER {:.1} dB, {} program{}{}{}",
        if t.band == 2 { "AM" } else { "FM" },
        t.mode_name,
        t.snr_db,
        n,
        if n == 1 { "" } else { "s" },
        if v.call_sign.is_empty() { "" } else { ", " },
        v.call_sign
    )
}

pub struct HdrReceiver {
    inbuf: Vec<C>,
    l2: L2Decoder,
    fm: FmRx,
    am: AmRx,
    l2m: L2Decoder,
    am_m: AmRx,
    interp: Interp,
    analog: Analog,
    analog_on: bool,
    center_hz: f64,
    band: i32,
    mirror: bool,
    mirror_since: f64,
    lost_for: f64,
    fm_last_p1: f64,
    am_last_p1: f64,
    m_last_p1: f64,
    fm_bad_p1: u32,
    am_bad_p1: u32,
    m_bad_p1: u32,
    now: f64,
    next_report: f64,
    power: f64,
    n_power: u64,
    tel: HdrTelemetry,
    view: L2View,
    decodes: u64,
    // what was reported already
    station_sig: String,
    call_first: Option<f64>,
    slogan: String,
    message: String,
    psd_sig: Vec<(i32, String)>,
    alerts: Vec<String>,
    tables_sig: String,
    next_constel: f64,
    work: Vec<C>,
    mirror_buf: Vec<C>,
    pcm: Vec<f32>,
}

impl Default for HdrReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl HdrReceiver {
    pub fn new() -> Self {
        HdrReceiver {
            inbuf: Vec::with_capacity(PIECE),
            l2: L2Decoder::new(),
            fm: FmRx::new(),
            am: AmRx::new(),
            l2m: L2Decoder::new(),
            am_m: AmRx::new(),
            interp: Interp::new(),
            analog: Analog::new(),
            analog_on: true,
            center_hz: 0.0,
            band: 0,
            mirror: false,
            mirror_since: 0.0,
            lost_for: 0.0,
            fm_last_p1: -1e9,
            am_last_p1: -1e9,
            m_last_p1: -1e9,
            fm_bad_p1: 0,
            am_bad_p1: 0,
            m_bad_p1: 0,
            now: 0.0,
            next_report: 0.0,
            power: 0.0,
            n_power: 0,
            tel: HdrTelemetry {
                level_db: -200.0,
                mode: -1,
                block_count: -1,
                ..Default::default()
            },
            view: L2View::default(),
            decodes: 0,
            station_sig: String::new(),
            call_first: None,
            slogan: String::new(),
            message: String::new(),
            psd_sig: Vec::new(),
            alerts: Vec::new(),
            tables_sig: String::new(),
            next_constel: 0.0,
            work: Vec::new(),
            mirror_buf: Vec::new(),
            pcm: Vec::new(),
        }
    }

    pub fn telemetry(&self) -> &HdrTelemetry {
        &self.tel
    }
    pub fn view(&self) -> &L2View {
        &self.view
    }
    /// The step of the AM sample clock interpolator (input samples per output sample).
    pub fn clock_step(&self) -> f64 {
        self.interp.step
    }
    pub fn l2(&self) -> &L2Decoder {
        &self.l2
    }

    fn reset_l1(&mut self) {
        self.fm.reset();
        self.am.reset();
        self.am_m.reset();
        self.interp = Interp::new();
    }

    fn say(out: &mut RxOutput, s: impl Into<String>) {
        out.text.push(TextOut {
            channel: "log".into(),
            text: s.into() + "\n",
        });
    }

    fn piece(&mut self, x: &[C], out: &mut RxOutput) {
        self.work.clear();
        for &v in x {
            let v = clean(v);
            let v = if self.mirror { v.conj() } else { v };
            self.power += v.norm_sqr() as f64;
            self.work.push(v);
        }
        self.n_power += x.len() as u64;
        // the AM sample clock: the interpolator takes out what the receiver measures
        let mut bb = std::mem::take(&mut self.work);
        if self.band == 2 && self.interp.step != 1.0 {
            let mut o = Vec::with_capacity(bb.len() + 4);
            self.interp.process(&bb, &mut o);
            bb = o;
        }
        let now = self.now;
        if self.band != 2 {
            let mut s = Sink {
                l2: &mut self.l2,
                now,
                last_p1: &mut self.fm_last_p1,
                bad_p1: &mut self.fm_bad_p1,
            };
            self.fm.feed(&bb, &mut s);
        }
        if self.band != 1 {
            let mut s = Sink {
                l2: &mut self.l2,
                now,
                last_p1: &mut self.am_last_p1,
                bad_p1: &mut self.am_bad_p1,
            };
            self.am.feed(&bb, &mut s);
        }
        let dt = x.len() as f64 / RATE;
        if self.band == 0 {
            if self.fm.state() == 2 {
                self.band = 1;
                self.am.reset();
                self.fm_bad_p1 = 0;
                Self::say(out, "HD Radio: FM hybrid signal found");
            } else if self.am.state() == 2 {
                self.band = 2;
                self.fm.reset();
                Self::say(
                    out,
                    if self.am.stats().mode == 2 {
                        "HD Radio: AM all-digital (MA3) signal found"
                    } else {
                        "HD Radio: AM hybrid signal found"
                    },
                );
            }
        } else {
            let st = if self.band == 1 {
                self.fm.state()
            } else {
                self.am.state()
            };
            self.lost_for = if st == 2 { 0.0 } else { self.lost_for + dt };
            if self.lost_for > 8.0 {
                self.band = 0;
                self.lost_for = 0.0;
                self.reset_l1();
            }
        }
        if self.band == 2
            && let Some(ppm) = self.am.clock_ppm()
            && ppm.abs() > 0.5
            && ppm.is_finite()
        {
            self.interp.step = (self.interp.step * (1.0 + ppm * 1e-6)).clamp(0.999, 1.001);
        }
        // the mirrored spectrum: AM block sync only on the conjugated input, three failed FM P1 frames and not one good one, or no P1
        // frame at all for a long time
        let none_good = self.fm_last_p1.max(self.am_last_p1) < self.mirror_since;
        if self.band == 0 && none_good {
            self.mirror_buf.clear();
            self.mirror_buf.extend(bb.iter().map(|v| v.conj()));
            let mut s = Sink {
                l2: &mut self.l2m,
                now,
                last_p1: &mut self.m_last_p1,
                bad_p1: &mut self.m_bad_p1,
            };
            self.am_m.feed(&self.mirror_buf, &mut s);
            self.l2m.events.clear();
        }
        if none_good
            && ((self.band == 0 && self.am_m.state() == 2 && self.am.state() != 2)
                || (self.band == 1 && self.fm_bad_p1 >= 3)
                || self.now - self.mirror_since > MIRROR_WAIT)
        {
            self.mirror = !self.mirror;
            self.mirror_since = self.now;
            self.band = 0;
            self.lost_for = 0.0;
            self.reset_l1();
            self.fm_bad_p1 = 0;
            self.am_bad_p1 = 0;
            self.l2m.reset();
            Self::say(
                out,
                if self.mirror {
                    "HD Radio: the spectrum is mirrored (I and Q swapped), turning it round"
                } else {
                    "HD Radio: trying the spectrum the right way round"
                },
            );
        }
        if self.analog_on {
            let am =
                self.band == 2 || (self.band == 0 && self.center_hz > 0.0 && self.center_hz < 30e6);
            self.analog.process(&bb, am, &mut self.pcm);
        }
        self.work = bb;
        self.now += dt;
        self.l2.set_time(self.now);
        self.events(out);
        while self.now >= self.next_report {
            self.next_report += REPORT_SEC;
            self.report(out);
        }
    }

    fn events(&mut self, out: &mut RxOutput) {
        let ev = std::mem::take(&mut self.l2.events);
        for e in ev {
            match e {
                L2Event::Log(s) => Self::say(out, s),
                L2Event::Psd(p) => {
                    let Some(pr) = self.l2.program(p) else {
                        continue;
                    };
                    let sig = format!("{}|{}|{}|{}", pr.title, pr.artist, pr.album, pr.genre);
                    if self.psd_sig.iter().any(|(n, s)| *n == p && *s == sig) {
                        continue;
                    }
                    self.psd_sig.retain(|(n, _)| *n != p);
                    self.psd_sig.push((p, sig));
                    let mut d = Decode::new(
                        ID,
                        format!(
                            "HD{}: {}{}",
                            p + 1,
                            pr.title,
                            if pr.artist.is_empty() {
                                String::new()
                            } else {
                                format!(" / {}", pr.artist)
                            }
                        ),
                    )
                    .field("type", "program service data")
                    .field("program", format!("HD{}", p + 1))
                    .field("title", &pr.title)
                    .field("artist", &pr.artist);
                    if !pr.album.is_empty() {
                        d = d.field("album", &pr.album);
                    }
                    if !pr.genre.is_empty() {
                        d = d.field("genre", &pr.genre);
                    }
                    if pr.xhdr_lot >= 0 {
                        d = d.field("album art LOT", pr.xhdr_lot);
                    }
                    self.decodes += 1;
                    out.decodes.push(d);
                }
                L2Event::LotDone(port, lot) => {
                    let (Some(info), Some(bytes)) =
                        (self.l2.lot_info(port, lot), self.l2.lot_bytes(port, lot))
                    else {
                        continue;
                    };
                    let what = match self
                        .l2
                        .view()
                        .programs
                        .iter()
                        .find(|p| p.art_port == port || p.logo_port == port)
                    {
                        Some(p) if p.logo_port == port => {
                            format!("HD{} station logo", p.number + 1)
                        }
                        Some(p) => format!("HD{} album art", p.number + 1),
                        None => "data service".into(),
                    };
                    let d = Decode::new(
                        ID,
                        format!("File {} ({} bytes, {})", info.name, info.size, what),
                    )
                    .field("type", "large object")
                    .field("port", format!("{port:04X}"))
                    .field("lot", lot)
                    .field("name", &info.name)
                    .field("bytes", info.size)
                    .field(
                        "mime",
                        format!("{:08X} {}", info.mime, mime_name(info.mime)),
                    )
                    .field("expires", &info.expires);
                    self.decodes += 1;
                    out.decodes.push(d);
                    if let Some((w, h, rgba)) = crate::util::decode_image(bytes) {
                        out.images.push(ImageOut {
                            key: format!("hdr_lot_{port:04x}_{lot}"),
                            title: format!("{} ({what})", info.name),
                            width: w,
                            height: h,
                            rgba,
                            partial: false,
                        });
                    }
                }
                L2Event::Alert => {
                    let v = self.l2.view();
                    if v.alert.is_empty() || self.alerts.contains(&v.alert) {
                        continue;
                    }
                    if self.alerts.len() >= 16 {
                        self.alerts.remove(0);
                    }
                    self.alerts.push(v.alert.clone());
                    self.decodes += 1;
                    out.decodes.push(
                        Decode::new(ID, format!("Emergency alert: {}", v.alert))
                            .field("type", "emergency alert")
                            .field("text", &v.alert),
                    );
                }
                L2Event::Sig => {}
            }
        }
    }

    fn report(&mut self, out: &mut RxOutput) {
        let f = self.fm.stats();
        let a = self.am.stats();
        let is_am = self.band == 2 || (self.band == 0 && a.state > f.state);
        let s: &L1Stats = if is_am { &a } else { &f };
        let last_p1 = if is_am {
            self.am_last_p1
        } else {
            self.fm_last_p1
        };
        let t = &mut self.tel;
        t.time_sec = self.now;
        t.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
        t.band = self.band;
        t.state = s.state;
        if s.state == 2 && self.now - last_p1 < 3.5 {
            t.state = 3;
        }
        t.cfo_hz = s.cfo_hz;
        t.mer_lower = s.mer_lower;
        t.mer_upper = s.mer_upper;
        t.snr_db = if s.state == 2 {
            0.5 * (s.mer_lower + s.mer_upper)
        } else {
            0.0
        };
        t.ber = s.ber;
        t.block_count = s.bc;
        t.syncs = f.syncs + a.syncs;
        t.mode = s.mode;
        t.mode_name = if s.mode < 0 {
            String::new()
        } else if is_am {
            match s.mode {
                1 => "MA1".into(),
                2 => "MA3".into(),
                _ => "MA?".into(),
            }
        } else if s.mode == 0 {
            "none".into()
        } else {
            format!("MP{}", s.mode)
        };
        t.p1_ok = self.l2.pci_ok(0);
        t.p1_bad = self.l2.pci_bad(0);
        t.p3_ok = self.l2.pci_ok(1) + self.l2.pci_ok(2);
        t.p3_bad = self.l2.pci_bad(1) + self.l2.pci_bad(2);
        t.mirrored = self.mirror;
        self.view = self.l2.view();
        if s.state == 2 && self.now >= self.next_constel && !s.constel.is_empty() {
            self.next_constel = self.now + 1.0;
            out.images
                .push(constellation(&s.constel, if is_am { 4.0 } else { 1.6 }));
        }
        self.station(out);
        self.tables(out);
    }

    /// The station decode: once the station's identity is complete (name, long name and location, or 30 s after the call sign
    /// came), and again whenever it changes. The slogan and the station message are decodes of their own.
    fn station(&mut self, out: &mut RxOutput) {
        let v = &self.view;
        if v.call_sign.is_empty() {
            return;
        }
        let first = *self.call_first.get_or_insert(self.now);
        let sig = format!(
            "{}|{}|{}|{}|{}|{:?}",
            v.call_sign, v.station_name, v.long_name, v.country, v.facility_id, v.location
        );
        let complete =
            !v.station_name.is_empty() && !v.long_name.is_empty() && v.location.is_some();
        if sig != self.station_sig && (complete || self.now - first > 30.0) {
            self.station_sig = sig;
            let mut d = Decode::new(
                ID,
                format!(
                    "{}{}{}",
                    v.call_sign,
                    if v.station_name.is_empty() {
                        String::new()
                    } else {
                        format!(" \"{}\"", v.station_name)
                    },
                    if v.long_name.is_empty() {
                        String::new()
                    } else {
                        format!(", {}", v.long_name)
                    }
                ),
            )
            .field("type", "station")
            .field("call sign", &v.call_sign);
            for (k, val) in [
                ("name", &v.station_name),
                ("long name", &v.long_name),
                ("country", &v.country),
            ] {
                if !val.is_empty() {
                    d = d.field(k, val);
                }
            }
            if v.facility_id >= 0 {
                d = d.field("facility id", v.facility_id);
            }
            if let Some((lat, lon, alt)) = v.location {
                d = d.field("altitude (m)", alt).at(lat, lon);
            }
            self.decodes += 1;
            out.decodes.push(d);
        }
        if !v.slogan.is_empty() && v.slogan != self.slogan {
            self.slogan = v.slogan.clone();
            self.decodes += 1;
            out.decodes.push(
                Decode::new(ID, format!("{} slogan: {}", v.call_sign, v.slogan))
                    .field("type", "slogan")
                    .field("text", &v.slogan),
            );
        }
        if !v.message.is_empty() && v.message != self.message {
            self.message = v.message.clone();
            self.decodes += 1;
            out.decodes.push(
                Decode::new(ID, format!("{} message: {}", v.call_sign, v.message))
                    .field("type", "station message")
                    .field("text", &v.message),
            );
        }
    }

    fn tables(&mut self, out: &mut RxOutput) {
        let v = &self.view;
        let progs: Vec<Vec<String>> = v
            .programs
            .iter()
            .map(|p| {
                vec![
                    format!("HD{}", p.number + 1),
                    p.name.clone(),
                    program_type_name(p.ptype).to_string(),
                    if p.codec_mode >= 0 {
                        p.codec_mode.to_string()
                    } else {
                        String::new()
                    },
                    format!("{:.1}", p.kbps),
                    format!("{} / {}", p.packets_ok, p.packets_bad),
                    p.title.clone(),
                    p.artist.clone(),
                    p.album.clone(),
                ]
            })
            .collect();
        let data: Vec<Vec<String>> = v
            .data_services
            .iter()
            .map(|d| {
                vec![
                    if d.from_sig {
                        "SIG".into()
                    } else {
                        "SIS".into()
                    },
                    d.name.clone(),
                    if d.port >= 0 {
                        format!("{:04X}", d.port)
                    } else {
                        String::new()
                    },
                    data_type_name(d.sd_type).to_string(),
                    if d.from_sig {
                        mime_name(d.mime).to_string()
                    } else {
                        format!("{}", d.sis_mime)
                    },
                    format!("{}", d.packets),
                ]
            })
            .collect();
        let lots: Vec<Vec<String>> = v
            .lots
            .iter()
            .map(|l| {
                vec![
                    format!("{:04X}", l.port),
                    l.lot.to_string(),
                    l.name.clone(),
                    mime_name(l.mime).to_string(),
                    format!("{} / {}", l.have.min(l.size), l.size),
                    if l.complete {
                        "yes".into()
                    } else {
                        "no".into()
                    },
                ]
            })
            .collect();
        let t = &self.tel;
        let stats = vec![
            vec![
                "Waveform".into(),
                format!("{} {}", if t.band == 2 { "AM" } else { "FM" }, t.mode_name),
            ],
            vec![
                "MER lower / upper (dB)".into(),
                format!("{:.1} / {:.1}", t.mer_lower, t.mer_upper),
            ],
            vec!["Carrier offset (Hz)".into(), format!("{:.1}", t.cfo_hz)],
            vec!["Channel BER".into(), format!("{:.2e}", t.ber)],
            vec![
                "P1 frames good / bad".into(),
                format!("{} / {}", t.p1_ok, t.p1_bad),
            ],
            vec![
                "P3 frames good / bad".into(),
                format!("{} / {}", t.p3_ok, t.p3_bad),
            ],
            vec![
                "PIDS good / bad".into(),
                format!("{} / {}", v.pids_ok, v.pids_bad),
            ],
            vec!["Audio PDUs".into(), v.pdus.to_string()],
            vec![
                "AAS packets good / bad".into(),
                format!("{} / {}", v.aas_ok, v.aas_bad),
            ],
            vec!["Block syncs".into(), t.syncs.to_string()],
            vec![
                "Spectrum mirrored".into(),
                if t.mirrored {
                    "yes".into()
                } else {
                    "no".into()
                },
            ],
        ];
        let sig = format!("{progs:?}{data:?}{lots:?}");
        let changed = sig != self.tables_sig;
        self.tables_sig = sig;
        if t.state >= 2 {
            out.tables.push(TableOut {
                key: "hdr_stats".into(),
                title: "HD Radio signal".into(),
                columns: vec!["".into(), "".into()],
                rows: stats,
            });
        }
        if !changed {
            return;
        }
        let cols = |c: &[&str]| c.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "hdr_programs".into(),
            title: "Programs".into(),
            columns: cols(&[
                "Program",
                "Name",
                "Type",
                "Codec mode",
                "kbit/s",
                "Packets ok / bad",
                "Title",
                "Artist",
                "Album",
            ]),
            rows: progs,
        });
        out.tables.push(TableOut {
            key: "hdr_data".into(),
            title: "Data services".into(),
            columns: cols(&["From", "Name", "Port", "Type", "MIME", "Packets"]),
            rows: data,
        });
        out.tables.push(TableOut {
            key: "hdr_lots".into(),
            title: "Files (LOT)".into(),
            columns: cols(&["Port", "LOT", "Name", "MIME", "Bytes", "Complete"]),
            rows: lots,
        });
    }

    fn clear(&mut self) {
        let (analog_on, center) = (self.analog_on, self.center_hz);
        *self = Self::new();
        self.analog_on = analog_on;
        self.center_hz = center;
    }
}

fn constellation(pts: &[C], range: f32) -> ImageOut {
    const N: usize = 128;
    let mut rgba = vec![0u8; N * N * 4];
    for px in rgba.chunks_exact_mut(4) {
        px.copy_from_slice(&[16, 20, 28, 255]);
    }
    for i in 0..N {
        for p in [i * N + N / 2, (N / 2) * N + i] {
            rgba[p * 4..p * 4 + 4].copy_from_slice(&[60, 64, 72, 255]);
        }
    }
    for v in pts.iter().take(20_000) {
        if !v.re.is_finite() || !v.im.is_finite() {
            continue;
        }
        let x = ((v.re / range + 1.0) * 0.5 * N as f32) as isize;
        let y = ((1.0 - v.im / range) * 0.5 * N as f32) as isize;
        if (0..N as isize).contains(&x) && (0..N as isize).contains(&y) {
            let p = (y as usize * N + x as usize) * 4;
            rgba[p..p + 4].copy_from_slice(&[240, 190, 90, 255]);
        }
    }
    ImageOut {
        key: "hdr_constellation".into(),
        title: "Constellation".into(),
        width: N as u32,
        height: N as u32,
        rgba,
        partial: true,
    }
}

impl Receiver for HdrReceiver {
    fn mode(&self) -> onair_core::ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            let k = (PIECE - self.inbuf.len()).min(iq.len() - i);
            self.inbuf.extend_from_slice(&iq[i..i + k]);
            i += k;
            if self.inbuf.len() == PIECE {
                let buf = std::mem::take(&mut self.inbuf);
                self.piece(&buf, out);
                self.inbuf = buf;
                self.inbuf.clear();
            }
        }
        if !self.pcm.is_empty() {
            push_audio(out, 48_000, 1, &self.pcm);
            self.pcm.clear();
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.tel.state >= 2,
            level_db: self.tel.level_db,
            snr_db: (self.tel.state >= 2).then_some(self.tel.snr_db),
            text: summary(&self.tel, &self.view),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "analog",
            "Analog audio (the host station)",
            self.analog_on,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "analog" => {
                Param::bool("analog", "", false).kind.check(value)?;
                self.analog_on = value == "true";
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        if f.is_finite() {
            self.center_hz = f;
        }
    }
}
