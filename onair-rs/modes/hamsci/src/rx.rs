// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The receivers of the ham science modes: one type for all sixteen rows, built with the kind. Port of
//! core/src/hamsci/hamsci_rx.cpp (the engine side): the audio kinds take the upper sideband of the channel (USB
//! dial at 0 Hz, 12 kHz) into their decoder; the science kinds take the complex samples. What the C++ panels showed
//! is given as decodes, running text, tables and pictures.

use crate::evt::{EvtKind, EvtMonitor};
use crate::fsk441::Fsk441Decoder;
use crate::iscat::IscatDecoder;
use crate::jt6m::Jt6mDecoder;
use crate::pi4::Pi4Decoder;
use crate::pulsar::{PulsarConfig, PulsarFolder, PulsarResult, TARGETS};
use crate::qrss::QrssGrabber;
use crate::rio::Riometer;
use crate::sid::{STATIONS, SidMonitor};
use crate::throb::ThrobDecoder;
use crate::util::{clean, line_plot, spectrogram};
use onair_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use onair_dsp::{Sideband, SsbDemod};
use std::thread::JoinHandle;

/// The audio rate of the digital and grabber kinds (their complex input rate too).
pub const AUDIO_RATE: f64 = 12_000.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Qrss,
    Dfcw,
    Fsk441,
    Iscat,
    Pi4,
    Throb,
    Jt6m,
    Sid,
    Riometer,
    Pulsar,
    Evt(EvtKind),
}

impl Kind {
    pub fn is_audio(self) -> bool {
        matches!(
            self,
            Kind::Qrss
                | Kind::Dfcw
                | Kind::Fsk441
                | Kind::Iscat
                | Kind::Pi4
                | Kind::Throb
                | Kind::Jt6m
        )
    }
}

enum AudioDec {
    Fsk(Fsk441Decoder),
    Jt6m(Box<Jt6mDecoder>),
    Iscat(IscatDecoder),
    Pi4(Pi4Decoder),
    Throb(ThrobDecoder),
    Qrss(Box<QrssGrabber>),
}

struct PulsarRx {
    folder: PulsarFolder,
    worker: Option<JoinHandle<PulsarResult>>,
    result: PulsarResult,
    next: f64,
    reported: bool,
    target: usize,
}

#[allow(clippy::large_enum_variant)] // one per receiver
enum Core {
    Audio {
        demod: SsbDemod,
        audio: Vec<f32>,
        dec: AudioDec,
    },
    Sid(Box<SidMonitor>),
    Rio(Box<Riometer>),
    Pulsar(Box<PulsarRx>),
    Evt(Box<EvtMonitor>),
}

pub struct HamsciRx {
    id: ModeId,
    kind: Kind,
    rate: f64,
    core: Core,
    centre_hz: Hz,
    offset_hz: Hz,
    n: u64,
    next_show: u64,
    level_acc: f64,
    level_n: u64,
    level_db: f32,
    snr_db: Option<f32>,
    decodes: u64,
    found: String,
    text_sent: String,
    folded: String,
    last_event: bool,
    // settings kept across reset
    qrss_centre: f64,
    qrss_dot: f64,
    dfcw_rev: bool,
    variant: Option<usize>,
    thr_db: f64,
    sid_rise: f64,
    rio_lon: f64,
    rio_thr: f64,
    period_s: f64,
    dm: f64,
}

const ISCAT_VARIANTS: [&str; 3] = ["Auto", "ISCAT-A", "ISCAT-B"];
const THROB_VARIANTS: [&str; 7] = [
    "Auto", "Throb1", "Throb2", "Throb4", "ThrobX1", "ThrobX2", "ThrobX4",
];

impl HamsciRx {
    pub fn new(id: ModeId, kind: Kind, rate: f64) -> Self {
        let mut r = HamsciRx {
            id,
            kind,
            rate,
            core: Core::Sid(Box::default()),
            centre_hz: 0.0,
            offset_hz: 0.0,
            n: 0,
            next_show: 0,
            level_acc: 0.0,
            level_n: 0,
            level_db: -200.0,
            snr_db: None,
            decodes: 0,
            found: String::new(),
            text_sent: String::new(),
            folded: String::new(),
            last_event: false,
            qrss_centre: 0.0,
            qrss_dot: 0.0,
            dfcw_rev: false,
            variant: None,
            thr_db: 0.0,
            sid_rise: 1.5,
            rio_lon: 20.0,
            rio_thr: 0.3,
            period_s: TARGETS[0].period_s,
            dm: TARGETS[0].dm,
        };
        r.build();
        r
    }

    fn build(&mut self) {
        let fs = AUDIO_RATE;
        self.core = match self.kind {
            Kind::Sid => {
                let mut m = SidMonitor::new();
                m.rise_db = self.sid_rise;
                m.configure(self.rate, self.centre_hz + self.offset_hz);
                Core::Sid(Box::new(m))
            }
            Kind::Riometer => {
                let mut m = Riometer::new();
                if let Core::Rio(old) = &self.core {
                    // keep the quiet-day curve
                    let _ = m.import_qdc(&old.export_qdc());
                }
                m.lon_deg = self.rio_lon;
                m.thr_db = self.rio_thr;
                m.start_unix = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map(|d| d.as_secs_f64())
                    .unwrap_or(0.0);
                m.configure(self.rate);
                Core::Rio(Box::new(m))
            }
            Kind::Pulsar => {
                let target = TARGETS
                    .iter()
                    .position(|t| (t.period_s - self.period_s).abs() < 1e-9)
                    .unwrap_or(usize::MAX);
                let c = PulsarConfig {
                    rate_hz: self.rate,
                    centre_hz: if self.centre_hz > 1e6 {
                        self.centre_hz + self.offset_hz
                    } else {
                        408e6
                    },
                    period_s: self.period_s,
                    dm: self.dm,
                    sample_sec: if self.period_s < 0.1 { 0.25e-3 } else { 0.5e-3 },
                    ..PulsarConfig::default()
                };
                Core::Pulsar(Box::new(PulsarRx {
                    folder: PulsarFolder::new(c),
                    worker: None,
                    result: PulsarResult::default(),
                    next: 20.0,
                    reported: false,
                    target,
                }))
            }
            Kind::Evt(k) => {
                let mut m = EvtMonitor::new(k, self.rate);
                m.thr_db = self.thr_db;
                Core::Evt(Box::new(m))
            }
            k => {
                let dec = match k {
                    Kind::Fsk441 => AudioDec::Fsk(Fsk441Decoder::new(fs)),
                    Kind::Jt6m => AudioDec::Jt6m(Box::new(Jt6mDecoder::new(fs))),
                    Kind::Iscat => {
                        let mut d = IscatDecoder::new(fs);
                        d.variant = self.variant.map(|v| v.min(1)).unwrap_or(2);
                        AudioDec::Iscat(d)
                    }
                    Kind::Pi4 => AudioDec::Pi4(Pi4Decoder::new(fs)),
                    Kind::Throb => {
                        let mut d = ThrobDecoder::new(fs);
                        d.variant = self.variant;
                        AudioDec::Throb(d)
                    }
                    _ => {
                        let mut g = QrssGrabber::new(fs, k == Kind::Dfcw);
                        g.dfcw_rev = self.dfcw_rev;
                        if self.qrss_centre > 0.0 {
                            g.set_centre(Some(self.qrss_centre));
                        }
                        g.set_dot_sec(self.qrss_dot);
                        AudioDec::Qrss(Box::new(g))
                    }
                };
                Core::Audio {
                    demod: SsbDemod::new(fs as f32, Sideband::Upper, 100.0, 3300.0),
                    audio: Vec::new(),
                    dec,
                }
            }
        };
    }

    fn secs(&self) -> f64 {
        self.n as f64 / self.rate
    }

    fn audio_outputs(&mut self, out: &mut RxOutput, show: bool) {
        let Core::Audio { audio, dec, .. } = &mut self.core else {
            return;
        };
        let mut decs = Vec::new();
        let mut found = None;
        let mut snr = None;
        let mut text = None;
        let mut table = None;
        let mut image = None;
        match dec {
            AudioDec::Fsk(d) => {
                d.feed(audio);
                for b in d.take() {
                    decs.push(
                        Decode::new(self.id, format!("{} ({:+.0} Hz)", b.text, b.freq_offset_hz))
                            .field("text", &b.text)
                            .field("start_s", format!("{:.2}", b.start_sec))
                            .field("duration_s", format!("{:.2}", b.dur_sec))
                            .field("offset_hz", format!("{:.0}", b.freq_offset_hz))
                            .field("contrast_db", format!("{:.1}", b.snr_db)),
                    );
                    snr = Some(b.snr_db as f32);
                    found = Some(format!(
                        "ping at {:.1} s, tuning {:+.0} Hz",
                        b.start_sec, b.freq_offset_hz
                    ));
                }
            }
            AudioDec::Jt6m(d) => {
                d.feed(audio);
                for p in d.take() {
                    decs.push(
                        Decode::new(self.id, format!("{} ({} frames)", p.text, p.frames))
                            .field("text", &p.text)
                            .field("start_s", format!("{:.2}", p.start_sec))
                            .field("duration_s", format!("{:.1}", p.dur_sec))
                            .field("frames", p.frames)
                            .field("offset_hz", format!("{:.0}", p.freq_offset_hz))
                            .field("snr_db", format!("{:.1}", p.snr_db)),
                    );
                    snr = Some(p.snr_db as f32);
                    found = Some(format!("JT6M, tuning {:+.0} Hz", p.freq_offset_hz));
                }
                if let Some(b) = &d.last
                    && b.averaged != self.folded
                {
                    self.folded = b.averaged.clone();
                    text = Some(TextOut {
                        channel: "folded".into(),
                        text: format!("{} (period {})\n", b.averaged, b.period),
                    });
                }
            }
            AudioDec::Iscat(d) => {
                d.feed(audio);
                for r in d.take() {
                    let v = if r.variant == 0 { "A" } else { "B" };
                    decs.push(
                        Decode::new(self.id, format!("{} (ISCAT-{v})", r.text))
                            .field("text", &r.text)
                            .field("variant", format!("ISCAT-{v}"))
                            .field("offset_hz", format!("{:.0}", r.freq_offset_hz))
                            .field("sync", format!("{:.1}", r.sync))
                            .field("frames", r.frames)
                            .field("snr_db", format!("{:.1}", r.snr_db)),
                    );
                    snr = Some(r.snr_db as f32);
                    found = Some(format!("ISCAT-{v}, tuning {:+.0} Hz", r.freq_offset_hz));
                }
            }
            AudioDec::Pi4(d) => {
                d.feed(audio);
                for r in d.take() {
                    decs.push(
                        Decode::new(self.id, format!("{} ({:.1} Hz)", r.text, r.freq_hz))
                            .field("text", &r.text)
                            .field("tone0_hz", format!("{:.1}", r.freq_hz))
                            .field("start_s", format!("{:.1}", r.start_sec))
                            .field("sync", format!("{:.2}", r.sync))
                            .field("snr_db", format!("{:.1}", r.snr_db)),
                    );
                    snr = Some(r.snr_db as f32);
                    found = Some(format!("PI4 at {:.0} Hz", r.freq_hz));
                }
            }
            AudioDec::Throb(d) => {
                d.feed(audio);
                let mut t = String::new();
                for r in d.take() {
                    t.push_str(&r.text);
                    snr = Some(r.snr_db as f32);
                    found = Some(format!(
                        "{} at {:.0} Hz",
                        crate::throb::name(r.variant),
                        r.centre_hz
                    ));
                    self.decodes += r.text.chars().count() as u64;
                }
                if !t.is_empty() {
                    text = Some(TextOut {
                        channel: "rx".into(),
                        text: t,
                    });
                }
            }
            AudioDec::Qrss(g) => {
                g.feed(audio);
                let st = g.state();
                // the grabber re-reads the whole record: the text is a reading that can change; the new tail goes out
                // as running text and the whole reading in the table
                if st.text != self.text_sent {
                    let fresh = st
                        .text
                        .strip_prefix(self.text_sent.as_str())
                        .map(str::to_owned);
                    match fresh {
                        Some(f) if !f.is_empty() => {
                            text = Some(TextOut {
                                channel: "rx".into(),
                                text: f,
                            })
                        }
                        _ => {
                            text = Some(TextOut {
                                channel: "rx".into(),
                                text: format!("\n{}", st.text),
                            })
                        }
                    }
                    self.text_sent = st.text.clone();
                    self.decodes = st.text.len() as u64;
                }
                if st.locked || st.dot_sec > 0.0 {
                    snr = Some(st.snr_db as f32);
                    found = Some(format!(
                        "tone {:.1} Hz, elements {:.1} s",
                        st.centre_hz, st.dot_sec
                    ));
                }
                if show {
                    table = Some(TableOut {
                        key: "qrss".into(),
                        title: "Grabber".into(),
                        columns: vec![
                            "Tone, Hz".into(),
                            "Element, s".into(),
                            "S/N, dB".into(),
                            "Text".into(),
                        ],
                        rows: vec![vec![
                            format!("{:.2}", st.centre_hz),
                            format!("{:.1}", st.dot_sec),
                            format!("{:.1}", st.snr_db),
                            st.text.clone(),
                        ]],
                    });
                    image = spectrogram(
                        "qrss",
                        &format!(
                            "Grabber, {:.1} Hz +- {:.0} Hz",
                            st.centre_hz,
                            st.span_hz / 2.0
                        ),
                        &st.rows,
                        -3.0,
                        25.0,
                    );
                }
            }
        }
        self.decodes += decs.len() as u64;
        out.decodes.extend(decs);
        if let Some(f) = found {
            self.found = f;
        }
        if snr.is_some() {
            self.snr_db = snr;
        }
        out.text.extend(text);
        out.tables.extend(table);
        out.images.extend(image);
    }

    fn sid_outputs(&mut self, out: &mut RxOutput, show: bool) {
        let Core::Sid(m) = &mut self.core else { return };
        for e in m.take_events() {
            let s = &STATIONS[e.station];
            out.decodes.push(
                Decode::new(
                    self.id,
                    format!(
                        "{}: sudden change {:+.1} dB (possible SID)",
                        s.call, e.rise_db
                    ),
                )
                .field("station", s.call)
                .field("khz", s.khz)
                .field("rise_db", format!("{:.2}", e.rise_db))
                .field("time_s", format!("{:.0}", e.time_sec))
                .at(s.lat, s.lon),
            );
            self.decodes += 1;
        }
        let present = m.stations.iter().filter(|s| s.present).count();
        self.found = format!(
            "{present} stations heard, {} sudden changes",
            m.events_total
        );
        if !show {
            return;
        }
        let mut rows = Vec::new();
        let mut hist: Vec<&[f32]> = Vec::new();
        for (i, s) in m.stations.iter().enumerate() {
            if !s.in_span {
                continue;
            }
            let st = &STATIONS[i];
            rows.push(vec![
                st.call.to_string(),
                format!("{:.2}", st.khz),
                st.site.to_string(),
                if s.level_db > -199.0 {
                    format!("{:.1}", s.level_db)
                } else {
                    "-".into()
                },
                if s.baseline_db > -199.0 {
                    format!("{:.1}", s.baseline_db)
                } else {
                    "-".into()
                },
                format!("{:+.1}", s.rise_db),
                if s.present { "yes" } else { "no" }.into(),
                if s.event { "SID" } else { "" }.into(),
            ]);
            if s.present && !s.history.is_empty() && hist.len() < 4 {
                hist.push(&s.history);
            }
        }
        out.tables.push(TableOut {
            key: "stations".into(),
            title: "VLF stations".into(),
            columns: [
                "Call",
                "kHz",
                "Site",
                "Level, dB",
                "Baseline, dB",
                "Rise, dB",
                "Heard",
                "Event",
            ]
            .map(String::from)
            .to_vec(),
            rows,
        });
        if let Some(img) = line_plot(
            "levels",
            "Station levels, dB over noise, one point per minute",
            &hist,
            600,
            200,
        ) {
            out.images.push(img);
        }
    }

    fn rio_outputs(&mut self, out: &mut RxOutput, show: bool) {
        let Core::Rio(m) = &mut self.core else { return };
        let st = m.state();
        if st.event && !self.last_event {
            out.decodes.push(
                Decode::new(self.id, format!("absorption {:.2} dB", st.absorption_db))
                    .field("absorption_db", format!("{:.2}", st.absorption_db))
                    .field("lst_h", format!("{:.2}", st.lst_hours)),
            );
            self.decodes += 1;
        }
        self.last_event = st.event;
        self.found = if st.power_history.is_empty() {
            "measuring the first minute".into()
        } else if !st.have_qdc {
            format!(
                "{:.1} dB, quiet-day curve {} of 288 bins",
                st.power_db, st.qdc_fill
            )
        } else {
            format!("absorption {:.2} dB", st.absorption_db)
        };
        if !show {
            return;
        }
        out.tables.push(TableOut {
            key: "riometer".into(),
            title: "Riometer".into(),
            columns: [
                "Power, dB",
                "QDC, dB",
                "Absorption, dB",
                "LST, h",
                "QDC bins",
                "Interference",
            ]
            .map(String::from)
            .to_vec(),
            rows: vec![vec![
                format!("{:.2}", st.power_db),
                if st.qdc_db > -199.0 {
                    format!("{:.2}", st.qdc_db)
                } else {
                    "-".into()
                },
                format!("{:.2}", st.absorption_db),
                format!("{:.2}", st.lst_hours),
                st.qdc_fill.to_string(),
                format!("{:.0} %", st.interfered_frac * 100.0),
            ]],
        });
        if let Some(img) = line_plot(
            "power",
            "Sky noise power, dB (one point per minute)",
            &[&st.power_history],
            600,
            160,
        ) {
            out.images.push(img);
        }
        if st.have_qdc
            && let Some(img) =
                line_plot("absorption", "Absorption, dB", &[&st.abs_history], 600, 160)
        {
            out.images.push(img);
        }
    }

    fn pulsar_outputs(&mut self, out: &mut RxOutput, show: bool) {
        let id = self.id;
        let Core::Pulsar(p) = &mut self.core else {
            return;
        };
        let obs = p.folder.observed_sec();
        if p.worker.as_ref().is_some_and(|w| w.is_finished()) {
            if let Some(w) = p.worker.take()
                && let Ok(r) = w.join()
            {
                p.result = r;
            }
            let r = &p.result;
            if r.ok && !p.reported {
                p.reported = true;
                let name = TARGETS.get(p.target).map(|t| t.name).unwrap_or("pulsar");
                out.decodes.push(
                    Decode::new(
                        id,
                        format!(
                            "{name} detected: S/N {:.1}, period {:.6} s, DM {:.2}",
                            r.snr, r.period_s, r.dm
                        ),
                    )
                    .field("snr", format!("{:.1}", r.snr))
                    .field("period_s", format!("{:.7}", r.period_s))
                    .field("dm", format!("{:.2}", r.dm))
                    .field("duty", format!("{:.3}", r.duty_cycle))
                    .field("observed_s", format!("{:.0}", r.observed_sec)),
                );
                self.decodes += 1;
            }
            self.snr_db = Some(p.result.snr as f32);
        }
        if obs >= p.next && p.worker.is_none() {
            p.next = obs + 15f64.max(obs * 0.3);
            let cfg = p.folder.config().clone();
            let series = p.folder.series().to_vec();
            p.worker = std::thread::Builder::new()
                .name("pulsar-search".into())
                .spawn(move || crate::pulsar::search(&cfg, &series))
                .ok();
        }
        let r = &p.result;
        self.found = if r.ok {
            format!(
                "detected, S/N {:.1}, period {:.6} s, DM {:.1}",
                r.snr, r.period_s, r.dm
            )
        } else {
            format!(
                "no detection yet ({obs:.0} s observed, best S/N {:.1})",
                r.snr
            )
        };
        if !show {
            return;
        }
        out.tables.push(TableOut {
            key: "pulsar".into(),
            title: "Pulsar search".into(),
            columns: ["Observed, s", "S/N", "Period, s", "DM", "Duty", "Detected"]
                .map(String::from)
                .to_vec(),
            rows: vec![vec![
                format!("{obs:.0}"),
                format!("{:.1}", r.snr),
                format!("{:.7}", r.period_s),
                format!("{:.2}", r.dm),
                format!("{:.3}", r.duty_cycle),
                if r.ok { "yes" } else { "no" }.into(),
            ]],
        });
        if let Some(img) = line_plot(
            "profile",
            "Folded profile (noise sigma units)",
            &[&r.profile],
            400,
            160,
        ) {
            out.images.push(img);
        }
    }

    fn evt_outputs(&mut self, out: &mut RxOutput, show: bool) {
        let id = self.id;
        let Core::Evt(m) = &mut self.core else { return };
        for e in m.take() {
            out.decodes.push(
                Decode::new(id, format!("{} at {:.1} s: {}", e.kind, e.time_sec, e.note))
                    .field("type", &e.kind)
                    .field("time_s", format!("{:.3}", e.time_sec))
                    .field("duration_s", format!("{:.3}", e.dur_sec))
                    .field("frequency_hz", format!("{:.2}", e.freq_hz))
                    .field("peak_db", format!("{:.2}", e.peak_db))
                    .field("aux1", format!("{:.4}", e.aux1))
                    .field("aux2", format!("{:.4}", e.aux2)),
            );
            self.decodes += 1;
        }
        let st = &m.st;
        self.found = st.info.last().cloned().unwrap_or_default();
        self.level_db = st.level_db;
        if !show {
            return;
        }
        let rows: Vec<Vec<f32>> = st.rows.iter().cloned().collect();
        let (lo, hi) = if m.kind == EvtKind::Jove || m.kind == EvtKind::Callisto {
            (-1.0, 8.0)
        } else {
            (-3.0, 25.0)
        };
        if let Some(img) = spectrogram(
            "spectrogram",
            "Spectrogram, dB over the background",
            &rows,
            lo,
            hi,
        ) {
            out.images.push(img);
        }
        if m.kind == EvtKind::Schumann
            && !st.avg_spec.is_empty()
            && let Some(img) = line_plot(
                "average",
                &format!(
                    "Average spectrum from {:.1} Hz, dB over the baseline",
                    st.avg_f0_hz
                ),
                &[&st.avg_spec],
                600,
                200,
            )
        {
            out.images.push(img);
        }
        let mut t = vec![vec![
            st.trend_name.to_string(),
            st.trend
                .last()
                .map(|v| format!("{v:.2}"))
                .unwrap_or_default(),
        ]];
        t.push(vec![
            st.trend2_name.to_string(),
            st.trend2
                .last()
                .map(|v| format!("{v:.2}"))
                .unwrap_or_default(),
        ]);
        t.push(vec!["events".into(), st.events_total.to_string()]);
        if m.kind == EvtKind::Schumann {
            for i in 0..st.peak_hz.len() {
                t.push(vec![
                    format!("mode {}", i + 1),
                    if st.peak_hz[i] > 0.0 {
                        format!(
                            "{:.2} Hz, {:.1} dB, Q {:.1}",
                            st.peak_hz[i], st.peak_db[i], st.peak_q[i]
                        )
                    } else {
                        "-".into()
                    },
                ]);
            }
        }
        for line in &st.info {
            t.push(vec!["status".into(), line.clone()]);
        }
        out.tables.push(TableOut {
            key: "summary".into(),
            title: "Monitor".into(),
            columns: vec!["Item".into(), "Value".into()],
            rows: t,
        });
    }
}

impl Receiver for HamsciRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let clean_iq = |v: &Complex32| Complex32::new(clean(v.re), clean(v.im));
        match &mut self.core {
            Core::Audio { demod, audio, .. } => {
                audio.clear();
                for v in iq {
                    let a = demod.process_sample(clean_iq(v));
                    let a = clean(a);
                    audio.push(a);
                    self.level_acc += f64::from(a) * f64::from(a);
                }
                self.level_n += iq.len() as u64;
            }
            Core::Sid(m) => {
                let x: Vec<Complex32> = iq.iter().map(clean_iq).collect();
                m.feed(&x);
            }
            Core::Rio(m) => {
                let x: Vec<Complex32> = iq.iter().map(clean_iq).collect();
                m.feed(&x);
            }
            Core::Pulsar(p) => {
                let x: Vec<Complex32> = iq.iter().map(clean_iq).collect();
                p.folder.feed(&x);
            }
            Core::Evt(m) => m.feed(iq),
        }
        if !self.kind.is_audio() {
            for v in iq {
                let v = clean_iq(v);
                self.level_acc += f64::from(v.norm_sqr());
            }
            self.level_n += iq.len() as u64;
        }
        self.n += iq.len() as u64;
        let show = self.n >= self.next_show;
        if show {
            self.next_show = self.n + self.rate.max(1.0) as u64;
            if self.level_n > 0 {
                self.level_db =
                    (10.0 * (self.level_acc / self.level_n as f64).max(1e-20).log10()) as f32;
                self.level_acc = 0.0;
                self.level_n = 0;
            }
        }
        match self.kind {
            Kind::Sid => self.sid_outputs(out, show),
            Kind::Riometer => self.rio_outputs(out, show),
            Kind::Pulsar => self.pulsar_outputs(out, show),
            Kind::Evt(_) => self.evt_outputs(out, show),
            _ => self.audio_outputs(out, show),
        }
    }

    fn status(&self) -> RxStatus {
        let text = if self.n == 0 {
            "waiting for samples".to_string()
        } else if self.found.is_empty() {
            format!("listening ({:.0} s)", self.secs())
        } else {
            self.found.clone()
        };
        RxStatus {
            locked: self.decodes > 0,
            level_db: self.level_db,
            snr_db: self.snr_db,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.n = 0;
        self.next_show = 0;
        self.level_acc = 0.0;
        self.level_n = 0;
        self.snr_db = None;
        self.found.clear();
        self.text_sent.clear();
        self.folded.clear();
        self.last_event = false;
        self.build();
    }

    fn params(&self) -> Vec<Param> {
        match self.kind {
            Kind::Qrss | Kind::Dfcw => {
                let mut v = vec![
                    Param::float(
                        "centre_hz",
                        "Tone, Hz (0 = find it)",
                        self.qrss_centre,
                        0.0,
                        3500.0,
                    ),
                    Param::float(
                        "dot_s",
                        "Element length, s (0 = find it)",
                        self.qrss_dot,
                        0.0,
                        120.0,
                    ),
                ];
                if self.kind == Kind::Dfcw {
                    v.push(Param::bool(
                        "reverse",
                        "Dash on the lower frequency",
                        self.dfcw_rev,
                    ));
                }
                v
            }
            Kind::Iscat => {
                let cur = ISCAT_VARIANTS[self.variant.map(|v| v.min(1) + 1).unwrap_or(0)];
                vec![Param::choice("variant", "Variant", cur, &ISCAT_VARIANTS)]
            }
            Kind::Throb => {
                let cur = THROB_VARIANTS[self.variant.map(|v| v.min(5) + 1).unwrap_or(0)];
                vec![Param::choice("variant", "Variant", cur, &THROB_VARIANTS)]
            }
            Kind::Sid => vec![Param::float(
                "rise_db",
                "Sudden change threshold, dB",
                self.sid_rise,
                0.3,
                12.0,
            )],
            Kind::Riometer => {
                let qdc = match &self.core {
                    Core::Rio(m) => m.export_qdc(),
                    _ => String::new(),
                };
                vec![
                    Param::float(
                        "longitude",
                        "Longitude, degrees east",
                        self.rio_lon,
                        -180.0,
                        180.0,
                    ),
                    Param::float(
                        "threshold_db",
                        "Absorption event threshold, dB",
                        self.rio_thr,
                        0.05,
                        6.0,
                    ),
                    Param::text("qdc", "Quiet-day curve (export / import)", &qdc),
                ]
            }
            Kind::Pulsar => {
                let mut names: Vec<&str> = TARGETS.iter().map(|t| t.name).collect();
                names.push("Custom");
                let cur = TARGETS
                    .iter()
                    .find(|t| {
                        (t.period_s - self.period_s).abs() < 1e-9 && (t.dm - self.dm).abs() < 1e-9
                    })
                    .map(|t| t.name)
                    .unwrap_or("Custom");
                vec![
                    Param::choice("target", "Pulsar", cur, &names),
                    Param::float("period_s", "Period, s", self.period_s, 0.0015, 10.0),
                    Param::float("dm", "Dispersion measure, pc/cm3", self.dm, 0.0, 1000.0),
                ]
            }
            Kind::Evt(_) => vec![Param::float(
                "threshold_db",
                "Detection threshold, dB (0 = default)",
                self.thr_db,
                0.0,
                60.0,
            )],
            Kind::Fsk441 | Kind::Jt6m | Kind::Pi4 => Vec::new(),
        }
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let f = || value.trim().parse::<f64>().unwrap_or(0.0);
        match key {
            "centre_hz" => self.qrss_centre = f(),
            "dot_s" => self.qrss_dot = f(),
            "reverse" => self.dfcw_rev = value == "true",
            "variant" => {
                let list: &[&str] = if self.kind == Kind::Iscat {
                    &ISCAT_VARIANTS
                } else {
                    &THROB_VARIANTS
                };
                self.variant = list
                    .iter()
                    .position(|v| *v == value)
                    .and_then(|i| i.checked_sub(1));
            }
            "rise_db" => self.sid_rise = f(),
            "longitude" => self.rio_lon = f(),
            "threshold_db" if self.kind == Kind::Riometer => self.rio_thr = f(),
            "threshold_db" => self.thr_db = f(),
            "qdc" => {
                if let Core::Rio(m) = &mut self.core
                    && !value.trim().is_empty()
                    && !m.import_qdc(value)
                {
                    return Err(Error::Format(
                        "not a quiet-day curve (\"qdc1\" and 288 values)".into(),
                    ));
                }
                return Ok(());
            }
            "target" => {
                if let Some(t) = TARGETS.iter().find(|t| t.name == value) {
                    self.period_s = t.period_s;
                    self.dm = t.dm;
                } else {
                    return Ok(());
                }
            }
            "period_s" => self.period_s = f(),
            "dm" => self.dm = f(),
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        // settings that the running state can take without a restart
        match (&mut self.core, key) {
            (Core::Sid(m), "rise_db") => m.rise_db = self.sid_rise,
            (Core::Rio(m), "longitude") => m.lon_deg = self.rio_lon,
            (Core::Rio(m), "threshold_db") => m.thr_db = self.rio_thr,
            (Core::Evt(m), "threshold_db") => m.thr_db = self.thr_db,
            (
                Core::Audio {
                    dec: AudioDec::Qrss(g),
                    ..
                },
                "reverse",
            ) => g.dfcw_rev = self.dfcw_rev,
            (
                Core::Audio {
                    dec: AudioDec::Qrss(g),
                    ..
                },
                "dot_s",
            ) => g.set_dot_sec(self.qrss_dot),
            (
                Core::Audio {
                    dec: AudioDec::Throb(d),
                    ..
                },
                "variant",
            ) => d.variant = self.variant,
            (
                Core::Audio {
                    dec: AudioDec::Iscat(d),
                    ..
                },
                "variant",
            ) => d.variant = self.variant.map(|v| v.min(1)).unwrap_or(2),
            _ => self.reset(),
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let (c, o) = (
            if center.is_finite() { center } else { 0.0 },
            if offset.is_finite() { offset } else { 0.0 },
        );
        let changed = (c + o - self.centre_hz - self.offset_hz).abs() > 1.0;
        self.centre_hz = c;
        self.offset_hz = o;
        match &mut self.core {
            Core::Sid(m) if changed => {
                m.configure(self.rate, c + o);
            }
            Core::Pulsar(_) if changed && c > 1e6 => self.reset(),
            _ => {}
        }
    }
}
