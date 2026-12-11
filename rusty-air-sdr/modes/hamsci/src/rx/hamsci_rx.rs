// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(300.0),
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

    pub(super) fn build(&mut self) {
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

    pub(super) fn secs(&self) -> f64 {
        self.n as f64 / self.rate
    }

    pub(super) fn audio_outputs(&mut self, out: &mut RxOutput, show: bool) {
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

    pub(super) fn sid_outputs(&mut self, out: &mut RxOutput, show: bool) {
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

    pub(super) fn rio_outputs(&mut self, out: &mut RxOutput, show: bool) {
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
}
