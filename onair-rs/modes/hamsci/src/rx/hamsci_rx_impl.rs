// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HamsciRx {
    pub(super) fn pulsar_outputs(&mut self, out: &mut RxOutput, show: bool) {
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

    pub(super) fn evt_outputs(&mut self, out: &mut RxOutput, show: bool) {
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
        self.lock_hold
            .count(self.decodes, iq.len() as f64 / self.rate.max(1.0));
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
            locked: self.lock_hold.locked(),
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
