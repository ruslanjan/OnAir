// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sections of the Transmit page: safety, what to send, the target
//! and the status.

use super::*;

impl TxPanel {
    pub(super) fn safety_ui(&mut self, ui: &mut Ui) {
        let sc = &mut self.s.safety;
        ui.horizontal(|ui| {
            ui.label("Licence class");
            let mut i = LicenceClass::NAMES
                .iter()
                .position(|n| *n == sc.licence.name())
                .unwrap_or(0);
            egui::ComboBox::from_id_salt("tx_licence")
                .selected_text(LicenceClass::NAMES[i])
                .show_index(ui, &mut i, LicenceClass::NAMES.len(), |k| {
                    LicenceClass::NAMES[k]
                });
            if LicenceClass::NAMES[i] != sc.licence.name() {
                sc.licence = match i {
                    1 => LicenceClass::Entry,
                    2 => LicenceClass::Intermediate,
                    3 => LicenceClass::Full,
                    4 => LicenceClass::Custom(LicenceClass::Entry.bands()),
                    _ => LicenceClass::None,
                };
            }
            ui.label("Call sign");
            ui.add(egui::TextEdit::singleline(&mut sc.callsign).desired_width(80.0));
            if !sc.callsign.is_empty() && !safety::call_valid(&sc.callsign) {
                ui.colored_label(Color32::YELLOW, "not a valid call sign");
            }
        });
        if let LicenceClass::Custom(bands) = &mut sc.licence {
            let mut remove = None;
            for (i, b) in bands.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut b.name).desired_width(50.0));
                    let mut lo = b.lo_hz / 1e6;
                    let mut hi = b.hi_hz / 1e6;
                    ui.add(egui::DragValue::new(&mut lo).speed(0.01).suffix(" MHz"));
                    ui.add(egui::DragValue::new(&mut hi).speed(0.01).suffix(" MHz"));
                    ui.add(
                        egui::DragValue::new(&mut b.max_power_w)
                            .range(0.0..=2000.0)
                            .suffix(" W"),
                    );
                    b.lo_hz = lo * 1e6;
                    b.hi_hz = hi * 1e6;
                    if ui.small_button("x").clicked() {
                        remove = Some(i);
                    }
                });
            }
            if let Some(i) = remove {
                bands.remove(i);
            }
            if ui.small_button("Add band").clicked() {
                bands.push(safety::BandLimit {
                    name: "new".into(),
                    lo_hz: 144e6,
                    hi_hz: 146e6,
                    max_power_w: 10.0,
                });
            }
        } else if !sc.licence.bands().is_empty() {
            let t: Vec<String> = sc
                .licence
                .bands()
                .iter()
                .map(|b| format!("{} {:.0} W", b.name, b.max_power_w))
                .collect();
            ui.small(format!(
                "Example table: {}. Check your national rules.",
                t.join(", ")
            ));
        }
        ui.horizontal(|ui| {
            ui.label("Time limit");
            ui.add(
                egui::DragValue::new(&mut sc.time_limit_s)
                    .range(1.0..=safety::MAX_TIME_LIMIT_S)
                    .suffix(" s"),
            );
            ui.label("ID every");
            ui.add(
                egui::DragValue::new(&mut sc.id_interval_s)
                    .range(10.0..=600.0)
                    .suffix(" s"),
            );
            ui.add(
                egui::DragValue::new(&mut sc.id_wpm)
                    .range(5.0..=40.0)
                    .suffix(" WPM"),
            );
        });
        ui.checkbox(
            &mut sc.radio_output,
            RichText::new("Enable radio output (RF from the antenna; not saved)")
                .color(Color32::LIGHT_RED),
        );
    }

    pub(super) fn what_ui(&mut self, ui: &mut Ui, cx: &PanelCtx<'_>) {
        ui.horizontal(|ui| {
            ui.radio_value(&mut self.s.what, What::Mode, "Mode test signal");
            ui.radio_value(&mut self.s.what, What::Voice, "Voice (WAV)");
            ui.radio_value(&mut self.s.what, What::Dtmf, "DTMF");
            ui.radio_value(&mut self.s.what, What::Carrier, "Carrier");
        });
        match self.s.what {
            What::Mode => {
                let cur = self.mode_id(cx);
                let name = onair_modes::registry::name(cur);
                egui::ComboBox::from_id_salt("tx_mode")
                    .selected_text(name)
                    .height(400.0)
                    .show_ui(ui, |ui| {
                        if ui
                            .selectable_label(self.s.mode.is_none(), "The selected receive mode")
                            .clicked()
                        {
                            self.s.mode = None;
                        }
                        for (id, n) in modes_with_generator() {
                            if ui
                                .selectable_label(self.s.mode.as_deref() == Some(id), n)
                                .clicked()
                            {
                                self.s.mode = Some(id.to_owned());
                            }
                        }
                    });
                if onair_modes::registry::get(cur).is_some_and(|d| d.generator.is_none()) {
                    ui.colored_label(Color32::YELLOW, format!("{name} has no transmit generator"));
                }
            }
            What::Voice | What::Dtmf => {
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("tx_mod")
                        .selected_text(self.s.modulation.name())
                        .show_ui(ui, |ui| {
                            for m in Modulation::ALL {
                                ui.selectable_value(&mut self.s.modulation, m, m.name());
                            }
                        });
                    if self.s.what == What::Voice {
                        if ui.button("WAV file...").clicked()
                            && let Some(p) = rfd::FileDialog::new()
                                .add_filter("WAV", &["wav"])
                                .pick_file()
                        {
                            self.s.wav = Some(p);
                            self.wav_audio = None;
                        }
                        ui.checkbox(&mut self.s.looped, "loop");
                    }
                });
                if self.s.what == What::Voice {
                    self.wav_status(ui);
                }
                ui.horizontal(|ui| {
                    ui.label("Keys");
                    ui.add(egui::TextEdit::singleline(&mut self.s.keys).desired_width(120.0));
                    for k in [
                        "1", "2", "3", "A", "4", "5", "6", "B", "7", "8", "9", "C", "*", "0", "#",
                        "D",
                    ] {
                        if ui.small_button(k).clicked() {
                            if self.sending() {
                                self.dtmf.push(k);
                            } else {
                                self.s.keys.push_str(k);
                            }
                        }
                    }
                });
                if self.sending() && ui.button("Send the keys now").clicked() {
                    self.dtmf.set_timing(DtmfTiming::default());
                    self.dtmf.push(&self.s.keys);
                }
                let sent = self.dtmf.sent();
                if !sent.is_empty() {
                    ui.small(format!("Keys sent: {sent}"));
                }
            }
            What::Carrier => {
                ui.small("An unmodulated carrier, for drive and SWR into a dummy load.");
            }
        }
    }

    pub(super) fn wav_status(&mut self, ui: &mut Ui) {
        if let Some(rx) = &self.wav_loading
            && let Ok(r) = rx.try_recv()
        {
            self.wav_loading = None;
            match r {
                Ok((p, a)) => self.wav_audio = Some((p, Arc::new(a))),
                Err(e) => self.message = e,
            }
        }
        let Some(p) = self.s.wav.clone() else {
            ui.small("No WAV file.");
            return;
        };
        match &self.wav_audio {
            Some((lp, a)) if *lp == p => {
                ui.small(format!(
                    "{}: {:.1} s",
                    p.display(),
                    a.len() as f64 / onair_tx::voice::VOICE_RATE
                ));
            }
            _ if self.wav_loading.is_some() => {
                ui.small("Reading the WAV file...");
            }
            _ => {
                let (tx, rx) = channel();
                self.wav_loading = Some(rx);
                std::thread::spawn(move || {
                    let r = std::fs::read(&p)
                        .map_err(|e| format!("{}: {e}", p.display()))
                        .and_then(|b| {
                            onair_tx::voice::wav_to_voice_rate(&b).map_err(|e| e.to_string())
                        })
                        .map(|a| (p, a));
                    let _ = tx.send(r);
                });
            }
        }
    }

    pub(super) fn target_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.label("Send to");
            ui.radio_value(&mut self.s.target, Target::DummyLoad, "Dummy load");
            ui.radio_value(&mut self.s.target, Target::IqFile, "IQ file");
            ui.radio_value(&mut self.s.target, Target::Network, "Network");
            ui.radio_value(&mut self.s.target, Target::Radio, "Radio")
                .on_hover_text("A radio that can transmit (HackRF, PlutoSDR, LimeSDR ...). An RTL-SDR, an Airspy and an SDRplay only receive.");
        });
        match self.s.target {
            Target::DummyLoad => {
                ui.small("Nothing leaves the computer.");
            }
            Target::IqFile => {
                ui.horizontal(|ui| {
                    let f = self
                        .s
                        .folder
                        .as_ref()
                        .map_or("(the current folder)".into(), |p| p.display().to_string());
                    ui.label(f);
                    if ui.button("Folder...").clicked()
                        && let Some(p) = rfd::FileDialog::new().pick_folder()
                    {
                        self.s.folder = Some(p);
                    }
                    egui::ComboBox::from_id_salt("tx_fmt")
                        .selected_text(self.s.format.name())
                        .show_ui(ui, |ui| {
                            for f in FileFormat::ALL {
                                ui.selectable_value(&mut self.s.format, f, f.name());
                            }
                        });
                });
            }
            Target::Network => {
                ui.horizontal(|ui| {
                    ui.radio_value(&mut self.s.net_tcp, false, "UDP to");
                    ui.radio_value(&mut self.s.net_tcp, true, "TCP, serve on");
                    ui.add(egui::TextEdit::singleline(&mut self.s.net_addr).desired_width(150.0));
                });
            }
            Target::Radio => {
                ui.horizontal(|ui| {
                    ui.label("Driver");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.s.radio_driver).desired_width(80.0),
                    );
                    ui.label("Arguments");
                    ui.add(egui::TextEdit::singleline(&mut self.s.radio_args).desired_width(160.0));
                    ui.label("Power");
                    ui.add(
                        egui::DragValue::new(&mut self.s.power_w)
                            .range(0.0..=2000.0)
                            .suffix(" W"),
                    );
                });
                if rx_only(&self.s.radio_driver) {
                    ui.colored_label(Color32::YELLOW, "This radio only receives. Select a radio that can transmit, or another target.");
                }
                if !self.s.safety.radio_output {
                    ui.colored_label(
                        Color32::YELLOW,
                        "Radio output is off: the start is refused.",
                    );
                }
            }
        }
        if self.s.target != Target::Radio {
            ui.horizontal(|ui| {
                ui.label("Sample rate");
                ui.add(
                    egui::DragValue::new(&mut self.s.rate)
                        .range(8_000.0..=20e6)
                        .speed(1000.0)
                        .suffix(" Hz"),
                );
            });
        }
        ui.horizontal(|ui| {
            ui.label("Centre");
            ui.add(
                egui::DragValue::new(&mut self.s.center_mhz)
                    .range(0.0..=10_000.0)
                    .speed(0.001)
                    .suffix(" MHz"),
            );
            ui.label("Offset");
            ui.add(
                egui::DragValue::new(&mut self.s.offset_khz)
                    .range(-10_000.0..=10_000.0)
                    .suffix(" kHz"),
            );
            ui.checkbox(&mut self.s.endless, "until stopped");
            if !self.s.endless {
                ui.add(
                    egui::DragValue::new(&mut self.s.seconds)
                        .range(0.1..=3600.0)
                        .suffix(" s"),
                );
            }
        });
    }

    pub(super) fn status_ui(&mut self, ui: &mut Ui) {
        if let Some(rx) = &self.starting
            && let Ok(r) = rx.try_recv()
        {
            self.starting = None;
            match r {
                Ok(s) => {
                    self.session = Some(s);
                    self.message = "sending".into();
                }
                Err(e) => self.message = format!("refused: {e}"),
            }
        }
        if !self.message.is_empty() {
            ui.label(&self.message);
        }
        let Some(s) = &self.session else { return };
        let st = s.stats();
        let state = if st.running {
            if st.sending_id {
                "sending the identification"
            } else {
                "sending"
            }
        } else if st.finished {
            "ended"
        } else if st.stopped {
            "stopped"
        } else {
            "failed"
        };
        ui.label(format!(
            "{state}: {:.1} s, {:.0} samples/s, peak {:.2}, RMS {:.2}, limited {:.2} %, IDs {}{}",
            st.seconds,
            st.rate_hz,
            st.peak,
            st.rms,
            st.limited_pct,
            st.ids_sent,
            st.error
                .map(|e| format!(", error: {e}"))
                .unwrap_or_default()
        ));
        if ui.button("Measure the last 0.5 s").clicked() {
            let (x, rate) = s.tap();
            let p = measure::welch_psd(&x, rate, 4096, 64);
            let papr = measure::papr(&x);
            let obw = measure::obw_hz(&p, 0.99);
            let m = measure::check_mask(
                &p,
                &measure::generic_mask(obw),
                obw,
                measure::centroid_hz(&p),
            );
            self.measured = Some(format!(
                "99 % bandwidth {:.0} Hz, -26 dB bandwidth {:.0} Hz, centre {:+.0} Hz, PAPR {:.1} dB, generic mask {}",
                obw,
                measure::obw_below_peak_hz(&p, 26.0, 0.0),
                measure::centroid_hz(&p),
                papr.papr_db,
                if !m.valid {
                    "not judged".into()
                } else if m.pass {
                    "passed".to_string()
                } else {
                    format!(
                        "exceeded by {:.1} dB at {:+.0} Hz",
                        m.worst_excess_db, m.at_hz
                    )
                }
            ));
        }
        if let Some(m) = &self.measured {
            ui.small(m);
        }
        egui::CollapsingHeader::new("Log")
            .id_salt("tx_log")
            .show(ui, |ui| {
                for l in s.log() {
                    ui.small(l);
                }
                for e in self.audit.recent(20).iter().rev() {
                    ui.small(safety::audit_line(e));
                }
            });
    }
}

/// True for the drivers of radios that cannot transmit.
pub(super) fn rx_only(driver: &str) -> bool {
    let d = driver.trim().to_ascii_lowercase();
    ["rtl", "rtlsdr", "rtl-sdr", "rtl_tcp", "rtltcp", "rtlusb", "airspy", "airspyhf", "sdrplay"].contains(&d.as_str())
}
