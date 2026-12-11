// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl ShortwaveReceiver {
    pub fn new() -> ShortwaveReceiver {
        ShortwaveReceiver {
            listen: Listener::new(Demod::Am, Demod::Am.default_bw()),
            demod: Demod::Am,
            bw: 0.0,
            user_chan: 0.0,
            router: Router::default(),
            slots: Vec::new(),
            applied_rev: 0,
            dial_hz: 0.0,
            ident: SwIdent::default(),
            interval: IntervalDetector::new(AUDIO_RATE as usize),
            sched_path: String::new(),
            sched_note: String::new(),
            fixed_time: None,
            signal_sec: 0.0,
            next_table: 0.0,
            last_guess: String::new(),
            decodes: 0,
            buf: Vec::new(),
        }
    }
    pub fn router(&self) -> &Router {
        &self.router
    }
    pub fn ident_mut(&mut self) -> &mut SwIdent {
        &mut self.ident
    }
    /// Tests and recordings: the UTC time (Unix seconds) the schedule is looked up at, None for the computer clock.
    pub fn set_time(&mut self, t: Option<f64>) {
        self.fixed_time = t;
    }
    pub fn listener(&self) -> &Listener {
        &self.listen
    }
    /// What a running decoder decoded: (its channel, the newest text) per signal.
    pub fn decoder_text(&self, d: Dec) -> Vec<(String, String)> {
        self.slots
            .iter()
            .filter(|s| s.dec == d)
            .flat_map(|s| s.text.iter().map(|(k, v)| (k.clone(), v.clone())))
            .collect()
    }
    pub fn running(&self) -> Vec<Dec> {
        self.slots.iter().map(|s| s.dec).collect()
    }
    pub fn start(&mut self, d: Dec) -> bool {
        available(d) && self.router.start(d) && {
            self.push_channel();
            true
        }
    }
    pub fn stop(&mut self, d: Dec) -> bool {
        let r = self.router.stop(d);
        self.push_channel();
        r
    }
    pub fn set_channel(&mut self, hz: f64) {
        if hz.is_finite() {
            self.user_chan = hz.clamp(-RATE * 0.48, RATE * 0.48);
            self.router.set_channel(self.user_chan);
            self.push_channel();
        }
    }
    pub fn set_demod(&mut self, d: Demod) {
        self.demod = d;
        let bw = if self.bw > 0.0 {
            self.bw
        } else {
            d.default_bw()
        };
        self.listen.set_demod(d, bw);
        self.push_channel();
    }
    /// The listening channel: the marker plus the running decoder's audio shift.
    pub(super) fn push_channel(&mut self) {
        let shift = self
            .router
            .audio_shift_hz(self.demod == Demod::Usb, self.demod == Demod::Lsb);
        self.listen.set_channel(self.user_chan + shift);
    }
    pub(super) fn sync(&mut self) {
        if self.router.revision() != self.applied_rev {
            self.applied_rev = self.router.revision();
            let on = self.router.running();
            self.slots.retain(|s| on.contains(&s.dec));
            for d in on {
                if !self.slots.iter().any(|s| s.dec == d)
                    && let Some(s) = Slot::new(d)
                {
                    self.slots.push(s);
                }
            }
            self.slots.sort_by_key(|s| s.dec);
        }
        for s in &mut self.slots {
            let p = self.router.plan(s.dec);
            s.place(p.dial_offset_hz, p.mirror, self.dial_hz);
        }
    }
    pub(super) fn now(&self) -> f64 {
        self.fixed_time
            .map(|t| t + self.signal_sec)
            .unwrap_or_else(now_utc)
    }
    pub fn listened_khz(&self) -> f64 {
        (self.dial_hz + self.user_chan) / 1e3
    }

    pub(super) fn station_outputs(&mut self, out: &mut RxOutput) {
        let t = self.now();
        let days = (t / 86_400.0).floor();
        let minute = ((t - days * 86_400.0) / 60.0) as i32;
        // 1970-01-01 was a Thursday (3 counted from Monday)
        let day = ((days as i64 + 3).rem_euclid(7)) as u32;
        let khz = self.listened_khz();
        let rep = self.interval.repeating();
        let inp = IdentInput {
            khz,
            utc_minute: minute,
            weekday_mon0: day,
            interval_signal: rep,
            interval_print: if rep {
                self.interval.fingerprint()
            } else {
                Vec::new()
            },
            ..Default::default()
        };
        let g = self.ident.guess(&inp);
        let top = g.first().map(|g| g.station.clone()).unwrap_or_default();
        if top != self.last_guess {
            if let Some(b) = g.first() {
                let mut d =
                    Decode::new(ID, format!("Probably {} ({}, estimated)", b.station, b.why))
                        .field("kHz", format!("{khz:.1}"))
                        .field("score", format!("{:.2}", b.score));
                if let Some(band) = band_at(khz) {
                    d = d.field("band", band.name);
                }
                out.decodes.push(d);
                self.decodes += 1;
            }
            self.last_guess = top;
        }
        let rows: Vec<Vec<String>> = self
            .ident
            .on_now(khz, minute, day)
            .take(50)
            .map(|e| {
                vec![
                    format!("{:.1}", e.khz),
                    format!(
                        "{:02}{:02}-{:02}{:02}",
                        e.start_min / 60,
                        e.start_min % 60,
                        e.end_min / 60,
                        e.end_min % 60
                    ),
                    e.station.clone(),
                    e.lang.clone(),
                    e.target.clone(),
                    e.itu.clone(),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "sw-schedule".into(),
            title: format!(
                "On the air now near {khz:.1} kHz{} (from your schedule file, {} entries; estimates)",
                band_at(khz).map(|b| format!(", {} band", b.name)).unwrap_or_default(),
                self.ident.schedule_size()
            ),
            columns: ["kHz", "UTC", "Station", "Language", "Target", "ITU"].iter().map(|s| s.to_string()).collect(),
            rows,
        });
        let mut rows = vec![vec![
            "Listening".to_string(),
            format!(
                "{} {:.1} kHz, {:.0} Hz wide, {:.0} dBFS",
                self.demod.name().to_uppercase(),
                khz,
                if self.bw > 0.0 {
                    self.bw
                } else {
                    self.demod.default_bw()
                },
                self.listen.level_db
            ),
        ]];
        rows.push(vec![
            "Interval signal".into(),
            if rep {
                format!(
                    "repeating every {:.1} s ({:.0} %)",
                    self.interval.period_sec(),
                    100.0 * self.interval.strength()
                )
            } else {
                "none".into()
            },
        ]);
        for g in g.iter().take(5) {
            rows.push(vec![
                "Probably".into(),
                format!("{} ({}, {:.2}, estimated)", g.station, g.why, g.score),
            ]);
        }
        for s in &self.slots {
            let st = s.rx.status();
            rows.push(vec![
                route::info(s.dec).name.to_string(),
                format!(
                    "{} (dial {:+.0} Hz{})",
                    st.text,
                    s.off,
                    if s.mirror { ", mirrored" } else { "" }
                ),
            ]);
        }
        out.tables.push(TableOut {
            key: "sw-status".into(),
            title: "Shortwave".into(),
            columns: vec!["".into(), "".into()],
            rows,
        });
    }
}

impl Receiver for ShortwaveReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.sync();
        self.buf.clear();
        self.buf.extend(iq.iter().map(|v| clean(*v)));
        self.listen.process(&self.buf);
        self.interval.push(&self.listen.audio);
        if !self.listen.audio.is_empty() {
            out.audio = Some(AudioBlock {
                rate: AUDIO_RATE as u32,
                channels: 1,
                samples: self.listen.audio.clone(),
            });
        }
        for s in &mut self.slots {
            s.process(&self.buf, out);
        }
        self.signal_sec += iq.len() as f64 / RATE;
        if self.signal_sec >= self.next_table {
            self.next_table = self.signal_sec + 1.0;
            self.station_outputs(out);
        }
    }
    fn status(&self) -> RxStatus {
        let mut text = format!(
            "{} {:.1} kHz, {:.0} dBFS",
            self.demod.name().to_uppercase(),
            self.listened_khz(),
            self.listen.level_db
        );
        if !self.last_guess.is_empty() {
            text += &format!(", probably {} (estimated)", self.last_guess);
        }
        for s in &self.slots {
            text += &format!(" · {}: {}", route::info(s.dec).name, s.rx.status().text);
        }
        RxStatus {
            locked: self.slots.iter().any(|s| s.rx.status().locked),
            level_db: self.listen.level_db,
            snr_db: None,
            text,
            decodes: self.decodes + self.slots.iter().map(|s| s.decodes).sum::<u64>(),
        }
    }
    fn reset(&mut self) {
        self.listen.reset();
        self.interval.reset();
        for s in &mut self.slots {
            s.rx.reset();
            s.rs.reset();
        }
    }
    fn params(&self) -> Vec<Param> {
        let pl = self.router.opts(Dec::Rtty);
        let mut v = vec![
            Param::choice("demod", "Demodulator", self.demod.name(), &Demod::NAMES),
            Param::float(
                "channel",
                "Channel marker Hz (from the tuned frequency)",
                self.user_chan,
                -46_000.0,
                46_000.0,
            ),
            Param::float(
                "bandwidth",
                "Filter Hz (0: the demodulator's default)",
                self.bw,
                0.0,
                20_000.0,
            ),
        ];
        for r in route::TABLE.iter().filter(|r| available(r.id)) {
            v.push(Param::bool(
                r.key,
                &format!("Decoder: {}", r.name),
                self.router.active(r.id),
            ));
        }
        v.push(Param::choice(
            "decoder_sideband",
            "Decoders' sideband",
            match pl.sideband {
                s if s < 0 => "lower",
                s if s > 0 => "upper",
                _ => "default",
            },
            &["default", "upper", "lower"],
        ));
        v.push(Param::float(
            "decoder_pitch",
            "Decoders' pitch Hz (-1: default)",
            pl.pitch_hz,
            -1.0,
            4000.0,
        ));
        v.push(Param::text(
            "schedule_file",
            "Schedule file (EiBi CSV; none ships)",
            &self.sched_path,
        ));
        v.push(Param::text(
            "learn_interval",
            "Name the interval signal heard now",
            "",
        ));
        v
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
            "demod" => self.set_demod(Demod::parse(value).unwrap_or(Demod::Am)),
            "channel" => self.set_channel(f()),
            "bandwidth" => {
                self.bw = f();
                self.set_demod(self.demod);
            }
            "decoder_sideband" | "decoder_pitch" => {
                let mut o = self.router.opts(Dec::Rtty);
                if key == "decoder_sideband" {
                    o.sideband = match value {
                        "lower" => -1,
                        "upper" => 1,
                        _ => 0,
                    };
                } else {
                    o.pitch_hz = if f() < 0.0 { -1.0 } else { f() };
                }
                for d in route::all() {
                    self.router.set_opts(d, Opts { ..o });
                }
                self.push_channel();
            }
            "schedule_file" => {
                let path = value.trim();
                self.ident.clear_schedule();
                self.sched_path = path.to_string();
                self.sched_note.clear();
                if !path.is_empty() {
                    let len = std::fs::metadata(path)?.len();
                    if len > MAX_FILE {
                        return Err(Error::Format(format!(
                            "{path}: larger than {} MB",
                            MAX_FILE >> 20
                        )));
                    }
                    let bytes = std::fs::read(path)?;
                    let e = parse_eibi(&String::from_utf8_lossy(&bytes));
                    if e.is_empty() {
                        return Err(Error::Format(format!(
                            "{path}: no schedule entries (EiBi CSV expected)"
                        )));
                    }
                    self.sched_note = format!("{} entries", e.len());
                    self.ident.add_schedule(e);
                }
                self.last_guess.clear();
            }
            "learn_interval" => {
                let name = value.trim();
                if !name.is_empty() {
                    let p = self.interval.fingerprint();
                    if p.is_empty() {
                        return Err(Error::Unsupported(
                            "no repeating interval signal heard now".into(),
                        ));
                    }
                    self.ident.teach_interval(name, p);
                }
            }
            k => {
                if let Some(d) = route::from_key(k) {
                    if value == "true" {
                        self.start(d);
                    } else {
                        self.stop(d);
                    }
                }
            }
        }
        Ok(())
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let d = center + offset;
        if d.is_finite() {
            self.dial_hz = d;
            self.applied_rev = 0;
            for s in &mut self.slots {
                s.off = f64::NAN;
            }
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(ShortwaveReceiver::new())
}

pub struct SwGenerator(pub(super) SwGen);

impl Generator for SwGenerator {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.fill(out);
    }
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(SwGenerator(SwGen::new(RATE, SwGenConfig::default())))
}
