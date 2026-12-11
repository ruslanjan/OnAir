// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The list of sources that a headless server offers: the test signal, a
/// file, network radios and the radios found by `rusty_air_sdr_sdr`.
pub fn default_devices(mode: ModeId) -> Vec<DeviceEntry> {
    let mut v = vec![DeviceEntry {
        name: "Test signal".into(),
        kind: "test".into(),
        source: SourceKind::TestSignal(mode),
    }];
    for d in rusty_air_sdr_sdr::list_devices() {
        v.push(DeviceEntry {
            name: d.name,
            kind: d.driver.clone(),
            source: SourceKind::Device {
                driver: d.driver,
                args: d.args,
            },
        });
    }
    v
}

pub(super) fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl Default for Bridge {
    fn default() -> Self {
        Bridge::new(Vec::new())
    }
}

impl Bridge {
    pub fn new(devices: Vec<DeviceEntry>) -> Bridge {
        let (tx, rx) = crossbeam_channel::bounded(CONTROL_QUEUE);
        Bridge {
            st: Mutex::new(State {
                snap: Arc::new(Snapshot::default()),
                tel_seq: 0,
                devices,
                device: None,
                wanted: false,
                gain: None,
                volume: 1.0,
                muted: false,
                ring: EventRing::new(EVENT_RING),
                seconds: 0.0,
                live: false,
                extra_status: String::new(),
            }),
            tx,
            rx,
            sinks: Mutex::new(Vec::new()),
            events: AtomicU64::new(0),
            audio: Arc::new(AudioHub::default()),
        }
    }

    pub(super) fn st(&self) -> MutexGuard<'_, State> {
        lock(&self.st)
    }

    // ---------------------------------------------------------------- owner side

    /// Set the device list and which one is in use.
    pub fn set_devices(&self, devices: Vec<DeviceEntry>, selected: Option<usize>) {
        let mut s = self.st();
        s.devices = devices;
        s.device = selected.filter(|&i| i < s.devices.len());
    }

    /// The device list.
    pub fn devices(&self) -> Vec<DeviceEntry> {
        self.st().devices.clone()
    }

    /// The selected device index.
    pub fn device_index(&self) -> Option<usize> {
        self.st().device
    }

    /// Extra JSON members (without braces) added to `/status` (the server's own).
    pub fn set_extra_status(&self, s: String) {
        self.st().extra_status = s;
    }

    /// Add a receiver of messages.
    pub fn add_sink(&self, s: Arc<dyn DecodeSink>) {
        lock(&self.sinks).push(s);
    }

    /// Remove all receivers of messages.
    pub fn clear_sinks(&self) {
        lock(&self.sinks).clear();
    }

    /// The new state: the latest snapshot and the decodes since the last call.
    pub fn publish(&self, snap: Arc<Snapshot>, decodes: &[Decode], seconds: f64) {
        let freq = snap.center + snap.offset;
        let evs: Vec<(Arc<Event>, &Decode)> = decodes
            .iter()
            .map(|d| (Arc::new(Event::from_decode(d, freq)), d))
            .collect();
        {
            let mut s = self.st();
            let changed = !s.live
                || s.snap.running != snap.running
                || s.snap.status.decodes != snap.status.decodes
                || s.snap.status.text != snap.status.text
                || s.snap.status.locked != snap.status.locked
                || (s.snap.status.level_db - snap.status.level_db).abs() > 0.05
                || s.snap.mode != snap.mode
                || s.snap.params != snap.params;
            if changed {
                s.tel_seq += 1;
            }
            s.snap = snap;
            s.seconds = seconds;
            s.live = true;
            for (e, _) in &evs {
                let n = s.ring.next();
                let line = policy::event_line(e, n + 1, policy::MAX_UDP_LINE - 1);
                s.ring.push(line);
            }
        }
        if evs.is_empty() {
            return;
        }
        self.events.fetch_add(evs.len() as u64, Ordering::Relaxed);
        let sinks = lock(&self.sinks).clone();
        for (e, d) in &evs {
            for k in &sinks {
                k.event(e, d);
            }
        }
    }

    /// The controls that wait (at most `max`).
    pub fn take_controls(&self, max: usize) -> Vec<Control> {
        self.rx.try_iter().take(max).collect()
    }

    /// The engine commands of a control, for an owner that drives an
    /// `rusty_air_sdr_engine::Engine` itself. Remembers what the status shows.
    pub fn commands_for(&self, c: &Control) -> Vec<Command> {
        let mut s = self.st();
        match c {
            Control::Start(dev) => {
                s.wanted = true;
                let mut v = Vec::new();
                if let Some(i) = dev
                    && let Some(d) = s.devices.get(*i)
                {
                    let mut src = d.source.clone();
                    if let (SourceKind::TestSignal(_), Some(m)) = (&src, s.snap.mode) {
                        src = SourceKind::TestSignal(m);
                    }
                    s.device = Some(*i);
                    v.push(Command::SetSource(src));
                }
                v.push(Command::Start);
                v
            }
            Control::Stop => {
                s.wanted = false;
                vec![Command::Stop]
            }
            Control::Mode(m) => {
                let mut v = vec![Command::SetMode(*m)];
                // the built-in test radio sends the signal of the selected mode
                if let Some(d) = s.device.and_then(|i| s.devices.get(i))
                    && matches!(d.source, SourceKind::TestSignal(_))
                {
                    v.insert(0, Command::SetSource(SourceKind::TestSignal(*m)));
                }
                v
            }
            Control::Frequency(hz) => vec![Command::SetCenter(*hz), Command::SetOffset(0.0)],
            Control::Gain(g) => {
                s.gain = *g;
                vec![Command::SetGain(*g)]
            }
            Control::Volume(v) => {
                s.volume = *v;
                vec![Command::SetVolume(*v)]
            }
            Control::Mute(m) => {
                s.muted = *m;
                vec![Command::SetMute(*m)]
            }
            Control::Param { key, value } => vec![Command::SetParam {
                key: key.clone(),
                value: value.clone(),
            }],
        }
    }

    /// For an owner that has an `Engine`: run the waiting controls and publish
    /// the new state. Call it often (every 20 to 50 ms).
    pub fn pump_engine(&self, engine: &rusty_air_sdr_engine::Engine) {
        for c in self.take_controls(CONTROL_QUEUE) {
            for cmd in self.commands_for(&c) {
                engine.send(cmd);
            }
        }
        let decodes = engine.take_decodes(rusty_air_sdr_engine::DECODE_QUEUE);
        self.publish(engine.snapshot(), &decodes, engine.stream_seconds());
    }

    /// Remember the settings an app owner applied by itself.
    pub fn note_settings(&self, gain: Option<f32>, volume: f32, muted: bool) {
        let mut s = self.st();
        s.gain = gain;
        s.volume = volume;
        s.muted = muted;
    }

    // ---------------------------------------------------------------- client side

    /// Queue a control. Err when the queue is full.
    pub fn control(&self, c: Control) -> Result<(), String> {
        self.tx
            .try_send(c)
            .map_err(|_| "busy: too many changes wait; try again".to_owned())
    }

    /// Check and queue a mode change: `key` is an id, a name or a number from `/modes`.
    pub fn set_mode(&self, key: &str) -> Result<ModeId, String> {
        let def =
            mode_by_key(key).ok_or_else(|| format!("no mode \"{key}\" (see /api/v1/modes)"))?;
        self.control(Control::Mode(def.info.id))?;
        Ok(def.info.id)
    }

    /// Check and queue a frequency.
    pub fn set_frequency(&self, hz: f64) -> Result<(), String> {
        if hz.is_nan() || hz <= 0.0 || hz > MAX_TUNE_HZ {
            return Err("frequency out of range".into());
        }
        self.control(Control::Frequency(hz))
    }

    /// The latest snapshot.
    pub fn snapshot(&self) -> Arc<Snapshot> {
        self.st().snap.clone()
    }

    /// The tuned frequency (centre + offset), Hz.
    pub fn frequency(&self) -> f64 {
        let s = self.st();
        s.snap.center + s.snap.offset
    }

    /// Messages since the program started.
    pub fn events_total(&self) -> u64 {
        self.events.load(Ordering::Relaxed)
    }

    /// The lines of the message ring from `cursor` (see `EventRing::since`).
    /// Returns true when lines were lost.
    pub fn events_since(&self, cursor: &mut u64, max: usize, out: &mut Vec<String>) -> bool {
        self.st().ring.since(cursor, max, out)
    }

    /// `GET /api/v1/status`.
    pub fn status_json(&self) -> String {
        let s = self.st();
        let sn = &s.snap;
        let dev = s.device.and_then(|i| s.devices.get(i));
        let mode = sn.mode.map_or("", |m| m.0);
        let family = sn.mode.and_then(mode_number).map_or(-1, |n| n as i64);
        let gain = s.gain.map_or("null".to_owned(), |g| json_num(f64::from(g)));
        let mut o = format!(
            "{{\"running\":{},\"wanted\":{},\"deviceIndex\":{},\"device\":{},\"deviceKind\":{},\"source\":{},\"family\":{family},\"mode\":{},\"modeId\":{},\"sub\":null,\"demod\":\"auto\",\"error\":{},\"frequencyHz\":{},\"centerHz\":{},\"offsetHz\":{},\"sampleRateHz\":{},\"gainDb\":{gain},\"autoGain\":{},\"gainMinDb\":0,\"gainMaxDb\":60,\"droppedSamples\":{},\"finished\":{},\"seconds\":{},\"volume\":{},\"muted\":{}",
            sn.running,
            s.wanted,
            s.device.map_or(-1, |i| i as i64),
            json_string(dev.map_or("", |d| d.name.as_str())),
            json_string(dev.map_or("unknown", |d| d.kind.as_str())),
            json_string(&sn.source),
            json_string(rusty_air_sdr_modes::registry::name(ModeId(mode))),
            json_string(mode),
            json_string(sn.error.as_deref().unwrap_or("")),
            json_num(sn.center + sn.offset),
            json_num(sn.center),
            json_num(sn.offset),
            json_num(sn.sample_rate),
            s.gain.is_none(),
            sn.dropped,
            sn.finished,
            json_num((s.seconds * 1000.0).round() / 1000.0),
            json_num(f64::from(s.volume)),
            s.muted,
        );
        if !s.extra_status.is_empty() {
            o.push(',');
            o += &s.extra_status;
        }
        o.push('}');
        o
    }

    /// `GET /api/v1/devices`.
    pub fn devices_json(&self) -> String {
        let s = self.st();
        let items: Vec<String> = s
            .devices
            .iter()
            .enumerate()
            .map(|(i, d)| {
                format!(
                    "{{\"index\":{i},\"name\":{},\"kind\":{},\"selected\":{}}}",
                    json_string(&d.name),
                    json_string(&d.kind),
                    s.device == Some(i)
                )
            })
            .collect();
        format!("[{}]", items.join(","))
    }

    /// `GET /api/v1/telemetry`; `seq` is set to the number of this state.
    pub fn telemetry_json(&self, seq: &mut u64) -> String {
        let s = self.st();
        *seq = s.tel_seq;
        let sn = &s.snap;
        if !sn.running {
            return "{\"running\":false,\"available\":false}".into();
        }
        let st = &sn.status;
        let params: Vec<String> = sn
            .params
            .iter()
            .map(|p| format!("{}:{}", json_string(&p.key), json_string(&p.value)))
            .collect();
        let tables: Vec<String> = sn
            .tables
            .iter()
            .map(|t| {
                format!(
                    "{{\"key\":{},\"title\":{},\"rows\":{}}}",
                    json_string(&t.key),
                    json_string(&t.title),
                    t.rows.len()
                )
            })
            .collect();
        let images: Vec<String> = sn
            .images
            .iter()
            .map(|i| {
                format!(
                    "{{\"key\":{},\"title\":{},\"width\":{},\"height\":{},\"partial\":{}}}",
                    json_string(&i.key),
                    json_string(&i.title),
                    i.width,
                    i.height,
                    i.partial
                )
            })
            .collect();
        format!(
            "{{\"running\":true,\"available\":true,\"mode\":{},\"locked\":{},\"levelDb\":{},\"snrDb\":{},\"text\":{},\"decodes\":{},\"params\":{{{}}},\"tables\":[{}],\"images\":[{}]}}",
            json_string(sn.mode.map_or("", |m| m.0)),
            st.locked,
            json_num((f64::from(st.level_db) * 10.0).round() / 10.0),
            st.snr_db.map_or("null".into(), |v| json_num(
                (f64::from(v) * 10.0).round() / 10.0
            )),
            json_string(&st.text),
            st.decodes,
            params.join(","),
            tables.join(","),
            images.join(",")
        )
    }

    /// `GET /api/v1/spectrum?bins=N`.
    pub fn spectrum_json(&self, bins: usize, seq: &mut u64) -> String {
        let s = self.st();
        let sn = &s.snap;
        if sn.spectrum.is_empty() || !sn.running {
            *seq = 0;
            return "{\"running\":false,\"dbfs\":[]}".into();
        }
        *seq = sn.spectrum_seq;
        let v = decimate_max(&sn.spectrum, bins);
        let peak = sn.spectrum.iter().copied().fold(f32::MIN, f32::max);
        let vals: Vec<String> = v.iter().map(|d| format!("{d:.1}")).collect();
        format!(
            "{{\"running\":true,\"seq\":{},\"centerHz\":{},\"sampleRateHz\":{},\"peak\":{},\"bins\":{},\"dbfs\":[{}]}}",
            sn.spectrum_seq,
            json_num(sn.center.round()),
            json_num(sn.sample_rate.round()),
            json_num((f64::from(peak) * 10.0).round() / 10.0),
            v.len(),
            vals.join(",")
        )
    }

    /// The spectrum as bytes (`fmt:"u8"`): 0x01, u32 sequence, four f32
    /// (centre Hz, rate Hz, floor dB, top dB), then one byte per bin. All
    /// little endian. None when there is no spectrum.
    pub fn spectrum_binary(&self, bins: usize, seq: &mut u64) -> Option<Vec<u8>> {
        let s = self.st();
        let sn = &s.snap;
        if sn.spectrum.is_empty() || !sn.running {
            return None;
        }
        *seq = sn.spectrum_seq;
        Some(spectrum_bytes(
            &sn.spectrum,
            bins,
            sn.spectrum_seq,
            sn.center,
            sn.sample_rate,
        ))
    }

    /// `GET /api/v1/audio`.
    pub fn audio_json(&self) -> String {
        let s = self.st();
        format!(
            "{{\"volume\":{},\"muted\":{}}}",
            json_num(f64::from(s.volume)),
            s.muted
        )
    }

    /// `GET /api/v1/metrics`.
    pub fn metrics(&self) -> policy::Metrics {
        let s = self.st();
        let sn = &s.snap;
        policy::Metrics {
            mode: sn
                .mode
                .map_or("", |m| rusty_air_sdr_modes::registry::name(m))
                .into(),
            device: sn.source.clone(),
            running: sn.running,
            frequency_hz: sn.center + sn.offset,
            sample_rate_hz: sn.sample_rate,
            gain_db: s.gain.map_or(0.0, f64::from),
            dropped: sn.dropped,
            events: self.events.load(Ordering::Relaxed),
            seconds: s.seconds,
        }
    }
}
