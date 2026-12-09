// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The bridge between the engine and the network services.
//!
//! The servers never touch the engine. The owner of the engine (the
//! `onair-server` main loop, or the app's network panel) calls
//! [`Bridge::publish`] with each new snapshot and the new decodes, and runs
//! the [`Control`]s that [`Bridge::take_controls`] gives. So the engine
//! thread and the UI thread never wait for the network, and the network
//! threads never wait for the engine: they read the last published state.
//!
//! The bridge also makes the JSON answers of the remote API (C++
//! `server/server_host.cpp`), keeps the message ring behind `/events`, and
//! hands each message to the [`DecodeSink`]s (feeds, MQTT, Wireshark).

use crate::policy::{self, Event, EventRing, json_num, json_string};
use onair_core::{AudioBlock, Decode, ModeId, SourceKind};
use onair_engine::{Command, Snapshot, Tap, TapCtx, TapEvent, TapMask};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

/// Most messages kept for `/events` and the WebSocket.
pub const EVENT_RING: usize = 512;
/// Most controls waiting for the engine owner; more are refused.
pub const CONTROL_QUEUE: usize = 256;
/// Highest frequency the API accepts, Hz.
pub const MAX_TUNE_HZ: f64 = 300e9;

/// A change that a network client asks for. The owner of the engine runs it.
#[derive(Debug, Clone, PartialEq)]
pub enum Control {
    /// Start; with a device index (from `/devices`), open that one first.
    Start(Option<usize>),
    Stop,
    Mode(ModeId),
    /// Put the channel on this frequency (Hz): the centre moves there and
    /// the offset goes to 0.
    Frequency(f64),
    /// Gain in dB, or None for automatic gain.
    Gain(Option<f32>),
    Volume(f32),
    Mute(bool),
    /// A receiver setting (`Snapshot::params`).
    Param {
        key: String,
        value: String,
    },
}

/// One entry of `/devices`.
#[derive(Debug, Clone, PartialEq)]
pub struct DeviceEntry {
    pub name: String,
    /// "test", "file", "rtltcp", "rtlsdr", or the `onair-sdr` driver key.
    pub kind: String,
    pub source: SourceKind,
}

/// The list of sources that a headless server offers: the test signal, a
/// file, network radios and the radios found by `onair_sdr`.
pub fn default_devices(mode: ModeId) -> Vec<DeviceEntry> {
    let mut v = vec![DeviceEntry {
        name: "Test signal".into(),
        kind: "test".into(),
        source: SourceKind::TestSignal(mode),
    }];
    for d in onair_sdr::list_devices() {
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

/// A receiver of messages (feeds, MQTT, Wireshark). `event` runs on the
/// thread that publishes: copy into an own bounded queue and return.
pub trait DecodeSink: Send + Sync {
    fn event(&self, e: &Arc<Event>, decode: &Decode);
}

struct State {
    snap: Arc<Snapshot>,
    tel_seq: u64,
    devices: Vec<DeviceEntry>,
    device: Option<usize>,
    wanted: bool,
    gain: Option<f32>,
    volume: f32,
    muted: bool,
    ring: EventRing,
    seconds: f64,
    /// False until the first publish (no engine yet).
    live: bool,
    extra_status: String,
}

/// See the module text. Cheap to share (`Arc<Bridge>`).
pub struct Bridge {
    st: Mutex<State>,
    tx: crossbeam_channel::Sender<Control>,
    rx: crossbeam_channel::Receiver<Control>,
    sinks: Mutex<Vec<Arc<dyn DecodeSink>>>,
    events: AtomicU64,
    pub audio: Arc<AudioHub>,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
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

    fn st(&self) -> MutexGuard<'_, State> {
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
    /// `onair_engine::Engine` itself. Remembers what the status shows.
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
    pub fn pump_engine(&self, engine: &onair_engine::Engine) {
        for c in self.take_controls(CONTROL_QUEUE) {
            for cmd in self.commands_for(&c) {
                engine.send(cmd);
            }
        }
        let decodes = engine.take_decodes(onair_engine::DECODE_QUEUE);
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
            json_string(onair_modes::registry::name(ModeId(mode))),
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
                .map_or("", |m| onair_modes::registry::name(m))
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

/// `GET /api/v1/modes`: every mode with its number (`family`).
pub fn modes_json() -> String {
    let items: Vec<String> = onair_modes::registry::all()
        .iter()
        .enumerate()
        .map(|(i, d)| {
            format!(
                "{{\"family\":{i},\"id\":{},\"name\":{},\"sub\":null,\"group\":{},\"defaultMhz\":{}}}",
                json_string(d.info.id.0),
                json_string(d.info.name),
                json_string(d.info.group),
                json_num(d.info.default_frequency / 1e6)
            )
        })
        .collect();
    format!("[{}]", items.join(","))
}

/// The number of a mode in `/modes`.
pub fn mode_number(m: ModeId) -> Option<usize> {
    onair_modes::registry::all()
        .iter()
        .position(|d| d.info.id == m)
}

/// A mode by id, name (any case) or number.
pub fn mode_by_key(key: &str) -> Option<&'static onair_core::ModeDef> {
    let key = key.trim();
    if !key.is_empty()
        && key.bytes().all(|b| b.is_ascii_digit())
        && let Ok(n) = key.parse::<usize>()
    {
        return onair_modes::registry::all().get(n);
    }
    onair_modes::registry::lookup(key)
}

/// The strongest bin of each group, so narrow carriers survive.
pub fn decimate_max(s: &[f32], max_bins: usize) -> Vec<f32> {
    let n = s.len();
    if n == 0 {
        return Vec::new();
    }
    let out = n.min(max_bins.max(16));
    let grp = n.div_ceil(out);
    s.chunks(grp)
        .map(|c| c.iter().copied().fold(f32::MIN, f32::max))
        .collect()
}

/// See [`Bridge::spectrum_binary`].
pub fn spectrum_bytes(db: &[f32], bins: usize, seq: u64, center: f64, rate: f64) -> Vec<u8> {
    let v = decimate_max(db, bins.min(db.len()));
    let (floor, top) = (-120f32, 0f32);
    let mut f = Vec::with_capacity(21 + v.len());
    f.push(1u8);
    f.extend_from_slice(&(seq as u32).to_le_bytes());
    for x in [center as f32, rate as f32, floor, top] {
        f.extend_from_slice(&x.to_le_bytes());
    }
    for d in v {
        let x = if d.is_finite() {
            ((d - floor) / (top - floor)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        f.push((x * 255.0).round() as u8);
    }
    f
}

// -------------------------------------------------------------------- audio

/// Most audio listeners at one time.
pub const MAX_AUDIO_LISTENERS: usize = 4;

struct Listener {
    id: u64,
    rate: u32,
    /// Resampler phase: position in input samples of the next output sample.
    phase: f64,
    last: f32,
    ring: VecDeque<i16>,
    alive: bool,
}

/// Audio for the WebSocket listeners: mono 16-bit samples at each listener's
/// rate, at most one second kept per listener (the oldest is lost).
#[derive(Default)]
pub struct AudioHub {
    ls: Mutex<Vec<Listener>>,
    next: AtomicU64,
}

impl AudioHub {
    /// A new listener at `rate` (8000 to 48000 Hz); None when there are too many.
    pub fn open(&self, rate: u32) -> Option<u64> {
        let mut ls = lock(&self.ls);
        if ls.len() >= MAX_AUDIO_LISTENERS {
            return None;
        }
        let id = self.next.fetch_add(1, Ordering::Relaxed) + 1;
        ls.push(Listener {
            id,
            rate: rate.clamp(8000, 48000),
            phase: 0.0,
            last: 0.0,
            ring: VecDeque::new(),
            alive: true,
        });
        Some(id)
    }

    pub fn close(&self, id: u64) {
        lock(&self.ls).retain(|l| l.id != id);
    }

    /// The samples that wait (little-endian i16 bytes). None when the listener is gone.
    pub fn read(&self, id: u64) -> Option<Vec<u8>> {
        let mut ls = lock(&self.ls);
        let l = ls.iter_mut().find(|l| l.id == id)?;
        if !l.alive {
            return None;
        }
        let mut b = Vec::with_capacity(l.ring.len() * 2);
        for s in l.ring.drain(..) {
            b.extend_from_slice(&s.to_le_bytes());
        }
        Some(b)
    }

    pub fn listeners(&self) -> usize {
        lock(&self.ls).len()
    }

    /// Add a block of the receiver's audio. Never waits: a busy hub drops it.
    pub fn push(&self, a: &AudioBlock) {
        let Ok(mut ls) = self.ls.try_lock() else {
            return;
        };
        if ls.is_empty() || a.rate == 0 || a.channels == 0 {
            return;
        }
        let ch = usize::from(a.channels);
        let mono: Vec<f32> = a
            .samples
            .chunks(ch)
            .map(|c| {
                let v = c.iter().sum::<f32>() / ch as f32;
                if v.is_finite() { v } else { 0.0 }
            })
            .collect();
        for l in ls.iter_mut() {
            let step = f64::from(a.rate) / f64::from(l.rate);
            // linear interpolation between the last sample and this block
            let n = mono.len() as f64;
            while l.phase < n {
                let i = l.phase.floor();
                let fr = (l.phase - i) as f32;
                let prev = if i < 1.0 {
                    l.last
                } else {
                    mono[i as usize - 1]
                };
                let cur = mono[i as usize];
                let v = prev + (cur - prev) * fr;
                l.ring
                    .push_back((v.clamp(-1.0, 1.0) * 32767.0).round() as i16);
                l.phase += step;
            }
            l.phase -= n;
            if let Some(&x) = mono.last() {
                l.last = x;
            }
            let cap = l.rate as usize;
            while l.ring.len() > cap {
                l.ring.pop_front();
            }
        }
    }
}

/// The tap that feeds an [`AudioHub`] (add it to the engine).
pub struct AudioTap(pub Arc<AudioHub>);

impl Tap for AudioTap {
    fn name(&self) -> &str {
        "net-audio"
    }
    fn wants(&self) -> TapMask {
        TapMask::AUDIO
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        if let TapEvent::Audio(a) = ev {
            self.0.push(a);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decimate_and_bytes() {
        let s: Vec<f32> = (0..100).map(|i| -(i as f32)).collect();
        let d = decimate_max(&s, 16);
        assert_eq!(d.len(), 15);
        assert_eq!(d[0], 0.0);
        assert_eq!(d[1], -7.0);
        assert_eq!(decimate_max(&s, 4096).len(), 100);
        let b = spectrum_bytes(&[0.0, -120.0, -60.0, f32::NAN], 16, 9, 100e6, 2e6);
        assert_eq!(b[0], 1);
        assert_eq!(u32::from_le_bytes([b[1], b[2], b[3], b[4]]), 9);
        assert_eq!(f32::from_le_bytes([b[5], b[6], b[7], b[8]]), 100e6);
        assert_eq!(&b[21..], &[255, 0, 128, 0]);
    }

    #[test]
    fn controls_and_json() {
        let b = Bridge::new(default_devices(ModeId("fm")));
        assert!(b.set_frequency(-1.0).is_err());
        assert!(b.set_frequency(1e13).is_err());
        b.set_frequency(100e6).unwrap();
        assert!(b.set_mode("no such").is_err());
        assert_eq!(b.set_mode("AIS").unwrap(), ModeId("ais"));
        let n = mode_number(ModeId("ais")).unwrap();
        assert_eq!(b.set_mode(&n.to_string()).unwrap(), ModeId("ais"));
        b.control(Control::Start(Some(0))).unwrap();
        let c = b.take_controls(100);
        assert_eq!(c.len(), 4);
        assert_eq!(
            b.commands_for(&c[0]).len(),
            2,
            "frequency: centre and offset"
        );
        let cmds = b.commands_for(&c[3]);
        assert!(matches!(
            cmds[0],
            Command::SetSource(SourceKind::TestSignal(_))
        ));
        assert_eq!(b.device_index(), Some(0));
        // a mode change on the test radio changes its signal too
        let cmds = b.commands_for(&Control::Mode(ModeId("ais")));
        assert!(matches!(
            cmds[0],
            Command::SetSource(SourceKind::TestSignal(ModeId("ais")))
        ));
        let v: serde_json::Value = serde_json::from_str(&b.status_json()).unwrap();
        assert_eq!(v["wanted"], true);
        assert_eq!(v["deviceKind"], "test");
        let v: serde_json::Value = serde_json::from_str(&b.devices_json()).unwrap();
        assert_eq!(v[0]["selected"], true);
        let v: serde_json::Value = serde_json::from_str(&modes_json()).unwrap();
        assert_eq!(v[n]["id"], "ais");
        let mut seq = 0;
        let v: serde_json::Value = serde_json::from_str(&b.telemetry_json(&mut seq)).unwrap();
        assert_eq!(v["running"], false);
        let v: serde_json::Value = serde_json::from_str(&b.spectrum_json(64, &mut seq)).unwrap();
        assert_eq!(v["running"], false);
        let snap = Snapshot {
            running: true,
            mode: Some(ModeId("ais")),
            spectrum: vec![-50.0; 256],
            spectrum_seq: 3,
            center: 162e6,
            sample_rate: 2e6,
            ..Snapshot::default()
        };
        let d = Decode::new(ModeId("ais"), "ship").field("mmsi", 1);
        b.publish(Arc::new(snap), &[d], 1.0);
        let v: serde_json::Value = serde_json::from_str(&b.spectrum_json(64, &mut seq)).unwrap();
        assert_eq!((v["bins"].as_u64(), seq), (Some(64), 3));
        let v: serde_json::Value = serde_json::from_str(&b.telemetry_json(&mut seq)).unwrap();
        assert_eq!(v["mode"], "ais");
        let mut cur = 0;
        let mut out = Vec::new();
        b.events_since(&mut cur, 10, &mut out);
        assert_eq!(out.len(), 1);
        let v: serde_json::Value = serde_json::from_str(&out[0]).unwrap();
        assert_eq!(v["fields"]["mmsi"], "1");
        assert_eq!(v["freqHz"], 162e6);
        assert_eq!(b.events_total(), 1);
        assert!(metrics_ok(&b));
    }

    fn metrics_ok(b: &Bridge) -> bool {
        policy::metrics_text(&b.metrics()).contains("onair_events_total 1\n")
    }

    #[test]
    fn audio_hub() {
        let h = AudioHub::default();
        let ids: Vec<u64> = (0..4).map(|_| h.open(16000).unwrap()).collect();
        assert!(h.open(16000).is_none());
        h.close(ids[3]);
        let a = AudioBlock {
            rate: 48000,
            channels: 2,
            samples: vec![0.5; 4800 * 2],
        };
        h.push(&a);
        let b = h.read(ids[0]).unwrap();
        assert!((b.len() / 2).abs_diff(1600) <= 1, "{}", b.len());
        // one second at most
        for _ in 0..20 {
            h.push(&a);
        }
        assert_eq!(h.read(ids[1]).unwrap().len(), 16000 * 2);
        assert!(h.read(ids[3]).is_none());
        let nan = AudioBlock {
            rate: 8000,
            channels: 1,
            samples: vec![f32::NAN; 10],
        };
        h.push(&nan);
        assert_eq!(&h.read(ids[2]).unwrap()[..2], &[0x00, 0x40]);
    }
}
