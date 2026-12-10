// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The text of a `.sigmf-meta` file.
pub fn sigmf_meta(i: &SigmfInfo) -> String {
    use serde_json::{Map, Value, json};
    let mut g = Map::new();
    let fmt = i.format.unwrap_or(IqFormat::Cs8);
    g.insert("core:datatype".into(), fmt.sigmf_datatype().into());
    g.insert("core:sample_rate".into(), i.rate.into());
    g.insert("core:version".into(), "1.0.0".into());
    g.insert("core:recorder".into(), "RustyAirSDR".into());
    if !i.description.is_empty() {
        g.insert("core:description".into(), i.description.clone().into());
    }
    if !i.data_file.is_empty() {
        g.insert("core:dataset".into(), i.data_file.clone().into());
    }
    if !i.hw.is_empty() {
        g.insert("core:hw".into(), i.hw.clone().into());
    }
    if let Some((lat, lon)) = i.position {
        g.insert(
            "core:geolocation".into(),
            json!({"type": "Point", "coordinates": [lon, lat]}),
        );
    }
    let mut cap = Map::new();
    cap.insert("core:sample_start".into(), 0.into());
    if i.center > 0.0 {
        cap.insert("core:frequency".into(), i.center.into());
    }
    if !i.datetime.is_empty() {
        cap.insert("core:datetime".into(), i.datetime.clone().into());
    }
    let mut root = Map::new();
    root.insert("global".into(), Value::Object(g));
    root.insert("captures".into(), json!([cap]));
    let mut ann = Vec::new();
    if i.samples > 0 {
        ann.push(json!({"core:sample_start": 0, "core:sample_count": i.samples}));
    }
    root.insert("annotations".into(), Value::Array(ann));
    serde_json::to_string_pretty(&Value::Object(root)).unwrap_or_default()
}

/// Writes `<stem>.sigmf-meta` beside `data`. When `data` is not itself a
/// `.sigmf-data` file, the meta names it in `core:dataset`. No second data
/// file is made (B7: a `.sigmf-data` link beside a `.cs8` file showed as
/// two files of the same size).
pub fn write_sigmf_beside(data: &Path, mut info: SigmfInfo) -> std::io::Result<PathBuf> {
    let meta = data.with_extension("sigmf-meta");
    if !is_sigmf_data(data) {
        info.data_file = data
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
    }
    std::fs::write(&meta, sigmf_meta(&info))?;
    Ok(meta)
}

fn is_sigmf_data(p: &Path) -> bool {
    p.extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("sigmf-data"))
}

/// The data file of a recording to `path`: with SigMF on, the samples go
/// into `<stem>.sigmf-data` (the format is in the meta file), so the
/// recording is one SigMF pair; else `path`.
pub fn data_path(path: &Path, sigmf: bool) -> PathBuf {
    if sigmf && !is_sigmf_data(path) {
        path.with_extension("sigmf-data")
    } else {
        path.to_path_buf()
    }
}

/// The file extension of a recording format.
pub fn extension(f: IqFormat) -> &'static str {
    match f {
        IqFormat::Cf32 { .. } => "cf32",
        IqFormat::Ci16 { .. } => "cs16",
        IqFormat::Cu8 => "cu8",
        _ => "cs8",
    }
}

/// Expands a name pattern. Tokens: {mode} {freq} (MHz, 3 decimals) {khz}
/// {rate} (Msps) {date} {time} {utcdate} {utctime}. Times are UTC (there is
/// no time zone database). Characters a file name cannot hold become `_`.
pub fn expand_pattern(pattern: &str, mode: &str, center: Hz, rate: f64, when: Utc) -> String {
    let id = safe_id(mode, "iq");
    let mut o = String::new();
    let mut rest = pattern;
    while let Some(p) = rest.find('{') {
        o.push_str(&rest[..p]);
        let after = &rest[p + 1..];
        let tok = after.find('}').map(|e| &after[..e]);
        let val = match tok {
            Some("mode") => Some(id.clone()),
            Some("freq") => Some(format!("{:.3}", center / 1e6)),
            Some("khz") => Some(format!("{:.0}", center / 1e3)),
            Some("rate") => Some(fmt_g(rate / 1e6)),
            Some("date") | Some("utcdate") => Some(when.date_compact()),
            Some("time") => Some(when.time_compact()),
            Some("utctime") => Some(format!("{}Z", when.time_compact())),
            _ => None,
        };
        match (val, tok) {
            (Some(v), Some(t)) => {
                o.push_str(&v);
                rest = &after[t.len() + 1..];
            }
            _ => {
                o.push('{');
                rest = after;
            }
        }
    }
    o.push_str(rest);
    let mut o: String = o
        .chars()
        .map(|c| {
            if (c as u32) < 32 || "/\\:*?\"<>|".contains(c) {
                '_'
            } else {
                c
            }
        })
        .collect();
    o = o.trim_matches(|c| c == '.' || c == ' ').to_owned();
    if o.len() > 180 {
        let mut cut = 180;
        while !o.is_char_boundary(cut) {
            cut -= 1;
        }
        o.truncate(cut);
    }
    o
}

/// A number like C's "%.9g".
fn fmt_g(v: f64) -> String {
    let s = format!("{:.9}", v);
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-0" {
        "0".into()
    } else {
        s.into()
    }
}

/// "rusty_air_sdr_dvb_554.000MHz_10Msps_20261009-071530.cs8", or the pattern when
/// it is not empty.
pub fn iq_file_name(
    mode: &str,
    center: Hz,
    rate: f64,
    f: IqFormat,
    pattern: &str,
    when: Utc,
) -> String {
    let ext = extension(f);
    if !pattern.trim().is_empty() {
        let n = expand_pattern(pattern, mode, center, rate, when);
        if !n.is_empty() {
            return format!("{n}.{ext}");
        }
    }
    format!(
        "rusty_air_sdr_{}_{:.3}MHz_{}Msps_{}.{ext}",
        safe_id(mode, "iq"),
        center / 1e6,
        fmt_g(rate / 1e6),
        when.stamp()
    )
}

impl Default for IqRecOptions {
    fn default() -> Self {
        IqRecOptions {
            format: IqFormat::Cs8,
            point: IqTapPoint::Radio,
            sigmf: true,
            description: String::new(),
            hw: String::new(),
            position: None,
            max_bytes: MAX_BYTES,
        }
    }
}

impl IqRecTap {
    fn take(&self, samples: &[Complex32], t: &Tuning, channel: bool) {
        let sh = &self.shared;
        if !sh.active.load(Ordering::Relaxed) || sh.channel.load(Ordering::Relaxed) != channel {
            return;
        }
        let bytes = std::mem::size_of_val(samples);
        if sh.queued.load(Ordering::Relaxed) + bytes > QUEUE_BYTES {
            sh.dropped
                .fetch_add(samples.len() as u64, Ordering::Relaxed);
            return;
        }
        let (rate, center) = if channel {
            (t.channel_rate, t.center + t.offset)
        } else {
            (t.source_rate, t.center)
        };
        sh.queued.fetch_add(bytes, Ordering::Relaxed);
        if self
            .tx
            .send(Blk {
                samples: samples.to_vec(),
                rate,
                center,
            })
            .is_err()
        {
            sh.queued.fetch_sub(bytes, Ordering::Relaxed);
        }
    }
}

impl Tap for IqRecTap {
    fn name(&self) -> &str {
        "IQ recorder"
    }
    fn wants(&self) -> TapMask {
        TapMask::IQ | TapMask::CHANNEL_IQ
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        match ev {
            TapEvent::Iq { samples, tuning } => self.take(samples, tuning, false),
            TapEvent::ChannelIq { samples, tuning } => self.take(samples, tuning, true),
            _ => {}
        }
    }
}

impl Default for IqRecorder {
    fn default() -> Self {
        Self::new()
    }
}

impl IqRecorder {
    pub fn new() -> IqRecorder {
        let (tx, rx) = unbounded();
        IqRecorder {
            tx,
            rx,
            shared: Arc::default(),
            stop: Arc::default(),
            thread: None,
        }
    }

    /// A tap for the engine.
    pub fn tap(&self) -> Box<dyn Tap> {
        Box::new(IqRecTap {
            tx: self.tx.clone(),
            shared: self.shared.clone(),
        })
    }

    /// Starts a recording to `path` (to [`data_path`] with SigMF on: see
    /// [`IqRecStats::path`] for the file); the file opens with the first block
    /// (its rate and centre go into the SigMF file). A change of the sample
    /// rate ends the recording.
    pub fn start(&mut self, path: &Path, o: IqRecOptions) -> Result<(), String> {
        self.stop();
        let f = match o.format {
            IqFormat::Cs8
            | IqFormat::Cu8
            | IqFormat::Ci16 { big_endian: false }
            | IqFormat::Cf32 { big_endian: false } => o.format,
            other => return Err(format!("{other} cannot be recorded")),
        };
        // with SigMF on, only the SigMF pair is written (B7)
        let path = &data_path(path, o.sigmf);
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).map_err(|e| format!("cannot create the folder: {e}"))?;
        }
        let writer = IqWriter::create(path, f)
            .map_err(|e| format!("cannot create {}: {e}", path.display()))?;
        while self.rx.try_recv().is_ok() {}
        let sh = &self.shared;
        sh.queued.store(0, Ordering::Relaxed);
        sh.dropped.store(0, Ordering::Relaxed);
        sh.channel
            .store(o.point == IqTapPoint::Channel, Ordering::Relaxed);
        *sh.stats.lock().unwrap_or_else(|e| e.into_inner()) = IqRecStats {
            active: true,
            path: path.to_path_buf(),
            ..Default::default()
        };
        self.stop.store(false, Ordering::Relaxed);
        sh.active.store(true, Ordering::Release);
        let (rx, shared, stop, path) = (
            self.rx.clone(),
            sh.clone(),
            self.stop.clone(),
            path.to_path_buf(),
        );
        let when = Utc::now().iso();
        let th = std::thread::Builder::new()
            .name("rusty-air-sdr-iqrec".into())
            .spawn(move || writer_loop(writer, rx, shared, stop, path, o, when))
            .map_err(|e| format!("cannot start the writer thread: {e}"))?;
        self.thread = Some(th);
        Ok(())
    }

    /// Ends the recording: the queue is written out, the SigMF file made.
    pub fn stop(&mut self) {
        self.shared.active.store(false, Ordering::Release);
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }

    pub fn active(&self) -> bool {
        self.shared.active.load(Ordering::Relaxed)
    }

    pub fn stats(&self) -> IqRecStats {
        let mut s = self
            .shared
            .stats
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone();
        s.active = self.active();
        s.dropped = self.shared.dropped.load(Ordering::Relaxed);
        s
    }
}

impl Drop for IqRecorder {
    fn drop(&mut self) {
        self.stop();
    }
}

fn writer_loop(
    mut w: IqWriter,
    rx: Receiver<Blk>,
    shared: Arc<Shared>,
    stop: Arc<AtomicBool>,
    path: PathBuf,
    o: IqRecOptions,
    when: String,
) {
    let bps = o.format.bytes_per_sample() as u64;
    let (mut rate, mut center) = (0.0f64, 0.0f64);
    let mut error = String::new();
    let mut cap = false;
    let set = |f: &dyn Fn(&mut IqRecStats)| {
        f(&mut shared.stats.lock().unwrap_or_else(|e| e.into_inner()))
    };
    loop {
        let stopping = stop.load(Ordering::Relaxed);
        let b = match rx.recv_timeout(Duration::from_millis(20)) {
            Ok(b) => b,
            Err(_) if stopping => break,
            Err(_) => continue,
        };
        shared
            .queued
            .fetch_sub(std::mem::size_of_val(&b.samples[..]), Ordering::Relaxed);
        if !error.is_empty() || cap {
            continue; // the recording has ended: empty the queue
        }
        if rate == 0.0 {
            rate = b.rate;
            center = b.center;
        } else if (b.rate - rate).abs() > 1e-6 * rate {
            error = "the sample rate changed: the recording ends here".into();
            shared.active.store(false, Ordering::Release);
            continue;
        }
        let room = o.max_bytes.saturating_sub(w.samples_written() * bps) / bps;
        let n = (b.samples.len() as u64).min(room) as usize;
        if let Err(e) = w.write(&b.samples[..n]) {
            error = format!("cannot write (disk full?): {e}");
            shared.active.store(false, Ordering::Release);
        }
        if n < b.samples.len() {
            cap = true;
            shared.active.store(false, Ordering::Release);
        }
        let (written, q) = (
            w.samples_written(),
            shared.queued.load(Ordering::Relaxed) as u64,
        );
        set(&|s| {
            s.seconds = if rate > 0.0 {
                written as f64 / rate
            } else {
                0.0
            };
            s.bytes = written * bps + q / 8 * bps;
            s.rate = rate;
            s.center = center;
            s.cap_reached = cap;
        });
        if stopping && rx.is_empty() {
            break;
        }
    }
    let samples = w.samples_written();
    if let Err(e) = w.finish()
        && error.is_empty()
    {
        error = format!("cannot write: {e}");
    }
    if o.sigmf {
        let info = SigmfInfo {
            format: Some(o.format),
            rate,
            center,
            datetime: when,
            samples,
            description: o.description.clone(),
            hw: o.hw.clone(),
            position: o.position,
            ..Default::default()
        };
        if let Err(e) = write_sigmf_beside(&path, info)
            && error.is_empty()
        {
            error = format!("cannot write the SigMF file: {e}");
        }
    }
    shared.active.store(false, Ordering::Release);
    set(&|s| {
        s.bytes = samples * bps;
        s.error = error.clone();
        s.active = false;
    });
}
