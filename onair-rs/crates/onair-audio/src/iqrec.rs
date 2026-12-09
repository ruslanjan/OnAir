// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Recording the radio's IQ samples to a file (port of the C++
//! `iq_record`), for bug reports and for replaying a signal later. An engine
//! tap copies each block into a bounded queue (a byte budget); a writer
//! thread converts and writes with `onair_source::IqWriter`. When the queue
//! is full the block is dropped and counted. A SigMF meta file can go beside
//! the recording (with a `.sigmf-data` hard link, so IQEngine pairs them).
//! The file name has the mode, the frequency and the rate, so a replay can
//! read them back.

use crate::timefmt::{Utc, safe_id};
use crossbeam_channel::{Receiver, Sender, unbounded};
use onair_core::{Complex32, Hz};
use onair_engine::{Tap, TapCtx, TapEvent, TapMask, Tuning};
use onair_source::{IqFormat, IqWriter};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

/// Bytes of samples the queue may hold (as complex f32).
pub const QUEUE_BYTES: usize = 64 << 20;
/// A recording stops by itself at this size (default cap).
pub const MAX_BYTES: u64 = 4 << 30;

/// Which samples to record.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum IqTapPoint {
    /// The source's samples, at the source rate.
    #[default]
    Radio,
    /// The receiver's channel, at the channel rate (small files).
    Channel,
}

/// SigMF fields of a recording.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SigmfInfo {
    pub format: Option<IqFormat>,
    pub rate: f64,
    /// 0: not known (left out).
    pub center: Hz,
    /// "2026-10-13T09:15:30Z" ("" leaves it out).
    pub datetime: String,
    /// The data file's own name (core:dataset; "" leaves it out).
    pub data_file: String,
    /// 0 leaves it out.
    pub samples: u64,
    pub description: String,
    /// core:hw: the radio ("" leaves it out).
    pub hw: String,
    /// core:geolocation (only when the user allows it).
    pub position: Option<(f64, f64)>,
}

/// The text of a `.sigmf-meta` file.
pub fn sigmf_meta(i: &SigmfInfo) -> String {
    use serde_json::{Map, Value, json};
    let mut g = Map::new();
    let fmt = i.format.unwrap_or(IqFormat::Cs8);
    g.insert("core:datatype".into(), fmt.sigmf_datatype().into());
    g.insert("core:sample_rate".into(), i.rate.into());
    g.insert("core:version".into(), "1.0.0".into());
    g.insert("core:recorder".into(), "OnAir".into());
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

/// Writes `<stem>.sigmf-meta` beside `data` and, when `data` is not itself a
/// `.sigmf-data` file, a `<stem>.sigmf-data` hard link to it (where the file
/// system allows). Returns the meta path.
pub fn write_sigmf_beside(data: &Path, mut info: SigmfInfo) -> std::io::Result<PathBuf> {
    let meta = data.with_extension("sigmf-meta");
    let is_pair = data
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("sigmf-data"));
    if !is_pair {
        let link = data.with_extension("sigmf-data");
        let _ = std::fs::remove_file(&link);
        let _ = std::fs::hard_link(data, &link);
        info.data_file = data
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
    }
    std::fs::write(&meta, sigmf_meta(&info))?;
    Ok(meta)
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

/// "onair_dvb_554.000MHz_10Msps_20261009-071530.cs8", or the pattern when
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
        "onair_{}_{:.3}MHz_{}Msps_{}.{ext}",
        safe_id(mode, "iq"),
        center / 1e6,
        fmt_g(rate / 1e6),
        when.stamp()
    )
}

/// The settings of one IQ recording.
#[derive(Debug, Clone, PartialEq)]
pub struct IqRecOptions {
    pub format: IqFormat,
    pub point: IqTapPoint,
    pub sigmf: bool,
    /// SigMF description (the mode the recording was made in).
    pub description: String,
    pub hw: String,
    /// Only when the user allows it.
    pub position: Option<(f64, f64)>,
    /// The recording stops by itself at this size.
    pub max_bytes: u64,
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

/// What the IQ recorder did so far.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct IqRecStats {
    pub active: bool,
    pub path: PathBuf,
    /// Seconds of signal recorded.
    pub seconds: f64,
    /// Size of the file (with what still waits in the queue).
    pub bytes: u64,
    /// Samples left out because the disk could not keep up.
    pub dropped: u64,
    /// The size cap ended the recording.
    pub cap_reached: bool,
    pub rate: f64,
    pub center: Hz,
    /// Why the recording ended by itself.
    pub error: String,
}

struct Blk {
    samples: Vec<Complex32>,
    rate: f64,
    center: Hz,
}

#[derive(Default)]
struct Shared {
    active: AtomicBool,
    channel: AtomicBool,
    queued: AtomicUsize,
    dropped: AtomicU64,
    stats: Mutex<IqRecStats>,
}

/// The engine side of the IQ recorder.
pub struct IqRecTap {
    tx: Sender<Blk>,
    shared: Arc<Shared>,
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

/// The UI side of the IQ recorder.
pub struct IqRecorder {
    tx: Sender<Blk>,
    rx: Receiver<Blk>,
    shared: Arc<Shared>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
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

    /// Starts a recording to `path`; the file opens with the first block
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
            .name("onair-iqrec".into())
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

#[cfg(test)]
mod tests {
    use super::*;
    use onair_core::ModeId;

    fn tuning(rate: f64) -> Tuning {
        Tuning {
            mode: ModeId("fm"),
            center: 100e6,
            offset: 25e3,
            source_rate: rate,
            channel_rate: 48e3,
        }
    }

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("onair-iqrec-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    fn feed(tap: &mut Box<dyn Tap>, t: &Tuning, n: usize, blocks: usize) {
        let x: Vec<Complex32> = (0..n)
            .map(|i| Complex32::new((i as f32 * 0.1).cos() * 0.5, 0.25))
            .collect();
        let mut ctx = TapCtx::default();
        for _ in 0..blocks {
            tap.event(
                &TapEvent::Iq {
                    samples: &x,
                    tuning: t,
                },
                &mut ctx,
            );
            tap.event(
                &TapEvent::ChannelIq {
                    samples: &x[..n / 10],
                    tuning: t,
                },
                &mut ctx,
            );
        }
    }

    #[test]
    fn record_and_read_back_sigmf() {
        let d = tmp("a");
        let p = d.join("rec.cs8");
        let mut r = IqRecorder::new();
        let mut tap = r.tap();
        let o = IqRecOptions {
            description: "fm".into(),
            hw: "test".into(),
            ..Default::default()
        };
        r.start(&p, o).unwrap();
        let t = tuning(1e6);
        feed(&mut tap, &t, 10_000, 50);
        std::thread::sleep(Duration::from_millis(50));
        r.stop();
        let s = r.stats();
        assert_eq!(s.error, "");
        assert!((s.seconds - 0.5).abs() < 1e-9, "{s:?}");
        assert_eq!(std::fs::metadata(&p).unwrap().len(), 500_000 * 2);
        let meta = std::fs::read_to_string(d.join("rec.sigmf-meta")).unwrap();
        let m = onair_source::sigmf::parse_meta(&meta).unwrap();
        assert_eq!(m.format, IqFormat::Cs8);
        assert_eq!(m.rate, Some(1e6));
        assert_eq!(m.center, Some(100e6));
        let v: serde_json::Value = serde_json::from_str(&meta).unwrap();
        assert_eq!(v["global"]["core:hw"], "test");
        assert_eq!(v["annotations"][0]["core:sample_count"], 500_000);
        assert!(d.join("rec.sigmf-data").exists());
        // the IQ reads back
        let raw = std::fs::read(&p).unwrap();
        let mut out = vec![Complex32::default(); 2];
        IqFormat::Cs8.decode(&raw[..4], &mut out);
        assert!((out[0].re - 0.5).abs() < 0.01 && (out[0].im - 0.25).abs() < 0.01);
        std::fs::remove_dir_all(d).ok();
    }

    #[test]
    fn channel_point_and_cap() {
        let d = tmp("b");
        let p = d.join("ch.cf32");
        let mut r = IqRecorder::new();
        let mut tap = r.tap();
        let o = IqRecOptions {
            format: IqFormat::CF32,
            point: IqTapPoint::Channel,
            sigmf: false,
            max_bytes: 8 * 2500,
            ..Default::default()
        };
        r.start(&p, o).unwrap();
        feed(&mut tap, &tuning(1e6), 10_000, 10); // 10 x 1000 channel samples
        std::thread::sleep(Duration::from_millis(50));
        r.stop();
        let s = r.stats();
        assert!(s.cap_reached);
        assert_eq!(s.rate, 48e3);
        assert_eq!(s.center, 100.025e6);
        assert_eq!(std::fs::metadata(&p).unwrap().len(), 8 * 2500);
        assert!(!d.join("ch.sigmf-meta").exists());
        std::fs::remove_dir_all(d).ok();
    }

    #[test]
    fn rate_change_ends() {
        let d = tmp("c");
        let p = d.join("x.cs16");
        let mut r = IqRecorder::new();
        let mut tap = r.tap();
        r.start(
            &p,
            IqRecOptions {
                format: IqFormat::CI16,
                sigmf: false,
                ..Default::default()
            },
        )
        .unwrap();
        feed(&mut tap, &tuning(1e6), 100, 2);
        feed(&mut tap, &tuning(2e6), 100, 2);
        std::thread::sleep(Duration::from_millis(50));
        r.stop();
        assert!(r.stats().error.contains("rate"));
        assert_eq!(std::fs::metadata(&p).unwrap().len(), 4 * 200);
        std::fs::remove_dir_all(d).ok();
    }

    #[test]
    fn names_and_patterns() {
        let t = Utc::from_unix(1_791_530_130); // 2026-10-09 07:15:30
        assert_eq!(
            iq_file_name("dvb", 554e6, 10e6, IqFormat::Cs8, "", t),
            "onair_dvb_554.000MHz_10Msps_20261009-071530.cs8"
        );
        assert_eq!(
            iq_file_name(
                "fm",
                100e6,
                2.4e6,
                IqFormat::CF32,
                "{mode}-{freq}MHz-{rate}Msps {date}/{x}",
                t
            ),
            "fm-100.000MHz-2.4Msps 20261009_{x}.cf32"
        );
        assert_eq!(
            expand_pattern("{khz}{utctime}", "", 7_074_000.0, 0.0, t),
            "7074071530Z"
        );
        assert_eq!(expand_pattern("..{", "", 0.0, 0.0, t), "{");
    }
}
