// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Recording the radio's IQ samples to a file (port of the C++
//! `iq_record`), for bug reports and for replaying a signal later. An engine
//! tap copies each block into a bounded queue (a byte budget); a writer
//! thread converts and writes with `rusty_air_sdr_source::IqWriter`. When the queue
//! is full the block is dropped and counted. A SigMF meta file can go beside
//! the recording (with SigMF on, the samples go into the `.sigmf-data` file of the pair).
//! The file name has the mode, the frequency and the rate, so a replay can
//! read them back.

use crate::timefmt::{Utc, safe_id};
use crossbeam_channel::{Receiver, Sender, unbounded};
use rusty_air_sdr_core::{Complex32, Hz};
use rusty_air_sdr_engine::{Tap, TapCtx, TapEvent, TapMask, Tuning};
use rusty_air_sdr_source::{IqFormat, IqWriter};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

mod recorder;

pub use recorder::{
    data_path, expand_pattern, extension, iq_file_name, sigmf_meta, write_sigmf_beside,
};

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

/// The UI side of the IQ recorder.
pub struct IqRecorder {
    tx: Sender<Blk>,
    rx: Receiver<Blk>,
    shared: Arc<Shared>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

#[cfg(test)]
mod tests;
