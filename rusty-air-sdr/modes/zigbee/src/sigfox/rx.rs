// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Sigfox uplink receiver. Port of core/src/ism/ism_sigfox.cpp (the demodulator is the C++ app's own) and of
//! core/src/sigfox/sigfox_rx.cpp (the mode). The dial (band centre) is at 0 Hz in the input; the input is low-passed and
//! decimated to about 400 kHz, a ~100 Hz resolution spectrogram over +-98 kHz is watched for narrow carriers that stay up, and
//! when one ends it is demodulated: carrier frequency from the squared signal, symbol timing, differential bits (both polarities
//! tried), preamble, frame type, convolution code, CRC. The three repetitions of a message (ranks 1 - 3, on other frequencies)
//! are merged into one message. The authentication code is shown as received, never checked.

use super::proto::{self, PREAMBLE_BITS};
use crate::util::hex;
use rusty_air_sdr_core::{Complex32, Decode, Hz, ImageOut, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

mod demod;

const BAND_HZ: f64 = 98e3;
const AVG: usize = 8;
const THR: f32 = 3.1;
const TRACK_HZ: f64 = 350.0;
const MIN_DUR: f64 = 0.1;
const MAX_DUR: f64 = 3.2;
const GAP: f64 = 0.15;
const SURE: f64 = 0.3;
const RING_SEC: f64 = 3.8;
pub const COLS: usize = 192;
const ROWS_MAX: usize = 160;
const MSG_MAX: usize = 300;
const MAX_TRACKS: usize = 400;

type C64 = rustfft::num_complex::Complex<f64>;

/// One message: its repetitions merged.
#[derive(Clone, Debug, Default)]
pub struct Message {
    pub sec: f64,
    pub id: u32,
    pub seq: u32,
    pub payload: Vec<u8>,
    pub auth: Vec<u8>,
    pub crc: u16,
    pub frame_type: u16,
    pub li: u8,
    pub downlink_request: bool,
    pub single_bit: bool,
    pub bit_value: bool,
    pub control: bool,
    pub container: usize,
    pub rank_mask: u8,
    pub baud: u32,
    pub reps: u32,
    pub freqs: Vec<f64>,
    pub rep_secs: Vec<f64>,
    pub level_db: f32,
}

impl Message {
    pub fn payload_text(&self) -> String {
        if self.single_bit {
            format!("bit {}", self.bit_value as u8)
        } else if self.payload.is_empty() {
            "(no payload)".into()
        } else {
            hex(&self.payload, "")
        }
    }
}

#[derive(Clone, Debug)]
struct Track {
    f: f64,
    start: u64,
    last: u64,
    peak: f32,
    dead: bool,
}

/// The receiver core (ism_sigfox.cpp's SigfoxRx).
pub struct SigfoxCore {
    pub dial_hz: f64,
    on: bool,
    d1: usize,
    fs1: f64,
    taps: Vec<f32>,
    rot: C64,
    osc: C64,
    pend: Vec<Complex32>,
    ring: Vec<Complex32>,
    total1: u64,
    n: usize,
    hop: usize,
    nb: usize,
    k_lo: i64,
    bin_hz: f64,
    fft: Option<Arc<dyn Fft<f32>>>,
    scratch: Vec<Complex32>,
    win: Vec<f32>,
    fb: Vec<Complex32>,
    hist: Vec<Vec<f32>>,
    sum: Vec<f32>,
    e: Vec<f32>,
    hpos: usize,
    nframes: u64,
    wf_acc: Vec<f32>,
    col_of: Vec<usize>,
    wf_frames: usize,
    row_frames: usize,
    pub rows: Vec<u8>,
    pub row_count: u64,
    tracks: Vec<Track>,
    pub carriers: u64,
    pub frames: u64,
    pub messages: Vec<Message>,
    /// Indexes into `messages` of new messages since the last take.
    new_msgs: Vec<(u32, u32, Vec<u8>)>,
    planner: FftPlanner<f32>,
}

impl SigfoxCore {
    pub fn new(rate: f64, dial_off: f64, dial_hz: f64) -> Self {
        let mut s = SigfoxCore {
            dial_hz,
            on: false,
            d1: 1,
            fs1: 0.0,
            taps: Vec::new(),
            rot: C64::new(1.0, 0.0),
            osc: C64::new(1.0, 0.0),
            pend: Vec::new(),
            ring: Vec::new(),
            total1: 0,
            n: 256,
            hop: 128,
            nb: 0,
            k_lo: 0,
            bin_hz: 100.0,
            fft: None,
            scratch: Vec::new(),
            win: Vec::new(),
            fb: Vec::new(),
            hist: Vec::new(),
            sum: Vec::new(),
            e: Vec::new(),
            hpos: 0,
            nframes: 0,
            wf_acc: vec![0.0; COLS],
            col_of: Vec::new(),
            wf_frames: 0,
            row_frames: 20,
            rows: Vec::new(),
            row_count: 0,
            tracks: Vec::new(),
            carriers: 0,
            frames: 0,
            messages: Vec::new(),
            new_msgs: Vec::new(),
            planner: FftPlanner::new(),
        };
        if !(rate.is_finite() && rate >= 4e5) {
            return s;
        }
        let dial_off = if dial_off.is_finite() { dial_off } else { 0.0 };
        s.on = true;
        s.d1 = ((rate / 400e3).floor() as usize).max(1);
        s.fs1 = rate / s.d1 as f64;
        let fc = 108e3;
        let nt = ((3.3 * rate / (50e3f64).max(s.fs1 - 2.0 * fc)).ceil() as usize).max(15) | 1;
        let mut taps = vec![0f32; nt];
        let mut sum = 0.0;
        for (i, t) in taps.iter_mut().enumerate() {
            let m = i as f64 - (nt - 1) as f64 / 2.0;
            let f = fc / rate;
            let h = if m == 0.0 {
                2.0 * f
            } else {
                (2.0 * PI * f * m).sin() / (PI * m)
            };
            let v = h * (0.54 - 0.46 * (2.0 * PI * i as f64 / (nt - 1) as f64).cos());
            *t = v as f32;
            sum += v;
        }
        for t in taps.iter_mut() {
            *t = (*t as f64 / sum) as f32;
        }
        s.taps = taps;
        s.rot = C64::from_polar(1.0, -2.0 * PI * dial_off / rate);
        s.ring = vec![Complex32::new(0.0, 0.0); (RING_SEC * s.fs1) as usize];
        let mut n = 256;
        while n < 65536 && s.fs1 / (n as f64 * 2.0) >= 80.0 {
            n *= 2;
        }
        s.n = n;
        s.hop = n / 2;
        s.bin_hz = s.fs1 / n as f64;
        let fft = s.planner.plan_fft_forward(n);
        s.scratch = vec![Complex32::new(0.0, 0.0); fft.get_inplace_scratch_len()];
        s.fft = Some(fft);
        s.win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        s.fb = vec![Complex32::new(0.0, 0.0); n];
        let half = (BAND_HZ / s.bin_hz) as usize;
        s.nb = 2 * half + 1;
        s.k_lo = -(half as i64);
        s.hist = vec![vec![0.0; s.nb]; AVG];
        s.sum = vec![0.0; s.nb];
        s.e = vec![0.0; s.nb];
        s.col_of = (0..s.nb).map(|j| j * COLS / s.nb).collect();
        s.row_frames = ((0.1 * s.fs1 / s.hop as f64).round() as usize).max(1);
        s
    }

    pub fn active(&self) -> bool {
        self.on
    }

    pub fn seconds(&self) -> f64 {
        if self.fs1 > 0.0 {
            self.total1 as f64 / self.fs1
        } else {
            0.0
        }
    }

    /// Messages that appeared since the last call (id, seq, payload), oldest first.
    pub fn take_new(&mut self) -> Vec<(u32, u32, Vec<u8>)> {
        std::mem::take(&mut self.new_msgs)
    }
}

/// The Sigfox mode.
pub struct SigfoxReceiver {
    id: ModeId,
    rate: f64,
    center: Hz,
    core: SigfoxCore,
    level: f32,
    last_decode: f64,
    next_pub: f64,
    last_rows: u64,
    pending: Vec<(u32, u32, Vec<u8>)>,
}

impl SigfoxReceiver {
    pub fn new(id: ModeId, rate: f64) -> Self {
        SigfoxReceiver {
            id,
            rate,
            center: 0.0,
            core: SigfoxCore::new(rate, 0.0, 0.0),
            level: -200.0,
            last_decode: -1e9,
            next_pub: 0.0,
            last_rows: 0,
            pending: Vec::new(),
        }
    }

    pub fn core(&self) -> &SigfoxCore {
        &self.core
    }

    fn decode_of(&self, m: &Message) -> Decode {
        let mut d = Decode::new(
            self.id,
            format!("Sigfox {:08X} #{} {}", m.id, m.seq, m.payload_text()),
        )
        .field("device", format!("{:08X}", m.id))
        .field("counter", m.seq)
        .field("payload", m.payload_text())
        .field("length", m.payload.len())
        .field("auth", hex(&m.auth, ""))
        .field("crc", format!("{:04X}", m.crc))
        .field("downlink_request", m.downlink_request)
        .field("frame_type", format!("{:03X}", m.frame_type))
        .field("container", m.container)
        .field("baud", m.baud)
        .field("level_dbfs", format!("{:.1}", m.level_db));
        if m.control {
            d = d.field("control", true);
        }
        if let Some(f) = m.freqs.first() {
            d = d.field("frequency_hz", format!("{f:.0}"));
        }
        d
    }

    fn tables(&self, out: &mut RxOutput) {
        let ranks = |m: u8| {
            (1..=3)
                .filter(|r| m >> (r - 1) & 1 != 0)
                .map(|r: u8| r.to_string())
                .collect::<Vec<_>>()
                .join(" ")
        };
        out.tables.push(TableOut {
            key: "messages".into(),
            title: "Uplinks".into(),
            columns: [
                "Device",
                "Counter",
                "Payload",
                "Auth",
                "Downlink",
                "Bit/s",
                "Ranks",
                "Frequencies",
                "Level dBFS",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .core
                .messages
                .iter()
                .map(|m| {
                    vec![
                        format!("{:08X}", m.id),
                        m.seq.to_string(),
                        m.payload_text(),
                        hex(&m.auth, ""),
                        if m.downlink_request { "yes" } else { "" }.into(),
                        m.baud.to_string(),
                        ranks(m.rank_mask),
                        m.freqs
                            .iter()
                            .map(|f| format!("{:.3}", f / 1e3))
                            .collect::<Vec<_>>()
                            .join(" "),
                        format!("{:.1}", m.level_db),
                    ]
                })
                .collect(),
        });
    }

    fn image(&self, out: &mut RxOutput) {
        let h = self.core.rows.len() / COLS;
        if h == 0 {
            return;
        }
        let mut rgba = Vec::with_capacity(h * COLS * 4);
        for &v in &self.core.rows {
            let x = v as f32 / 255.0;
            rgba.extend_from_slice(&[
                (255.0 * x.powf(0.7)) as u8,
                (230.0 * x) as u8,
                (80.0 + 120.0 * (1.0 - x)) as u8,
                255,
            ]);
        }
        out.images.push(ImageOut {
            key: "waterfall".into(),
            title: "Waterfall +-96 kHz (0.1 s rows)".into(),
            width: COLS as u32,
            height: h as u32,
            rgba,
            partial: false,
        });
    }
}

impl Receiver for SigfoxReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0f64;
        let mut n = 0usize;
        for x in iq.iter().step_by(16) {
            if x.re.is_finite() && x.im.is_finite() {
                p += (x.re as f64).powi(2) + (x.im as f64).powi(2);
                n += 1;
            }
        }
        if n > 0 {
            self.level = (10.0 * (p / n as f64 + 1e-20).log10()) as f32;
        }
        for chunk in iq.chunks(65536) {
            self.core.feed(chunk);
            self.pending.extend(self.core.take_new());
        }
        let now = self.core.seconds();
        if !self.pending.is_empty() {
            self.last_decode = now;
        }
        // a new message is reported once, when its first repetition is decoded
        for (id, seq, pl) in std::mem::take(&mut self.pending) {
            if let Some(m) = self
                .core
                .messages
                .iter()
                .find(|m| m.id == id && m.seq == seq && m.payload == pl)
            {
                out.decodes.push(self.decode_of(m));
            }
        }
        if now >= self.next_pub {
            self.next_pub = now + 0.25;
            if !self.core.messages.is_empty() {
                self.tables(out);
            }
            if self.core.row_count != self.last_rows {
                self.last_rows = self.core.row_count;
                self.image(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let zone = proto::zone_of(self.center);
        let text = if !self.core.active() {
            "waiting for samples (needs 400 ksps or more)".into()
        } else if let Some(m) = self.core.messages.first() {
            format!(
                "Sigfox {:08X} #{} {}, {} carriers, {} frames",
                m.id,
                m.seq,
                m.payload_text(),
                self.core.carriers,
                self.core.frames
            )
        } else {
            format!(
                "listening{}, {} carriers",
                zone.map(|z| format!(" on {} ({} bit/s)", z.name, z.baud))
                    .unwrap_or_default(),
                self.core.carriers
            )
        };
        RxStatus {
            locked: self.core.seconds() - self.last_decode < 300.0,
            level_db: self.level,
            snr_db: None,
            text,
            decodes: self.core.messages.len() as u64,
        }
    }

    fn reset(&mut self) {
        self.core = SigfoxCore::new(self.rate, 0.0, self.center);
        self.last_decode = -1e9;
        self.next_pub = 0.0;
        self.last_rows = 0;
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        let c = if c.is_finite() && c > 0.0 { c } else { 0.0 };
        self.center = c;
        self.core.dial_hz = c;
    }
}
