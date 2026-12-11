// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAIT receiver for the engine, after `core/src/kait/kait_live.cpp`: a search for the start sweep once a second, then the burst is
//! collected and decoded in one go. Unlike the C++ (which always waits 10.45 s), the header is read as soon as it is in, and the wait ends with
//! the burst length it gives. The decode runs inside `process` (no thread).

use super::ID;
use super::frame::{self, Header, PILOT_GROUP, RATE};
use super::rx::{self, RxResult};
use num_complex::Complex32;
use rusty_air_sdr_core::{Decode, ImageOut, ModeId, Receiver, RxOutput, RxStatus};

const SEC: u64 = RATE as u64;
/// Samples kept before the start sweep (a positive carrier offset moves its correlation peak earlier).
const LEAD: u64 = (0.3 * RATE) as u64;
/// From the start sweep to the end of the capture when the header does not say (the C++ value).
const CAPTURE_END: u64 = (10.45 * RATE) as u64;
const SLACK: u64 = (0.1 * RATE) as u64;
const KEEP: u64 = (11.5 * RATE) as u64;
const SWEEP: u64 = frame::SWEEP_SAMPLES as u64;
const HDR_NEED: u64 = 2 * SWEEP
    + frame::GUARD_SAMPLES as u64
    + 4 * (frame::HEADER_DATA_SYMS + frame::HEADER_DATA_SYMS / PILOT_GROUP) as u64
    + 4000;
const SCAN_RATIO: f32 = 60.0;

enum State {
    Scan,
    /// Start sweep at `start`; `end` once the header gave the length.
    Capture {
        start: u64,
        end: Option<u64>,
    },
}

pub struct KaitRx {
    buf: Vec<Complex32>,
    /// Absolute index of buf[0].
    head: u64,
    total: u64,
    scanned: u64,
    blocked_until: u64,
    state: State,
    status: RxStatus,
    bursts: u64,
}

impl Default for KaitRx {
    fn default() -> Self {
        Self::new()
    }
}

impl KaitRx {
    pub fn new() -> Self {
        KaitRx {
            buf: vec![Complex32::new(0.0, 0.0); LEAD as usize],
            head: 0,
            total: LEAD,
            scanned: 0,
            blocked_until: 0,
            state: State::Scan,
            status: RxStatus::default(),
            bursts: 0,
        }
    }

    fn seg(&self, from: u64, to: u64) -> &[Complex32] {
        let a = (from.max(self.head) - self.head) as usize;
        let b = (to.max(self.head) - self.head) as usize;
        &self.buf[a.min(self.buf.len())..b.min(self.buf.len())]
    }

    /// The sample count at which the state machine acts next.
    fn next_event(&self) -> u64 {
        match self.state {
            State::Scan => self.scanned.max(self.blocked_until).max(self.head) + SEC,
            State::Capture { start, end: None } => start + HDR_NEED,
            State::Capture { end: Some(e), .. } => e,
        }
    }

    fn step(&mut self, out: &mut RxOutput) {
        match self.state {
            State::Scan => {
                let from0 = self.scanned.max(self.blocked_until).max(self.head);
                let from = if from0 >= 2 * SWEEP
                    && from0 - 2 * SWEEP >= self.blocked_until.max(self.head)
                {
                    from0 - 2 * SWEEP
                } else {
                    from0
                };
                let hit = rx::find_start_sweep(self.seg(from, self.total), SCAN_RATIO);
                self.scanned = self.total;
                if let Some((pos, _)) = hit {
                    self.state = State::Capture {
                        start: from + pos.max(0.0) as u64,
                        end: None,
                    };
                    self.bursts += 1;
                    self.status.text = "KAIT: sweep found, receiving the burst".into();
                }
            }
            State::Capture { start, end: None } => {
                let r = rx::decode_burst(
                    self.seg(start.saturating_sub(LEAD), self.total),
                    true,
                    false,
                );
                let end = if r.header_ok {
                    start + (r.hdr.burst_samples() as u64).min(CAPTURE_END) + SLACK
                } else {
                    start + CAPTURE_END
                };
                if r.header_ok {
                    self.status.text = format!(
                        "KAIT: {} {}x{}, receiving",
                        r.hdr.callsign, r.hdr.width, r.hdr.height
                    );
                }
                self.state = State::Capture {
                    start,
                    end: Some(end.max(self.total)),
                };
            }
            State::Capture {
                start,
                end: Some(end),
            } => {
                let r = rx::decode_burst(
                    self.seg(start.saturating_sub(LEAD), self.total),
                    false,
                    true,
                );
                self.blocked_until = end;
                self.scanned = self.scanned.max(end);
                self.state = State::Scan;
                self.report(&r, out);
            }
        }
    }

    fn report(&mut self, r: &RxResult, out: &mut RxOutput) {
        if !r.header_ok {
            self.status.text = "KAIT: a sweep was found but the header did not decode".into();
            return;
        }
        let h: &Header = &r.hdr;
        self.status.snr_db = Some(r.snr_db as f32);
        self.status.text = format!(
            "KAIT: {} {}x{}, {} of {} layers, {} of {} bytes, SNR {:.1} dB",
            h.callsign,
            h.width,
            h.height,
            r.layers_complete,
            h.layers.len(),
            r.bytes_good,
            h.stream_bytes(),
            r.snr_db
        );
        if r.bytes_good == 0 || r.image.rgb.is_empty() {
            return;
        }
        let layers: Vec<String> = r
            .layers
            .iter()
            .map(|l| format!("{}/{}", l.blocks_ok, l.blocks))
            .collect();
        out.decodes.push(
            Decode::new(
                ID,
                format!(
                    "{} picture {}x{}, {} of {} layers, {} bytes",
                    h.callsign,
                    h.width,
                    h.height,
                    r.layers_complete,
                    h.layers.len(),
                    r.bytes_good
                ),
            )
            .field("callsign", h.callsign.clone())
            .field("size", format!("{}x{}", h.width, h.height))
            .field(
                "profile",
                frame::PROFILES.get(h.profile).map_or("?", |p| p.name),
            )
            .field("layers", layers.join(" "))
            .field("bytes", format!("{} of {}", r.bytes_good, h.stream_bytes()))
            .field("snr_db", format!("{:.1}", r.snr_db))
            .field("cfo_hz", format!("{:.0}", r.cfo_hz))
            .field("clock_ppm", format!("{:.1}", r.clock_ppm)),
        );
        self.status.decodes += 1;
        let img = &r.image;
        let mut rgba = Vec::with_capacity(img.w * img.h * 4);
        for p in img.rgb.chunks_exact(3) {
            rgba.extend_from_slice(&[p[0], p[1], p[2], 255]);
        }
        out.images.push(ImageOut {
            key: "kait".into(),
            title: format!(
                "KAIT {} ({} of {} layers)",
                h.callsign,
                r.layers_complete,
                h.layers.len()
            ),
            width: img.w as u32,
            height: img.h as u32,
            rgba,
            partial: false,
        });
    }

    fn trim(&mut self) {
        let keep_from = match self.state {
            State::Scan => self.total.saturating_sub(3 * SEC),
            State::Capture { start, .. } => start.saturating_sub(LEAD),
        }
        .max(self.total.saturating_sub(KEEP));
        if keep_from > self.head + SEC {
            self.buf.drain(..(keep_from - self.head) as usize);
            self.head = keep_from;
        }
    }
}

impl Receiver for KaitRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let p: f32 = iq.iter().map(|v| v.norm_sqr()).sum::<f32>() / iq.len() as f32;
        if p.is_finite() {
            self.status.level_db = 10.0 * p.max(1e-12).log10();
        }
        let mut rest = iq;
        while !rest.is_empty() {
            let next = self.next_event().max(self.total + 1);
            let k = ((next - self.total) as usize).min(rest.len());
            self.buf.extend(rest[..k].iter().map(|v| {
                if v.re.is_finite() && v.im.is_finite() {
                    *v
                } else {
                    Complex32::new(0.0, 0.0)
                }
            }));
            self.total += k as u64;
            rest = &rest[k..];
            if self.total >= next {
                self.step(out);
            }
            self.trim();
        }
        self.status.locked = matches!(self.state, State::Capture { .. });
    }

    fn status(&self) -> RxStatus {
        self.status.clone()
    }

    fn reset(&mut self) {
        let d = self.status.decodes;
        *self = KaitRx::new();
        self.status.decodes = d;
    }
}
