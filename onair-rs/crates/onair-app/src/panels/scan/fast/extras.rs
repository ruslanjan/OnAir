// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The workers of "name new signals" and "record hits" of the Sweep tab.
//! The scan tap sends `Capture`s; here:
//!
//! * an identifier thread names each new signal with
//!   `onair_wide::sigid::identify` (bounded queue: a capture is dropped
//!   when two wait), and the names come back as labels;
//! * an IQ recorder per hit writes the channel of the hit as a 2-channel
//!   16-bit WAV (I left, Q right) into the scan recordings folder.

use crate::panels::scan::channels_rec::scan_recordings_dir;
use crossbeam_channel::{Receiver, Sender, bounded};
use onair_core::Complex32;
use onair_scan::fastscan::Capture;
use onair_scan::hitlog::hit_file_name;
use onair_wide::sigid::{Options, Verdict, identify};
use std::collections::HashMap;
use std::path::PathBuf;

/// The name of a signal found by the identifier.
#[derive(Debug, Clone, PartialEq)]
pub(in crate::panels::scan) struct Label {
    pub freq_hz: f64,
    /// The best candidate ("" when not known).
    pub name: String,
    pub headline: String,
}

type Job = (f64, f64, f64, f64, Vec<Complex32>);

pub(in crate::panels::scan) struct Extras {
    id_tx: Option<Sender<Job>>,
    id_rx: Option<Receiver<Label>>,
    pub labels: Vec<Label>,
    recs: HashMap<u64, (PathBuf, onair_audio::wav::WavWriter)>,
    pub saved: Vec<PathBuf>,
    pub note: String,
    pub dropped: u64,
}

impl Default for Extras {
    fn default() -> Self {
        Extras { id_tx: None, id_rx: None, labels: Vec::new(), recs: HashMap::new(), saved: Vec::new(), note: String::new(), dropped: 0 }
    }
}

/// Name the signal at `freq_hz` in `x` (centre `centre_hz`, rate `rate_hz`).
pub(in crate::panels::scan) fn name_signal(freq_hz: f64, bw_hz: f64, centre_hz: f64, rate_hz: f64, x: &[Complex32]) -> Label {
    let off = freq_hz - centre_hz;
    let half = (0.7 * bw_hz).max(6000.0);
    let r = identify(x, rate_hz, &Options { rf_hz: centre_hz, lo_hz: off - half, hi_hz: off + half });
    let name = match (r.verdict, r.cands.first()) {
        (Verdict::Unknown, _) | (_, None) => String::new(),
        (_, Some(c)) => c.name.clone(),
    };
    Label { freq_hz, name, headline: r.headline }
}

impl Extras {
    fn identifier(&mut self) -> Option<&Sender<Job>> {
        if self.id_tx.is_none() {
            let (tx, rx) = bounded::<Job>(2);
            let (ltx, lrx) = bounded::<Label>(64);
            let ok = std::thread::Builder::new()
                .name("scan-name-signals".into())
                .spawn(move || {
                    while let Ok((f, bw, c, r, x)) = rx.recv() {
                        if ltx.send(name_signal(f, bw, c, r, &x)).is_err() {
                            return;
                        }
                    }
                })
                .is_ok();
            if ok {
                self.id_tx = Some(tx);
                self.id_rx = Some(lrx);
            }
        }
        self.id_tx.as_ref()
    }

    /// The name of the signal at `freq_hz`, when known.
    pub fn label_at(&self, freq_hz: f64) -> Option<&Label> {
        self.labels.iter().rev().find(|l| (l.freq_hz - freq_hz).abs() < 5000.0)
    }

    /// Take the names that came back.
    pub fn poll(&mut self) {
        if let Some(rx) = &self.id_rx {
            for l in rx.try_iter() {
                if self.labels.len() >= 2000 {
                    self.labels.remove(0);
                }
                self.labels.push(l);
            }
        }
    }

    pub fn take(&mut self, c: Capture) {
        match c {
            Capture::Identify { freq_hz, bw_hz, centre_hz, rate_hz, samples } => {
                let sent = self.identifier().is_some_and(|tx| tx.try_send((freq_hz, bw_hz, centre_hz, rate_hz, samples)).is_ok());
                if !sent {
                    self.dropped += 1;
                }
            }
            Capture::RecordStart { hit, freq_hz, rate_hz } => {
                let at_ms = (onair_scan::util::wall_now() * 1000.0) as i64;
                let path = scan_recordings_dir().join(hit_file_name(at_ms, freq_hz, "iq"));
                match onair_audio::wav::WavWriter::create(&path, rate_hz.round().max(1.0) as u32, 2) {
                    Ok(w) => {
                        self.recs.insert(hit, (path, w));
                    }
                    Err(e) => self.note = format!("Cannot record {}: {e}", path.display()),
                }
            }
            Capture::RecordChunk { hit, iq } => {
                if let Some((_, w)) = self.recs.get_mut(&hit) {
                    let flat: Vec<f32> = iq.iter().flat_map(|s| [s.re, s.im]).collect();
                    if let Err(e) = w.write_f32(&flat) {
                        self.note = e.to_string();
                    }
                }
            }
            Capture::RecordEnd { hit } => self.finish(hit),
        }
    }

    fn finish(&mut self, hit: u64) {
        if let Some((p, w)) = self.recs.remove(&hit) {
            match w.finish() {
                Ok(_) => self.saved.push(p),
                Err(e) => self.note = e.to_string(),
            }
        }
    }

    /// Recordings open now.
    pub fn recording(&self) -> usize {
        self.recs.len()
    }
}

impl super::FastPanel {
    /// "HackRF firmware sweep": the HackRF driver of this program does not
    /// do the firmware sweep (`hackrf_init_sweep`), so the box stays off.
    pub(super) fn fw_sweep_ui(&mut self, ui: &mut egui::Ui, _run: bool) {
        ui.add_enabled(false, egui::Checkbox::new(&mut false, "HackRF firmware sweep"))
            .on_disabled_hover_text("The HackRF driver of this program does not do the firmware sweep. The sweep tunes step by step.");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_carrier_is_named_and_a_hit_is_written_as_iq() {
        // a plain carrier 10 kHz above the centre
        let rate = 250_000.0;
        let x: Vec<Complex32> = (0..150_000)
            .map(|i| {
                let ph = std::f64::consts::TAU * 10_000.0 * i as f64 / rate;
                Complex32::new(0.5 * ph.cos() as f32, 0.5 * ph.sin() as f32)
            })
            .collect();
        let l = name_signal(100.01e6, 5_000.0, 100e6, rate, &x);
        assert_eq!(l.freq_hz, 100.01e6);
        assert!(!l.headline.is_empty());

        let mut e = Extras::default();
        e.take(Capture::RecordStart { hit: 3, freq_hz: 433.92e6, rate_hz: 20_000.0 });
        assert_eq!(e.recording(), 1);
        e.take(Capture::RecordChunk { hit: 3, iq: vec![Complex32::new(0.5, -0.5); 100] });
        e.take(Capture::RecordEnd { hit: 3 });
        assert_eq!(e.recording(), 0);
        let p = e.saved.pop().unwrap();
        let bytes = std::fs::read(&p).unwrap();
        assert_eq!(bytes.len(), 44 + 100 * 4);
        let _ = std::fs::remove_file(p);
    }
}
