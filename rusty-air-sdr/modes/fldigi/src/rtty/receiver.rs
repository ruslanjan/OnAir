// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl RttyReceiver {
    pub fn new() -> Self {
        RttyReceiver {
            front: UsbFront::new(),
            audio: Vec::new(),
            dec: RttyDecoder::new(),
            level: -200.0,
            line: String::new(),
            decodes: 0,
        }
    }
}

impl Receiver for RttyReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.audio.clear();
        self.front.process(iq, &mut self.audio);
        self.level = self.front.level_peek();
        self.dec.feed(&self.audio);
        if !self.dec.out.is_empty() {
            let t = std::mem::take(&mut self.dec.out);
            // one decode per line of text
            for c in t.chars() {
                if c == '\n' {
                    let l = self.line.trim().to_string();
                    if !l.is_empty() {
                        self.decodes += 1;
                        out.decodes.push(
                            Decode::new(ID, l)
                                .field("mark_hz", format!("{:.0}", self.dec.mark_hz))
                                .field("space_hz", format!("{:.0}", self.dec.space_hz))
                                .field("baud", BAUD_NAMES[self.dec.baud_idx])
                                .field("shift_hz", SHIFT_NAMES[self.dec.shift_idx]),
                        );
                    }
                    self.line.clear();
                } else {
                    self.line.push(c);
                    keep_tail(&mut self.line, 200);
                }
            }
            out.text.push(TextOut {
                channel: "rx".into(),
                text: t,
            });
        }
    }
    fn status(&self) -> RxStatus {
        let st = self.dec.state();
        RxStatus {
            locked: st > 0,
            level_db: self.level,
            snr_db: self.dec.locked.then(|| self.dec.snr_db()),
            text: match st {
                0 => "searching".into(),
                _ => format!(
                    "mark {:.0} Hz, space {:.0} Hz, {} bd, quality {:.0} %, {} chars, {} framing errors",
                    self.dec.mark_hz,
                    self.dec.space_hz,
                    BAUD_NAMES[self.dec.baud_idx],
                    self.dec.quality() * 100.0,
                    self.dec.chars,
                    self.dec.framing_errors
                ),
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.front.reset();
        self.dec.reset();
        self.line.clear();
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice("baud", "Baud", BAUD_NAMES[self.dec.baud_idx], &BAUD_NAMES),
            Param::choice(
                "shift",
                "Shift (Hz)",
                SHIFT_NAMES[self.dec.shift_idx],
                &SHIFT_NAMES,
            ),
            Param::bool(
                "reverse",
                "Reverse (mark is the upper tone)",
                self.dec.reverse,
            ),
            Param::bool("unshift", "Unshift on space", self.dec.unshift),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Format(format!("\"{value}\" for {key}"));
        match key {
            "baud" => {
                self.dec.baud_idx = BAUD_NAMES
                    .iter()
                    .position(|b| *b == value)
                    .ok_or_else(bad)?;
            }
            "shift" => {
                self.dec.shift_idx = SHIFT_NAMES
                    .iter()
                    .position(|b| *b == value)
                    .ok_or_else(bad)?;
            }
            "reverse" => self.dec.reverse = value.parse().map_err(|_| bad())?,
            "unshift" => {
                self.dec.unshift = value.parse().map_err(|_| bad())?;
                return Ok(());
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        self.dec.apply_config();
        Ok(())
    }
}

/// RTTY test audio: a looping transmission of the text, amplitude 0.5 (hfdig_rtty.cpp `RttyTestAudio`).
pub struct RttyAudio {
    pub(super) segs: Vec<(bool, f64)>,
    pub(super) idx: usize,
    pub(super) rem: f64,
    pub(super) step: f64,
    pub(super) mark_w: f64,
    pub(super) space_w: f64,
    pub(super) phase: f64,
}

impl RttyAudio {
    pub fn new(baud_idx: usize, shift_idx: usize, reverse: bool, low_hz: f64, text: &str) -> Self {
        let step = BAUDS[baud_idx.min(3)] / FS;
        let lo = if low_hz > 0.0 { low_hz } else { 2125.0 };
        let hi = lo + SHIFTS[shift_idx.min(5)];
        let (m, s) = if reverse { (hi, lo) } else { (lo, hi) };
        let mut segs = vec![(true, 20.0)];
        let put = |segs: &mut Vec<(bool, f64)>, code: usize| {
            segs.push((false, 1.0));
            for b in 0..5 {
                segs.push(((code >> b) & 1 != 0, 1.0));
            }
            segs.push((true, 1.5));
        };
        put(&mut segs, LTRS);
        let mut figs = false;
        for ch in text.bytes() {
            if ch == b'\n' {
                put(&mut segs, 8);
                put(&mut segs, 2);
                continue;
            }
            let (code, need_figs) = match LETTERS.iter().position(|&c| c == ch && c != 0) {
                Some(k) => (k, false),
                None => match FIGURES.iter().position(|&c| c == ch && c != 0) {
                    Some(k) => (k, true),
                    None => continue,
                },
            };
            if code != 4 && need_figs != figs {
                put(&mut segs, if need_figs { FIGS } else { LTRS });
                figs = need_figs;
            }
            put(&mut segs, code);
        }
        segs.push((true, 20.0));
        let rem = segs[0].1;
        RttyAudio {
            segs,
            idx: 0,
            rem,
            step,
            mark_w: 2.0 * PI * m / FS,
            space_w: 2.0 * PI * s / FS,
            phase: 0.0,
        }
    }
}

impl AudioSource for RttyAudio {
    fn fill(&mut self, out: &mut [f32]) {
        for o in out {
            self.rem -= self.step;
            while self.rem <= 0.0 {
                self.idx = (self.idx + 1) % self.segs.len();
                self.rem += self.segs[self.idx].1;
            }
            self.phase += if self.segs[self.idx].0 {
                self.mark_w
            } else {
                self.space_w
            };
            if self.phase > 2.0 * PI {
                self.phase -= 2.0 * PI;
            }
            *o = (0.5 * self.phase.sin()) as f32;
        }
    }
}

/// The RTTY test signal: [`TEST_TEXT`] at 45.45 baud, 170 Hz shift, the lower tone at 2125 Hz, on the upper sideband.
pub struct RttyGen(pub(super) UsbTx);

impl RttyGen {
    pub fn new(baud_idx: usize, shift_idx: usize, reverse: bool, low_hz: f64, text: &str) -> Self {
        RttyGen(UsbTx::new(Box::new(RttyAudio::new(
            baud_idx, shift_idx, reverse, low_hz, text,
        ))))
    }
}

impl Default for RttyGen {
    fn default() -> Self {
        Self::new(0, 0, false, 2125.0, TEST_TEXT)
    }
}

impl Generator for RttyGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}
