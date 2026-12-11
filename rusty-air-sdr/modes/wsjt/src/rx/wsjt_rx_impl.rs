// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for WsjtRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            if self.first {
                self.first = false;
                match self.clock {
                    SlotClock::StreamStart(t) if t.is_finite() => {
                        self.follow = false;
                        self.anchor_utc = t;
                    }
                    _ => {
                        self.follow = true;
                        // the clock is the time of the last sample of this block
                        self.anchor_utc = self.now() - iq.len() as f64 / AUDIO_RATE;
                    }
                }
            }
            // NaN or infinite samples (a broken file, a driver fault) become silence
            self.tmp.clear();
            self.tmp.extend(iq.iter().map(|v| {
                if v.re.is_finite() && v.im.is_finite() {
                    *v
                } else {
                    Complex32::default()
                }
            }));
            let mut audio = std::mem::take(&mut self.audio);
            self.demod.process(&self.tmp, &mut audio);
            let pw = audio
                .iter()
                .map(|v| f64::from(*v) * f64::from(*v))
                .sum::<f64>()
                / audio.len().max(1) as f64;
            self.level_db = (10.0 * pw.max(1e-12).log10()) as f32;
            self.buf.extend_from_slice(&audio);
            self.audio = audio;
            self.n_audio += iq.len() as i64;
            if self.follow {
                // follow the clock; a jump (a stall, the clock set) moves the anchor at once
                let err = self.now() - self.utc_of(self.n_audio as f64 + self.delay);
                if err.is_finite() {
                    self.err_ema += 0.05 * (err - self.err_ema);
                    if err.abs() > 2.0 {
                        self.anchor_utc += err;
                        self.err_ema = 0.0;
                    } else if self.err_ema.abs() > 0.2 {
                        self.anchor_utc += self.err_ema;
                        self.err_ema = 0.0;
                    }
                }
            }
            self.schedule();
        }
        let done = self.take_done();
        if !done.is_empty() {
            for d in done {
                self.emit(d, out);
            }
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let p = self.cfg.period();
        let now = self.utc_of(self.n_audio as f64 + self.delay);
        let mut text = format!(
            "{} {}",
            self.cfg.label(),
            if self.follow {
                "system clock"
            } else {
                "stream clock"
            }
        );
        if self.next_slot.is_finite() {
            text.push_str(&format!(", next slot {}", hms(self.next_slot)));
        }
        let pending = self.pending();
        if pending > 0 {
            text.push_str(&format!(", decoding {pending}"));
        }
        let dropped = self.dropped;
        if dropped > 0 {
            text.push_str(&format!(", {dropped} slots dropped (slow computer)"));
        }
        RxStatus {
            locked: now - self.last_decode_utc < 3.0 * p,
            level_db: self.level_db,
            snr_db: self.last_snr,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.clear_stream();
    }

    fn params(&self) -> Vec<Param> {
        let c = &self.cfg;
        let mut v = Vec::new();
        let clock = if matches!(self.clock, SlotClock::StreamStart(_)) {
            "stream"
        } else {
            "system"
        };
        v.push(Param::choice(
            "clock",
            "Slot clock",
            clock,
            &["system", "stream"],
        ));
        match c.mode {
            Mode::Ft8 | Mode::Ft4 | Mode::Ft2 => {
                v.push(Param::bool(
                    "mirrored",
                    "Also decode mirrored (LSB) signals",
                    c.mirrored,
                ));
            }
            Mode::Jt65 => v.push(Param::choice(
                "submode",
                "Sub-mode",
                SUBS_JT65[c.sub.min(2)],
                &SUBS_JT65,
            )),
            Mode::Jt4 => v.push(Param::choice(
                "submode",
                "Sub-mode",
                SUBS_JT4[c.sub.min(6)],
                &SUBS_JT4,
            )),
            Mode::Q65 => {
                v.push(Param::choice(
                    "submode",
                    "Sub-mode",
                    SUBS_Q65[c.sub.min(4)],
                    &SUBS_Q65,
                ));
                let opts: Vec<String> = Q65_PERIODS.iter().map(|p| period_text(*p)).collect();
                let o: Vec<&str> = opts.iter().map(String::as_str).collect();
                v.push(Param::choice(
                    "period",
                    "Period (s)",
                    &period_text(c.period()),
                    &o,
                ));
            }
            Mode::Fst4 | Mode::Fst4w => {
                let var = if c.mode == Mode::Fst4w {
                    "FST4W"
                } else {
                    "FST4"
                };
                v.push(Param::choice("variant", "Variant", var, &["FST4", "FST4W"]));
                let opts: Vec<String> = FST4_PERIODS.iter().map(|p| period_text(*p)).collect();
                let o: Vec<&str> = opts.iter().map(String::as_str).collect();
                v.push(Param::choice(
                    "period",
                    "Period (s)",
                    &period_text(c.period()),
                    &o,
                ));
            }
            Mode::Msk144 => v.push(Param::choice(
                "period",
                "Period (s)",
                &period_text(c.period()),
                &["15", "30"],
            )),
            Mode::Wspr | Mode::Jt9 => {}
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key == "stream_utc" {
            // not a setting of the panel: a tool or a file reader says when sample 0 was (UTC seconds), and the slots
            // are counted from there instead of from the computer's clock
            let t = value
                .trim()
                .parse::<f64>()
                .ok()
                .filter(|t| t.is_finite() && *t >= 0.0);
            let Some(t) = t else {
                return Err(Error::Format(format!(
                    "\"{value}\": the UTC time of the first sample, in seconds"
                )));
            };
            self.clock = SlotClock::StreamStart(t);
            self.clear_stream();
            return Ok(());
        }
        let Some(p) = self.params().into_iter().find(|p| p.key == key) else {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        };
        p.kind.check(value)?;
        let old = self.cfg;
        match key {
            "clock" => {
                self.clock = if value == "stream" {
                    SlotClock::StreamStart(0.0)
                } else {
                    SlotClock::System
                };
                self.clear_stream();
                return Ok(());
            }
            "mirrored" => self.cfg.mirrored = value == "true",
            "submode" => {
                let b = value.as_bytes().first().copied().unwrap_or(b'A');
                self.cfg.sub = usize::from(b.saturating_sub(b'A'));
            }
            "period" => self.cfg.period = value.trim().parse::<f64>().unwrap_or(self.cfg.period),
            "variant" => {
                self.cfg.mode = if value == "FST4W" {
                    Mode::Fst4w
                } else {
                    Mode::Fst4
                };
                // FST4W has no period below two minutes
                if self.cfg.mode == Mode::Fst4w && self.cfg.period() < 120.0 {
                    self.cfg.period = 120.0;
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        if self.cfg.mode == Mode::Fst4w && self.cfg.period() < 120.0 {
            self.cfg = old;
            return Err(Error::Format(format!(
                "\"{value}\": FST4W periods are 120 s and longer"
            )));
        }
        if self.cfg != old && (self.cfg.period() != old.period() || self.cfg.mode != old.mode) {
            // another slot grid: start again
            self.clear_stream();
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        self.tuned = if f.is_finite() && center > 0.0 {
            Some(f)
        } else {
            None
        };
    }
}
