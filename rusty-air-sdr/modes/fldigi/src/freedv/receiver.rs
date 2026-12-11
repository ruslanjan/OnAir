// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl FreedvReceiver {
    pub fn new() -> Self {
        FreedvReceiver {
            front: UsbFront::new(),
            audio: Vec::new(),
            acc: Vec::new(),
            rx: Freedv1600Rx::new(),
            up: Resampler::with_passband(AUDIO_RATE, OUT_RATE, 0.9),
            speech: Vec::new(),
            out48: Vec::new(),
            confirmed: false,
            sync_run: 0,
            snr: 0.0,
            line: String::new(),
            last_line: String::new(),
            lines: 0,
            level: -200.0,
            speech_frames: 0,
        }
    }

    pub(super) fn end_line(&mut self, out: &mut RxOutput) {
        if self.line.is_empty() {
            return;
        }
        let l = std::mem::take(&mut self.line);
        if l != self.last_line {
            self.lines += 1;
            out.decodes.push(
                Decode::new(ID, format!("text: {l}"))
                    .field("text", &l)
                    .field("snr_db", format!("{:.0}", self.snr)),
            );
        }
        self.last_line = l;
    }
}

impl Receiver for FreedvReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.audio.clear();
        self.front.process(iq, &mut self.audio);
        self.level = self.front.level_peek();
        self.acc.extend(
            self.audio
                .iter()
                .map(|&v| Complex32::new(v.clamp(-1.0, 1.0) * IN_SCALE, 0.0)),
        );
        self.speech.clear();
        let mut head = 0;
        while self.acc.len() - head >= self.rx.nin() {
            let nin = self.rx.nin();
            let fr = self.rx.frame(&self.acc[head..head + nin]);
            head += nin;
            let snr = self.rx.modem.snr_db();
            self.snr = if snr.is_finite() { snr } else { 0.0 };
            if self.rx.modem.sync && self.snr >= MIN_SNR_DB {
                self.sync_run += nin as u64;
                if !self.confirmed && self.sync_run >= CONFIRM_SAMPLES {
                    // the text so far was noise
                    self.confirmed = true;
                    self.line.clear();
                }
            } else {
                if self.confirmed {
                    self.end_line(out);
                }
                self.sync_run = 0;
                self.confirmed = false;
                self.line.clear();
            }
            if !self.confirmed {
                continue;
            }
            if let Some(c) = fr.text {
                if c == b'\r' || c == b'\n' || c == 0 {
                    self.end_line(out);
                } else if (32..127).contains(&c) {
                    if self.line.len() >= 80 {
                        self.end_line(out);
                    }
                    self.line.push(c as char);
                    out.text.push(TextOut {
                        channel: "text".into(),
                        text: (c as char).to_string(),
                    });
                }
                if c == b'\r' || c == b'\n' {
                    out.text.push(TextOut {
                        channel: "text".into(),
                        text: "\n".into(),
                    });
                }
            }
            if let Some(s) = fr.speech {
                self.speech_frames += 1;
                self.speech.extend(s.iter().map(|&v| v as f32 / 32768.0));
            }
        }
        self.acc.drain(..head);
        if !self.speech.is_empty() {
            self.out48.clear();
            self.up.process(&self.speech, &mut self.out48);
            out.audio = Some(AudioBlock {
                rate: OUT_RATE as u32,
                channels: 1,
                samples: self.out48.clone(),
            });
        }
    }
    fn status(&self) -> RxStatus {
        let text = if self.confirmed {
            let t = if self.line.is_empty() {
                &self.last_line
            } else {
                &self.line
            };
            format!(
                "FreeDV 1600, SNR {:.0} dB, offset {:.0} Hz, Golay bit errors {} of {}{}",
                self.snr,
                self.rx.modem.foff,
                self.rx.bit_errors,
                self.rx.bits,
                if t.is_empty() {
                    String::new()
                } else {
                    format!(", text: {t}")
                }
            )
        } else if self.rx.modem.sync {
            "FreeDV 1600: checking the sync".into()
        } else {
            "searching for FreeDV 1600".into()
        };
        RxStatus {
            locked: self.confirmed,
            level_db: self.level,
            snr_db: self.confirmed.then_some(self.snr),
            text,
            decodes: self.lines,
        }
    }
    fn reset(&mut self) {
        self.front.reset();
        self.acc.clear();
        self.rx = Freedv1600Rx::new();
        self.up.reset();
        self.confirmed = false;
        self.sync_run = 0;
        self.line.clear();
        self.last_line.clear();
    }
    fn params(&self) -> Vec<Param> {
        Vec::new()
    }
    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(Error::Unsupported(format!("no setting \"{key}\"")))
    }
}
