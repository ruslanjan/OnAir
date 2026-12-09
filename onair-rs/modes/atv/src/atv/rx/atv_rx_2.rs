// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for AtvRx {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut scratch = std::mem::take(&mut self.scratch);
        let x: &[Complex32] = if sanitize(iq, &mut scratch) {
            &scratch
        } else {
            iq
        };
        let lv = power_db(x);
        self.level_db += 0.1 * (lv - self.level_db);
        self.t += x.len() as f64 / self.fs;
        if self.searching {
            if let Some(p) = self.search.feed(x) {
                let (lo, hi) = (-self.fs * 0.45, self.fs * 0.2);
                if let Some(f) = find_carriers(&p, self.fs, lo, hi, &self.spacings()) {
                    self.found(f);
                }
            }
            self.scratch = scratch;
            return;
        }
        self.mix(x);
        self.scratch = scratch;
        self.v.clear();
        let mut v = std::mem::take(&mut self.v);
        let y = std::mem::take(&mut self.y);
        self.nyq.process(&y, &mut v);
        self.y = y;
        self.video.process(&v);
        self.v = v;
        self.sound(out);
        self.outputs(out);
        // lost: search again
        let info = self.video.info();
        if info.line_locked {
            self.lost_time = 0.0;
        } else {
            self.lost_time += iq.len() as f64 / self.fs;
            if self.lost_time > 1.0 {
                self.start_search();
            }
        }
    }

    fn status(&self) -> RxStatus {
        let i = self.video.info();
        let mut text = if self.searching {
            "searching for a vision carrier".to_owned()
        } else if !i.line_locked {
            "no line sync".to_owned()
        } else {
            format!(
                "{} {}",
                i.colour,
                if i.colour_on { "colour" } else { "no colour" }
            )
        };
        if !self.sound_now.is_empty() {
            text.push_str(", ");
            text.push_str(self.sound_now);
        }
        if i.ttx_packets > 0 {
            text.push_str(&format!(", teletext {} pages", self.ttx_seen.len()));
        }
        RxStatus {
            locked: i.line_locked && i.field_locked,
            level_db: self.level_db,
            snr_db: i.line_locked.then_some(i.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.video.reset();
        self.fm.reset();
        self.a2.reset();
        self.nicam.reset();
        self.nyq.reset();
        self.ttx_seen.clear();
        self.caption.clear();
        self.wss = None;
        self.start_search();
    }

    fn params(&self) -> Vec<Param> {
        let mut sys: Vec<&str> = vec!["Auto"];
        sys.extend(ALL_SYS.iter().map(|&s| sys_label(s)));
        let sys_v = self.sys_set.map_or("Auto", sys_label);
        let col = match self.video.colour_mode {
            ColourMode::Auto => "Auto",
            ColourMode::Pal => "PAL",
            ColourMode::Ntsc => "NTSC",
            ColourMode::Secam => "SECAM",
            ColourMode::Mono => "Mono",
        };
        let snd = match self.sound_pick {
            SoundPick::Auto => "Auto",
            SoundPick::Mono => "Mono",
            SoundPick::A2 => "A2",
            SoundPick::Nicam => "NICAM",
        };
        vec![
            Param::choice("system", "System", sys_v, &sys),
            Param::choice(
                "colour",
                "Colour",
                col,
                &["Auto", "PAL", "NTSC", "SECAM", "Mono"],
            ),
            Param::float(
                "saturation",
                "Saturation",
                self.video.saturation as f64,
                0.0,
                3.0,
            ),
            Param::float(
                "hue",
                "Hue (degrees)",
                self.video.hue_deg as f64,
                -180.0,
                180.0,
            ),
            Param::choice("sound", "Sound", snd, &["Auto", "Mono", "A2", "NICAM"]),
            Param::choice(
                "dual",
                "Dual sound",
                if self.dual == 0 { "A" } else { "B" },
                &["A", "B"],
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if let Some(p) = self.params().into_iter().find(|p| p.key == key) {
            p.kind.check(value)?;
        } else {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        match key {
            "system" => {
                self.sys_set = sys_of_label(value);
                self.reset();
            }
            "colour" => {
                self.video.colour_mode = match value {
                    "PAL" => ColourMode::Pal,
                    "NTSC" => ColourMode::Ntsc,
                    "SECAM" => ColourMode::Secam,
                    "Mono" => ColourMode::Mono,
                    _ => ColourMode::Auto,
                };
                self.video.colour_changed();
            }
            "saturation" => self.video.saturation = value.trim().parse().unwrap_or(1.0),
            "hue" => self.video.hue_deg = value.trim().parse().unwrap_or(0.0),
            "sound" => {
                self.sound_pick = match value {
                    "Mono" => SoundPick::Mono,
                    "A2" => SoundPick::A2,
                    "NICAM" => SoundPick::Nicam,
                    _ => SoundPick::Auto,
                }
            }
            "dual" => self.dual = usize::from(value == "B"),
            _ => {}
        }
        Ok(())
    }
}
