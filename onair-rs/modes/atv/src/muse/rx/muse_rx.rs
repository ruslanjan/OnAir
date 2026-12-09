// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Parts adapted from museld, GPL-3.0-or-later, Copyright 2024-2026 Staffan Ulfberg
// (diamond interpolation filter, luma placement).

use super::*;

impl Receiver for MuseRx {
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
        let mut mixed = std::mem::take(&mut self.mixed);
        mixed.clear();
        let w = -2.0 * PI * self.info.afc_hz / self.fs;
        for (i, z) in x.iter().enumerate() {
            let p = self.afc_rot + w * i as f64;
            mixed.push(*z * Complex32::new(p.cos() as f32, p.sin() as f32));
        }
        self.afc_rot = (self.afc_rot + w * x.len() as f64).rem_euclid(2.0 * PI);
        self.scratch = scratch;
        let mut bb = std::mem::take(&mut self.bb);
        bb.clear();
        self.demod.process(&mixed, &mut bb);
        self.mixed = mixed;
        self.sync.process(&bb);
        self.bb = bb;
        for f in self.sync.take() {
            self.frame(f, out);
        }
        let was = self.info.locked;
        self.info.locked = self.sync.st.locked;
        if was && !self.info.locked {
            self.announced = false;
            self.info.afc_hz = 0.0;
        }
        if self.t - self.tbl_t > 1.0 {
            self.tbl_t = self.t;
            let s = &self.sync.st;
            let i = &self.info;
            let c = &i.ctrl[0];
            let opt = |v: Option<u8>| v.map_or("-".to_owned(), |v| v.to_string());
            let q = if s.lines > 0 {
                100.0 * (1.0 - s.missed as f64 / s.lines as f64)
            } else {
                0.0
            };
            out.tables.push(TableOut {
                key: "muse".into(),
                title: "MUSE".into(),
                columns: vec!["Item".into(), "Value".into()],
                rows: vec![
                    vec![
                        "Line sync".into(),
                        format!(
                            "{} ({q:.1} % of lines seen)",
                            if s.locked { "locked" } else { "searching" }
                        ),
                    ],
                    vec![
                        "Frames".into(),
                        format!("{} ok, {} bad", i.frames_ok, i.frames_bad),
                    ],
                    vec![
                        "Line period".into(),
                        format!("{:+.1} ppm", (s.period_ratio - 1.0) * 1e6),
                    ],
                    vec!["Picture SNR".into(), format!("{:.1} dB", i.snr_db)],
                    vec![
                        "Carrier offset".into(),
                        format!("{:+.0} kHz", i.afc_hz / 1e3),
                    ],
                    vec![
                        "Field phase Y".into(),
                        format!(
                            "{} / {}",
                            opt(c.field_phase_y),
                            opt(i.ctrl[1].field_phase_y)
                        ),
                    ],
                    vec!["Motion info".into(), opt(c.motion_info)],
                    vec!["Sound".into(), "not decoded".into()],
                ],
            });
        }
    }

    fn status(&self) -> RxStatus {
        let i = &self.info;
        let text = if !i.locked {
            "searching for the HD sync".to_owned()
        } else if i.frames_ok == 0 {
            "line sync found".to_owned()
        } else {
            format!("Hi-Vision 1125/60, {} frames", i.frames_ok)
        };
        RxStatus {
            locked: i.locked && i.frames_ok > 0,
            level_db: self.level_db,
            snr_db: (i.locked && i.frames_ok > 0).then_some(i.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        *self = MuseRx::new(self.id, self.fs);
    }
}
