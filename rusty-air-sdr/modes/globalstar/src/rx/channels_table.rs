// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl GlobalstarRx {
    pub(super) fn channels_table(&self) -> TableOut {
        let rows = self
            .ch
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let db = |x: f64| format!("{:.1}", 10.0 * x.max(1e-12).log10());
                if !c.in_view {
                    return vec![
                        format!("{}", i + 1),
                        format!("{:.2}", channel_hz(i) / 1e6),
                        "out of band".into(),
                        String::new(),
                        String::new(),
                        String::new(),
                        String::new(),
                        String::new(),
                        String::new(),
                    ];
                }
                vec![
                    format!("{}", i + 1),
                    format!("{:.2}", channel_hz(i) / 1e6),
                    if c.active { "active" } else { "idle" }.into(),
                    db(c.power),
                    if c.nf > 0.0 { db(c.nf) } else { "-".into() },
                    if c.active {
                        format!("{:.1}", c.snr)
                    } else {
                        String::new()
                    },
                    format!("{:.0}", c.occ * 100.0),
                    if c.active {
                        format!("{:+.1}", c.dop / 1e3)
                    } else {
                        String::new()
                    },
                    format!("{}", c.events),
                ]
            })
            .collect();
        TableOut {
            key: "globalstar.channels".into(),
            title: "Globalstar channels (uplink, 1.23 MHz CDMA)".into(),
            columns: [
                "Ch",
                "MHz",
                "State",
                "Power dBFS",
                "Floor dBFS",
                "SNR dB",
                "Occupancy %",
                "Doppler kHz",
                "Events",
            ]
            .iter()
            .map(|s| (*s).to_string())
            .collect(),
            rows,
        }
    }

    /// The Doppler track as a picture: time across (the last 60 s), Doppler up (+-40 kHz), a colour per channel.
    pub(super) fn track_image(&self) -> ImageOut {
        const W: usize = 480;
        const H: usize = 200;
        let mut px = vec![0u8; W * H * 4];
        for p in px.chunks_exact_mut(4) {
            p.copy_from_slice(&[16, 16, 24, 255]);
        }
        // zero line
        for x in 0..W {
            let i = ((H / 2) * W + x) * 4;
            px[i..i + 4].copy_from_slice(&[60, 60, 70, 255]);
        }
        let t1 = self.now;
        let t0 = t1 - 60.0;
        for p in &self.track {
            if p.time_sec < t0 || !p.hz.is_finite() {
                continue;
            }
            let x = ((p.time_sec - t0) / 60.0 * (W - 1) as f64).round() as i64;
            let y = ((0.5 - p.hz as f64 / 80_000.0) * (H - 1) as f64).round() as i64;
            let hue = p.chan as f32 / CHANNELS as f32;
            let rgb = hue_rgb(hue);
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let (xx, yy) = (x + dx, y + dy);
                    if (0..W as i64).contains(&xx) && (0..H as i64).contains(&yy) {
                        let i = (yy as usize * W + xx as usize) * 4;
                        px[i..i + 4].copy_from_slice(&[rgb[0], rgb[1], rgb[2], 255]);
                    }
                }
            }
        }
        ImageOut {
            key: "globalstar.doppler".into(),
            title: "Doppler track (last 60 s, +-40 kHz)".into(),
            width: W as u32,
            height: H as u32,
            rgba: px,
            partial: true,
        }
    }
}

pub(super) fn hue_rgb(h: f32) -> [u8; 3] {
    let h6 = (h.fract() * 6.0).clamp(0.0, 5.999);
    let f = h6.fract();
    let (r, g, b) = match h6 as u32 {
        0 => (1.0, f, 0.0),
        1 => (1.0 - f, 1.0, 0.0),
        2 => (0.0, 1.0, f),
        3 => (0.0, 1.0 - f, 1.0),
        4 => (f, 0.0, 1.0),
        _ => (1.0, 0.0, 1.0 - f),
    };
    let s = |v: f32| (60.0 + 195.0 * v) as u8;
    [s(r), s(g), s(b)]
}

impl Receiver for GlobalstarRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !self.ready || iq.is_empty() {
            return;
        }
        self.feed(iq);
        for e in std::mem::take(&mut self.pending) {
            out.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "Ch {} ({:.2} MHz): {:.2} s of activity, peak SNR {:.1} dB, Doppler {:+.1} -> {:+.1} kHz",
                        e.chan + 1,
                        channel_hz(e.chan) / 1e6,
                        e.duration_sec,
                        e.peak_snr_db,
                        e.doppler_start_hz / 1e3,
                        e.doppler_end_hz / 1e3
                    ),
                )
                .field("channel", e.chan + 1)
                .field("centre_mhz", format!("{:.2}", channel_hz(e.chan) / 1e6))
                .field("start_s", format!("{:.2}", e.start_sec))
                .field("duration_s", format!("{:.3}", e.duration_sec))
                .field("peak_snr_db", format!("{:.1}", e.peak_snr_db))
                .field("doppler_start_hz", format!("{:.0}", e.doppler_start_hz))
                .field("doppler_end_hz", format!("{:.0}", e.doppler_end_hz)),
            );
        }
        if self.publish_due {
            self.publish_due = false;
            out.tables.push(self.channels_table());
            out.images.push(self.track_image());
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.active_now > 0,
            level_db: self.level_db,
            snr_db: (self.active_now > 0).then_some(self.last_snr),
            text: if self.ready {
                self.summary()
            } else {
                format!("sample rate {:.0} Hz is below 3 MHz", self.fs)
            },
            decodes: self.events_done,
        }
    }

    fn reset(&mut self) {
        if self.ready {
            self.reset_state();
        }
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "local_floor_cap",
            "Cap a busy channel's first floor over its neighbours'",
            self.local_cap,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "local_floor_cap" => {
                rusty_air_sdr_core::ParamKind::Bool.check(value)?;
                self.local_cap = value == "true";
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        // the input is centred on center + offset; a frequency outside the band (a file) leaves the default dial
        let f = center + offset;
        let dial = if f.is_finite() && (1.55e9..=1.70e9).contains(&f) {
            f
        } else {
            0.0
        };
        if dial == self.dial_hz {
            return;
        }
        self.dial_hz = dial;
        if self.ready {
            self.plan();
            self.reset_state();
        }
    }
}
