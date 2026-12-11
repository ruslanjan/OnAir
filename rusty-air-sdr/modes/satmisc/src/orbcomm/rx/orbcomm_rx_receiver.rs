// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A spectrum of the input (Hann, about 60 Hz bins, averaged, smoothed over 5 kHz) finds the downlinks: peaks 4 dB over
// the median floor, narrower than 15 kHz (the APT weather satellites nearby are wider), inside 137.15 - 137.85 MHz when
// the tuned frequency is known. Each downlink gets a decoder: mixed to 0 Hz, filtered and decimated in two steps to
// about 50 kHz, the carrier from the square of the signal (SDPSK is a BPSK at +-1200 Hz: the square holds two lines
// 4800 Hz apart), then a fine mixer steered by a frequency locked loop on the differential phase, AGC, the RRC matched
// filter, a symbol clock with interpolation, differential detection, the sync word search in both polarities, 12-byte
// packets with their Fletcher checksum, 600-byte frames. A decoder without frames for some seconds lets its downlink go.

use super::*;

impl Receiver for OrbcommRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let pub_n = (PUB_SEC * self.r) as u64;
        let mut p = 0.0f64;
        for &x in iq {
            let x = clean(x);
            p += f64::from(x.norm_sqr());
            self.feed_one(x);
            if self.n_in.is_multiple_of(HOUSE) {
                self.dedupe();
            }
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + pub_n;
                self.publish(out);
            }
        }
        if !iq.is_empty() {
            self.level = 0.9 * self.level + 0.1 * p / iq.len() as f64;
        }
        self.flush(out);
    }

    fn status(&self) -> RxStatus {
        let ch = self.channels();
        let locked: Vec<&OrbcommChannel> =
            ch.iter().filter(|c| c.state == DecState::Locked).collect();
        let text = if locked.is_empty() {
            if ch.iter().any(|c| c.state != DecState::Free) {
                "downlink found, looking for frames".to_owned()
            } else {
                "searching 137.2 - 137.8 MHz for downlinks".to_owned()
            }
        } else {
            let s: Vec<String> = locked
                .iter()
                .map(|c| {
                    format!(
                        "sat {} {:.4} MHz {:+.0} Hz",
                        c.sat,
                        c.freq_hz / 1e6,
                        c.doppler_hz
                    )
                })
                .collect();
            format!("{}; {} messages", s.join(", "), self.messages)
        };
        RxStatus {
            locked: !locked.is_empty(),
            level_db: db(self.level) as f32,
            snr_db: ch
                .iter()
                .filter(|c| c.state >= DecState::Tracking)
                .map(|c| c.snr_db)
                .reduce(f32::max),
            text,
            decodes: self.blocks_ok,
        }
    }

    fn reset(&mut self) {
        let (c, m) = (self.center, self.max_ch);
        *self = OrbcommRx::new(self.r);
        self.center = c;
        self.max_ch = m;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::int(
            "max_channels",
            "Downlinks at once",
            self.max_ch as i64,
            1,
            CHANNELS as i64,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> rusty_air_sdr_core::Result<()> {
        match key {
            "max_channels" => match value.trim().parse::<usize>() {
                Ok(n @ 1..=CHANNELS) => {
                    self.max_ch = n;
                    Ok(())
                }
                _ => Err(rusty_air_sdr_core::Error::Format(format!(
                    "max_channels: \"{value}\" is not 1 or 2"
                ))),
            },
            _ => Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        self.center = if c.is_finite() && center > 0.0 {
            c
        } else {
            0.0
        };
    }
}
