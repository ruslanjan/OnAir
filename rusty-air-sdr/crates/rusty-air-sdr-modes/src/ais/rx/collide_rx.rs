// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The burst decoding of the receiver with the collision search (port of `decodeBurst`, `refreshHints`, `designChannels`,
//! `setSatelliteMode` and `setCollisionCancel` of core/src/ais/ais_rx.cpp), and the settings.

use super::super::collide::{CollideConfig, CollideResult, Found, decode_collided};
use super::*;
use rusty_air_sdr_core::Param;

/// In coast mode a frame found only by the extra tries (a part, a frequency candidate, a cancellation) must stand clearly above
/// the noise, or a few more tries on a noise burst let a chance FCS match through. The C++ limit is 6 dB against the noise in
/// 48 kHz; the noise floor here is the noise in the channel filter, about 3.4 dB higher.
const LAYER_MIN_SNR_DB: f32 = 9.5;

/// The channel filter at 48 kHz: pass 7.5 kHz, stop 15 kHz; the satellite mode widens it for the Doppler shift (12 / 18 kHz).
pub(super) fn chan_taps(sat: bool) -> Vec<f32> {
    let (pass, stop) = if sat {
        (12_000.0, 18_000.0)
    } else {
        (7_500.0, 15_000.0)
    };
    lowpass_taps(
        ((pass + stop) / 2.0 / WORK_RATE) as f32,
        ((stop - pass) / WORK_RATE) as f32,
    )
}

/// 96 -> 48 kHz: pass the channel (wider in satellite mode), reject the other channel 50 kHz away.
pub(super) fn dec_taps(sat: bool) -> Vec<f32> {
    if sat {
        lowpass_taps((25_750.0 / IN_RATE) as f32, (24_500.0 / IN_RATE) as f32)
    } else {
        lowpass_taps((20_000.0 / IN_RATE) as f32, (20_000.0 / IN_RATE) as f32)
    }
}

impl AisReceiver {
    /// Satellite mode on or off: new channel filters (the channel state starts again) and no frequency candidates.
    pub fn set_satellite(&mut self, on: bool) {
        if self.satellite == on {
            return;
        }
        self.satellite = on;
        let (d, h) = (dec_taps(on), chan_taps(on));
        self.ch = [
            Chan::new('A', CHAN_HZ, &d, &h),
            Chan::new('B', -CHAN_HZ, &d, &h),
        ];
        self.chan_taps = h;
        for t in &mut self.dop {
            t.clear();
        }
    }

    /// Decodes one burst of channel `c`.
    pub(super) fn handle_burst(&mut self, c: usize, p: Pending, out: &mut RxOutput) {
        let Some((seg, c0, c1, snr)) = self.ch[c].cut(p) else {
            return;
        };
        let t = self.ch[c].total as f64 / WORK_RATE;
        let r = if self.satellite {
            let hints = self.dop[c].hints(t);
            decode_collided(
                &seg,
                c0,
                c1,
                &self.narrow,
                &self.chan_taps,
                &hints,
                &CollideConfig::SATELLITE,
            )
        } else if self.collision_cancel {
            decode_collided(
                &seg,
                c0,
                c1,
                &self.narrow,
                &self.chan_taps,
                &[],
                &CollideConfig::COAST,
            )
        } else {
            let r = phy::decode_burst(&seg, c0, c1, &self.narrow);
            let frames = r
                .frames
                .into_iter()
                .map(|payload| Found {
                    payload,
                    cfo_hz: r.cfo_hz,
                    power: 0.0,
                    layer: 0,
                })
                .collect();
            CollideResult { frames, bad: r.bad }
        };
        let letter = self.ch[c].letter;
        let nf = self.ch[c].nf_known.then_some(self.ch[c].nf);
        for f in &r.frames {
            // a burst that was fitted: its own power
            let s = match nf {
                Some(nf) if f.power > 0.0 && nf > 0.0 => {
                    Some((10.0 * (f.power / nf).log10()) as f32)
                }
                _ => snr,
            };
            if !self.satellite && f.layer >= 1 && s.is_none_or(|s| s < LAYER_MIN_SNR_DB) {
                continue;
            }
            if self.on_frame(letter, &f.payload, s, f.cfo_hz, out) {
                self.ch[c].good += 1;
                self.last_good = Some(self.ch[c].total);
                if f.layer > 0 {
                    self.recovered += 1;
                }
                if self.satellite {
                    self.dop[c].add(t, f.cfo_hz);
                }
            }
        }
    }

    pub(super) fn param_list(&self) -> Vec<Param> {
        vec![
            Param::bool(
                "collision_cancel",
                "Separate bursts on top of each other (successive cancellation)",
                self.collision_cancel,
            ),
            Param::bool(
                "satellite",
                "Satellite mode (Doppler search +-4.5 kHz, wider channel filters)",
                self.satellite,
            ),
        ]
    }

    pub(super) fn set_param_impl(&mut self, key: &str, value: &str) -> rusty_air_sdr_core::Result<()> {
        let on = match value {
            "true" | "1" | "on" => true,
            "false" | "0" | "off" => false,
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "\"{value}\" is not on or off"
                )));
            }
        };
        match key {
            "collision_cancel" => self.collision_cancel = on,
            "satellite" => self.set_satellite(on),
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }
}
