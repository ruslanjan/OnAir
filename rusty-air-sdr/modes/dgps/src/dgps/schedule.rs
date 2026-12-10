// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for DgpsRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            self.block.push(clean(x));
            if self.block.len() == BLOCK {
                self.run_block(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let d = &self.demods[self.best];
        let locked = self
            .last_good_s
            .is_some_and(|t| self.seconds.saturating_sub(t) < 30);
        let text = match &self.station {
            Some((h, r)) if locked => format!(
                "station {}, type {}, {:.0} bit/s, carrier {:+.1} Hz, {} messages",
                h.station, h.msg_type, r, d.carrier_hz, self.decodes
            ),
            _ => format!("listening ({:.0} dBFS)", self.level_db),
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let sel = self.rate_sel;
        *self = DgpsRx::new();
        self.rate_sel = sel;
    }

    fn params(&self) -> Vec<Param> {
        let v = if self.rate_sel == 0 {
            "auto".to_string()
        } else {
            self.rate_sel.to_string()
        };
        vec![Param::choice(
            "bit_rate",
            "Bit rate",
            &v,
            &["auto", "200", "100", "50"],
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "bit_rate" {
            return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            )));
        }
        let p = &self.params()[0];
        p.kind.check(value)?;
        self.rate_sel = value.parse().unwrap_or(0);
        if !self.active(self.best) {
            self.best = (0..RATES.len()).find(|&i| self.active(i)).unwrap_or(0);
        }
        Ok(())
    }
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            bit_rate: 200.0,
            offset_hz: 0.0,
            rate_scale: 1.0,
            amp: 0.5,
            station: 425,
            inverted: false,
        }
    }
}

/// The messages the test signal sends, in turn: reference station (type 3),
/// corrections (types 9 and 1), health (5), almanac (7), text (16), null (6).
pub fn schedule(station: u16, k: u64) -> (Header, Vec<u32>) {
    let mut h = Header {
        station,
        seq: (k % 8) as u8,
        ..Header::default()
    };
    let words = match k % 7 {
        0 => {
            h.msg_type = 3;
            rtcm::body_type3(3_341_274.10, 1_577_964.94, 5_181_447.44)
        }
        1 | 2 => {
            h.msg_type = if k % 7 == 1 { 9 } else { 1 };
            let sats: Vec<SatCorr> = (0..if h.msg_type == 9 { 3 } else { 6 })
                .map(|i| SatCorr {
                    sat: (3 + 5 * i) as u8,
                    udre: (i % 4) as u8,
                    sf: false,
                    prc_raw: (i * 137 + (k as i32 % 50)) - 400,
                    rrc_raw: 7 - 3 * i,
                    iod: (40 + i) as u8,
                })
                .collect();
            rtcm::body_type1(&sats)
        }
        3 => {
            h.msg_type = 5;
            let s: Vec<SatHealth> = (0..4)
                .map(|i| SatHealth {
                    sat: 2 + 7 * i,
                    cn0: 15 + i,
                    health_enable: i == 1,
                    ..SatHealth::default()
                })
                .collect();
            rtcm::body_type5(&s)
        }
        4 => {
            h.msg_type = 7;
            rtcm::body_type7(&[
                Almanac {
                    latitude: 52.0,
                    longitude: 4.0 + 7.0 / 60.0,
                    range_km: 120,
                    frequency_khz: 287.5,
                    station: 425,
                    bit_rate: 200,
                    ..Almanac::default()
                },
                Almanac {
                    latitude: 56.3,
                    longitude: 12.45,
                    range_km: 150,
                    frequency_khz: 293.5,
                    health: 1,
                    station: 466,
                    bit_rate: 100,
                    sync_type: 1,
                    ..Almanac::default()
                },
            ])
        }
        5 => {
            h.msg_type = 16;
            rtcm::body_type16("ONAIR TEST BEACON")
        }
        _ => {
            h.msg_type = 6;
            Vec::new()
        }
    };
    h.length = words.len() as u8;
    (h, words)
}

impl Default for DgpsGen {
    fn default() -> Self {
        Self::new(GenOptions::default())
    }
}

impl DgpsGen {
    pub fn new(o: GenOptions) -> Self {
        DgpsGen {
            o,
            bits: VecDeque::new(),
            prev: (0, 0),
            msg_k: 0,
            bit_k: 0,
            left: 0,
            bit: 0,
            phase: 0.0,
            zcount_bits: 0,
        }
    }

    pub(super) fn next_bit(&mut self) -> u8 {
        if self.bits.is_empty() {
            let (mut h, w) = schedule(self.o.station, self.msg_k);
            h.zcount = ((self.zcount_bits as f64 / self.o.bit_rate / 0.6) as u64 % 6000) as u16;
            let b = rtcm::encode_message(&h, &w, u8::from(self.o.inverted), &mut self.prev);
            self.zcount_bits += b.len() as u64;
            self.bits.extend(b);
            self.msg_k += 1;
        }
        self.bits.pop_front().unwrap_or(0)
    }
}

impl Generator for DgpsGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let sps = FS / (self.o.bit_rate * self.o.rate_scale);
        let dev = self.o.bit_rate / 4.0;
        let amp = f64::from(self.o.amp);
        for o in out.iter_mut() {
            while self.left == 0 {
                self.bit = self.next_bit();
                let k = self.bit_k as f64;
                self.left = ((k + 1.0) * sps).round() as u64 - (k * sps).round() as u64;
                self.bit_k += 1;
            }
            self.left -= 1;
            *o = Complex32::new(
                (amp * self.phase.cos()) as f32,
                (amp * self.phase.sin()) as f32,
            );
            let f = self.o.offset_hz + if self.bit != 0 { dev } else { -dev };
            self.phase = (self.phase + 2.0 * PI * f / FS).rem_euclid(2.0 * PI);
        }
    }
}
