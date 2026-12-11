// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A synthetic audio and video source for tests and the test transmitter.

use super::*;

/// Video units (30 per second, a key unit 5 x larger every 30) and 20 ms audio units, as packets. Bytes are a function of (stream, unit).
pub struct SyntheticAv {
    video_bps: f64,
    audio_bps: f64,
    max_payload: usize,
    v_unit: u32,
    a_unit: u32,
    pub v_t: f64,
    pub a_t: f64,
    v_seq: u16,
    a_seq: u16,
    q: VecDeque<AvPacket>,
}

impl SyntheticAv {
    pub fn new(video_bps: f64, audio_bps: f64, max_payload: usize) -> Self {
        SyntheticAv {
            video_bps,
            audio_bps,
            max_payload,
            v_unit: 0,
            a_unit: 0,
            v_t: 0.0,
            a_t: 0.0,
            v_seq: 0,
            a_seq: 0,
            q: VecDeque::new(),
        }
    }
    pub fn unit_bytes(stream: u8, unit: u32, n: usize) -> Vec<u8> {
        let mut g = XorShift64::raw(
            (u64::from(stream) << 40)
                ^ u64::from(unit).wrapping_mul(0x9E37_79B9_7F4A_7C15)
                ^ 0x123_4567,
        );
        (0..n).map(|_| (g.next() >> 24) as u8).collect()
    }
    pub fn time(&self) -> f64 {
        self.v_t.max(self.a_t)
    }
    pub fn next_packet(&mut self) -> AvPacket {
        if self.q.is_empty() {
            const FPS: f64 = 30.0;
            const KEY: u32 = 30;
            if self.v_t <= self.a_t {
                let key = self.v_unit.is_multiple_of(KEY);
                let base = self.video_bps / 8.0 / FPS * f64::from(KEY) / (f64::from(KEY) + 4.0);
                let n = if key { 5.0 * base } else { base } as usize;
                let u = Self::unit_bytes(0, self.v_unit, n);
                self.q.extend(fragment_unit(
                    TYPE_VIDEO,
                    0,
                    &mut self.v_seq,
                    (self.v_t * 1000.0) as u32,
                    key,
                    &u,
                    self.max_payload,
                ));
                self.v_unit += 1;
                self.v_t += 1.0 / FPS;
            } else {
                let u = Self::unit_bytes(1, self.a_unit, (self.audio_bps / 8.0 * 0.02) as usize);
                self.q.extend(fragment_unit(
                    TYPE_AUDIO,
                    0,
                    &mut self.a_seq,
                    (self.a_t * 1000.0) as u32,
                    true,
                    &u,
                    self.max_payload,
                ));
                self.a_unit += 1;
                self.a_t += 0.02;
            }
        }
        self.q.pop_front().unwrap_or_default()
    }
}
