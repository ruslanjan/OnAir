// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl MfsGen {
    pub fn new() -> Self {
        MfsGen {
            n: 0,
            control: ControlTables {
                network_name: Some("RustyAirSDR CMMB".into()),
                network_id: Some(0x123),
                frequency_hz: Some(530_000_000),
                multiplex: vec![CmctEntry {
                    mf_id: 1,
                    rs: 1,
                    interleave: 1,
                    ldpc: 0,
                    modulation: 1,
                    scrambler: 0,
                    slots: (0..40).collect(),
                    service_ids: vec![0x0601],
                }],
                services: vec![0x0601],
            },
        }
    }

    /// The video subframe of frame number `k`.
    pub fn video_subframe(k: u64) -> Vec<u8> {
        let start = (k * 22500 / 25) as u32; // 25 units a second
        let mut units = Vec::new();
        for u in 0..2u64 {
            let nal = vec![0x09, 0xF0]; // access unit delimiter
            let mut fill = vec![0x0C]; // filler data with a counter
            fill.extend_from_slice(&(k * 2 + u).to_be_bytes());
            fill.extend(std::iter::repeat_n(0xFF, 40));
            fill.push(0x80);
            let mut b = mux_block(0, &nal);
            b.extend(mux_block(0, &fill));
            units.push(b);
        }
        // the video section
        let mut w = BitW::default();
        w.put((2 + 3 * units.len()) as u32, 12);
        w.put(0, 4);
        for u in &units {
            w.put(u.len() as u32, 16);
            w.put(0, 8);
        }
        let mut sec = w.v;
        let c = crc32(&sec);
        sec.extend_from_slice(&c.to_be_bytes());
        for u in &units {
            sec.extend_from_slice(u);
        }
        // the subframe header: start time, video section, extension with the algorithm (H.264 = 1)
        let mut w = BitW::default();
        w.put(0, 8);
        w.put(0x80 | 0x40 | 0x08, 8);
        w.put(start, 32);
        w.put(sec.len() as u32, 21);
        w.put(1, 3);
        w.put(1, 3);
        w.put(0, 5);
        let mut h = w.v;
        h[0] = h.len() as u8;
        let c = crc32(&h);
        h.extend_from_slice(&c.to_be_bytes());
        h.extend_from_slice(&sec);
        h
    }

    /// The next multiplex frame.
    pub fn next_frame(&mut self) -> Vec<u8> {
        let k = self.n;
        self.n += 1;
        if k.is_multiple_of(2) {
            build_mf(0, [0; 6], &self.control.build())
        } else {
            build_mf(1, [0; 6], &[Self::video_subframe(k / 2)])
        }
    }
}
