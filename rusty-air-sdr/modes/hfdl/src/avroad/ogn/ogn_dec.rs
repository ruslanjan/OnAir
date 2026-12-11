// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The OGN tracker radio protocol (the FLARM air format with its own sync word and an LDPC code): 868.2 and 868.4 MHz,
// 100 kchip/s Manchester 2-FSK, sync 0x0AF3656C (chips AA66 55A5 9699 965A), a 26 byte packet: 20 bytes of data (the
// position words scrambled with TEA) and 6 bytes of (208,160) LDPC parity. Packet layout and value coding follow OGN-Tracker
// (Pawel Jalocha) as carried in SoftRF (ogn.h), GPL-3.0; the LDPC tables are copied (`ogn_ldpc`). Receive only.

use super::*;

impl Dec for Ogn {
    fn feed(&mut self, x: &[Complex32], s: &mut Sink) {
        for i in 0..2 {
            if self.ch[i].on {
                self.process(i, x, s);
            }
        }
    }
    fn reset(&mut self) {
        self.ch = [Chan::new(self.fs), Chan::new(self.fs)];
        self.place();
    }
    fn set_freq(&mut self, hz: f64) {
        if hz > 0.0 {
            self.freq = hz;
            self.place();
        }
    }
    fn fill(&self, t: &mut Facts) {
        t.headline = if self.packets > 0 {
            format!("{} trackers, {} packets", self.seen.len(), self.packets)
        } else {
            "listening on 868.2 and 868.4 MHz".into()
        };
        let on = |b: bool| if b { "on" } else { "off" };
        t.fact(
            "channels",
            format!(
                "868.2 MHz {}, 868.4 MHz {}",
                on(self.ch[0].on),
                on(self.ch[1].on)
            ),
        );
        t.fact("repaired", self.repaired.to_string());
        t.fact("encrypted positions", format!("{} counted", self.encrypted));
    }
    fn tables(&self, out: &mut Vec<TableOut>) {
        out.push(TableOut {
            key: "trackers".into(),
            title: "Trackers".into(),
            columns: vec!["address".into(), "packets".into(), "last".into()],
            rows: self
                .seen
                .iter()
                .map(|(k, v)| {
                    vec![
                        format!("{:06X}", k & 0xFFFFFF),
                        v.0.to_string(),
                        v.1.clone(),
                    ]
                })
                .collect(),
        });
    }
}

// ---------------------------------------------------------------- test signal

/// A position packet, whitened and with its parity.
pub fn ogn_packet(addr: u32, acft: u32, lat: f64, lon: f64, alt_m: u32) -> [u8; 26] {
    let mut p = [0u8; 26];
    let mut h = addr | (3 << 24);
    if (h & 0x0FFFFFFF).count_ones() & 1 != 0 {
        h ^= 0x08000000;
    }
    let la = ((lat * 600000.0).round() as i32) >> 3;
    let lo = ((lon * 600000.0).round() as i32) >> 4;
    let w = [
        h,
        (la as u32 & 0xFFFFFF) | (12 << 24),
        lo as u32 & 0xFFFFFF,
        alt_m | (123 << 14),
        512 | (acft << 20),
    ];
    for (i, v) in w.iter().enumerate() {
        wr32(&mut p[4 * i..], *v);
    }
    ogn_whiten(&mut p);
    ogn_parity(&mut p);
    p
}

/// Manchester chips of a packet (bit 1 is chips 01).
pub fn ogn_chips(p: &[u8; 26], preamble: usize) -> Vec<u8> {
    let mut c = Vec::new();
    let mut man = |b: u8| {
        c.push(b ^ 1);
        c.push(b);
    };
    for i in 0..preamble {
        man((i & 1) as u8);
    }
    let s = 0x0AF3656Cu32;
    for i in (0..32).rev() {
        man(((s >> i) & 1) as u8);
    }
    for v in p {
        for i in (0..8).rev() {
            man((v >> i) & 1);
        }
    }
    c
}

/// Two-level FM chips at `chip_rate`, +-dev.
pub fn append_fsk(
    out: &mut Vec<Complex32>,
    chips: &[u8],
    chip_rate: f64,
    fs: f64,
    dev: f64,
    ph: &mut f64,
    ppm: f64,
) {
    let spc = fs / chip_rate * (1.0 + ppm * 1e-6);
    let mut acc = 0.0;
    let mut i = 0;
    while i < chips.len() {
        *ph += 2.0 * PI * if chips[i] != 0 { dev } else { -dev } / fs;
        out.push(Complex32::new(ph.cos() as f32, ph.sin() as f32));
        acc += 1.0;
        if acc >= spc {
            acc -= spc;
            i += 1;
        }
    }
}

/// Packets one after the other, moved to `chan_hz`.
pub fn ogn_scene(fs: f64, chan_hz: f64, pk: &[[u8; 26]], ppm: f64, gap: f64) -> Vec<Complex32> {
    let mut x = vec![Complex32::default(); (fs * 0.01) as usize];
    let mut ph = 0.0;
    for p in pk {
        append_fsk(&mut x, &ogn_chips(p, 8), 100e3, fs, 50e3, &mut ph, ppm);
        x.resize(x.len() + (fs * gap) as usize, Complex32::default());
    }
    let mut p0 = 0.0;
    crate::util::mix(&mut x, chan_hz, fs, &mut p0);
    x
}
