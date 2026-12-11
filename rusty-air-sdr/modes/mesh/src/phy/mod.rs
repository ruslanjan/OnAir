// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LoRa physical layer: coding chain, modulator, channelizer and demodulator.

pub mod code;
pub mod demod;
pub mod tx;

pub use code::{FrameDecoder, Header, Params, air_seconds, auto_ldro, encode};
pub use demod::{ChanBuf, Channelizer, Demod, DemodStats, RxFrame};
pub use tx::TxFrame;

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_core::Complex32;

    fn run(p: &Params, fs: f64, payload: &[u8], cfo: f64, ppm: f64) -> Vec<RxFrame> {
        let data = encode(p, payload);
        let f = TxFrame {
            p: p.clone(),
            data,
            start_sec: 0.01,
            freq_hz: cfo,
            sro_ppm: ppm,
            amp: 0.5,
            phase0: 0.1,
        };
        let n = ((f.end_sec() + 0.05) * fs) as usize;
        let mut x = vec![Complex32::default(); n];
        f.render(&mut x, 0.0, fs);
        let mut b = ChanBuf::default();
        let mut d = Demod::new(p.clone(), fs);
        let mut out = Vec::new();
        for c in x.chunks(4096) {
            b.append(c);
            d.process(&b, &mut out);
            b.trim(d.oldest_needed());
        }
        out
    }

    #[test]
    fn demod_clean_frames() {
        for (sf, cr, bw) in [
            (7, 5, 125e3),
            (8, 8, 62.5e3),
            (11, 5, 250e3),
            (12, 5, 125e3),
            (9, 7, 250e3),
        ] {
            let p = Params {
                sf,
                cr,
                bw_hz: bw,
                ldro: auto_ldro(sf, bw),
                preamble: 8,
                sync_word: 0x12,
                ..Params::default()
            };
            let pl: Vec<u8> = (0..40u8).map(|i| i ^ 0x5a).collect();
            let fr = run(&p, 2.0 * bw, &pl, 1234.0, 0.0);
            assert_eq!(fr.len(), 1, "sf {sf}");
            assert!(fr[0].crc_ok, "sf {sf}");
            assert_eq!(fr[0].payload, pl);
            let fr = run(&p, 2.0 * bw, &pl, -3000.0, 20.0);
            assert!(fr.len() == 1 && fr[0].crc_ok, "sf {sf} ppm");
        }
    }

    #[test]
    fn demod_implicit_header_frames() {
        // ExpressLRS 900 MHz rates: 500 kHz, implicit header, no CRC, 8 / 13 byte payloads
        for (sf, cr, len) in [(6, 7, 8), (6, 8, 13), (7, 7, 8), (9, 7, 8)] {
            let p = Params {
                sf,
                cr,
                bw_hz: 500e3,
                preamble: 8,
                sync_word: 0x12,
                crc: false,
                implicit_len: Some(len),
                ..Params::default()
            };
            let pl: Vec<u8> = (0..len as u8).map(|i| i.wrapping_mul(53) ^ 0x3c).collect();
            for (cfo, ppm) in [(2500.0, 0.0), (-6000.0, 10.0)] {
                let fr = run(&p, 1e6, &pl, cfo, ppm);
                assert_eq!(fr.len(), 1, "sf {sf} cfo {cfo}");
                assert_eq!(fr[0].payload, pl, "sf {sf} cfo {cfo}");
            }
        }
    }
}
