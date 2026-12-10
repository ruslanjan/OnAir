// SPDX-License-Identifier: GPL-3.0-or-later
//! AMSS decoder test (port of `tests/amss/test_amss.cpp`): an AM carrier,
//! phase modulated by the AMSS waveform, carries a service identifier and a
//! label. At 30 dB SNR the decoder gives both; on a plain carrier, nothing.

use super::code::*;
use super::*;

const RATE: f64 = 12_000.0;
const SERVICE: u32 = 0x5A3C1E;
const LABEL: &str = "RustyAirSDR AMSS";

/// splitmix64 with Box-Muller.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn gauss(&mut self) -> f64 {
        let u = ((self.next() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
        let v = ((self.next() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
        (-2.0 * u.ln()).sqrt() * (2.0 * PI * v).cos()
    }
}

/// One entity of type 1 (the label), padded to 4 segments, with the CRC.
fn entity_group(label: &str) -> Vec<u8> {
    let mut d = vec![(label.len() as u8) << 1, 1 << 4];
    d.extend_from_slice(label.as_bytes());
    d.resize(14, 0);
    let crc = crc16_sdc(&d) ^ 0xFFFF;
    d.extend_from_slice(&crc.to_be_bytes());
    d
}

/// Lead-in (lets the carrier lock), then 12 groups of block 1 and block 2.
fn data_bits() -> Vec<bool> {
    let mut rng = Rng(1234);
    let mut bits: Vec<bool> = (0..120).map(|_| rng.next() & 1 == 1).collect();
    let ent = entity_group(LABEL);
    let mut push = |block: u64| bits.extend((0..47).rev().map(|i| (block >> i) & 1 == 1));
    for g in 0..12usize {
        let p1 = (3u64 << 28) | (1 << 24) | u64::from(SERVICE);
        push(block_encode(p1, OFFSET_BLOCK1));
        let addr = g % 4;
        let seg = u32::from_be_bytes(ent[4 * addr..4 * addr + 4].try_into().unwrap());
        push(block_encode(
            ((addr as u64) << 32) | u64::from(seg),
            OFFSET_BLOCK2,
        ));
    }
    bits
}

/// exp(j theta(t)) with the AMSS phase waveform (peak 20 degrees), in noise.
fn carrier(bits: &[bool], phase_mod: bool, snr_db: f64, invert: bool) -> Vec<Complex32> {
    let n = (bits.len() as f64 * TB * RATE) as usize + 4 * 256;
    let mut theta = vec![0.0f64; n];
    if phase_mod {
        for (i, th) in theta.iter_mut().enumerate() {
            let t = i as f64 / RATE;
            let k0 = (t / TB).floor() as i64;
            for k in (k0 - 6).max(0)..=(k0 + 6).min(bits.len() as i64 - 1) {
                let s = if bits[k as usize] { 1.0 } else { -1.0 };
                let tk = t - k as f64 * TB;
                *th += s * (shaping_impulse(tk) - shaping_impulse(tk - TB / 2.0));
            }
        }
        let peak = theta.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let scale = 20f64.to_radians() / peak * if invert { -1.0 } else { 1.0 };
        theta.iter_mut().for_each(|v| *v *= scale);
    }
    let mut rng = Rng(777);
    let sigma = (0.5 * 10f64.powf(-snr_db / 10.0)).sqrt();
    theta
        .iter()
        .map(|&th| {
            Complex32::new(
                (th.cos() + sigma * rng.gauss()) as f32,
                (th.sin() + sigma * rng.gauss()) as f32,
            )
        })
        .collect()
}

fn decode(x: &[Complex32], rate: f64) -> AmssStatus {
    let mut dec = AmssDecoder::new(rate);
    for c in x.chunks(1000) {
        dec.feed(c);
    }
    dec.status().clone()
}

#[test]
fn block_code() {
    let b = block_encode(0x1_2345_6789, OFFSET_BLOCK1);
    assert!(block_valid(b, OFFSET_BLOCK1) && !block_valid(b, OFFSET_BLOCK2));
    for i in 0..47 {
        assert_eq!(
            block_correct(b ^ (1 << i), OFFSET_BLOCK1),
            Some(b),
            "bit {i}"
        );
    }
    assert_eq!(
        parse_entity_group(&entity_group(LABEL)).as_deref(),
        Some(LABEL)
    );
    let mut bad = entity_group(LABEL);
    bad[3] ^= 1;
    assert_eq!(parse_entity_group(&bad), None);
    assert_eq!(parse_entity_group(&[1, 2]), None);
}

#[test]
fn service_and_label_at_30_db() {
    let bits = data_bits();
    for invert in [false, true] {
        let st = decode(&carrier(&bits, true, 30.0, invert), RATE);
        assert!(st.locked, "invert {invert}");
        assert_eq!(st.service_id, SERVICE);
        assert_eq!(st.label, LABEL);
        assert_eq!((st.segments_of, st.language), (4, 1));
        assert!(st.groups_ok >= 1);
    }
}

#[test]
fn plain_carrier_and_bad_input_give_nothing() {
    let bits = data_bits();
    let st = decode(&carrier(&bits, false, 30.0, false), RATE);
    assert_eq!(st, AmssStatus::default());
    // a rate that is not a multiple of 12 kHz: idle
    let x = carrier(&bits, true, 30.0, false);
    assert_eq!(decode(&x, 44_100.0), AmssStatus::default());
    // NaN and infinite samples do no harm
    let mut dec = AmssDecoder::new(48_000.0);
    dec.feed(&vec![Complex32::new(f32::NAN, f32::INFINITY); 50_000]);
    assert!(!dec.status().locked);
}

/// The AM receiver reports the AMSS station once (48 kHz input, AM audio on the carrier).
#[test]
fn am_receiver_reports_the_station() {
    use rusty_air_sdr_core::{Receiver, RxOutput};
    let x12 = carrier(&data_bits(), true, 30.0, false);
    // to 48 kHz (each sample four times), with a 1 kHz tone at 30 % modulation
    let x: Vec<Complex32> = (0..4 * x12.len())
        .map(|i| x12[i / 4] * (1.0 + 0.3 * (2.0 * PI * 1000.0 * i as f64 / 48_000.0).sin() as f32))
        .collect();
    let mut rx = crate::analog::AmReceiver::new();
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    for c in x.chunks(4096) {
        out.clear();
        rx.process(c, &mut out);
        decodes.append(&mut out.decodes);
    }
    let last = decodes.last().expect("an AMSS decode");
    assert_eq!(last.summary, "AMSS \"RustyAirSDR AMSS\" service 5A3C1E");
    assert!(decodes.len() <= 2, "{}", decodes.len());
    let st = rx.status();
    assert!(
        st.text.contains("AMSS 5A3C1E \"RustyAirSDR AMSS\""),
        "{}",
        st.text
    );
    assert_eq!(st.decodes, decodes.len() as u64);
}
