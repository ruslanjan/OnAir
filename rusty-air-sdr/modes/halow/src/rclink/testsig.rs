// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signals of the radio-control and mesh links: the bursts of tests/rclink (rc_test_gen.h, test_rclink_rx.cpp,
//! test_rclink_39.cpp) in a scene that repeats, with noise. Only for tests and the demo source: nothing here transmits.

use super::dsm::*;
use super::fsk::{add_gfsk, bits_of_bytes};
use super::proto::*;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mode_mesh::phy::{Params, TxFrame, auto_ldro, encode};

/// The capture centre of the DSM scene: rf channel n sits at (n - 40) MHz.
pub const DSM_CENTRE: f64 = 2440e6;

#[derive(Clone, Copy, Debug)]
pub struct GenCfg {
    pub proto: u32,
    pub rate: f64,
    /// Complex noise, standard deviation per component (bursts have amplitude 0.4, the LoRa frame 0.3).
    pub sigma: f64,
    /// Added to every carrier.
    pub cfo_hz: f64,
    pub seed: u64,
}

impl GenCfg {
    pub fn new(proto: u32, rate: f64) -> Self {
        GenCfg {
            proto,
            rate,
            sigma: 0.01,
            cfo_hz: 0.0,
            seed: 7,
        }
    }
}

/// The SiK test frame: MAVLink v1 GLOBAL_POSITION_INT at 54.6872 N, 25.2797 E, 180 m.
pub fn mav_position() -> Vec<u8> {
    let mut pos = vec![0u8; 28];
    pos[4..8].copy_from_slice(&546_872_000i32.to_le_bytes());
    pos[8..12].copy_from_slice(&252_797_000i32.to_le_bytes());
    pos[12..16].copy_from_slice(&180_000i32.to_le_bytes());
    mavlink_frame(1, 33, 1, 1, 1, &pos)
}

/// Preamble + sync + body + two trailing bytes, as the C++ tests send.
pub fn air(head: &[u8], body: &[u8]) -> Vec<u8> {
    let mut v = head.to_vec();
    v.extend_from_slice(body);
    v.extend_from_slice(&[0x55, 0x55]);
    v
}

pub const SIK_PRE: [u8; 10] = [0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x2D, 0xD4];
pub const CC_PRE: [u8; 6] = [0xAA, 0xAA, 0xAA, 0xAA, 0xD3, 0x91];
pub const FLY_PRE: [u8; 6] = [0xAA, 0xAA, 0x54, 0x75, 0xC5, 0x2A];

/// The Reticulum test announce in an RNode frame (header byte 0x10).
pub fn reticulum_frame() -> Vec<u8> {
    let mut seed = [0u8; 32];
    let mut x = [0u8; 32];
    for i in 0..32 {
        seed[i] = (i * 5 + 2) as u8;
        x[i] = (150 + i) as u8;
    }
    let rnd: [u8; 10] = core::array::from_fn(|i| (i * 7) as u8);
    let mut lp = vec![0x10];
    lp.extend(reticulum_announce(
        &seed,
        &x,
        "nomadnetwork.node",
        &rnd,
        &[],
        1,
    ));
    lp
}

pub fn reticulum_params(sf: u32, bw: f64) -> Params {
    Params {
        sf,
        bw_hz: bw,
        cr: 5,
        preamble: 18,
        sync_word: 0x12,
        more_sync: Vec::new(),
        ldro: auto_ldro(sf, bw),
        crc: true,
        implicit_len: None,
    }
}

/// Adds a LoRa frame (test signals).
pub fn add_lora(
    x: &mut [Complex32],
    fs: f64,
    p: &Params,
    payload: &[u8],
    start_sec: f64,
    offset_hz: f64,
    amp: f32,
) {
    let f = TxFrame {
        p: p.clone(),
        data: encode(p, payload),
        start_sec,
        freq_hz: offset_hz,
        sro_ppm: 0.0,
        amp,
        phase0: 0.0,
    };
    f.render(x, 0.0, fs);
}

/// The binding phrase of the ExpressLRS test link.
pub const ELRS_TEST_PHRASE: &str = "onair test link";
/// The RC channels of the ExpressLRS test frames.
pub const ELRS_TEST_CHANNELS: [u16; 4] = [172, 992, 811, 500];

/// Adds an ExpressLRS frame at `off` Hz; `inverted`: sent with inverted IQ (the conjugate waveform).
pub fn add_elrs(
    x: &mut [Complex32],
    fs: f64,
    rate: usize,
    frame: &[u8],
    start_sec: f64,
    off: f64,
    inverted: bool,
) {
    let (sf, cr, pre, len) = super::rx::ELRS_RATES[rate];
    let p = super::rx::elrs_params(sf, cr, pre, len);
    if !inverted {
        add_lora(x, fs, &p, frame, start_sec, off, 0.3);
        return;
    }
    let mut t = vec![Complex32::default(); x.len()];
    add_lora(&mut t, fs, &p, frame, start_sec, -off, 0.3);
    for (o, v) in x.iter_mut().zip(&t) {
        *o += v.conj();
    }
}

/// The ExpressLRS scene on the EU868 hop plan (capture centred on the plan): a SYNC frame of the test link, then its RC and
/// data frames on other hop channels, one of them with inverted IQ, at SF6 / SF7 / SF9 and in the 13 byte format.
pub fn elrs_scene(fs: f64, cfo: f64) -> Vec<Complex32> {
    let d = super::rx::ELRS_DOMAINS[super::rx::ELRS_DEFAULT_DOMAIN];
    let offs = super::rx::elrs_channel_offsets(&d, 0.5 * (d.start_hz + d.stop_hz), fs);
    let uid = elrs_uid_from_phrase(ELRS_TEST_PHRASE);
    let (u4, u5) = (uid[4], uid[5]);
    let mut x = vec![Complex32::default(); (0.085 * fs) as usize];
    let at = |i: usize| offs[i.min(offs.len() - 1)] + cfo;
    // SYNC: hop 4, nonce 17, rate index 2
    let sync = elrs_build(8, 2, &[4, 17, 2, 0, u4, u5], u4, u5, 0); // a SYNC CRC has no nonce
    add_elrs(&mut x, fs, 0, &sync, 0.002, at(4), false);
    let rc = elrs_pack_channels(ELRS_TEST_CHANNELS);
    let mut body = rc.to_vec();
    body.push(0x80); // armed
    add_elrs(
        &mut x,
        fs,
        0,
        &elrs_build(8, 0, &body, u4, u5, 18),
        0.012,
        at(8),
        true,
    );
    add_elrs(
        &mut x,
        fs,
        1,
        &elrs_build(8, 1, &[1, 2, 3, 4, 5, 6], u4, u5, 19),
        0.022,
        at(1),
        false,
    );
    add_elrs(
        &mut x,
        fs,
        4,
        &elrs_build(13, 0x80, &rc, u4, u5, 20),
        0.034,
        at(11),
        false,
    );
    add_elrs(
        &mut x,
        fs,
        3,
        &elrs_build(8, 0, &body, u4, u5, 21),
        0.044,
        at(6),
        false,
    );
    x
}

pub const DSM_ID4: [u8; 4] = [0x12, 0x34, 0x56, 0x79];
pub const DSM2_ID4: [u8; 4] = [0xAB, 0xCD, 0x0F, 0x1E];
pub const DSM_IDX: [i32; 7] = [1, 5, 2, 3, 0, 4, -1];
pub const DSM_VAL: [u16; 7] = [0x156, 0x400, 0x6AA, 0x400, 0x300, 0x500, 0];

/// DSM: two DSMX packets of one transmitter on the hop channels nearest `off` and a DSM2 packet 2 MHz away (test_rclink_39).
pub fn add_dsm(x: &mut [Complex32], fs: f64, at: usize, off: f64) {
    let col = dsm_sop_column(&DSM_ID4);
    let hops = dsmx_channels(&DSM_ID4);
    let mut near = hops.iter().copied().filter(|&c| {
        (f64::from(c - 40) * 1e6 - off).abs() <= 3e6 && (f64::from(c - 40) * 1e6).abs() < 3.2e6
    });
    let a = near.next().unwrap_or(40 + (off / 1e6).round() as i32);
    let b = near.next().unwrap_or(a);
    for (n, c) in [a, b].into_iter().enumerate() {
        let k = dsm_codes(dsm_pn_row(c, true), col);
        let pk = dsm_data_packet(&DSM_ID4, true, n == 1, 11, &DSM_IDX, &DSM_VAL);
        let chips = dsm_chips(&k, &pk, if n == 1 { 0x1234 } else { !0x1234 });
        add_gfsk(
            x,
            at + ((0.004 * n as f64) * fs) as usize,
            &chips,
            1e6,
            250e3,
            fs,
            f64::from(c - 40) * 1e6,
            0.4,
        );
    }
    let c2 = if (a - 40).abs() < 2 { a + 2 } else { 40 };
    let k2 = dsm_codes(dsm_pn_row(c2, false), 3);
    let p2 = dsm_data_packet(&DSM2_ID4, false, false, 10, &DSM_IDX, &DSM_VAL);
    add_gfsk(
        x,
        at + (0.008 * fs) as usize,
        &dsm_chips(&k2, &p2, 0xABCD),
        1e6,
        250e3,
        fs,
        f64::from(c2 - 40) * 1e6,
        0.4,
    );
}

/// One period of the clean scene of a protocol, every carrier moved by `cfo`.
pub fn scene(proto: u32, fs: f64, cfo: f64) -> Vec<Complex32> {
    let s = |t: f64| (t * fs) as usize;
    match proto {
        RETICULUM => {
            let mut x = vec![Complex32::default(); s(1.2)];
            add_lora(
                &mut x,
                fs,
                &reticulum_params(8, 125e3),
                &reticulum_frame(),
                0.05,
                cfo,
                0.3,
            );
            x
        }
        ELRS => elrs_scene(fs, cfo),
        SIK => {
            let mut x = vec![Complex32::default(); s(0.05)];
            let mav = mav_position();
            for b in 0..3 {
                let a = air(&SIK_PRE, &sik_build(25, &mav, 300, b == 2));
                let f = cfo + (b as f64 - 1.0) * 0.3e6;
                add_gfsk(
                    &mut x,
                    s(0.003 + b as f64 * 0.014),
                    &bits_of_bytes(&a, true),
                    64e3,
                    32e3,
                    fs,
                    f,
                    0.4,
                );
            }
            x
        }
        FRSKY => {
            let mut x = vec![Complex32::default(); s(0.025)];
            let d8 = frsky_d8_build(0x4321, 9, &[1500, 1600, 1700, 1800, 2000, 2200, 2400, 2600]);
            add_gfsk(
                &mut x,
                s(0.001),
                &bits_of_bytes(&air(&CC_PRE, &d8)[..CC_PRE.len() + d8.len()], true),
                31044.0,
                31700.0,
                fs,
                cfo + 2e5,
                0.4,
            );
            let xb = frsky_x_build(0xBEEF, 3, &[0x11; 20]);
            add_gfsk(
                &mut x,
                s(0.0105),
                &bits_of_bytes(&air(&CC_PRE, &xb)[..CC_PRE.len() + xb.len()], true),
                70e3,
                57e3,
                fs,
                cfo - 2.2e6,
                0.4,
            );
            x
        }
        FLYSKY => {
            let mut x = vec![Complex32::default(); s(0.01)];
            let fp = flysky_build(
                0x1122_3344,
                &[1500, 1400, 1300, 1200, 1100, 1000, 1700, 1900],
            );
            add_gfsk(
                &mut x,
                s(0.001),
                &bits_of_bytes(&air(&FLY_PRE, &fp)[..FLY_PRE.len() + fp.len()], true),
                500e3,
                186e3,
                fs,
                cfo + 1.5e6,
                0.4,
            );
            let f2 = afhds2a_build(0xAABB_CCDD, 0x0102_0304, &[1500; 14]);
            add_gfsk(
                &mut x,
                s(0.005),
                &bits_of_bytes(&air(&FLY_PRE, &f2)[..FLY_PRE.len() + f2.len()], true),
                500e3,
                186e3,
                fs,
                cfo - 1e6,
                0.4,
            );
            x
        }
        SFHSS => {
            let mut x = vec![Complex32::default(); s(0.01)];
            for k in 0..2u8 {
                let p = sfhss_build(0xBC11, 7 + k, 11, 2 | k, &[1520, 1300, 1900, 1100]);
                let a = [&CC_PRE[..], &p].concat();
                add_gfsk(
                    &mut x,
                    s(0.002 + 0.0032 * f64::from(k)),
                    &bits_of_bytes(&a, true),
                    128_143.0,
                    38_086.0,
                    fs,
                    cfo + f64::from(k) * 400e3,
                    0.4,
                );
            }
            x
        }
        _ => {
            let mut x = vec![Complex32::default(); s(0.016)];
            add_dsm(&mut x, fs, s(0.001), -2e6 + cfo);
            x
        }
    }
}

/// The looping test signal of one protocol mode.
pub struct RcGen {
    id: ModeId,
    scene: Vec<Complex32>,
    pos: usize,
    rng: Rng,
    sigma: f64,
}

impl RcGen {
    pub fn new(id: ModeId, c: GenCfg) -> Self {
        RcGen {
            id,
            scene: scene(c.proto, c.rate, c.cfo_hz),
            pos: 0,
            rng: Rng::new(c.seed),
            sigma: c.sigma,
        }
    }
}

impl Generator for RcGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.scene.get(self.pos).copied().unwrap_or_default();
            self.pos += 1;
            if self.pos >= self.scene.len() {
                self.pos = 0;
            }
        }
        self.rng.add_noise(out, 2.0 * self.sigma * self.sigma);
    }
}
