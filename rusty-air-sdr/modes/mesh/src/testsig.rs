// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signals: LoRa frames of each protocol (a small scene of nodes that repeats with new packet ids), with white noise at a
//! chosen SNR in the LoRa bandwidth, a carrier offset per node and a transmitter clock error. After core/src/mesh/mesh_gen.cpp
//! (made-up nodes and calls; the scene is shorter).

use crate::phy::{Params, TxFrame, encode};
use crate::presets::{self, Proto, Setting};
use crate::proto::{self, MtNode};
use crate::rx::ModeCfg;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mesh::tables::DEFAULT_PSK;

/// Options of the test signal.
#[derive(Clone, Copy, Debug)]
pub struct GenOpts {
    /// SNR in the LoRa bandwidth, dB (the noise is white over the whole sample rate).
    pub snr_db: f64,
    /// Carrier offset added to every frame, Hz (each node also has its own small offset).
    pub cfo_hz: f64,
    /// The transmitters' clock error, ppm.
    pub ppm: f64,
    /// Silence between frames, seconds.
    pub gap_s: f64,
    pub seed: u64,
}

impl Default for GenOpts {
    fn default() -> Self {
        GenOpts {
            snr_db: 10.0,
            cfo_hz: 0.0,
            ppm: 0.0,
            gap_s: 0.25,
            seed: 1,
        }
    }
}

const UNIX0: u32 = 1_791_360_000;

fn mt_nodes() -> [MtNode; 3] {
    [
        MtNode {
            num: 0x2a1b3c01,
            long_name: "Vilnius Base",
            short_name: "VB1",
            hw: 4,
            lat: 54.6872,
            lon: 25.2797,
            alt: 112.0,
        },
        MtNode {
            num: 0x2a1b3c02,
            long_name: "Neris Walker",
            short_name: "NW",
            hw: 43,
            lat: 54.6950,
            lon: 25.2650,
            alt: 95.0,
        },
        MtNode {
            num: 0x2a1b3c03,
            long_name: "Hill Relay",
            short_name: "HR",
            hw: 25,
            lat: 54.6780,
            lon: 25.3000,
            alt: 180.0,
        },
    ]
}

/// The frame of scene item `i` in cycle `cycle`, and its frequency offset from the tuned frequency (Hz) and SF override.
fn packet(proto: Proto, i: usize, cycle: u32) -> (Vec<u8>, Option<Setting>) {
    let id = 0x1000_0000u32
        .wrapping_add(cycle.wrapping_mul(100))
        .wrapping_add(i as u32);
    let unix = UNIX0
        .wrapping_add(cycle.wrapping_mul(60))
        .wrapping_add(i as u32 * 5);
    match proto {
        Proto::Meshtastic => {
            let n = mt_nodes();
            let k = &DEFAULT_PSK[..];
            let pk = |from: &MtNode, to: u32, hl: u8, data: Vec<u8>| {
                proto::meshtastic_packet(from.num, to, id, hl, 3, "LongFast", k, &data)
            };
            let p = match i % 8 {
                0 => pk(
                    &n[0],
                    u32::MAX,
                    3,
                    proto::meshtastic_data(4, &proto::mt_user(&n[0]), 0),
                ),
                1 => pk(
                    &n[0],
                    u32::MAX,
                    3,
                    proto::meshtastic_data(1, b"Good morning mesh, base is up", 0),
                ),
                2 => pk(
                    &n[1],
                    u32::MAX,
                    2,
                    proto::meshtastic_data(4, &proto::mt_user(&n[1]), 0),
                ),
                3 => pk(
                    &n[1],
                    u32::MAX,
                    2,
                    proto::meshtastic_data(3, &proto::mt_position(&n[1], unix), 0),
                ),
                4 => pk(
                    &n[0],
                    u32::MAX,
                    3,
                    proto::meshtastic_data(67, &proto::mt_telemetry(87, 4.07, 12.5, 1.5, 3600), 0),
                ),
                5 => pk(
                    &n[2],
                    u32::MAX,
                    1,
                    proto::meshtastic_data(4, &proto::mt_user(&n[2]), 0),
                ),
                6 => pk(
                    &n[2],
                    n[0].num,
                    1,
                    proto::meshtastic_data(1, b"Hill relay hears you 5/5", 0),
                ),
                _ => pk(
                    &n[2],
                    u32::MAX,
                    1,
                    proto::meshtastic_data(67, &proto::mt_env(18.5, 61.0, 1013.2), 0),
                ),
            };
            (p, None)
        }
        Proto::MeshCore => {
            let p = match i % 4 {
                0 => {
                    proto::meshcore_advert(11, "Old Town Companion", 54.6810, 25.2870, false, unix)
                }
                1 => proto::meshcore_group_text(
                    &proto::MESHCORE_PUBLIC,
                    "Old Town Companion",
                    unix,
                    "Hello from the old town",
                    &[],
                ),
                2 => proto::meshcore_advert(12, "TV Tower Repeater", 54.6870, 25.2140, true, unix),
                _ => {
                    let hop = proto::meshcore_keys(12).1[0];
                    proto::meshcore_group_text(
                        &proto::MESHCORE_PUBLIC,
                        "Antakalnis",
                        unix,
                        "Repeater on the tower works well",
                        &[hop],
                    )
                }
            };
            (p, None)
        }
        Proto::LoraAprs => {
            let s = [
                "LY1AB-7>APLRT1,WIDE1-1:!5441.23N/02516.78E>Tracker on the move 12.6V",
                "LY2CD-10>APLRG1:=5442.00N/02517.50E&LoRa iGate Vilnius",
                "LY1AB-7>APLRT1,WIDE1-1::LY2CD-10 :Meet at the tower at 9{01",
                "LY2CD-10>APLRG1:>Vilnius iGate online",
            ][i % 4];
            (proto::lora_aprs_frame(s), None)
        }
        Proto::MeshCom => {
            let p = match i % 3 {
                0 => proto::meshcom_frame(
                    b'!',
                    id,
                    "LY1MC-1",
                    "*",
                    "5441.10N/02516.20E#/B=085/A=000040",
                ),
                1 => proto::meshcom_frame(b':', id, "LY1MC-1", "*", "Hello MeshCom from Vilnius"),
                _ => proto::meshcom_frame(b':', id, "LY1MC-2,LY1MC-1", "246", "Group 246 check-in"),
            };
            (p, None)
        }
        Proto::Lorawan => {
            let fc = (cycle as u16).wrapping_mul(5);
            let (p, mhz, sf) = match i % 5 {
                0 => (
                    proto::lorawan_data(
                        2,
                        0x260B_1A2C,
                        true,
                        1200u16.wrapping_add(fc),
                        &[],
                        Some(1),
                        &[0x11; 10],
                        0x1234_5678 ^ id,
                    ),
                    868.1,
                    7,
                ),
                1 => (
                    proto::lorawan_join(
                        0xA840_4100_0000_0101,
                        0xA840_4100_0181_C61A,
                        (id & 0xffff) as u16,
                        id,
                    ),
                    868.3,
                    9,
                ),
                2 => (
                    proto::lorawan_data(
                        2,
                        0x01AB_CDEF,
                        false,
                        33u16.wrapping_add(fc),
                        &[0x02],
                        None,
                        &[],
                        id,
                    ),
                    868.5,
                    8,
                ),
                3 => (
                    proto::lorawan_data(
                        4,
                        0x22A1_B2C3,
                        false,
                        7001u16.wrapping_add(fc),
                        &[0x06, 0xC8, 0x07],
                        Some(3),
                        &[0x22; 6],
                        id,
                    ),
                    868.1,
                    10,
                ),
                _ => (
                    proto::lorawan_data(
                        2,
                        0x4800_0A31,
                        true,
                        52u16.wrapping_add(fc),
                        &[],
                        Some(2),
                        &[0x33; 11],
                        id,
                    ),
                    868.3,
                    12,
                ),
            };
            (
                p,
                Some(Setting::new("LoRaWAN", mhz * 1e6, sf, 125e3, 5, 8, 0x34)),
            )
        }
    }
}

fn scene_len(p: Proto) -> usize {
    match p {
        Proto::Meshtastic => 8,
        Proto::MeshCore | Proto::LoraAprs => 4,
        Proto::MeshCom => 3,
        Proto::Lorawan => 5,
    }
}

/// The primary setting of a mode (the one at the default frequency).
pub fn primary(p: Proto) -> Setting {
    match p {
        Proto::Meshtastic => presets::meshtastic_setting("EU_868", "LongFast").expect("LongFast"),
        Proto::MeshCore => presets::core_setting(&presets::CORE_PRESETS[0]),
        Proto::LoraAprs => presets::lora_aprs_presets().remove(0),
        Proto::MeshCom => presets::meshcom_presets().remove(0),
        Proto::Lorawan => Setting::new("LoRaWAN", 868.3e6, 7, 125e3, 5, 8, 0x34),
    }
}

/// The test signal of one mode.
pub struct MeshGen {
    cfg: ModeCfg,
    opts: GenOpts,
    pos: u64,
    next_free: f64,
    item: usize,
    cycle: u32,
    active: Vec<TxFrame>,
    rng: u64,
    sigma: f32,
    /// Payloads sent so far (for the tests), at most 64.
    pub sent: Vec<Vec<u8>>,
}

impl MeshGen {
    pub fn new(cfg: ModeCfg, opts: GenOpts) -> Self {
        let bw = primary(cfg.proto).bw_hz;
        let amp = 0.3f64;
        // noise power in the LoRa band = signal power / SNR; white over the sample rate
        let var = amp * amp / 10f64.powf(opts.snr_db / 10.0) * cfg.rate / bw;
        MeshGen {
            cfg,
            opts,
            pos: 0,
            next_free: 0.05,
            item: 0,
            cycle: 0,
            active: Vec::new(),
            rng: opts.seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            sigma: (var / 2.0).sqrt() as f32,
            sent: Vec::new(),
        }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.rng = x;
        x
    }

    fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }

    fn schedule(&mut self, until: f64) {
        while self.next_free < until {
            let (payload, set) = packet(self.cfg.proto, self.item, self.cycle);
            let s = set.unwrap_or_else(|| primary(self.cfg.proto));
            let p = Params {
                sf: s.sf,
                bw_hz: s.bw_hz,
                cr: s.cr,
                preamble: s.preamble,
                sync_word: s.sync,
                ldro: s.ldro,
                ..Params::default()
            };
            // each scene item has its own small carrier offset (the nodes' crystals), within +-1.5 kHz
            let node_cfo = (((self.item as u64 * 2_654_435_761) % 3001) as f64 - 1500.0)
                * (s.bw_hz / 250e3).min(1.0);
            let f = TxFrame {
                data: encode(&p, &payload),
                p,
                start_sec: self.next_free,
                freq_hz: s.freq_hz - self.cfg.default_hz + self.opts.cfo_hz + node_cfo,
                sro_ppm: self.opts.ppm,
                amp: 0.3,
                phase0: self.uniform(),
            };
            self.next_free = f.end_sec() + self.opts.gap_s;
            if self.sent.len() < 64 {
                self.sent.push(payload);
            }
            self.active.push(f);
            self.item += 1;
            if self.item >= scene_len(self.cfg.proto) {
                self.item = 0;
                self.cycle = self.cycle.wrapping_add(1);
            }
        }
    }
}

impl Generator for MeshGen {
    fn mode(&self) -> ModeId {
        self.cfg.id
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let rate = self.cfg.rate;
        let t0 = self.pos as f64 / rate;
        let t1 = (self.pos + out.len() as u64) as f64 / rate;
        self.schedule(t1 + 0.5);
        for o in out.iter_mut() {
            // Box-Muller
            let (u1, u2) = (self.uniform(), self.uniform());
            let r = (-2.0 * u1.ln()).sqrt() as f32 * self.sigma;
            let a = std::f64::consts::TAU * u2;
            *o = Complex32::new(r * a.cos() as f32, r * a.sin() as f32);
        }
        for f in &self.active {
            if f.start_sec < t1 {
                f.render(out, t0, rate);
            }
        }
        self.active.retain(|f| f.end_sec() >= t1);
        self.pos += out.len() as u64;
    }
}
