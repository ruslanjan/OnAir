// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAVB receiver for the engine, after `core/src/kavb/kavb_live.cpp`: the input (2.8 Msps) is resampled to 4 samples per symbol of the
//! profile listened to, a mixer steps through carrier hypotheses (0, +-0.04, +-0.08, +-0.12 symbol rates, 0.1 s each) while no frame is found and
//! stays where one is; frames go to the container layer. Packets are not decoded further (no AV1 / Opus decoder): the station identification and
//! text packets are reported, the rest is counted. Work is done in whole 16384-sample steps (5.9 ms) so the result does not depend on the block
//! size.

use super::ID;
use super::av::{AvPacket, DepStats, Depacketiser, TYPE_TEXT, fec_profile};
use super::phy::{SPS, SYM_RATES};
use super::rx::{FrameRx, RxFrame};
use num_complex::{Complex32, Complex64};
use rusty_air_sdr_core::{
    Decode, Error, ImageOut, ModeId, Param, ParamKind, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rusty_air_sdr_dsp::Resampler;
use std::f64::consts::TAU;

pub const INPUT_RATE: f64 = 2_800_000.0;
const STEP: usize = 16_384;
const DWELL_S: f64 = 0.1;
const LOST_S: f64 = 0.5;
const STEP_FRAC: f64 = 0.04;
const MAX_STEP: i32 = 3;
const FOLD_FRAC: f64 = 0.022;
const FLUSH_IDLE_S: f64 = 1.5;
const ID_REPEAT_S: f64 = 60.0;
const LISTEN: [&str; 3] = ["A 700 ksym/s", "B 1050 ksym/s", "C/D 1400 ksym/s"];
const TYPE_NAMES: [&str; 5] = ["video", "audio", "text", "picture", "data"];

pub struct KavbRx {
    listen: usize,
    rs: Option<Resampler>,
    rx: FrameRx,
    dep: Option<(usize, Depacketiser)>,
    dep_base: DepStats,
    samples: u64,
    pending: Vec<Complex32>,
    shift_hz: f64,
    base_hz: f64,
    search_idx: i32,
    dwell_end: u64,
    phasor: Complex64,
    step_w: Complex64,
    last_frame: f64,
    flushed: bool,
    frames: Vec<RxFrame>,
    tmp: Vec<Complex32>,
    tmp2: Vec<Complex32>,
    callsign: String,
    id_at: f64,
    by_type: [u64; 5],
    frames_good: u64,
    frames_bad: u64,
    last_image: f64,
    status: RxStatus,
}

impl Default for KavbRx {
    fn default() -> Self {
        Self::new()
    }
}

fn sym_rate(listen: usize) -> f64 {
    SYM_RATES[listen.min(2)]
}

impl KavbRx {
    pub fn new() -> Self {
        Self::with_listen(0)
    }

    fn with_listen(listen: usize) -> Self {
        let sr = sym_rate(listen);
        let out_rate = sr * SPS as f64;
        let mut s = KavbRx {
            listen,
            rs: ((out_rate - INPUT_RATE).abs() > 1.0).then(|| Resampler::new(INPUT_RATE, out_rate)),
            rx: FrameRx::new(sr),
            dep: None,
            dep_base: DepStats::default(),
            samples: 0,
            pending: Vec::with_capacity(STEP),
            shift_hz: 0.0,
            base_hz: 0.0,
            search_idx: 0,
            dwell_end: (DWELL_S * INPUT_RATE) as u64,
            phasor: Complex64::new(1.0, 0.0),
            step_w: Complex64::new(1.0, 0.0),
            last_frame: -1e9,
            flushed: true,
            frames: Vec::new(),
            tmp: Vec::new(),
            tmp2: Vec::new(),
            callsign: String::new(),
            id_at: -1e9,
            by_type: [0; 5],
            frames_good: 0,
            frames_bad: 0,
            last_image: -1e9,
            status: RxStatus::default(),
        };
        s.set_step();
        s
    }

    fn now(&self) -> f64 {
        self.samples as f64 / INPUT_RATE
    }

    fn set_step(&mut self) {
        self.step_w = Complex64::from_polar(1.0, -TAU * self.shift_hz / INPUT_RATE);
    }

    fn search_step(&mut self) {
        self.search_idx = (self.search_idx + 1) % (2 * MAX_STEP + 1);
        let k = (self.search_idx + 1) / 2 * if self.search_idx & 1 == 1 { 1 } else { -1 };
        self.shift_hz = self.base_hz + f64::from(k) * STEP_FRAC * sym_rate(self.listen);
        self.set_step();
        self.dwell_end = self.samples + (DWELL_S * INPUT_RATE) as u64;
    }

    fn stats(&self) -> DepStats {
        let mut s = self.dep_base;
        if let Some((_, d)) = &self.dep {
            s.groups_ok += d.stats.groups_ok;
            s.groups_recovered += d.stats.groups_recovered;
            s.groups_lost += d.stats.groups_lost;
            s.packets += d.stats.packets;
            s.packets_dropped += d.stats.packets_dropped;
        }
        s
    }

    fn retire_dep(&mut self, out: &mut RxOutput) {
        if let Some((_, mut d)) = self.dep.take() {
            d.flush();
            let pk = d.take_packets();
            self.handle(&pk, None, out);
            let s = d.stats;
            self.dep_base.groups_ok += s.groups_ok;
            self.dep_base.groups_recovered += s.groups_recovered;
            self.dep_base.groups_lost += s.groups_lost;
            self.dep_base.packets += s.packets;
            self.dep_base.packets_dropped += s.packets_dropped;
        }
    }

    fn on_frame(&mut self, f: &RxFrame, out: &mut RxOutput) {
        let t = self.now();
        self.last_frame = t;
        self.flushed = false;
        let sr = sym_rate(self.listen);
        if f.cfo_hz.abs() > FOLD_FRAC * sr {
            self.shift_hz += f.cfo_hz;
            self.set_step();
        }
        self.base_hz = self.shift_hz;
        self.search_idx = 0;
        if f.all_ok {
            self.frames_good += 1;
        } else {
            self.frames_bad += 1;
        }
        self.status.snr_db = Some(f.esn0_db as f32);
        let key = f.hdr.profile * 2 + usize::from(f.hdr.robust);
        if self.dep.as_ref().is_none_or(|(k, _)| *k != key) {
            self.retire_dep(out);
            self.dep = Some((key, Depacketiser::new(&f.prof)));
        }
        let pk = match self.dep.as_mut() {
            Some((_, d)) => {
                d.push_frame(f);
                d.take_packets()
            }
            None => Vec::new(),
        };
        self.handle(&pk, Some(f), out);
        if t - self.last_image >= 0.5 {
            self.last_image = t;
            out.images.push(constellation(
                &f.data_syms,
                format!("KAVB {} constellation", f.prof.name),
            ));
        }
    }

    fn handle(&mut self, pk: &[AvPacket], f: Option<&RxFrame>, out: &mut RxOutput) {
        let t = self.now();
        for p in pk {
            if let Some(c) = self.by_type.get_mut(usize::from(p.kind)) {
                *c += 1;
            }
            if p.kind == TYPE_TEXT && p.payload.starts_with(b"KAVB de ") {
                let c: String = p.payload[8..]
                    .iter()
                    .map(|&b| b as char)
                    .take_while(|c| c.is_ascii_digit() || c.is_ascii_uppercase() || *c == '/')
                    .take(8)
                    .collect();
                if !c.is_empty() && (c != self.callsign || t - self.id_at >= ID_REPEAT_S) {
                    self.callsign = c.clone();
                    self.id_at = t;
                    let mut d = Decode::new(ID, format!("KAVB de {c}")).field("callsign", c);
                    if let Some(f) = f {
                        let (g, par) = fec_profile(f.hdr.fec);
                        d = d
                            .field(
                                "profile",
                                format!(
                                    "{} {} ksym/s {}",
                                    f.prof.name,
                                    f.prof.sym_rate / 1000.0,
                                    if f.prof.robust {
                                        "QPSK 1/2"
                                    } else {
                                        f.prof.modulation.name()
                                    }
                                ),
                            )
                            .field("fec", format!("{g}+{par}"))
                            .field("esn0_db", format!("{:.1}", f.esn0_db))
                            .field("cfo_hz", format!("{:.0}", self.shift_hz + f.cfo_hz));
                    }
                    out.decodes.push(d);
                    self.status.decodes += 1;
                }
                continue;
            }
            if p.kind == TYPE_TEXT {
                let text: String = String::from_utf8_lossy(&p.payload)
                    .chars()
                    .filter(|c| !c.is_control())
                    .take(500)
                    .collect();
                out.decodes.push(
                    Decode::new(
                        ID,
                        format!(
                            "{}: {}",
                            if self.callsign.is_empty() {
                                "?"
                            } else {
                                &self.callsign
                            },
                            text
                        ),
                    )
                    .field("text", text),
                );
                self.status.decodes += 1;
            }
        }
    }

    fn table(&self, out: &mut RxOutput) {
        let s = self.stats();
        let mut rows = vec![
            vec![
                "callsign".into(),
                if self.callsign.is_empty() {
                    "-".into()
                } else {
                    self.callsign.clone()
                },
            ],
            vec![
                "frames good / bad".into(),
                format!("{} / {}", self.frames_good, self.frames_bad),
            ],
            vec![
                "FEC groups ok / recovered / lost".into(),
                format!(
                    "{} / {} / {}",
                    s.groups_ok, s.groups_recovered, s.groups_lost
                ),
            ],
            vec![
                "packets / dropped".into(),
                format!("{} / {}", s.packets, s.packets_dropped),
            ],
            vec!["carrier shift".into(), format!("{:.0} Hz", self.shift_hz)],
        ];
        for (i, n) in TYPE_NAMES.iter().enumerate() {
            rows.push(vec![format!("{n} packets"), self.by_type[i].to_string()]);
        }
        out.tables.push(TableOut {
            key: "kavb_stats".into(),
            title: "KAVB".into(),
            columns: vec!["Count".into(), "Value".into()],
            rows,
        });
    }

    fn step(&mut self, x: &[Complex32], out: &mut RxOutput) {
        self.tmp.clear();
        for v in x {
            let v = if v.re.is_finite() && v.im.is_finite() {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            };
            self.tmp
                .push(v * Complex32::new(self.phasor.re as f32, self.phasor.im as f32));
            self.phasor *= self.step_w;
        }
        self.phasor /= self.phasor.norm().max(1e-30);
        self.samples += x.len() as u64;
        let now = self.now();
        if self.samples >= self.dwell_end {
            if now - self.last_frame > LOST_S {
                self.search_step();
            } else {
                self.dwell_end = self.samples + (DWELL_S * INPUT_RATE) as u64;
            }
        }
        let input = match self.rs.as_mut() {
            Some(rs) => {
                rs.process(&self.tmp, &mut self.tmp2);
                &self.tmp2
            }
            None => &self.tmp,
        };
        let mut frames = std::mem::take(&mut self.frames);
        self.rx.push(input, &mut frames);
        let any = !frames.is_empty();
        for f in frames.drain(..) {
            self.on_frame(&f, out);
        }
        self.frames = frames;
        if !self.flushed && now - self.last_frame > FLUSH_IDLE_S {
            self.flushed = true;
            if let Some((_, d)) = self.dep.as_mut() {
                d.flush();
                let pk = d.take_packets();
                self.handle(&pk, None, out);
            }
            self.table(out);
        }
        if any {
            self.table(out);
        }
    }
}

fn constellation(syms: &[Complex32], title: String) -> ImageOut {
    const W: usize = 160;
    let mut rgba = vec![0u8; W * W * 4];
    for px in rgba.chunks_mut(4) {
        px.copy_from_slice(&[16, 16, 24, 255]);
    }
    let scale = W as f32 / 3.2;
    for s in syms {
        let x = (W as f32 / 2.0 + s.re * scale) as i64;
        let y = (W as f32 / 2.0 - s.im * scale) as i64;
        if (0..W as i64).contains(&x) && (0..W as i64).contains(&y) {
            let i = (y as usize * W + x as usize) * 4;
            rgba[i..i + 3].copy_from_slice(&[120, 220, 255]);
        }
    }
    ImageOut {
        key: "kavb_constellation".into(),
        title,
        width: W as u32,
        height: W as u32,
        rgba,
        partial: false,
    }
}

impl Receiver for KavbRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let p: f32 = iq.iter().map(|v| v.norm_sqr()).sum::<f32>() / iq.len() as f32;
        if p.is_finite() {
            self.status.level_db = 10.0 * p.max(1e-12).log10();
        }
        // whole steps only: the same work whatever the block size
        let mut rest = iq;
        while !rest.is_empty() {
            let k = (STEP - self.pending.len()).min(rest.len());
            self.pending.extend_from_slice(&rest[..k]);
            rest = &rest[k..];
            if self.pending.len() < STEP {
                return;
            }
            let block = std::mem::take(&mut self.pending);
            self.step(&block, out);
            self.pending = block;
            self.pending.clear();
        }
        self.status.locked = self.now() - self.last_frame <= 2.0;
        let s = self.stats();
        self.status.text = format!(
            "KAVB {}: {} frames good, {} bad; {} packets, {} groups lost",
            if self.callsign.is_empty() {
                "-"
            } else {
                &self.callsign
            },
            self.frames_good,
            self.frames_bad,
            s.packets,
            s.groups_lost
        );
    }

    fn status(&self) -> RxStatus {
        self.status.clone()
    }

    fn reset(&mut self) {
        let d = self.status.decodes;
        *self = KavbRx::with_listen(self.listen);
        self.status.decodes = d;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::new(
            "listen",
            "Profile",
            LISTEN[self.listen],
            ParamKind::Choice(LISTEN.iter().map(|s| s.to_string()).collect()),
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "listen" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let Some(i) = LISTEN.iter().position(|n| *n == value) else {
            return Err(Error::Unsupported(format!("no profile \"{value}\"")));
        };
        if i != self.listen {
            self.listen = i;
            self.reset();
        }
        Ok(())
    }
}
