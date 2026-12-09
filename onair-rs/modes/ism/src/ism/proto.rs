// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ISM sensors: the protocol layer. A burst arrives as a train of pulses with their lengths in microseconds; every device
//! protocol slices it its own way (PWM, PPM, Manchester, NRZ) into rows of bits and checks them.
//!
//! The formats follow rtl_433 (GPL-2.0-or-later, <https://github.com/merbanan/rtl_433>, src/devices/*.c, and its
//! pulse_slicer.c / bitbuffer.c for the slicing): every decoder names the rtl_433 file it was written from, and the timings of
//! the table below are the r_device values of those files. A reading leaves this layer only when its CRC, checksum or (for the
//! few protocols without one) the repetition and constant-bit checks that rtl_433 uses have passed.
//! Port of core/src/ism/ism_proto.cpp.

use super::bits::Bits;
use super::slice::{Pulse, Timing, Train, slice_mc_zero, slice_pcm, slice_ppm, slice_pwm};
use super::{dec_39, dec_energy, dec_iot, dec_misc, dec_more, dec_tpms, dec_weather};

/// One value of a reading.
#[derive(Clone, Debug, PartialEq)]
pub struct Field {
    pub name: String,
    pub unit: &'static str,
    pub value: f64,
    pub decimals: usize,
    /// Shown instead of the number when not empty.
    pub text: String,
}

impl Field {
    pub fn show(&self) -> String {
        if !self.text.is_empty() {
            return self.text.clone();
        }
        let v = format!("{:.*}", self.decimals, self.value);
        if self.unit.is_empty() {
            v
        } else {
            format!("{v} {}", self.unit)
        }
    }
}

/// One decoded message of a device.
#[derive(Clone, Debug, PartialEq)]
pub struct Reading {
    /// rtl_433's model name, "Bresser-6in1".
    pub model: String,
    /// Weather, TPMS, Remote, Energy, Meter, Sensor, Z-Wave.
    pub kind: &'static str,
    /// As the device broadcasts it.
    pub id: String,
    /// -1: the device has none.
    pub channel: i32,
    /// Instead of the number when the device names it (Acurite: A, B, C).
    pub channel_name: String,
    /// 1 ok, 0 low, -1 not sent.
    pub battery: i32,
    /// What validated it: CRC, CHECKSUM, PARITY, REPEAT...
    pub mic: &'static str,
    pub fields: Vec<Field>,
}

impl Reading {
    pub fn new(
        model: &str,
        kind: &'static str,
        id: impl Into<String>,
        mic: &'static str,
    ) -> Reading {
        Reading {
            model: model.to_owned(),
            kind,
            id: id.into(),
            channel: -1,
            channel_name: String::new(),
            battery: -1,
            mic,
            fields: Vec::new(),
        }
    }
    pub fn add(&mut self, name: &str, value: f64, unit: &'static str, decimals: usize) {
        self.fields.push(Field {
            name: name.to_owned(),
            unit,
            value,
            decimals,
            text: String::new(),
        });
    }
    pub fn add_text(&mut self, name: &str, text: impl Into<String>) {
        self.fields.push(Field {
            name: name.to_owned(),
            unit: "",
            value: 0.0,
            decimals: 0,
            text: text.into(),
        });
    }
    /// A number with a text label (the Z-Wave fields).
    pub fn add_both(&mut self, name: &str, value: f64, text: impl Into<String>) {
        self.fields.push(Field {
            name: name.to_owned(),
            unit: "",
            value,
            decimals: 0,
            text: text.into(),
        });
    }
    pub fn field(&self, name: &str) -> Option<&Field> {
        self.fields.iter().find(|f| f.name == name)
    }
    /// The channel as shown: its name, its number, or "".
    pub fn channel_text(&self) -> String {
        if !self.channel_name.is_empty() {
            self.channel_name.clone()
        } else if self.channel >= 0 {
            self.channel.to_string()
        } else {
            String::new()
        }
    }
    /// The fields as one line.
    pub fn fields_text(&self) -> String {
        self.fields
            .iter()
            .map(|f| format!("{} {}", f.name, f.show()))
            .collect::<Vec<_>>()
            .join(", ")
    }
}

pub type Out = Vec<Reading>;

/// What a decoder may know beyond its bits (the C++ thread-locals).
#[derive(Default)]
pub struct Ctx {
    /// The bit width the PCM slicer measured for the rows it handed out.
    pub pcm_bit_us: f32,
    /// The remote codes seen in the current train.
    pub remote_seen: Vec<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mod {
    OokPwm,
    OokPpm,
    OokPcm,
    OokMcZero,
    FskPcm,
    FskPwm,
}

pub type DecFn = fn(&mut Bits, &mut Ctx, &mut Out);

/// One protocol of the table.
pub struct Proto {
    pub name: &'static str,
    /// The rtl_433 file (or other source) it was written from.
    pub file: &'static str,
    pub kind: &'static str,
    pub fsk: bool,
    pub modulation: Mod,
    pub t: Timing,
    pub dec: DecFn,
    /// FSK noise: tone runs shorter than this are merged into their neighbours before slicing.
    pub despike_us: f32,
}

const fn tm(s: f32, l: f32, reset: f32, gap: f32, sync: f32, tol: f32) -> Timing {
    Timing {
        s,
        l,
        reset,
        gap,
        sync,
        tol,
    }
}

macro_rules! p {
    ($name:expr, $file:expr, $kind:expr, $fsk:expr, $m:ident, $t:expr, $dec:expr) => {
        p!($name, $file, $kind, $fsk, $m, $t, $dec, 0.0)
    };
    ($name:expr, $file:expr, $kind:expr, $fsk:expr, $m:ident, $t:expr, $dec:expr, $ds:expr) => {
        Proto {
            name: $name,
            file: $file,
            kind: $kind,
            fsk: $fsk,
            modulation: Mod::$m,
            t: $t,
            dec: $dec,
            despike_us: $ds,
        }
    };
}

use dec_39 as d39;
use dec_energy as en;
use dec_iot as iot;
use dec_misc as misc;
use dec_more as more;
use dec_tpms as tp;
use dec_weather as wx;

/// Every protocol, in the order they are tried.
pub static PROTOS: &[Proto] = include!("proto/protos.in");

/// Merges every run shorter than `min_us` into the run before it (the run after it joins that one too): a noise spike of the
/// FSK discriminator inside a chip.
pub fn despike(t: &Train, min_us: f32) -> Train {
    merge_short(t, min_us, false)
}

/// The run list of a train with every run under `thr` merged into its neighbours; with `drop_first`, a short first run is
/// dropped with the run after it (the receiver's fold).
pub fn merge_short(t: &Train, thr: f32, drop_first: bool) -> Train {
    let mut d: Vec<f32> = Vec::with_capacity(t.p.len() * 2);
    for q in &t.p {
        d.push(q.pulse_us);
        d.push(q.gap_us);
    }
    let mut o: Vec<f32> = Vec::with_capacity(d.len());
    // a stack walk: equivalent to erasing d[i], d[i+1] and adding them to d[i-1], without the quadratic erase
    let mut i = 0;
    while i < d.len() {
        if !o.is_empty() && i + 1 < d.len() && d[i] < thr {
            let l = o.len() - 1;
            o[l] += d[i] + d[i + 1];
            i += 2;
        } else {
            o.push(d[i]);
            i += 1;
        }
    }
    if drop_first && o.len() >= 2 && o[0] < thr {
        o.drain(0..2);
    }
    let mut r = Train {
        fsk: t.fsk,
        p: Vec::with_capacity(o.len() / 2),
    };
    for c in o.chunks_exact(2) {
        r.p.push(Pulse {
            pulse_us: c[0],
            gap_us: c[1],
        });
    }
    r
}

/// Every protocol that matches the train (normally none or one). Bad input gives no reading.
pub fn decode(t: &Train) -> Vec<Reading> {
    let mut out: Out = Vec::new();
    if t.p.is_empty() || t.p.len() > 20000 {
        return out;
    }
    if t.p.iter().any(|q| {
        !(q.pulse_us >= 0.0 && q.gap_us >= 0.0 && q.pulse_us.is_finite() && q.gap_us.is_finite())
    }) {
        return out;
    }
    let mut ctx = Ctx::default();
    for pr in PROTOS {
        if pr.fsk != t.fsk {
            continue;
        }
        let clean;
        let tt = if pr.despike_us > 0.0 {
            clean = despike(t, pr.despike_us);
            &clean
        } else {
            t
        };
        let rows = match pr.modulation {
            Mod::OokPwm | Mod::FskPwm => slice_pwm(tt, &pr.t),
            Mod::OokPpm => slice_ppm(tt, &pr.t),
            Mod::OokPcm | Mod::FskPcm => {
                let (rows, w) = slice_pcm(tt, &pr.t);
                ctx.pcm_bit_us = w;
                rows
            }
            Mod::OokMcZero => slice_mc_zero(tt, &pr.t),
        };
        for b in rows {
            let mut c = b;
            (pr.dec)(&mut c, &mut ctx, &mut out);
        }
    }
    // a device repeats its packet within a burst: keep one of each
    let mut u: Out = Vec::new();
    for r in out {
        let dup = u.iter().any(|k| {
            k.model == r.model
                && k.id == r.id
                && k.channel == r.channel
                && k.fields.len() == r.fields.len()
                && k.fields
                    .iter()
                    .zip(&r.fields)
                    .all(|(a, b)| a.value == b.value && a.text == b.text)
        });
        if !dup {
            u.push(r);
        }
    }
    u
}

/// The line code of an unknown train, as rtl_433's analyzer would guess it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Guess {
    pub code: &'static str,
    pub short_us: f32,
    pub long_us: f32,
    pub gap_us: f32,
    pub bits: usize,
}

fn clusters(mut v: Vec<f32>) -> Vec<f32> {
    v.sort_by(|a, b| a.total_cmp(b));
    let mut c: Vec<f32> = Vec::new();
    let mut cnt: Vec<usize> = Vec::new();
    for &x in &v {
        if let (Some(cb), Some(nb)) = (c.last_mut(), cnt.last_mut())
            && x <= *cb * 1.3 + 2.0
        {
            *cb = (*cb * *nb as f32 + x) / (*nb + 1) as f32;
            *nb += 1;
            continue;
        }
        c.push(x);
        cnt.push(1);
    }
    // drop clusters under 10 % of the values (glitches, sync gaps, the end gap)
    c.iter()
        .zip(&cnt)
        .filter(|(_, n)| **n * 10 >= v.len())
        .map(|(c, _)| *c)
        .collect()
}

pub fn classify(t: &Train) -> Guess {
    let mut g = Guess {
        code: "?",
        ..Guess::default()
    };
    if t.p.len() < 4 {
        return g;
    }
    let mut pw: Vec<f32> = t.p.iter().map(|q| q.pulse_us).collect();
    let gw: Vec<f32> = t.p[..t.p.len() - 1].iter().map(|q| q.gap_us).collect();
    pw.truncate(t.p.len());
    let mut sg = gw.clone();
    sg.sort_by(|a, b| a.total_cmp(b));
    let med = if sg.is_empty() { 0.0 } else { sg[sg.len() / 2] };
    let mut g_in = Vec::new();
    for &x in &gw {
        if x < med * 6.0 + 1.0 {
            g_in.push(x);
        } else {
            g.gap_us = g.gap_us.max(x);
        }
    }
    let pc = clusters(pw.clone());
    let gc = clusters(g_in.clone());
    let near = |a: f32, b: f32| (a - b).abs() <= 0.25 * a.max(b) + 2.0;
    let total = || pw.iter().sum::<f32>() + g_in.iter().sum::<f32>();
    if pc.len() == 1 && gc.len() == 2 {
        g.code = "PPM";
        g.short_us = gc[0];
        g.long_us = gc[1];
        g.bits = g_in.len();
    } else if pc.len() == 2 && gc.len() <= 2 && !near(pc[1], 2.0 * pc[0]) {
        g.code = "PWM";
        g.short_us = pc[0];
        g.long_us = pc[1];
        g.bits = pw.len();
    } else if !pc.is_empty()
        && pc.len() <= 2
        && gc.len() <= 2
        && near(pc[0], if gc.is_empty() { pc[0] } else { gc[0] })
        && (pc.len() < 2 || near(pc[1], 2.0 * pc[0]))
        && (gc.len() < 2 || near(gc[1], 2.0 * gc[0]))
    {
        g.code = "Manchester";
        g.short_us = pc[0];
        g.long_us = 2.0 * pc[0];
        if pc[0] > 0.0 {
            g.bits = (total() / (2.0 * pc[0]) + 0.5) as usize;
        }
    } else if pc.len() == 2 && gc.len() <= 2 {
        g.code = "PWM";
        g.short_us = pc[0];
        g.long_us = pc[1];
        g.bits = pw.len();
    } else {
        let base = pc
            .first()
            .copied()
            .unwrap_or(1e9)
            .min(gc.first().copied().unwrap_or(1e9));
        let mut mult = base > 0.0 && base < 1e8;
        for &c in pc.iter().chain(gc.iter()) {
            mult = mult && (c / base - (c / base).round()).abs() < 0.2;
        }
        if mult {
            g.code = "NRZ";
            g.short_us = base;
            g.long_us = base;
            g.bits = (total() / base + 0.5) as usize;
        }
    }
    g
}
