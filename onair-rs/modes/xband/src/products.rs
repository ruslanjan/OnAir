// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Products made from the channels of a pass (port of core/src/xband/xband_products.cpp): colour composites
//! and, for AVHRR, brightness temperature maps from the instrument's own calibration. AVHRR is calibrated from
//! its on-board black body and space views (NOAA KLM User's Guide method), coefficients from SatDump's
//! resources/calibration/AVHRR.json (GPL-3.0, Copyright Aang23 and contributors). MODIS and VIIRS are not
//! calibrated here, so their band differences are relative contrast only ("uncalibrated").

use crate::link::Profile;
use crate::store::{Plane, Store};
use onair_core::ImageOut;

const C1: f64 = 1.1910427e-5;
const C2: f64 = 1.4387752;

struct ChanSpec {
    vc: f64,
    a: f64,
    b: f64,
    ns: f64,
    b0: f64,
    b1: f64,
    b2: f64,
}
const fn cs(vc: f64, a: f64, b: f64, ns: f64, b0: f64, b1: f64, b2: f64) -> ChanSpec {
    ChanSpec {
        vc,
        a,
        b,
        ns,
        b0,
        b1,
        b2,
    }
}
// channels 3b, 4, 5 of MetOp-B and MetOp-C
const METOP: [[ChanSpec; 3]; 2] = [
    [
        cs(2664.32, 1.763611, 0.997018, 0.0, 0.0, 0.0, 0.0),
        cs(
            933.63, 0.504183, 0.998638, -4.75, 4.85, -0.096771, 0.00048091,
        ),
        cs(
            839.62, 0.381279, 0.998861, -4.39, 4.36, -0.076635, 0.00033524,
        ),
    ],
    [
        cs(2671.94, 1.711878, 0.997197, 0.0, 0.0, 0.0, 0.0),
        cs(930.31, 0.5899, 0.998403, -6.27, 6.58, -0.13203, 0.00065922),
        cs(828.6, 0.378105, 0.998854, -2.55, 3.23, -0.05692, 0.00024963),
    ],
];
const PRT: [[[f64; 3]; 4]; 2] = [
    [
        [276.5853, 0.050933, 1.54333e-06],
        [276.5335, 0.051033, 1.49751e-06],
        [276.5721, 0.051097, 1.42928e-06],
        [276.575, 0.05102, 1.50841e-06],
    ],
    [
        [276.5862, 0.051051, 1.474208e-06],
        [276.6136, 0.051029, 1.472138e-06],
        [276.5975, 0.051065, 1.469268e-06],
        [276.4595, 0.05099, 1.506223e-06],
    ],
];

fn planck(t: f64, vc: f64) -> f64 {
    C1 * vc * vc * vc / ((C2 * vc / t).exp() - 1.0)
}
fn inv_planck(n: f64, vc: f64) -> f64 {
    C2 * vc / (1.0 + C1 * vc * vc * vc / n).ln()
}

/// The on-board targets of one AVHRR line.
#[derive(Clone, Copy, Debug, Default)]
pub struct CalLine {
    pub prt: [f32; 4],
    pub n_prt: usize,
    /// Space and black body counts of channels 3b, 4, 5.
    pub cs: [f32; 3],
    pub cb: [f32; 3],
    pub is3b: bool,
}

/// AVHRR line calibration of a pass (bounded: the last lines only, like the planes).
#[derive(Clone, Debug, Default)]
pub struct AvhrrCal {
    /// 0 MetOp-B, 1 MetOp-C.
    pub sat_index: usize,
    pub base: usize,
    pub lines: Vec<CalLine>,
}

const CAL_MAX: usize = 1 << 16;

impl AvhrrCal {
    /// From the ten-bit words of a packet (from byte 14): PRTs at 10297.., black body views at 10305 + 5 i + j + 2,
    /// space views at 5 i + j + 2.
    pub fn set_line(&mut self, y: usize, is3b: bool, w: &[u16]) {
        if w.len() < 10355 || y < self.base {
            return;
        }
        if y - self.base >= CAL_MAX {
            let drop = (y - self.base + 1 - CAL_MAX / 2).min(self.lines.len());
            self.lines.drain(..drop);
            self.base += y - self.base + 1 - CAL_MAX / 2;
        }
        let i = y - self.base;
        if self.lines.len() <= i {
            self.lines.resize(i + 1, CalLine::default());
        }
        let ln = &mut self.lines[i];
        *ln = CalLine {
            is3b,
            ..Default::default()
        };
        for k in 0..3 {
            let pv = w[10295 + 2 + k];
            if pv > 100 && pv < 500 {
                ln.prt[ln.n_prt] = pv as f32;
                ln.n_prt += 1;
            }
        }
        for j in 0..3 {
            let (mut bb, mut bn, mut sp, mut sn) = (0f64, 0, 0f64, 0);
            for k in 0..10 {
                let bv = w[10305 + 5 * k + j + 2];
                let sv = w[5 * k + j + 2];
                if bv > 100 {
                    bb += bv as f64;
                    bn += 1;
                }
                if sv > 880 {
                    sp += sv as f64;
                    sn += 1;
                }
            }
            ln.cb[j] = if bn > 0 { (bb / bn as f64) as f32 } else { 0.0 };
            ln.cs[j] = if sn > 0 { (sp / sn as f64) as f32 } else { 0.0 };
        }
    }
    pub fn line(&self, y: usize) -> Option<&CalLine> {
        y.checked_sub(self.base).and_then(|i| self.lines.get(i))
    }
}

/// Channel 3b (0), 4 (1) or 5 (2) count of line `y` to brightness temperature in kelvin, 0 when the targets are missing.
pub fn avhrr_temperature(cal: &AvhrrCal, y: usize, ch: usize, count: f64) -> f64 {
    let Some(l) = cal.line(y) else { return 0.0 };
    if ch > 2 {
        return 0.0;
    }
    let sat = cal.sat_index.min(1);
    let sp = &METOP[sat][ch];
    let (csv, cbv) = (l.cs[ch] as f64, l.cb[ch] as f64);
    if l.n_prt == 0 || csv < 800.0 || cbv <= 0.0 || csv <= cbv {
        return 0.0;
    }
    let mut tbb = 0.0;
    for i in 0..l.n_prt {
        let co = PRT[sat][i % 4];
        let v = l.prt[i] as f64;
        tbb += co[0] + co[1] * v + co[2] * v * v;
    }
    tbb /= l.n_prt as f64;
    let tp = sp.a + sp.b * tbb;
    let nb = planck(tp, sp.vc);
    let nl = sp.ns + (nb - sp.ns) * (csv - count) / (csv - cbv);
    let ne = nl + sp.b0 + sp.b1 * nl + sp.b2 * nl * nl;
    if ne <= 0.0 || !ne.is_finite() {
        return 0.0;
    }
    (inv_planck(ne, sp.vc) - sp.a) / sp.b
}

struct Band<'a> {
    p: &'a Plane,
    lo: f64,
    hi: f64,
}

fn band<'a>(s: &'a Store, name: &str) -> Option<Band<'a>> {
    let p = s.find(name)?;
    let (_, px) = p.held();
    let mut v: Vec<u16> = px.iter().step_by(13).copied().filter(|&x| x != 0).collect();
    if v.len() < 16 {
        return None;
    }
    v.sort_unstable();
    let lo = v[v.len() / 100] as f64;
    let mut hi = v[v.len() * 99 / 100] as f64;
    if hi <= lo {
        hi = lo + 1.0;
    }
    Some(Band { p, lo, hi })
}

impl Band<'_> {
    fn at(&self, x: usize, y: usize) -> f64 {
        match self.p.get(y, x) {
            Some(v) => ((v as f64 - self.lo) / (self.hi - self.lo)).clamp(0.0, 1.0),
            None => 0.0,
        }
    }
}

fn rgb(r: f64, g: f64, b: f64) -> [u8; 4] {
    let c = |v: f64| (v * 255.0).round().clamp(0.0, 255.0) as u8;
    [c(r), c(g), c(b), 255]
}

fn image(key: &str, title: &str, w: usize, h: usize, rgba: Vec<u8>) -> Option<ImageOut> {
    (w > 0 && h > 0 && rgba.len() == w * h * 4).then(|| ImageOut {
        key: key.to_owned(),
        title: title.to_owned(),
        width: w as u32,
        height: h as u32,
        rgba,
        partial: true,
    })
}

/// Natural colour by nearest neighbour when the channels have different widths; over the lines all three hold.
fn composite(
    key: &str,
    title: &str,
    bands: [Option<Band>; 3],
    max_width: usize,
) -> Option<ImageOut> {
    let [Some(r), Some(g), Some(b)] = bands else {
        return None;
    };
    let full = r.p.width.max(g.p.width).max(b.p.width);
    let step = full.div_ceil(max_width.max(1)).max(1);
    // lines in units of the widest channel
    let sc = |p: &Plane| full / p.width.max(1);
    let first = [&r, &g, &b]
        .iter()
        .map(|c| c.p.base * sc(c.p))
        .max()
        .unwrap_or(0);
    let end = [&r, &g, &b]
        .iter()
        .map(|c| c.p.lines * sc(c.p))
        .min()
        .unwrap_or(0);
    if end <= first {
        return None;
    }
    let (w, h) = (full / step, (end - first) / step);
    let mut rgba = Vec::with_capacity(w * h * 4);
    for y in 0..h {
        let fy = first + y * step;
        for x in 0..w {
            let fx = x * step;
            let v = |c: &Band| c.at(fx / sc(c.p), fy / sc(c.p)).powf(0.8);
            rgba.extend_from_slice(&rgb(v(&r), v(&g), v(&b)));
        }
    }
    image(key, title, w, h, rgba)
}

/// A difference-based RGB on counts: (a - b, c - d, e), each stretched by its own percentiles.
fn diff_rgb(key: &str, title: &str, s: &Store, n: [&str; 5], max_width: usize) -> Option<ImageOut> {
    let p: Vec<&Plane> = n.iter().filter_map(|k| s.find(k)).collect();
    if p.len() != 5 {
        return None;
    }
    let full = p[0].width;
    if p.iter().any(|q| q.width != full) {
        return None;
    }
    let first = p.iter().map(|q| q.base).max().unwrap_or(0);
    let end = p.iter().map(|q| q.lines).min().unwrap_or(0);
    if end <= first {
        return None;
    }
    let step = full.div_ceil(max_width.max(1)).max(1);
    let (w, h) = (full / step, (end - first) / step);
    let val = |q: &Plane, x: usize, y: usize| q.get(y, x).unwrap_or(0) as f64;
    let (mut dr, mut dg, mut db) = (Vec::new(), Vec::new(), Vec::new());
    for y in (0..h).step_by(4) {
        for x in (0..w).step_by(4) {
            let (fx, fy) = (x * step, first + y * step);
            if val(p[0], fx, fy) == 0.0 || val(p[2], fx, fy) == 0.0 {
                continue;
            }
            dr.push(val(p[0], fx, fy) - val(p[1], fx, fy));
            dg.push(val(p[2], fx, fy) - val(p[3], fx, fy));
            db.push(val(p[4], fx, fy));
        }
    }
    if dr.len() < 16 {
        return None;
    }
    let pct = |v: &mut Vec<f64>| {
        v.sort_by(|a, b| a.total_cmp(b));
        let lo = v[v.len() / 100];
        let hi = v[v.len() * 99 / 100];
        (lo, if hi <= lo { lo + 1.0 } else { hi })
    };
    let ((lr, hr), (lg, hg), (lb, hb)) = (pct(&mut dr), pct(&mut dg), pct(&mut db));
    let mut rgba = Vec::with_capacity(w * h * 4);
    for y in 0..h {
        for x in 0..w {
            let (fx, fy) = (x * step, first + y * step);
            let r = (val(p[0], fx, fy) - val(p[1], fx, fy) - lr) / (hr - lr);
            let g = (val(p[2], fx, fy) - val(p[3], fx, fy) - lg) / (hg - lg);
            let b = (val(p[4], fx, fy) - lb) / (hb - lb);
            rgba.extend_from_slice(&rgb(
                r.clamp(0.0, 1.0),
                g.clamp(0.0, 1.0),
                b.clamp(0.0, 1.0),
            ));
        }
    }
    image(key, title, w, h, rgba)
}

/// A blue to red scale for temperature maps.
fn temp_colour(k: f64, lo: f64, hi: f64) -> [u8; 4] {
    let t = ((k - lo) / (hi - lo)).clamp(0.0, 1.0);
    let f = |c: f64| (1.5 - (4.0 * t - c).abs()).clamp(0.0, 1.0);
    rgb(f(3.0), f(2.0), f(1.0))
}

/// All products the channels of this profile allow, at most `max_width` wide.
pub fn make_products(
    s: &Store,
    profile: Profile,
    cal: Option<&AvhrrCal>,
    max_width: usize,
) -> Vec<ImageOut> {
    let mut out = Vec::new();
    let mut add = |p: Option<ImageOut>| {
        if let Some(p) = p {
            out.push(p);
        }
    };
    let b = |n: &str| band(s, n);
    match profile {
        Profile::Npp | Profile::Jpss2 => {
            add(composite(
                "xb_natural",
                "Natural colour (M10, M7, M5)",
                [b("VIIRS M10"), b("VIIRS M7"), b("VIIRS M5")],
                max_width,
            ));
            add(composite(
                "xb_true",
                "True colour (M5, M4, M3)",
                [b("VIIRS M5"), b("VIIRS M4"), b("VIIRS M3")],
                max_width,
            ));
            add(diff_rgb(
                "xb_dust",
                "Dust (uncalibrated)",
                s,
                [
                    "VIIRS M16",
                    "VIIRS M15",
                    "VIIRS M15",
                    "VIIRS M14",
                    "VIIRS M15",
                ],
                max_width,
            ));
            add(diff_rgb(
                "xb_fog",
                "Fog (uncalibrated)",
                s,
                [
                    "VIIRS M16",
                    "VIIRS M15",
                    "VIIRS M15",
                    "VIIRS M12",
                    "VIIRS M15",
                ],
                max_width,
            ));
        }
        Profile::AquaAura | Profile::Terra => {
            add(composite(
                "xb_natural",
                "Natural colour (7, 2, 1)",
                [b("MODIS 7"), b("MODIS 2"), b("MODIS 1")],
                max_width,
            ));
            add(composite(
                "xb_true",
                "True colour (1, 4, 3)",
                [b("MODIS 1"), b("MODIS 4"), b("MODIS 3")],
                max_width,
            ));
            add(diff_rgb(
                "xb_airmass",
                "Airmass (uncalibrated)",
                s,
                ["MODIS 27", "MODIS 28", "MODIS 30", "MODIS 31", "MODIS 27"],
                max_width,
            ));
            add(diff_rgb(
                "xb_dust",
                "Dust (uncalibrated)",
                s,
                ["MODIS 32", "MODIS 31", "MODIS 31", "MODIS 29", "MODIS 31"],
                max_width,
            ));
            add(diff_rgb(
                "xb_fog",
                "Fog (uncalibrated)",
                s,
                ["MODIS 32", "MODIS 31", "MODIS 31", "MODIS 22", "MODIS 31"],
                max_width,
            ));
        }
        Profile::MetopDump => {
            // AVHRR has no blue: channels 2, 1, 4 as false colour
            add(composite(
                "xb_natural",
                "Natural colour (2, 1, 4)",
                [b("AVHRR 2"), b("AVHRR 1"), b("AVHRR 4")],
                max_width,
            ));
            if let Some(cal) = cal {
                for p in avhrr_maps(s, cal, max_width) {
                    add(Some(p));
                }
            }
        }
        _ => {}
    }
    out
}

fn avhrr_maps(s: &Store, cal: &AvhrrCal, max_width: usize) -> Vec<ImageOut> {
    let (Some(p4), Some(p5)) = (s.find("AVHRR 4"), s.find("AVHRR 5")) else {
        return Vec::new();
    };
    let p3 = s.find("AVHRR 3");
    let first = p4.base.max(p5.base).max(cal.base);
    let end = p4.lines.min(p5.lines).min(cal.base + cal.lines.len());
    if end <= first {
        return Vec::new();
    }
    let step = p4.width.div_ceil(max_width.max(1)).max(1);
    let (w, h) = (p4.width / step, (end - first) / step);
    let (mut ct, mut sst, mut fire) = (Vec::new(), Vec::new(), Vec::new());
    let mut any3b = false;
    for y in 0..h {
        let fy = first + y * step;
        let is3b = cal.line(fy).is_some_and(|l| l.is3b);
        for x in 0..w {
            let fx = x * step;
            let c4 = (p4.get(fy, fx).unwrap_or(0) >> 6) as f64;
            let c5 = (p5.get(fy, fx).unwrap_or(0) >> 6) as f64;
            let t4 = avhrr_temperature(cal, fy, 1, c4);
            let t5 = avhrr_temperature(cal, fy, 2, c5);
            ct.extend_from_slice(&if t4 > 0.0 {
                temp_colour(t4, 190.0, 320.0)
            } else {
                [0, 0, 0, 255]
            });
            let t = if t4 > 0.0 && t5 > 0.0 {
                1.0346 * t4 + 2.5779 * (t4 - t5) - 283.21 + 273.15
            } else {
                0.0
            };
            sst.extend_from_slice(&if t > 240.0 {
                temp_colour(t, 270.0, 305.0)
            } else {
                [0, 0, 0, 255]
            });
            let mut f = rgb(0.0, ((t4 - 190.0) / 130.0).clamp(0.0, 1.0) * 0.3, 0.0);
            if let (Some(p3), true) = (p3, is3b) {
                any3b = true;
                let c3 = (p3.get(fy, fx).unwrap_or(0) >> 6) as f64;
                let t3 = avhrr_temperature(cal, fy, 0, c3);
                if t3 > 310.0 && t3 - t4 > 10.0 {
                    f = rgb(1.0, 0.15, 0.0);
                }
            }
            fire.extend_from_slice(&f);
        }
    }
    let mut out = Vec::new();
    out.extend(image(
        "xb_cloudtop",
        "Cloud-top temperature (channel 4, 190 K blue to 320 K red)",
        w,
        h,
        ct,
    ));
    out.extend(image(
        "xb_sst",
        "Sea surface temperature (split window, clear sky only, no land mask, 270 K to 305 K)",
        w,
        h,
        sst,
    ));
    if any3b {
        out.extend(image(
            "xb_fire",
            "Fire (T3b > 310 K and T3b - T4 > 10 K, night passes)",
            w,
            h,
            fire,
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn black_body_count_gives_black_body_temperature() {
        let mut cal = AvhrrCal::default();
        let mut w = vec![0u16; 10400];
        for (k, v) in [300u16, 301, 302].iter().enumerate() {
            w[10297 + k] = *v;
        }
        for i in 0..10 {
            for j in 0..3 {
                w[10305 + 5 * i + j + 2] = 400;
                w[5 * i + j + 2] = 985;
            }
        }
        cal.set_line(0, false, &w);
        let tbb =
            (276.5853 + 276.5335 + 276.5721) / 3.0 + 0.05102 * 301.0 + 1.5e-06 * 301.0 * 301.0;
        let t4 = avhrr_temperature(&cal, 0, 1, 400.0);
        let t5 = avhrr_temperature(&cal, 0, 2, 400.0);
        assert!(
            (t4 - tbb).abs() < 2.0 && (t5 - tbb).abs() < 2.0,
            "{t4} {t5} {tbb}"
        );
        assert_eq!(avhrr_temperature(&cal, 5, 1, 400.0), 0.0);
        cal.set_line(1 << 30, false, &w);
        assert!(cal.lines.len() <= CAL_MAX);
    }
}
