// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The SSTV mode table (core/src/hfdig/hfdig_sstv_modes.h). Timings are the published ones: J. L. Barber (N7CXI), "Proposal
//! for SSTV Mode Specifications", Dayton SSTV forum, 2000 (Martin, Scottie, Robot, PD, VIS codes), cross-checked against the
//! line times of MMSSTV and slowrx; Wraase SC2-180 as in slowrx; the Robot B&W modes from the SSTV Handbook, ch. 5.
//! Tones: sync 1200 Hz, black 1500 Hz, white 2300 Hz.

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Seq,
    Robot36,
    Robot72,
    Pd,
    RobotBw,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Comp {
    R = 0,
    G,
    B,
    Y,
    Ry,
    By,
    Y2,
}

#[derive(Clone, Copy, Debug)]
pub struct Scan {
    pub start_ms: f64,
    pub len_ms: f64,
    pub px: usize,
    pub comp: Comp,
}

/// A stretch of constant tone other than the sync (hz < 0: the Robot 36 separator, 1500 on even lines, 2300 on odd).
#[derive(Clone, Copy, Debug)]
pub struct Fixed {
    pub start_ms: f64,
    pub len_ms: f64,
    pub hz: f64,
}

#[derive(Clone, Debug)]
pub struct Spec {
    pub vis: u32,
    pub name: &'static str,
    pub width: usize,
    pub height: usize,
    /// Time of one transmitted line (PD: two picture rows).
    pub line_ms: f64,
    pub sync_ms: f64,
    pub kind: Kind,
    /// From the start of the line to the start of the sync pulse (Scottie sends its sync in the middle).
    pub sync_off_ms: f64,
    pub total_lines: usize,
    pub scans: Vec<Scan>,
    pub fixed: Vec<Fixed>,
}

fn sc(start_ms: f64, len_ms: f64, px: usize, comp: Comp) -> Scan {
    Scan {
        start_ms,
        len_ms,
        px,
        comp,
    }
}
fn fx(start_ms: f64, len_ms: f64, hz: f64) -> Fixed {
    Fixed {
        start_ms,
        len_ms,
        hz,
    }
}

#[allow(clippy::too_many_arguments)]
fn spec(
    vis: u32,
    name: &'static str,
    width: usize,
    height: usize,
    line_ms: f64,
    sync_ms: f64,
    kind: Kind,
    sync_off_ms: f64,
    total_lines: usize,
    scans: Vec<Scan>,
    fixed: Vec<Fixed>,
) -> Spec {
    Spec {
        vis,
        name,
        width,
        height,
        line_ms,
        sync_ms,
        kind,
        sync_off_ms,
        total_lines,
        scans,
        fixed,
    }
}

fn build() -> Vec<Spec> {
    use Comp::*;
    let mut t = vec![
        spec(
            8,
            "Robot 36",
            320,
            240,
            150.0,
            9.0,
            Kind::Robot36,
            0.0,
            240,
            vec![sc(12.0, 88.0, 320, Y), sc(106.0, 44.0, 160, Ry)],
            vec![fx(100.0, 4.5, -1.0), fx(104.5, 1.5, 1900.0)],
        ),
        spec(
            12,
            "Robot 72",
            320,
            240,
            300.0,
            9.0,
            Kind::Robot72,
            0.0,
            240,
            vec![
                sc(12.0, 138.0, 320, Y),
                sc(156.0, 69.0, 160, Ry),
                sc(231.0, 69.0, 160, By),
            ],
            vec![
                fx(150.0, 4.5, 1500.0),
                fx(154.5, 1.5, 1900.0),
                fx(225.0, 4.5, 2300.0),
                fx(229.5, 1.5, 1900.0),
            ],
        ),
    ];
    for (vis, name, scan) in [(44, "Martin M1", 146.432), (40, "Martin M2", 73.216)] {
        let a = 4.862 + 0.572;
        let step = scan + 0.572;
        t.push(spec(
            vis,
            name,
            320,
            256,
            a + 3.0 * step,
            4.862,
            Kind::Seq,
            0.0,
            256,
            vec![
                sc(a, scan, 320, G),
                sc(a + step, scan, 320, B),
                sc(a + 2.0 * step, scan, 320, R),
            ],
            vec![],
        ));
    }
    for (vis, name, scan) in [
        (60, "Scottie S1", 138.240),
        (56, "Scottie S2", 88.064),
        (76, "Scottie DX", 345.600),
    ] {
        t.push(spec(
            vis,
            name,
            320,
            256,
            3.0 * scan + 13.5,
            9.0,
            Kind::Seq,
            2.0 * scan + 3.0,
            256,
            vec![
                sc(1.5, scan, 320, G),
                sc(scan + 3.0, scan, 320, B),
                sc(2.0 * scan + 13.5, scan, 320, R),
            ],
            vec![],
        ));
    }
    for (vis, name, w, h, scan) in [
        (93, "PD50", 320, 256, 91.520),
        (99, "PD90", 320, 256, 170.240),
        (95, "PD120", 640, 496, 121.600),
        (97, "PD180", 640, 496, 183.040),
    ] {
        let a = 20.0 + 2.08;
        t.push(spec(
            vis,
            name,
            w,
            h,
            a + 4.0 * scan,
            20.0,
            Kind::Pd,
            0.0,
            h / 2,
            vec![
                sc(a, scan, w, Y),
                sc(a + scan, scan, w, Ry),
                sc(a + 2.0 * scan, scan, w, By),
                sc(a + 3.0 * scan, scan, w, Y2),
            ],
            vec![],
        ));
    }
    t.push(spec(
        55,
        "Wraase SC2-180",
        320,
        256,
        5.5225 + 0.5 + 3.0 * 235.0,
        5.5225,
        Kind::Seq,
        0.0,
        256,
        vec![
            sc(6.0225, 235.0, 320, R),
            sc(241.0225, 235.0, 320, G),
            sc(476.0225, 235.0, 320, B),
        ],
        vec![],
    ));
    t.push(spec(
        10,
        "Robot 24 B&W",
        320,
        240,
        100.0,
        9.0,
        Kind::RobotBw,
        0.0,
        240,
        vec![sc(12.0, 88.0, 320, Y)],
        vec![],
    ));
    t.push(spec(
        14,
        "Robot 36 B&W",
        320,
        240,
        150.0,
        9.0,
        Kind::RobotBw,
        0.0,
        240,
        vec![sc(12.0, 138.0, 320, Y)],
        vec![],
    ));
    t.push(spec(
        2,
        "Robot 8 B&W",
        160,
        120,
        60000.0 / 900.0,
        10.0,
        Kind::RobotBw,
        0.0,
        120,
        vec![sc(60000.0 / 900.0 - 56.0, 56.0, 160, Y)],
        vec![],
    ));
    t.push(spec(
        6,
        "Robot 12 B&W",
        160,
        120,
        100.0,
        7.0,
        Kind::RobotBw,
        0.0,
        120,
        vec![sc(7.0, 93.0, 160, Y)],
        vec![],
    ));
    t
}

pub fn table() -> &'static [Spec] {
    static T: std::sync::OnceLock<Vec<Spec>> = std::sync::OnceLock::new();
    T.get_or_init(build)
}

pub fn clamp8(v: f64) -> u8 {
    if v.is_nan() || v < 0.0 {
        0
    } else if v > 255.0 {
        255
    } else {
        (v + 0.5) as u8
    }
}

pub fn yuv_to_rgb(y: f64, ry: f64, by: f64, o: &mut [u8]) {
    o[0] = clamp8(y + 1.4 * (ry - 128.0));
    o[1] = clamp8(y - 0.71 * (ry - 128.0) - 0.33 * (by - 128.0));
    o[2] = clamp8(y + 1.78 * (by - 128.0));
}

pub fn rgb_to_yuv(r: f64, g: f64, b: f64) -> (f64, f64, f64) {
    let y = 0.299 * r + 0.587 * g + 0.114 * b;
    let ry = (128.0 + (r - y) / 1.4).clamp(0.0, 255.0);
    let by = (128.0 + (b - y) / 1.78).clamp(0.0, 255.0);
    (y, ry, by)
}
