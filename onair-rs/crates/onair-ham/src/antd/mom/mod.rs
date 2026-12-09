// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The method-of-moments solver: mesh, impedance matrix, excitation,
//! currents, far field and pattern. Port of `core/src/antd/antd_mom.cpp`
//! and `antd_lu.cpp`.

use num_complex::Complex64 as C;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::OnceLock;

mod geometry;
mod mesh;
mod pattern;
mod solver;

pub use geometry::{auto_segments, ctanh, model_extent};
use geometry::{image_k, pair_integrals, rule, wire_zs};
pub use mesh::{build_mesh, load_impedance, lu_factor, lu_solve, reflection, vswr};
pub use pattern::{
    azimuth_cut, check_model, elevation_cut, far_field, figures, gain_at, pattern, rotate_z,
    solve_scaled, sweep, translate,
};
pub use solver::{solve, solve_mesh};

pub const C0: f64 = 299_792_458.0;
pub const MU0: f64 = 1.256_637_062_12e-6;
pub const EPS0: f64 = 8.854_187_812_8e-12;
pub const ETA0: f64 = 376.730_313_668;

const J: C = C::new(0.0, 1.0);

/// A point or a direction.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Wire {
    pub a: Vec3,
    pub b: Vec3,
    /// Metres.
    pub radius: f64,
    /// 0: automatic.
    pub segments: usize,
    /// S/m; 0 = a perfect conductor.
    pub conductivity: f64,
}

/// A delta-gap voltage source.
#[derive(Debug, Clone, PartialEq)]
pub struct Source {
    pub wire: usize,
    /// 0..1 along the wire from a to b.
    pub pos: f64,
    pub volts: C,
    /// Some(i): the source drives end 2 of transmission line i.
    pub line: Option<usize>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LoadType {
    #[default]
    Rx,
    SeriesRlc,
    ParallelRlc,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Load {
    pub wire: usize,
    pub pos: f64,
    pub kind: LoadType,
    pub r: f64,
    pub x: f64,
    /// Henry and farad.
    pub l: f64,
    pub c: f64,
}

/// A transmission line between two wire points (as the NEC TL card).
#[derive(Debug, Clone, PartialEq)]
pub struct TLine {
    pub wire1: usize,
    pub wire2: usize,
    pub pos1: f64,
    pub pos2: f64,
    pub z0: f64,
    /// Metres; 0 = the straight distance.
    pub length: f64,
    pub vf: f64,
    pub loss_db_per_m: f64,
    pub crossed: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GroundType {
    #[default]
    Free,
    Perfect,
    Real,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ground {
    pub kind: GroundType,
    pub epsr: f64,
    pub sigma: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Model {
    pub name: String,
    pub wires: Vec<Wire>,
    pub sources: Vec<Source>,
    pub loads: Vec<Load>,
    pub lines: Vec<TLine>,
    pub ground: Ground,
    pub seg_per_wavelength: f64,
    pub min_segments: usize,
}

/// Most segments in one model (the matrix is n^2 complex numbers).
pub const MAX_SEGMENTS: usize = 3000;

// ---- Gauss-Legendre rules on [0, 1] ----

struct Rule {
    x: Vec<f64>,
    w: Vec<f64>,
}

#[derive(Clone, Copy, Default)]
struct PairInt {
    s: C,
    /// [test shape][source shape]; shape 0 = rise (u/L), 1 = fall.
    v: [[C; 2]; 2],
}

// ---- mesh ----

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Segment {
    pub a: Vec3,
    pub b: Vec3,
    pub radius: f64,
    pub conductivity: f64,
    pub wire: usize,
}

/// One triangle (two pieces) or a half triangle (one piece, at the ground).
#[derive(Debug, Clone, Copy, Default)]
pub struct Basis {
    pub n_pieces: usize,
    pub seg: [usize; 2],
    /// +1: the current flows from the segment's a to b.
    pub sign: [i32; 2],
    /// The triangle rises toward b.
    pub rise: [bool; 2],
    pub node: Vec3,
}

#[derive(Debug, Clone, Default)]
pub struct Mesh {
    pub segs: Vec<Segment>,
    pub basis: Vec<Basis>,
    pub src_basis: Vec<Option<usize>>,
    pub src_sign: Vec<i32>,
    pub load_basis: Vec<Option<usize>>,
    /// Per line: end 1 and end 2 (None at end 2 = the source terminal).
    pub tl_basis1: Vec<Option<usize>>,
    pub tl_basis2: Vec<Option<usize>>,
    pub tl_driven: Vec<bool>,
    pub tl_sign1: Vec<i32>,
    pub tl_sign2: Vec<i32>,
    pub warnings: Vec<String>,
}

// ---- solve ----

#[derive(Debug, Clone, Copy, Default)]
pub struct SegCurrent {
    pub ia: C,
    pub ib: C,
}

#[derive(Debug, Clone, Default)]
pub struct Solution {
    pub ok: bool,
    pub error: String,
    pub f_hz: f64,
    pub mesh: Mesh,
    pub coef: Vec<C>,
    pub seg_i: Vec<SegCurrent>,
    pub src_z: Vec<C>,
    pub src_i: Vec<C>,
    /// The first source's impedance.
    pub zin: C,
    pub p_in: f64,
    pub p_loss: f64,
}

#[derive(Clone, Copy)]
struct PieceRef {
    basis: usize,
    shape: usize,
    sign: i32,
}

// ---- far field ----

/// r e^{jkr} E (V): the far field times the distance.
#[derive(Debug, Clone, Copy, Default)]
pub struct FarField {
    pub eth: C,
    pub eph: C,
}

/// Gain in dBi (relative to the input power); -999 when not known.
#[derive(Debug, Clone, Copy)]
pub struct Gain {
    pub total: f64,
    pub vert: f64,
    pub horiz: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Pattern {
    pub th_step: f64,
    pub ph_step: f64,
    pub n_th: usize,
    pub n_ph: usize,
    /// n_th x n_ph, total gain dBi (row = theta).
    pub gdbi: Vec<f32>,
    pub max_dbi: f64,
    pub max_theta: f64,
    pub max_phi: f64,
    pub p_rad: f64,
    pub efficiency: f64,
    pub directivity_dbi: f64,
}

/// The figures of a pattern.
#[derive(Debug, Clone, Copy, Default)]
pub struct Figures {
    pub max_dbi: f64,
    pub max_dbd: f64,
    pub az_max_deg: f64,
    pub el_max_deg: f64,
    pub fb_db: f64,
    pub fs_db: f64,
    pub bw_az_deg: f64,
    pub bw_el_deg: f64,
    pub takeoff_deg: f64,
    pub efficiency: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct SweepPoint {
    pub f_hz: f64,
    pub z: C,
    pub swr: f64,
    pub ok: bool,
}

#[cfg(test)]
mod tests;
