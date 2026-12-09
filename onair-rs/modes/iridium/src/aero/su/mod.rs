// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat Aero signal-unit layer (port of aero_su.cpp and aero_acars.cpp): the information bytes of one P-channel block ->
//! 12-byte SUs -> logons, system table and ACARS messages (ISU + SSUs, ARINC 618 block inside), and the builders of the test signal.
//! Field positions follow JAERO (aerol.cpp / aerol.h).

use super::phy::{crc16, su_crc_ok};
use crate::util::hex;
use std::collections::VecDeque;

mod parse_system_su;
mod su_decoder;

pub use parse_system_su::*;
pub use su_decoder::*;

pub const FILL: u8 = 0x01;
pub const SYS_GES_CHAN: u8 = 0x05;
pub const SYS_SAT: u8 = 0x0C;
pub const LOGON_CONFIRM: u8 = 0x11;
pub const LOGOFF_REQ: u8 = 0x12;
pub const PR_CONTROL: u8 = 0x40;
pub const USER_ISU: u8 = 0x71;

#[derive(Clone, Debug, PartialEq)]
pub struct Su {
    pub bytes: [u8; 12],
    pub crc_ok: bool,
}

/// System information (P channel system table SUs).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SysInfo {
    /// 0 none, 1 GES channels (0x05), 2 satellite id (0x0C), 3 P/R channel control (0x40)
    pub kind: u8,
    pub ges_id: i32,
    pub seq: u8,
    pub lsu: u8,
    pub sat_id: i32,
    pub lon_deg: f64,
    pub bit_rate: u32,
    pub freq_mhz: [f64; 3],
    pub spot_beam: bool,
    pub names: &'static str,
}

// ---- ACARS block (ARINC 618 inside the ISU user data) ----
const SOH: u8 = 0x01;
const STX: u8 = 0x02;
const ETX: u8 = 0x03;
const ETB: u8 = 0x17;
const DEL: u8 = 0x7f;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct AcarsBlock {
    pub mode: String,
    /// as sent: 7 characters, '.' in front
    pub registration: String,
    pub tak: u8,
    pub label: String,
    pub block_id: u8,
    pub text: String,
    pub has_text: bool,
    pub more: bool,
    pub parity_ok: bool,
    pub crc_ok: bool,
}

// ---- messages ----

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Acars {
    pub aes_id: u32,
    pub ges_id: i32,
    pub uplink: bool,
    pub mode: String,
    pub registration: String,
    pub label: String,
    pub block_id: String,
    pub msg_no: String,
    pub flight: String,
    pub text: String,
    pub crc_ok: bool,
    /// user data that is not an ACARS block (shown as hex)
    pub non_acars: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Logon {
    pub aes_id: u32,
    pub ges_id: i32,
    pub logon: bool,
}

struct Isu {
    aes: u32,
    ges: i32,
    qno: u8,
    refno: u8,
    remaining: u8,
    last_octets: usize,
    data: Vec<u8>,
    t: f64,
}

struct Frag {
    msg: Acars,
    tak: u8,
    last_bi: u8,
    t: f64,
}

/// Reassembles ACARS messages from the user-data SUs (bounded: 16 open ISUs and 16 open multi-block messages).
#[derive(Default)]
pub struct SuDecoder {
    isus: VecDeque<Isu>,
    frags: VecDeque<Frag>,
}

#[cfg(test)]
mod tests;
