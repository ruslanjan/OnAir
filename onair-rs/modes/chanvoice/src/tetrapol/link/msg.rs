// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signalling messages: system information, call signals and their builders.

use super::*;

pub const D_SYSTEM_INFO: u8 = 0x90;
pub const D_GROUP_ACTIVATION: u8 = 0x55;
pub const D_CALL_CONNECT: u8 = 0x34;
pub const D_CALL_START: u8 = 0x3e;
pub const D_CALL_END: u8 = 0xe2;
pub const D_NEIGHBOURING_CELL: u8 = 0x94;
pub(super) const IEI_KEY_REFERENCE: u8 = 0x83;
pub(super) const IEI_KEY_OF_CALL: u8 = 0x03;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SysInfo {
    pub country: i32,
    pub system_id: i32,
    pub loc_area: i32,
    pub bn_id: i32,
    pub bs_id: i32,
    pub rsw_id: i32,
    pub u_scramble: i32,
    pub channel_id: i32,
    pub disconnected: bool,
    pub mode: i32,
    pub bch: i32,
    pub cell_config: i32,
    pub cell_bn: i32,
}

impl Default for SysInfo {
    fn default() -> Self {
        SysInfo {
            country: -1,
            system_id: -1,
            loc_area: -1,
            bn_id: -1,
            bs_id: -1,
            rsw_id: -1,
            u_scramble: -1,
            channel_id: -1,
            disconnected: false,
            mode: 0,
            bch: 0,
            cell_config: -1,
            cell_bn: -1,
        }
    }
}

impl SysInfo {
    pub fn mux_type(&self) -> i32 {
        if self.cell_config < 0 {
            0
        } else {
            (self.cell_config >> 2) & 7
        }
    }
}

pub(super) fn cell_id(t: &[u8], off: usize) -> (i32, i32) {
    match field(t, off, 2) {
        0 => (field(t, off + 2, 6), field(t, off + 8, 4)),
        1 => (field(t, off + 8, 4), field(t, off + 2, 6)),
        _ => (-1, -1),
    }
}

pub fn parse_sys_info(t: &[u8]) -> Option<SysInfo> {
    if t.len() < 9 || t[0] != D_SYSTEM_INFO {
        return None;
    }
    let mut s = SysInfo {
        mode: i32::from((t[1] >> 5) & 7),
        bch: i32::from((t[1] >> 4) & 1),
        ..SysInfo::default()
    };
    if s.mode == 0 {
        if t.len() < 17 {
            return None;
        }
        s.cell_config = i32::from(t[2]);
        s.cell_bn = field(&t[8..], 4, 12);
        s.country = i32::from(t[3]);
        s.system_id = i32::from(t[4]);
        s.loc_area = i32::from(t[5]);
        s.bn_id = i32::from(t[6]);
        (s.bs_id, s.rsw_id) = cell_id(&t[7..], 0);
        s.u_scramble = i32::from(t[10]);
        return Some(s);
    }
    if s.mode > 4 {
        return None;
    }
    s.disconnected = true;
    (s.bs_id, s.rsw_id) = cell_id(&t[1..], 4);
    s.bn_id = i32::from(t[3]);
    s.u_scramble = i32::from(t[4]);
    s.channel_id = field(&t[7..], 4, 12);
    Some(s)
}

pub fn build_sys_info(s: &SysInfo) -> Vec<u8> {
    let mut t = vec![0u8; 17];
    t[0] = D_SYSTEM_INFO;
    t[1] = ((s.bch & 1) << 4) as u8;
    t[2] = s.cell_config.max(0) as u8;
    t[3] = s.country as u8;
    t[4] = s.system_id as u8;
    t[5] = s.loc_area as u8;
    t[6] = s.bn_id as u8;
    t[7] = (s.bs_id & 63) as u8;
    t[8] = ((s.rsw_id & 15) << 4) as u8;
    t[10] = s.u_scramble as u8;
    t
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CallKind {
    #[default]
    None,
    GroupActivation,
    CallConnect,
    CallStart,
    CallEnd,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CallSignal {
    pub kind: CallKind,
    pub group_id: i32,
    pub channel_id: i32,
    pub key_ref: i32,
    pub d_scramble: i32,
}

pub fn parse_call_signal(t: &[u8]) -> Option<CallSignal> {
    let mut c = CallSignal {
        kind: CallKind::None,
        group_id: -1,
        channel_id: -1,
        key_ref: -1,
        d_scramble: -1,
    };
    let len = t.len();
    match *t.first()? {
        D_GROUP_ACTIVATION => {
            if len < 9 {
                return None;
            }
            c.kind = CallKind::GroupActivation;
            c.group_id = field(&t[1..], 4, 12);
            c.channel_id = field(&t[4..], 4, 12);
            c.d_scramble = i32::from(t[7]);
            c.key_ref = i32::from(t[8]);
            Some(c)
        }
        D_CALL_CONNECT => {
            if len < 15 {
                return None;
            }
            c.kind = CallKind::CallConnect;
            c.channel_id = field(&t[2..], 4, 12);
            c.d_scramble = i32::from(t[5]);
            c.key_ref = i32::from(t[6]);
            Some(c)
        }
        D_CALL_START => {
            c.kind = CallKind::CallStart;
            let mut i = 1;
            while i < len {
                let iei = t[i];
                i += 1;
                if iei == IEI_KEY_REFERENCE {
                    c.key_ref = i32::from(*t.get(i)?);
                    i += 1;
                } else if iei == IEI_KEY_OF_CALL {
                    i += 1 + usize::from(*t.get(i)?);
                } else {
                    return (c.key_ref >= 0).then_some(c);
                }
            }
            (i == len).then_some(c)
        }
        D_CALL_END | 0x57 | 0x0c | 0x0b | 0x58 => {
            c.kind = CallKind::CallEnd;
            Some(c)
        }
        _ => None,
    }
}

/// A clear call is key type 0 (RNK) or 15 (ESC) with key index 0.
pub fn key_ref_clear(k: i32) -> bool {
    k == 0x00 || k == 0xf0
}

pub fn build_group_activation(group: i32, channel: i32, d_scramble: i32, key_ref: i32) -> Vec<u8> {
    let mut t = vec![0u8; 9];
    t[0] = D_GROUP_ACTIVATION;
    t[1] = ((group >> 8) & 15) as u8;
    t[2] = (group & 255) as u8;
    t[4] = ((channel >> 8) & 15) as u8;
    t[5] = (channel & 255) as u8;
    t[6] = d_scramble as u8;
    t[7] = d_scramble as u8;
    t[8] = key_ref as u8;
    t
}

pub fn build_call_start(key_ref: i32) -> Vec<u8> {
    let mut t = vec![D_CALL_START];
    if key_ref >= 0 {
        t.extend([IEI_KEY_REFERENCE, key_ref as u8]);
    }
    t
}

pub fn build_call_end() -> Vec<u8> {
    vec![D_CALL_END, 0]
}
