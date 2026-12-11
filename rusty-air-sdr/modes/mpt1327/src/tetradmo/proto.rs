// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA Direct Mode Operation (a port of `core/src/tetradmo/tetradmo_proto.cpp`, ETSI EN 300 396-2 and -3): the DM
//! bursts (470 modulation bits in the 510-bit slot), the DM colour code, SCH/S, SCH/H and DMAC-DATA. The channel coding
//! (mother code, CRC, interleaving, scrambling) is the TMO one of `rusty_air_sdr_mode_dmr::tetra::phy`. Encrypted calls are
//! reported and left alone; nothing is decrypted.

use rusty_air_sdr_mode_dmr::tetra::phy::{FREQ_CORR, TRAIN_N, TRAIN_P, TRAIN_Y, dibit_phase};

pub const BURST_BITS: usize = 470;
/// The guard period before the burst, in bits of the 510-bit slot.
pub const BURST_START_BIT: usize = 34;
pub const PREAMBLE_P1: [u8; 12] = [0, 0, 1, 1, 0, 0, 1, 0, 0, 0, 1, 1];
pub const PREAMBLE_P2: [u8; 12] = [1, 0, 0, 1, 1, 0, 1, 0, 1, 0, 0, 1];
pub const PREAMBLE_P3: [u8; 12] = [0, 0, 0, 1, 0, 1, 0, 0, 0, 1, 1, 1];
// burst bit fields (0-based in the 470 bits): Tables 15 / 16
pub const BKN1_AT: usize = 14;
pub const TRAIN_AT: usize = 230;
pub const BKN2_AT: usize = 252;
pub const FC_AT: usize = 14;
pub const SB_AT: usize = 94;
pub const Y_AT: usize = 214;

/// The phase adjustment bits at `at` so that the phase over symbols n1 ..= n2 is zero overall (9.4.3.3.5).
fn adjust(b: &mut [u8], at: usize, n1: usize, n2: usize) {
    let mut sum = 0;
    for n in n1..=n2 {
        if 2 * n - 2 == at {
            continue;
        }
        sum += dibit_phase(b[2 * n - 2], b[2 * n - 1]);
    }
    let want = (-sum).rem_euclid(8);
    for a in 0..2u8 {
        for c in 0..2u8 {
            if dibit_phase(a, c).rem_euclid(8) == want {
                b[at] = a;
                b[at + 1] = c;
                return;
            }
        }
    }
}

/// A DM normal burst (one channel: P1 and the normal training; two halves: P2 and the P training).
pub fn dnb(bkn1: &[u8], bkn2: &[u8], two: bool) -> Vec<u8> {
    let mut b = vec![0u8; BURST_BITS];
    b[..12].copy_from_slice(if two { &PREAMBLE_P2 } else { &PREAMBLE_P1 });
    b[BKN1_AT..BKN1_AT + 216].copy_from_slice(&bkn1[..216]);
    b[TRAIN_AT..TRAIN_AT + 22].copy_from_slice(if two { &TRAIN_P } else { &TRAIN_N });
    b[BKN2_AT..BKN2_AT + 216].copy_from_slice(&bkn2[..216]);
    adjust(&mut b, 12, 8, 126);
    b
}

/// A DM synchronisation burst.
pub fn dsb(sb120: &[u8], bkn2: &[u8]) -> Vec<u8> {
    let mut b = vec![0u8; BURST_BITS];
    b[..12].copy_from_slice(&PREAMBLE_P3);
    b[FC_AT..FC_AT + 80].copy_from_slice(&FREQ_CORR);
    b[SB_AT..SB_AT + 120].copy_from_slice(&sb120[..120]);
    b[Y_AT..Y_AT + 38].copy_from_slice(&TRAIN_Y);
    b[BKN2_AT..BKN2_AT + 216].copy_from_slice(&bkn2[..216]);
    adjust(&mut b, 12, 8, 126);
    b
}

/// The scrambling of the DNB channels (EN 300 396-3 clause 8.2.4.1).
pub fn dcc_init(mni24: u32, src24: u32) -> u32 {
    let e = ((mni24 & 0x3F) << 24) | (src24 & 0xFF_FFFF);
    (e << 2) | 3
}

pub const DM_SETUP: u32 = 8;
pub const DM_SETUP_PRES: u32 = 9;
pub const DM_CONNECT_ACK: u32 = 12;
pub const DM_OCCUPIED: u32 = 13;
pub const DM_RELEASE: u32 = 14;
pub const DM_TX_CEASED: u32 = 15;

pub fn dm_name(t: u32) -> &'static str {
    match t {
        0 => "DM-RESERVED",
        1 => "DM-SDS OCCUPIED",
        2 => "DM-TIMING REQUEST",
        3 => "DM-TIMING ACK",
        8 => "DM-SETUP",
        9 => "DM-SETUP PRES",
        10 => "DM-CONNECT",
        11 => "DM-DISCONNECT",
        12 => "DM-CONNECT ACK",
        13 => "DM-OCCUPIED",
        14 => "DM-RELEASE",
        15 => "DM-TX CEASED",
        16 => "DM-TX REQUEST",
        17 => "DM-TX ACCEPT",
        18 => "DM-PREEMPT",
        19 => "DM-PRE ACCEPT",
        20 => "DM-REJECT",
        21 => "DM-INFO",
        22 => "DM-SDS UDATA",
        23 => "DM-SDS DATA",
        24 => "DM-SDS ACK",
        25 => "gateway message",
        30 | 31 => "proprietary",
        _ => "reserved",
    }
}

pub fn comm_name(c: u32) -> &'static str {
    match c {
        0 => "direct MS-MS",
        1 => "via DM-REP",
        2 => "via DM-GATE",
        _ => "via DM-REP/GATE",
    }
}

struct W<'a>(&'a mut Vec<u8>);
impl W<'_> {
    fn u(&mut self, v: u32, n: u32) {
        for i in (0..n).rev() {
            self.0.push(v.checked_shr(i).map_or(0, |x| (x & 1) as u8));
        }
    }
}

struct R<'a> {
    b: &'a [u8],
    p: usize,
}
impl R<'_> {
    fn u(&mut self, n: u32) -> u32 {
        let mut v = 0u32;
        for _ in 0..n {
            let bit = self.b.get(self.p).copied().unwrap_or(0) & 1;
            v = (v << 1) | u32::from(bit);
            self.p += 1;
        }
        v
    }
    fn b(&mut self) -> bool {
        self.u(1) != 0
    }
}

/// SCH/S (60 bits): Table 21.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SyncS {
    pub system_code: u32,
    pub sync_pdu_type: u32,
    /// 0 direct, 1 via DM-REP, 2 via DM-GATE, 3 via DM-REP / GATE.
    pub comm_type: u32,
    pub ms_flag: bool,
    pub gateway_generated: bool,
    pub ab_usage: u32,
    /// 1 ..= 4.
    pub slot: u32,
    /// 1 ..= 18.
    pub frame: u32,
    /// 0 clear.
    pub ai_enc_state: u32,
    pub tvp: u32,
    pub ksg: u32,
    pub key_number: u32,
}

pub fn encode_sync_s(s: &SyncS) -> Vec<u8> {
    let mut b = Vec::with_capacity(60);
    let mut w = W(&mut b);
    w.u(s.system_code, 4);
    w.u(0, 2);
    w.u(s.comm_type, 2);
    w.u(
        u32::from((s.comm_type == 1 || s.comm_type == 3) && s.ms_flag),
        1,
    );
    w.u(u32::from(s.comm_type >= 2 && s.gateway_generated), 1);
    w.u(s.ab_usage, 2);
    w.u(s.slot.wrapping_sub(1) & 3, 2);
    w.u(s.frame, 5);
    w.u(s.ai_enc_state, 2);
    if s.ai_enc_state != 0 {
        w.u(s.tvp & 0x1FFF_FFFF, 29);
        w.u(0, 1);
        w.u(s.ksg, 4);
        w.u(s.key_number, 5);
    } else {
        w.u(0, 39);
    }
    b
}

pub fn parse_sync_s(b: &[u8]) -> Option<SyncS> {
    if b.len() < 60 {
        return None;
    }
    let mut r = R { b, p: 0 };
    let mut o = SyncS {
        system_code: r.u(4),
        sync_pdu_type: r.u(2),
        comm_type: r.u(2),
        ..SyncS::default()
    };
    let a = r.b();
    let g = r.b();
    o.ms_flag = (o.comm_type == 1 || o.comm_type == 3) && a;
    o.gateway_generated = o.comm_type >= 2 && g;
    o.ab_usage = r.u(2);
    o.slot = r.u(2) + 1;
    o.frame = r.u(5);
    o.ai_enc_state = r.u(2);
    if o.ai_enc_state != 0 {
        o.tvp = r.u(29);
        r.u(1);
        o.ksg = r.u(4);
        o.key_number = r.u(5);
    }
    (o.sync_pdu_type == 0 && (1..=18).contains(&o.frame)).then_some(o)
}

/// A DM message (SCH/H of the DSB, or DMAC-DATA).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DmMessage {
    pub repeater_address: u32,
    pub frame_countdown: u32,
    pub dest_type: u32,
    pub src_type: u32,
    pub dest: u32,
    pub src: u32,
    pub mni: u32,
    pub message_type: u32,
    pub fill_bit: bool,
    pub fragmented: bool,
    pub sch_f_slots: u32,
    // of DM-SETUP / DM-SETUP PRES
    pub setup_known: bool,
    pub e2e_encrypted: bool,
    pub group_call: bool,
    pub circuit_mode: u32,
    pub priority: u32,
    pub power_class: u32,
    pub timing_flag: bool,
    pub lch_flag: bool,
    pub preemption: bool,
    pub two_frequency: bool,
}

fn is_setup(t: u32) -> bool {
    t == DM_SETUP || t == DM_SETUP_PRES
}

/// SCH/H of the DSB (124 bits).
pub fn encode_sync_h(m: &DmMessage, comm_type: u32) -> Vec<u8> {
    let mut b = Vec::with_capacity(124);
    let mut w = W(&mut b);
    w.u(
        if comm_type == 1 {
            m.repeater_address
        } else {
            0
        },
        10,
    );
    w.u(0, 1);
    w.u(u32::from(m.fragmented), 1);
    if m.fragmented {
        w.u(m.sch_f_slots, 4);
    }
    w.u(m.frame_countdown, 2);
    w.u(m.dest_type, 2);
    w.u(m.dest, 24);
    w.u(m.src_type, 2);
    w.u(m.src, 24);
    w.u(m.mni, 24);
    w.u(m.message_type, 5);
    if is_setup(m.message_type) {
        w.u(u32::from(m.timing_flag), 1);
        w.u(u32::from(m.lch_flag), 1);
        w.u(u32::from(m.preemption), 1);
        w.u(m.power_class, 3);
        w.u(0, 4);
        w.u(u32::from(m.two_frequency), 1);
        w.u(m.circuit_mode, 4);
        w.u(0, 4);
        w.u(m.priority, 2);
        w.u(u32::from(m.e2e_encrypted), 1);
        w.u(u32::from(m.group_call), 1);
        w.u(0, 3);
    }
    b.resize(124, 0);
    b
}

pub fn parse_sync_h(b: &[u8]) -> Option<DmMessage> {
    if b.len() < 124 {
        return None;
    }
    let mut r = R { b, p: 0 };
    let mut o = DmMessage {
        repeater_address: r.u(10),
        fill_bit: r.b(),
        fragmented: r.b(),
        ..DmMessage::default()
    };
    if o.fragmented {
        o.sch_f_slots = r.u(4);
    }
    o.frame_countdown = r.u(2);
    o.dest_type = r.u(2);
    if o.dest_type != 2 {
        o.dest = r.u(24);
    }
    o.src_type = r.u(2);
    if o.src_type != 2 {
        o.src = r.u(24);
    }
    o.mni = r.u(24);
    o.message_type = r.u(5);
    o.group_call = true;
    if is_setup(o.message_type) {
        o.setup_known = true;
        o.timing_flag = r.b();
        o.lch_flag = r.b();
        o.preemption = r.b();
        o.power_class = r.u(3);
        r.u(4);
        o.two_frequency = r.b();
        o.circuit_mode = r.u(4);
        r.u(4);
        o.priority = r.u(2);
        o.e2e_encrypted = r.b();
        o.group_call = r.b();
    }
    Some(o)
}

/// DMAC-DATA on SCH/F (268 bits) or STCH (124 bits).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DmacData {
    pub null_pdu: bool,
    pub second_half_stolen: bool,
    pub ai_enc_state: u32,
    pub msg: DmMessage,
}

pub fn encode_dmac_data(d: &DmacData, comm_type: u32, len: usize) -> Vec<u8> {
    let mut b = Vec::with_capacity(len);
    let mut w = W(&mut b);
    w.u(0, 2); // MAC PDU type 00: DMAC-DATA
    w.u(0, 1);
    w.u(u32::from(d.second_half_stolen), 1);
    w.u(0, 1);
    w.u(u32::from(d.null_pdu), 1);
    if !d.null_pdu {
        w.u(d.msg.frame_countdown, 2);
        w.u(d.ai_enc_state, 2);
        w.u(d.msg.dest_type, 2);
        w.u(d.msg.dest, 24);
        w.u(d.msg.src_type, 2);
        w.u(d.msg.src, 24);
        w.u(if comm_type < 2 { d.msg.mni } else { 0 }, 24);
        w.u(d.msg.message_type, 5);
    }
    b.resize(len, 0);
    b
}

pub fn parse_dmac_data(b: &[u8], comm_type: u32) -> Option<DmacData> {
    if b.len() < 8 {
        return None;
    }
    let mut r = R { b, p: 0 };
    if r.u(2) != 0 {
        return None;
    }
    r.u(1);
    let mut o = DmacData {
        second_half_stolen: r.b(),
        ..DmacData::default()
    };
    r.u(1);
    o.null_pdu = r.b();
    if o.null_pdu {
        return Some(o);
    }
    o.msg.frame_countdown = r.u(2);
    o.ai_enc_state = r.u(2);
    o.msg.dest_type = r.u(2);
    if o.msg.dest_type != 2 {
        o.msg.dest = r.u(24);
    }
    o.msg.src_type = r.u(2);
    if o.msg.src_type != 2 {
        o.msg.src = r.u(24);
    }
    if comm_type < 2 {
        o.msg.mni = r.u(24);
    }
    o.msg.message_type = r.u(5);
    o.msg.group_call = true;
    Some(o)
}

/// MNI as "MCC/MNC".
pub fn mni_text(mni: u32) -> String {
    format!("{}/{}", mni >> 14, mni & 0x3FFF)
}

pub fn describe(m: &DmMessage) -> String {
    let mut s = format!(
        "{}: from {} to {}, MNI {}",
        dm_name(m.message_type),
        m.src,
        m.dest,
        mni_text(m.mni)
    );
    if m.setup_known {
        s += &format!(
            ", {}, circuit {}, priority {}{}{}",
            if m.group_call { "group" } else { "individual" },
            m.circuit_mode,
            m.priority,
            if m.e2e_encrypted {
                ", end-to-end encrypted"
            } else {
                ""
            },
            if m.two_frequency {
                ", two-frequency"
            } else {
                ""
            }
        );
    }
    s
}
