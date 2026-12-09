// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SBAS L1 message content (RTCA DO-229, public description), ported from
// core/src/sbas/sbas_msg.cpp. Bit numbers are offsets into the 250 message
// bits from 0: preamble 0..7, type 8..13, data 14..225, CRC 226..249.
// Receive only: the corrections are shown, not applied.

use super::*;

pub fn crc_ok(b: &[u8]) -> bool {
    b.len() >= MSG_BITS && crc24q(&b[..226]) == gb(b, 226, 24)
}

pub fn preamble_index(b: &[u8]) -> Option<usize> {
    let p = gb(b, 0, 8) as u8;
    PREAMBLES.iter().position(|&x| x == p)
}

pub fn message_type(b: &[u8]) -> u8 {
    gb(b, 8, 6) as u8
}

/// The whole message: preamble `index % 3`, type, data (212 bits), CRC.
pub fn build_message(index: u64, msg_type: u8, data: &[u8; 212]) -> [u8; MSG_BITS] {
    let mut out = [0u8; MSG_BITS];
    put_bits(&mut out, 0, 8, u32::from(PREAMBLES[(index % 3) as usize]));
    put_bits(&mut out, 8, 6, u32::from(msg_type & 63));
    out[14..226].copy_from_slice(data);
    let c = crc24q(&out[..226]);
    put_bits(&mut out, 226, 24, c);
    out
}

pub fn type_name(t: u8) -> &'static str {
    match t {
        0 => "Don't use (test)",
        1 => "PRN mask",
        2..=5 => "Fast corrections",
        6 => "Integrity information",
        7 => "Fast correction degradation",
        9 => "GEO navigation message",
        10 => "Degradation parameters",
        12 => "SBAS network time / UTC offset",
        17 => "GEO almanacs",
        18 => "Ionospheric grid point masks",
        24 => "Mixed fast / long-term corrections",
        25 => "Long-term satellite corrections",
        26 => "Ionospheric delay corrections",
        27 => "SBAS service message",
        28 => "Clock-ephemeris covariance matrix",
        62 => "Internal test message",
        63 => "Null message",
        _ => "Other / reserved on L1",
    }
}

/// What a PRN mask bit (1..=210) stands for, and its PRN (0 when none).
pub fn mask_bit_name(bit: usize) -> (String, usize) {
    match bit {
        1..=37 => (format!("GPS {bit}"), bit),
        38..=61 => (format!("GLONASS {}", bit - 37), bit - 37),
        120..=138 => (format!("SBAS {bit}"), bit),
        193..=202 => (format!("QZSS {bit}"), bit),
        _ => (format!("reserved {bit}"), 0),
    }
}

pub fn udre_text(i: u8) -> String {
    match i {
        14 => "not monitored".into(),
        15 => "do not use".into(),
        _ => format!("sigma {:.2} m", UDRE_VAR[usize::from(i.min(13))].sqrt()),
    }
}

/// The service of a GEO PRN.
pub fn service_of(prn: u8) -> &'static str {
    match prn {
        123 | 126 | 136 => "EGNOS",
        131 | 133 | 135 | 138 => "WAAS",
        129 | 137 => "MSAS",
        127 | 128 | 132 => "GAGAN",
        125 | 140 | 141 => "SDCM",
        130 => "BDSBAS",
        134 => "KASS",
        _ => "",
    }
}

impl GeoState {
    pub(super) fn new(prn: u8) -> Self {
        GeoState {
            prn,
            fast: vec![
                FastCorr {
                    udrei: 15,
                    ..FastCorr::default()
                };
                MAX_SLOTS
            ],
            iono: vec![IonoBand::default(); IONO_BANDS],
            ..GeoState::default()
        }
    }

    /// The name of a slot's satellite ("GPS 5"), or "slot n".
    pub fn slot_name(&self, slot: usize) -> String {
        match self.slot_bit.get(slot) {
            Some(&b) if self.mask_valid => mask_bit_name(b).0,
            _ => format!("slot {}", slot + 1),
        }
    }

    pub(super) fn set_fast(&mut self, slot: usize, prc: f64, udrei: u8, iodf: u8, iodp: u8) {
        if let Some(f) = self.fast.get_mut(slot) {
            *f = FastCorr {
                valid: true,
                prc_m: prc,
                udrei,
                iodf,
                iodp,
            };
        }
    }

    pub(super) fn put_long_term(&mut self, l: LongTerm) {
        if let Some(e) = self.long_term.iter_mut().find(|e| e.slot == l.slot) {
            *e = l;
        } else if self.long_term.len() < MAX_SLOTS {
            self.long_term.push(l);
        }
    }

    /// One long-term half message at `half`; returns the satellites added.
    pub(super) fn long_term_half(&mut self, b: &[u8], half: usize) -> usize {
        let mut added = 0;
        if gb(b, half, 1) == 0 {
            let iodp = gb(b, half + 103, 2);
            for p in [half + 1, half + 52] {
                let slot = gb(b, p, 6);
                if slot == 0 {
                    continue;
                }
                let mut l = LongTerm {
                    slot,
                    iode: gb(b, p + 6, 8),
                    iodp,
                    ..LongTerm::default()
                };
                for i in 0..3 {
                    l.dpos[i] = f64::from(gs(b, p + 14 + 9 * i, 9)) * 0.125;
                }
                l.daf0 = f64::from(gs(b, p + 41, 10)) * 2f64.powi(-31);
                self.put_long_term(l);
                added += 1;
            }
        } else {
            let p = half + 1;
            let slot = gb(b, p, 6);
            if slot != 0 {
                let mut l = LongTerm {
                    slot,
                    velocity: true,
                    iode: gb(b, p + 6, 8),
                    ..LongTerm::default()
                };
                for i in 0..3 {
                    l.dpos[i] = f64::from(gs(b, p + 14 + 11 * i, 11)) * 0.125;
                    l.dvel[i] = f64::from(gs(b, p + 58 + 8 * i, 8)) * 2f64.powi(-11);
                }
                l.daf0 = f64::from(gs(b, p + 47, 11)) * 2f64.powi(-31);
                l.daf1 = f64::from(gs(b, p + 82, 8)) * 2f64.powi(-39);
                l.t0_s = f64::from(gb(b, p + 90, 13)) * 16.0;
                l.iodp = gb(b, half + 104, 2);
                self.put_long_term(l);
                added += 1;
            }
        }
        added
    }
}

impl Network {
    /// A message with a good CRC (250 bits). Returns a one-line description.
    pub fn add(&mut self, prn: u8, b: &[u8]) -> String {
        if b.len() < MSG_BITS {
            return String::new();
        }
        let g = self.geos.entry(prn).or_insert_with(|| GeoState::new(prn));
        let t = message_type(b);
        g.messages += 1;
        g.last_type = t;
        g.types_seen |= 1u64 << t;
        self.total += 1;
        if self.per_type.len() < 64 {
            self.per_type.resize(64, 0);
        }
        self.per_type[usize::from(t)] += 1;
        match t {
            0 | 2..=5 => {
                let iodf = gb(b, 14, 2) as u8;
                let iodp = gb(b, 16, 2) as u8;
                // type 0 carries the slots of type 2
                let blk = if t == 0 { 0 } else { usize::from(t - 2) };
                let mut n = 0;
                for i in 0..13 {
                    let slot = 13 * blk + i;
                    if slot >= MAX_SLOTS {
                        break;
                    }
                    g.set_fast(
                        slot,
                        f64::from(gs(b, 18 + 12 * i, 12)) * 0.125,
                        gb(b, 174 + 4 * i, 4) as u8,
                        iodf,
                        iodp,
                    );
                    n += 1;
                }
                format!(
                    "{} slots {}-{}, IODF {iodf}, IODP {iodp}",
                    if t == 0 {
                        "MT0 (test)"
                    } else {
                        "fast corrections"
                    },
                    13 * blk + 1,
                    13 * blk + n
                )
            }
            1 => {
                g.slot_bit = (1..=210).filter(|&i| b[13 + i] != 0).collect();
                g.iodp = gb(b, 224, 2);
                g.mask_valid = true;
                format!("PRN mask: {} satellites, IODP {}", g.slot_bit.len(), g.iodp)
            }
            6 => {
                for k in 0..4 {
                    g.iodf[k] = gb(b, 14 + 2 * k, 2) as u8;
                }
                let mut n = 0;
                for i in 0..MAX_SLOTS {
                    let u = gb(b, 22 + 4 * i, 4) as u8;
                    let iodf = g.iodf[i / 13];
                    let f = &mut g.fast[i];
                    if !f.valid || f.iodf == iodf {
                        f.udrei = u;
                        n += usize::from(f.valid);
                    }
                }
                format!("integrity: IODF {:?}, {n} UDRE updated", g.iodf)
            }
            7 => {
                g.t_lat = Some(gb(b, 14, 4));
                format!(
                    "fast correction degradation: system latency {} s, IODP {}",
                    gb(b, 14, 4),
                    gb(b, 18, 2)
                )
            }
            9 => {
                let n = GeoNav {
                    iodn: gb(b, 14, 8),
                    t0_s: f64::from(gb(b, 22, 13)) * 16.0,
                    ura: gb(b, 35, 4),
                    pos: [
                        f64::from(gs(b, 39, 30)) * 0.08,
                        f64::from(gs(b, 69, 30)) * 0.08,
                        f64::from(gs(b, 99, 25)) * 0.4,
                    ],
                    vel: [
                        f64::from(gs(b, 124, 17)) * 0.000625,
                        f64::from(gs(b, 141, 17)) * 0.000625,
                        f64::from(gs(b, 158, 18)) * 0.004,
                    ],
                    acc: [
                        f64::from(gs(b, 176, 10)) * 0.0000125,
                        f64::from(gs(b, 186, 10)) * 0.0000125,
                        f64::from(gs(b, 196, 10)) * 0.0000625,
                    ],
                    af0: f64::from(gs(b, 206, 12)) * 2f64.powi(-31),
                    af1: f64::from(gs(b, 218, 8)) * 2f64.powi(-40),
                };
                g.nav = Some(n);
                let r = (n.pos[0] * n.pos[0] + n.pos[1] * n.pos[1] + n.pos[2] * n.pos[2]).sqrt();
                format!(
                    "GEO navigation: radius {:.0} km, URA index {}, t0 {:.0} s",
                    r / 1000.0,
                    n.ura,
                    n.t0_s
                )
            }
            10 => {
                g.degradation = true;
                "degradation parameters".into()
            }
            12 => {
                let u = TimeOffset {
                    a1: f64::from(gs(b, 14, 24)) * 2f64.powi(-50),
                    a0: f64::from(gs(b, 38, 32)) * 2f64.powi(-30),
                    t_utc: gb(b, 70, 8) * 4096,
                    wn_t: gb(b, 78, 8),
                    dt_ls: gs(b, 86, 8),
                    wn_lsf: gb(b, 94, 8),
                    dn: gb(b, 102, 8),
                    dt_lsf: gs(b, 110, 8),
                    utc_id: gb(b, 118, 3),
                    tow: gb(b, 121, 20),
                    wn: gb(b, 141, 10),
                    glonass: b[151] != 0,
                };
                g.utc = Some(u);
                format!(
                    "time offset: GPS week {}, TOW {} s, leap seconds {}, UTC id {}",
                    u.wn, u.tow, u.dt_ls, u.utc_id
                )
            }
            17 => {
                g.almanac.clear();
                for k in 0..3 {
                    let p = 14 + 67 * k;
                    let a = AlmEntry {
                        data_id: gb(b, p, 2),
                        prn: gb(b, p + 2, 8),
                        health: gb(b, p + 10, 8),
                        pos: [
                            f64::from(gs(b, p + 18, 15)) * 2600.0,
                            f64::from(gs(b, p + 33, 15)) * 2600.0,
                            f64::from(gs(b, p + 48, 9)) * 26000.0,
                        ],
                        vel: [
                            f64::from(gs(b, p + 57, 3)) * 10.0,
                            f64::from(gs(b, p + 60, 3)) * 10.0,
                            f64::from(gs(b, p + 63, 4)) * 60.0,
                        ],
                    };
                    if a.prn != 0 {
                        g.almanac.push(a);
                    }
                }
                format!("GEO almanac: {} satellite(s)", g.almanac.len())
            }
            18 => {
                let n_bands = gb(b, 14, 4);
                let band = gb(b, 18, 4) as usize;
                let iodi = gb(b, 22, 2);
                if band >= IONO_BANDS {
                    return format!("IGP mask: band {band} is not defined");
                }
                let ib = &mut g.iono[band];
                let n = (1..=IGP_PER_BAND).filter(|&i| b[23 + i] != 0).count();
                if ib.iodi != Some(iodi) || ib.values.len() != n {
                    ib.values = vec![None; n];
                    ib.blocks_seen = 0;
                }
                ib.n_igp = n;
                ib.mask_valid = true;
                ib.iodi = Some(iodi);
                format!("IGP mask: band {band} of {n_bands}, {n} grid points, IODI {iodi}")
            }
            24 => {
                let iodp = gb(b, 110, 2) as u8;
                let blk = gb(b, 112, 2) as usize;
                let iodf = gb(b, 114, 2) as u8;
                for i in 0..6 {
                    g.set_fast(
                        13 * blk + i,
                        f64::from(gs(b, 14 + 12 * i, 12)) * 0.125,
                        gb(b, 86 + 4 * i, 4) as u8,
                        iodf,
                        iodp,
                    );
                }
                let n = g.long_term_half(b, 120);
                format!(
                    "mixed: fast corrections slots {}-{}, IODF {iodf}, IODP {iodp}, long-term: {n} satellite(s)",
                    13 * blk + 1,
                    13 * blk + 6
                )
            }
            25 => {
                let n = g.long_term_half(b, 14) + g.long_term_half(b, 120);
                format!("long-term corrections: {n} satellite(s)")
            }
            26 => {
                let band = gb(b, 14, 4) as usize;
                let blk = gb(b, 18, 4) as usize;
                let iodi = gb(b, 217, 2);
                if band >= IONO_BANDS || blk > 13 {
                    return format!("ionospheric delays: band {band} block {blk} out of range");
                }
                let ib = &mut g.iono[band];
                let ok = ib.mask_valid && ib.iodi == Some(iodi);
                if ok {
                    for i in 0..15 {
                        let idx = blk * 15 + i;
                        if idx >= ib.values.len() {
                            break;
                        }
                        let d = gb(b, 22 + 13 * i, 9);
                        let e = gb(b, 31 + 13 * i, 4) as u8;
                        ib.values[idx] = Some(if d == 0x1ff {
                            (0.0, 15)
                        } else {
                            (d as f32 * 0.125, e)
                        });
                    }
                    ib.blocks_seen |= 1 << blk;
                }
                format!(
                    "ionospheric delays: band {band} block {blk}, IODI {iodi}{}",
                    if ok { "" } else { " (no matching mask yet)" }
                )
            }
            27 => "service message (text of the provider's service area)".into(),
            28 => "clock-ephemeris covariance matrix".into(),
            62 => "internal test message".into(),
            63 => "null message".into(),
            _ => format!("type {t} (not decoded)"),
        }
    }
}
