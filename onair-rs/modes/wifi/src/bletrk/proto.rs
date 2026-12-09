// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tracker advertisements: which item tracker an advertisement comes from, from the public structure of its advertising data only.
//! Port of core/src/bletrk/bletrk_proto.cpp.

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Kind {
    #[default]
    None = 0,
    FindMy = 1,
    Tile = 2,
    Chipolo = 3,
    SmartTag = 4,
    GoogleFmd = 5,
}

pub const KINDS: usize = 6;

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::FindMy => "Apple Find My (AirTag or compatible)",
            Kind::Tile => "Tile",
            Kind::Chipolo => "Chipolo",
            Kind::SmartTag => "Samsung SmartTag",
            Kind::GoogleFmd => "Google Find My Device tag",
            Kind::None => "-",
        }
    }
    pub fn short(self) -> &'static str {
        match self {
            Kind::FindMy => "Find My",
            Kind::Tile => "Tile",
            Kind::Chipolo => "Chipolo",
            Kind::SmartTag => "SmartTag",
            Kind::GoogleFmd => "Google",
            Kind::None => "-",
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Detection {
    pub kind: Kind,
    /// Find My: the offline-finding frame (an accessory away from its owner's devices).
    pub separated: bool,
    /// Find My: the status byte (-1 none); shown, not interpreted.
    pub status: i32,
    /// Google: the frame type that says the tag is away from its owner.
    pub unwanted_protection: bool,
}

const APPLE: u32 = 0x004C;
const OFFLINE_FINDING: u8 = 0x12;
const FIND_MY_LEN: u8 = 25;

fn kind_of_uuid(u: u32) -> Kind {
    match u {
        0xFEED | 0xFD84 => Kind::Tile,
        0xFE33 => Kind::Chipolo,
        0xFD5A => Kind::SmartTag,
        _ => Kind::None,
    }
}

/// Looks at the AD structures of an AdvData / ScanRspData block.
pub fn detect(ad: &[u8]) -> Option<Detection> {
    let mut out = Detection {
        status: -1,
        ..Detection::default()
    };
    let n = ad.len();
    let mut i = 0;
    while i < n {
        let len = ad[i] as usize;
        if len == 0 || i + 1 + len > n {
            break;
        }
        let typ = ad[i + 1];
        let d = &ad[i + 2..i + 1 + len];
        let dl = d.len();
        if typ == 0xFF && dl >= 2 {
            let company = u32::from(d[0]) | u32::from(d[1]) << 8;
            if company == APPLE
                && dl >= 4
                && d[2] == OFFLINE_FINDING
                && d[3] == FIND_MY_LEN
                && dl >= 4 + FIND_MY_LEN as usize
            {
                out.kind = Kind::FindMy;
                out.separated = true;
                out.status = i32::from(d[4]);
            }
        } else if typ == 0x02 || typ == 0x03 {
            for k in (0..dl / 2 * 2).step_by(2) {
                let kd = kind_of_uuid(u32::from(d[k]) | u32::from(d[k + 1]) << 8);
                if kd != Kind::None && out.kind == Kind::None {
                    out.kind = kd;
                }
            }
        } else if typ == 0x16 && dl >= 2 {
            let u = u32::from(d[0]) | u32::from(d[1]) << 8;
            let kd = kind_of_uuid(u);
            if kd != Kind::None && out.kind == Kind::None {
                out.kind = kd;
            }
            if u == 0xFEAA && dl >= 3 && (d[2] == 0x40 || d[2] == 0x41) && out.kind == Kind::None {
                out.kind = Kind::GoogleFmd;
                out.unwanted_protection = d[2] == 0x41;
            }
        }
        i += 1 + len;
    }
    (out.kind != Kind::None).then_some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kinds() {
        assert_eq!(detect(&[3, 3, 0xED, 0xFE]).unwrap().kind, Kind::Tile);
        assert_eq!(
            detect(&[5, 0x16, 0xAA, 0xFE, 0x41, 0]).unwrap().kind,
            Kind::GoogleFmd
        );
        // an Eddystone URL frame is not a tracker
        assert!(detect(&[5, 0x16, 0xAA, 0xFE, 0x10, 0]).is_none());
        let mut fm = vec![30, 0xFF, 0x4C, 0x00, 0x12, 0x19, 0x10];
        fm.extend([0u8; 24]);
        let d = detect(&fm).unwrap();
        assert!(d.kind == Kind::FindMy && d.separated && d.status == 0x10);
        assert!(detect(&[]).is_none() && detect(&[9, 1]).is_none());
    }
}
