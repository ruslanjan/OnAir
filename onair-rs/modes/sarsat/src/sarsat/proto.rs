// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! COSPAS-SARSAT 406 MHz first-generation beacon message layer (C/S T.001, public document), port of
//! `core/src/sarsat/sarsat_proto.cpp`.
//!
//! A burst is 24 sync bits (15 bit-sync ones, 9 frame-sync bits) and a 112 bit (short) or 144 bit (long) message. Bits are numbered
//! from 1 as in the specification; the arrays hold bit n at index n-1. Bits 25-85 are protected by the 21 bit BCH(82,61) check in
//! 86-106; a long message has a second field of bits 107-132 with the 12 bit BCH(38,26) check in 133-144.

use crate::util::bits_hex;
use std::collections::HashMap;
use std::sync::LazyLock;

pub const SHORT_BITS: usize = 112;
pub const LONG_BITS: usize = 144;
pub const SYNC_BITS: usize = 24;
pub const BIT_RATE: f64 = 400.0;
/// Frame sync (bits 16-24): normal operation and self-test.
pub const FRAME_SYNC_NORMAL: u64 = 0x02F;
pub const FRAME_SYNC_TEST: u64 = 0x0D0;

const GEN1: u32 = 0x26_D9E3; // BCH(82,61)
const GEN2: u32 = 0x1539; // BCH(38,26)

/// Bits first..=last (1-based, MSB first); bits past the end read 0.
pub fn get(b: &[u8], first: usize, last: usize) -> u64 {
    let mut v = 0u64;
    for i in first..=last {
        v = v << 1 | b.get(i - 1).map_or(0, |x| (x & 1) as u64);
    }
    v
}

pub fn put(b: &mut [u8], first: usize, last: usize, mut v: u64) {
    for i in (first..=last).rev() {
        if let Some(x) = b.get_mut(i - 1) {
            *x = (v & 1) as u8;
        }
        v >>= 1;
    }
}

/// Remainder of bits first..=last divided by the generator of `degree`.
pub fn bch_remainder(bits: &[u8], first: usize, last: usize, poly: u32, degree: u32) -> u32 {
    let mut rem = 0u32;
    for i in first..=last {
        rem = rem << 1 | bits.get(i - 1).map_or(0, |x| (x & 1) as u32);
        if rem >> degree & 1 != 0 {
            rem ^= poly;
        }
    }
    rem & ((1u32 << degree) - 1)
}

/// Syndrome table of a shortened BCH code: error positions for every pattern of up to t errors.
struct Bch {
    poly: u32,
    deg: u32,
    n: usize,
    tab: HashMap<u32, u32>,
}

impl Bch {
    fn new(poly: u32, deg: u32, n: usize, t: usize) -> Self {
        let single: Vec<u32> = (0..n)
            .map(|j| {
                let mut w = vec![0u8; n];
                w[j] = 1;
                bch_remainder(&w, 1, n, poly, deg)
            })
            .collect();
        let mut tab = HashMap::new();
        for a in 0..n {
            tab.insert(single[a], 1 << 24 | a as u32);
            if t < 2 {
                continue;
            }
            for b in a + 1..n {
                let s2 = single[a] ^ single[b];
                tab.entry(s2)
                    .or_insert(2 << 24 | a as u32 | (b as u32) << 8);
                if t < 3 {
                    continue;
                }
                for (c, sc) in single.iter().enumerate().skip(b + 1) {
                    tab.entry(s2 ^ sc)
                        .or_insert(3 << 24 | a as u32 | (b as u32) << 8 | (c as u32) << 16);
                }
            }
        }
        Bch { poly, deg, n, tab }
    }
    /// Repairs the code word bits first .. first+n-1: the bits repaired, None when it cannot.
    fn correct(&self, bits: &mut [u8], first: usize) -> Option<usize> {
        if bits.len() < first - 1 + self.n {
            return None;
        }
        let s = bch_remainder(bits, first, first + self.n - 1, self.poly, self.deg);
        if s == 0 {
            return Some(0);
        }
        let e = *self.tab.get(&s)?;
        let cnt = (e >> 24) as usize;
        for k in 0..cnt {
            let p = (e >> (8 * k) & 0xFF) as usize;
            bits[first - 1 + p] ^= 1;
        }
        Some(cnt)
    }
}

static BCH1: LazyLock<Bch> = LazyLock::new(|| Bch::new(GEN1, 21, 82, 3));
static BCH2: LazyLock<Bch> = LazyLock::new(|| Bch::new(GEN2, 12, 38, 2));

/// Only the BCH-1 repair (bits 25-106 in place): the bits repaired, None when the word cannot be repaired.
pub fn bch1_correct(bits: &mut [u8]) -> Option<usize> {
    if bits.len() < SHORT_BITS {
        return None;
    }
    BCH1.correct(bits, 25)
}

const MID: &[(u16, u16, &str)] = &[
    (201, 201, "Albania"),
    (202, 202, "Andorra"),
    (203, 203, "Austria"),
    (204, 204, "Portugal (Azores)"),
    (205, 205, "Belgium"),
    (206, 206, "Belarus"),
    (207, 207, "Bulgaria"),
    (208, 208, "Vatican"),
    (209, 210, "Cyprus"),
    (211, 211, "Germany"),
    (212, 212, "Cyprus"),
    (213, 213, "Georgia"),
    (214, 214, "Moldova"),
    (215, 215, "Malta"),
    (216, 216, "Armenia"),
    (218, 218, "Germany"),
    (219, 220, "Denmark"),
    (224, 225, "Spain"),
    (226, 228, "France"),
    (229, 229, "Malta"),
    (230, 230, "Finland"),
    (231, 231, "Faroe Islands"),
    (232, 235, "United Kingdom"),
    (236, 236, "Gibraltar"),
    (237, 237, "Greece"),
    (238, 238, "Croatia"),
    (239, 241, "Greece"),
    (242, 242, "Morocco"),
    (243, 243, "Hungary"),
    (244, 246, "Netherlands"),
    (247, 247, "Italy"),
    (248, 249, "Malta"),
    (250, 250, "Ireland"),
    (251, 251, "Iceland"),
    (252, 252, "Liechtenstein"),
    (253, 253, "Luxembourg"),
    (254, 254, "Monaco"),
    (255, 255, "Portugal (Madeira)"),
    (256, 256, "Malta"),
    (257, 259, "Norway"),
    (261, 261, "Poland"),
    (262, 262, "Montenegro"),
    (263, 263, "Portugal"),
    (264, 264, "Romania"),
    (265, 266, "Sweden"),
    (267, 267, "Slovakia"),
    (268, 268, "San Marino"),
    (269, 269, "Switzerland"),
    (270, 270, "Czechia"),
    (271, 271, "Turkey"),
    (272, 272, "Ukraine"),
    (273, 273, "Russia"),
    (274, 274, "North Macedonia"),
    (275, 275, "Latvia"),
    (276, 276, "Estonia"),
    (277, 277, "Lithuania"),
    (278, 278, "Slovenia"),
    (279, 279, "Serbia"),
    (301, 301, "Anguilla"),
    (303, 303, "USA (Alaska)"),
    (304, 305, "Antigua and Barbuda"),
    (306, 306, "Netherlands Antilles"),
    (307, 307, "Aruba"),
    (308, 309, "Bahamas"),
    (310, 310, "Bermuda"),
    (311, 311, "Bahamas"),
    (312, 312, "Belize"),
    (314, 314, "Barbados"),
    (316, 316, "Canada"),
    (319, 319, "Cayman Islands"),
    (321, 321, "Costa Rica"),
    (323, 323, "Cuba"),
    (325, 325, "Dominica"),
    (327, 327, "Dominican Republic"),
    (329, 329, "Guadeloupe"),
    (330, 330, "Grenada"),
    (331, 331, "Greenland"),
    (332, 332, "Guatemala"),
    (334, 334, "Honduras"),
    (336, 336, "Haiti"),
    (338, 338, "USA"),
    (339, 339, "Jamaica"),
    (341, 341, "Saint Kitts and Nevis"),
    (343, 343, "Saint Lucia"),
    (345, 345, "Mexico"),
    (347, 347, "Martinique"),
    (348, 348, "Montserrat"),
    (350, 350, "Nicaragua"),
    (351, 354, "Panama"),
    (358, 358, "Puerto Rico"),
    (361, 361, "Saint Pierre and Miquelon"),
    (362, 362, "Trinidad and Tobago"),
    (364, 364, "Turks and Caicos"),
    (366, 369, "USA"),
    (370, 373, "Panama"),
    (375, 377, "Saint Vincent"),
    (378, 378, "British Virgin Islands"),
    (379, 379, "US Virgin Islands"),
    (401, 401, "Afghanistan"),
    (403, 403, "Saudi Arabia"),
    (405, 405, "Bangladesh"),
    (408, 408, "Bahrain"),
    (410, 410, "Bhutan"),
    (412, 414, "China"),
    (416, 416, "Taiwan"),
    (417, 417, "Sri Lanka"),
    (419, 419, "India"),
    (422, 422, "Iran"),
    (423, 423, "Azerbaijan"),
    (425, 425, "Iraq"),
    (428, 428, "Israel"),
    (431, 432, "Japan"),
    (434, 434, "Turkmenistan"),
    (436, 436, "Kazakhstan"),
    (437, 437, "Uzbekistan"),
    (438, 438, "Jordan"),
    (440, 441, "South Korea"),
    (443, 443, "Palestine"),
    (445, 445, "North Korea"),
    (447, 447, "Kuwait"),
    (450, 450, "Lebanon"),
    (451, 451, "Kyrgyzstan"),
    (453, 453, "Macao"),
    (455, 455, "Maldives"),
    (457, 457, "Mongolia"),
    (459, 459, "Nepal"),
    (461, 461, "Oman"),
    (463, 463, "Pakistan"),
    (466, 466, "Qatar"),
    (468, 468, "Syria"),
    (470, 471, "United Arab Emirates"),
    (472, 472, "Tajikistan"),
    (473, 475, "Yemen"),
    (477, 477, "Hong Kong"),
    (478, 478, "Bosnia and Herzegovina"),
    (503, 503, "Australia"),
    (506, 506, "Myanmar"),
    (508, 508, "Brunei"),
    (510, 510, "Micronesia"),
    (511, 511, "Palau"),
    (512, 512, "New Zealand"),
    (514, 515, "Cambodia"),
    (516, 516, "Christmas Island"),
    (518, 518, "Cook Islands"),
    (520, 520, "Fiji"),
    (523, 523, "Cocos Islands"),
    (525, 525, "Indonesia"),
    (529, 529, "Kiribati"),
    (531, 531, "Laos"),
    (533, 533, "Malaysia"),
    (536, 536, "Northern Mariana Islands"),
    (538, 538, "Marshall Islands"),
    (540, 540, "New Caledonia"),
    (542, 542, "Niue"),
    (544, 544, "Nauru"),
    (546, 546, "French Polynesia"),
    (548, 548, "Philippines"),
    (553, 553, "Papua New Guinea"),
    (555, 555, "Pitcairn"),
    (557, 557, "Solomon Islands"),
    (559, 559, "American Samoa"),
    (561, 561, "Samoa"),
    (563, 566, "Singapore"),
    (567, 567, "Thailand"),
    (570, 570, "Tonga"),
    (572, 572, "Tuvalu"),
    (574, 574, "Vietnam"),
    (576, 577, "Vanuatu"),
    (578, 578, "Wallis and Futuna"),
    (601, 601, "South Africa"),
    (603, 603, "Angola"),
    (605, 605, "Algeria"),
    (609, 609, "Burundi"),
    (610, 610, "Benin"),
    (611, 611, "Botswana"),
    (612, 612, "Central African Republic"),
    (613, 613, "Cameroon"),
    (615, 615, "Congo"),
    (616, 616, "Comoros"),
    (617, 617, "Cabo Verde"),
    (619, 619, "Ivory Coast"),
    (620, 620, "Comoros"),
    (621, 621, "Djibouti"),
    (622, 622, "Egypt"),
    (624, 624, "Ethiopia"),
    (625, 625, "Eritrea"),
    (626, 626, "Gabon"),
    (627, 627, "Ghana"),
    (629, 629, "Gambia"),
    (630, 630, "Guinea-Bissau"),
    (631, 631, "Equatorial Guinea"),
    (632, 632, "Guinea"),
    (633, 633, "Burkina Faso"),
    (634, 634, "Kenya"),
    (636, 637, "Liberia"),
    (638, 638, "South Sudan"),
    (642, 642, "Libya"),
    (644, 644, "Lesotho"),
    (645, 645, "Mauritius"),
    (647, 647, "Madagascar"),
    (649, 649, "Mali"),
    (650, 650, "Mozambique"),
    (654, 654, "Mauritania"),
    (655, 655, "Malawi"),
    (656, 656, "Niger"),
    (657, 657, "Nigeria"),
    (659, 659, "Namibia"),
    (660, 660, "Reunion"),
    (661, 661, "Rwanda"),
    (662, 662, "Sudan"),
    (663, 663, "Senegal"),
    (664, 664, "Seychelles"),
    (665, 665, "Saint Helena"),
    (666, 666, "Somalia"),
    (667, 667, "Sierra Leone"),
    (668, 668, "Sao Tome and Principe"),
    (669, 669, "Eswatini"),
    (670, 670, "Chad"),
    (671, 671, "Togo"),
    (672, 672, "Tunisia"),
    (674, 675, "Tanzania"),
    (676, 676, "DR Congo"),
    (677, 677, "Tanzania"),
    (678, 678, "Zambia"),
    (679, 679, "Zimbabwe"),
    (701, 701, "Argentina"),
    (710, 710, "Brazil"),
    (720, 720, "Bolivia"),
    (725, 725, "Chile"),
    (730, 730, "Colombia"),
    (735, 735, "Ecuador"),
    (740, 740, "Falkland Islands"),
    (745, 745, "French Guiana"),
    (750, 750, "Guyana"),
    (755, 755, "Paraguay"),
    (760, 760, "Peru"),
    (765, 765, "Suriname"),
    (770, 770, "Uruguay"),
    (775, 775, "Venezuela"),
];

/// The country of a maritime identification digit set, "" when unknown.
pub fn country_of_mid(mid: i32) -> &'static str {
    MID.iter()
        .find(|(a, b, _)| mid >= *a as i32 && mid <= *b as i32)
        .map_or("", |r| r.2)
}

const BAUDOT: &[(char, u8)] = &[
    ('A', 0x38),
    ('B', 0x33),
    ('C', 0x2E),
    ('D', 0x32),
    ('E', 0x30),
    ('F', 0x36),
    ('G', 0x2B),
    ('H', 0x25),
    ('I', 0x2C),
    ('J', 0x3A),
    ('K', 0x3E),
    ('L', 0x29),
    ('M', 0x27),
    ('N', 0x26),
    ('O', 0x23),
    ('P', 0x2D),
    ('Q', 0x3D),
    ('R', 0x2A),
    ('S', 0x34),
    ('T', 0x21),
    ('U', 0x3C),
    ('V', 0x2F),
    ('W', 0x39),
    ('X', 0x37),
    ('Y', 0x35),
    ('Z', 0x31),
    ('0', 0x0D),
    ('1', 0x1D),
    ('2', 0x19),
    ('3', 0x10),
    ('4', 0x0A),
    ('5', 0x01),
    ('6', 0x15),
    ('7', 0x1C),
    ('8', 0x0C),
    ('9', 0x03),
    (' ', 0x24),
    ('-', 0x18),
    ('/', 0x17),
];

fn standard_location(code: u64) -> bool {
    matches!(code, 2..=7 | 12 | 14)
}

/// Text packed as the 6 bit modified Baudot of the user protocols (n characters).
pub fn baudot_pack(s: &str, n: usize) -> u64 {
    let chars: Vec<char> = s.chars().map(|c| c.to_ascii_uppercase()).collect();
    let mut v = 0u64;
    for i in 0..n {
        let c = chars.get(i).copied().unwrap_or(' ');
        let code = BAUDOT.iter().find(|e| e.0 == c).map_or(0x24, |e| e.1);
        v = v << 6 | code as u64;
    }
    v
}

pub fn baudot_unpack(v: u64, n: usize) -> String {
    (0..n)
        .rev()
        .map(|i| {
            let code = (v >> (6 * i) & 0x3F) as u8;
            BAUDOT.iter().find(|e| e.1 == code).map_or('?', |e| e.0)
        })
        .collect()
}

/// The 5 bit shortened Baudot of the aircraft operator designator (letters only, the leading 1 dropped).
pub fn baudot5_unpack(v: u64, n: usize) -> String {
    (0..n)
        .rev()
        .map(|i| {
            let code = 0x20 | (v >> (5 * i) & 0x1F) as u8;
            BAUDOT
                .iter()
                .find(|e| e.1 == code && e.0.is_ascii_uppercase())
                .map_or('?', |e| e.0)
        })
        .collect()
}

/// The protocol name and the beacon type of a protocol code.
pub fn protocol_name(user: bool, code: u64) -> (String, &'static str) {
    let (n, t): (String, &str) = if user {
        match code {
            0 => ("Orbitography".into(), "Test"),
            1 => ("Aviation user".into(), "ELT"),
            2 => ("Maritime user".into(), "EPIRB"),
            3 => ("Serial user".into(), "?"),
            4 => ("National user".into(), "?"),
            6 => ("Radio call sign user".into(), "EPIRB"),
            7 => ("Test user".into(), "Test"),
            _ => (format!("User protocol {code}"), "?"),
        }
    } else {
        match code {
            2 => ("EPIRB, MMSI and location".into(), "EPIRB"),
            3 => ("ELT, aircraft address and location".into(), "ELT"),
            4 => ("ELT, serial and location".into(), "ELT"),
            5 => ("ELT, aircraft operator and location".into(), "ELT"),
            6 => ("EPIRB, serial and location".into(), "EPIRB"),
            7 => ("PLB, serial and location".into(), "PLB"),
            8 => ("ELT, national location".into(), "ELT"),
            9 => ("ELT-DT location".into(), "ELT-DT"),
            10 => ("EPIRB, national location".into(), "EPIRB"),
            11 => ("PLB, national location".into(), "PLB"),
            12 => ("Ship security (SSAS)".into(), "Ship security"),
            14 => ("Location test".into(), "Test"),
            15 => ("National location test".into(), "Test"),
            _ => (format!("Location protocol {code}"), "?"),
        }
    };
    (n, t)
}

/// A decoded beacon message (first or second generation).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Beacon {
    pub valid: bool,
    pub long_msg: bool,
    pub user_proto: bool,
    pub self_test: bool,
    pub mid: i32,
    pub country: String,
    pub proto_code: i32,
    pub proto_name: String,
    pub beacon_type: String,
    /// 15 hex ID (first generation) or 23 hex ID (second generation).
    pub hex_id: String,
    pub id_text: String,
    pub has_pos: bool,
    pub fine: bool,
    pub lat: f64,
    pub lon: f64,
    pub pos_precision_deg: f64,
    pub homing: bool,
    pub bch2_present: bool,
    pub bch2_ok: bool,
    pub corrected: i32,
    pub repair_margin: f32,
    pub repair_cost: f32,
    pub raw_hex: String,
    pub rx_hex: String,
    pub fixed_bits: Vec<i32>,
    pub second: bool,
    pub tac: i32,
    pub serial: i32,
    pub rls: bool,
    pub test_proto: bool,
    pub rot_id: i32,
}

/// The sync bits 1-24 as the specification gives them.
pub fn sync_bits(self_test: bool) -> Vec<u8> {
    let mut b = vec![1u8; SYNC_BITS];
    put(
        &mut b,
        16,
        24,
        if self_test {
            FRAME_SYNC_TEST
        } else {
            FRAME_SYNC_NORMAL
        },
    );
    b
}

/// Checks and (up to 3 / 2 bit errors) repairs bits in place, then reads the message. The sync bits are not checked here.
pub fn decode(bits: &mut [u8]) -> Option<Beacon> {
    if bits.len() < SHORT_BITS {
        return None;
    }
    let c1 = BCH1.correct(bits, 25)?;
    let mut o = Beacon {
        corrected: c1 as i32,
        valid: true,
        long_msg: bits[24] != 0,
        ..Beacon::default()
    };
    if o.long_msg && bits.len() < LONG_BITS {
        return None;
    }
    o.self_test = get(bits, 16, 24) == FRAME_SYNC_TEST;
    o.user_proto = bits[25] != 0;
    o.mid = get(bits, 27, 36) as i32;
    o.country = country_of_mid(o.mid).to_string();
    {
        // the 15 hex ID: bits 26-85, with the position of a standard location protocol at its default value (C/S T.001 3.3)
        let mut id = bits[..85].to_vec();
        let pc = get(bits, 37, 40);
        if !o.user_proto && standard_location(pc) {
            put(&mut id, 65, 85, 0);
            put(&mut id, 66, 74, 511);
            put(&mut id, 76, 85, 1023);
        } else if !o.user_proto && pc == 9 {
            // ELT-DT: the PDF-1 position is not part of the identity
            put(&mut id, 67, 85, 0);
            put(&mut id, 68, 75, 255);
            put(&mut id, 77, 85, 511);
        }
        o.hex_id = bits_hex(&id, 25, 60);
    }
    {
        // the 121.5 MHz homing flag (C/S T.001 A3.3.2.2)
        let pc = if o.user_proto {
            get(bits, 37, 39)
        } else {
            get(bits, 37, 40)
        };
        if o.user_proto {
            o.homing = pc != 0 && get(bits, 84, 85) == 1;
        } else if pc == 13 {
            o.homing = o.long_msg && bits[107] != 0;
        } else if pc != 9 {
            o.homing = o.long_msg && bits[111] != 0;
        }
    }
    if o.long_msg {
        o.bch2_present = true;
        let c2 = BCH2.correct(bits, 107);
        o.bch2_ok = c2.is_some();
        if let Some(c) = c2 {
            o.corrected += c as i32;
        }
    }
    if o.user_proto {
        o.proto_code = get(bits, 37, 39) as i32;
        let (n, t) = protocol_name(true, o.proto_code as u64);
        o.proto_name = n;
        o.beacon_type = t.into();
        o.id_text = match o.proto_code {
            1 => format!("aircraft marking {}", baudot_unpack(get(bits, 40, 81), 7)),
            2 => format!(
                "call sign / MMSI digits {}, beacon {}",
                baudot_unpack(get(bits, 40, 75), 6),
                baudot_unpack(get(bits, 76, 81), 1)
            ),
            3 => {
                let ty = get(bits, 40, 42);
                o.beacon_type = match ty {
                    0 | 1 | 3 => "ELT",
                    2 | 4 => "EPIRB",
                    6 => "PLB",
                    _ => "?",
                }
                .into();
                let tn = match ty {
                    0 => "ELT",
                    1 => "ELT (aircraft operator)",
                    3 => "ELT (24-bit address)",
                    2 => "float-free EPIRB",
                    4 => "EPIRB (not float-free)",
                    6 => "PLB",
                    _ => "type unknown",
                };
                format!("{tn}, serial field {}", bits_hex(bits, 43, 30))
            }
            _ => format!("identification field {}", bits_hex(bits, 39, 46)),
        };
        return Some(o);
    }
    o.proto_code = get(bits, 37, 40) as i32;
    let (n, t) = protocol_name(false, o.proto_code as u64);
    o.proto_name = n;
    o.beacon_type = t.into();
    match o.proto_code {
        2 => {
            o.id_text = format!(
                "MMSI {:03}{:06}, beacon {}",
                o.mid,
                get(bits, 41, 60),
                get(bits, 61, 64)
            );
        }
        4 | 6 | 7 => {
            o.id_text = format!(
                "certificate {}, serial {}",
                get(bits, 41, 50),
                get(bits, 51, 64)
            );
        }
        5 => {
            o.id_text = format!(
                "operator {}, serial {}",
                baudot5_unpack(get(bits, 41, 55), 3),
                get(bits, 56, 64)
            );
        }
        3 => o.id_text = format!("aircraft address {:06X}", get(bits, 41, 64)),
        9 => {
            decode_elt_dt(bits, &mut o);
            return Some(o);
        }
        _ => o.id_text = format!("identification field {}", bits_hex(bits, 40, 24)),
    }
    if standard_location(o.proto_code as u64) {
        let lat_u = get(bits, 66, 74);
        let lon_u = get(bits, 76, 85);
        if lat_u <= 360 && lon_u <= 720 {
            o.has_pos = true;
            o.lat = if bits[64] != 0 { -1.0 } else { 1.0 } * lat_u as f64 * 0.25;
            o.lon = if bits[74] != 0 { -1.0 } else { 1.0 } * lon_u as f64 * 0.25;
            o.pos_precision_deg = 0.125;
            if o.long_msg && o.bch2_ok {
                // A3.3.5.4: bit 113 sign, 114-118 minutes, 119-122 seconds in 4 s steps (1111 default); 123-132 the same for longitude
                let (lm, ls) = (get(bits, 114, 118), get(bits, 119, 122));
                let (om, os) = (get(bits, 124, 128), get(bits, 129, 132));
                if lm <= 30 && ls <= 14 && om <= 30 && os <= 14 {
                    let dl = lm as f64 / 60.0 + ls as f64 * 4.0 / 3600.0;
                    let dn = om as f64 / 60.0 + os as f64 * 4.0 / 3600.0;
                    o.lat += if bits[112] != 0 { dl } else { -dl };
                    o.lon += if bits[122] != 0 { dn } else { -dn };
                    o.fine = true;
                    o.pos_precision_deg = 2.0 / 3600.0;
                }
            }
        }
    }
    Some(o)
}

/// ELT(DT) location protocol, C/S T.001 Issue 4 Rev. 7 A3.3.8.
fn decode_elt_dt(bits: &[u8], o: &mut Beacon) {
    let id_type = get(bits, 41, 42);
    let idv = get(bits, 43, 66) as u32;
    let cancel = get(bits, 67, 75) == 0x1FA
        && get(bits, 76, 85) == 0x3FA
        && (!o.long_msg || (get(bits, 107, 114) == 0x3C && get(bits, 115, 132) == 0x1E0F0));
    o.id_text = if idv == 0 || idv == 0xFF_FFFF {
        format!(
            "ELT(DT) location test (bits 43-66 all {})",
            if idv != 0 { 1 } else { 0 }
        )
    } else {
        match id_type {
            0 => format!("aircraft address {idv:06X}"),
            1 => format!(
                "aircraft operator {}, serial {} (bits 43-66 {idv:06X})",
                baudot5_unpack((idv >> 9) as u64, 3),
                idv & 0x1FF
            ),
            2 => format!(
                "certificate {}, serial {} (bits 43-66 {idv:06X})",
                idv >> 14,
                idv & 0x3FFF
            ),
            _ => format!("identity type 11 (reserved), bits 43-66 {idv:06X}"),
        }
    };
    if idv == 0 || idv == 0xFF_FFFF {
        o.beacon_type = "Test".into();
    }
    if cancel {
        o.id_text
            .push_str(", cancellation message (alert cancelled)");
        return;
    }
    let lat_u = get(bits, 68, 75);
    let lon_u = get(bits, 77, 85);
    let have_pos = lat_u <= 180 && lon_u <= 360;
    if have_pos {
        o.has_pos = true;
        o.lat = if bits[66] != 0 { -1.0 } else { 1.0 } * lat_u as f64 * 0.5;
        o.lon = if bits[75] != 0 { -1.0 } else { 1.0 } * lon_u as f64 * 0.5;
        o.pos_precision_deg = 0.25;
    }
    if o.long_msg && o.bch2_ok {
        const ACT: [&str; 4] = [
            "manual activation",
            "automatic activation by the beacon",
            "automatic activation by external means",
            "activation code 11 (spare)",
        ];
        const ALT: [&str; 16] = [
            "<=400 m",
            ">400 m",
            ">800 m",
            ">1200 m",
            ">1600 m",
            ">2200 m",
            ">2800 m",
            ">3400 m",
            ">4000 m",
            ">4800 m",
            ">5600 m",
            ">6600 m",
            ">7600 m",
            ">8800 m",
            ">10000 m",
            "not available",
        ];
        const FRESH: [&str; 4] = [
            "",
            "location more than 60 s old or default",
            "location 2-60 s old",
            "location current (<=2 s)",
        ];
        let fr = get(bits, 113, 114) as usize;
        let mut extra = format!(
            ", {}, altitude {}",
            ACT[get(bits, 107, 108) as usize & 3],
            ALT[get(bits, 109, 112) as usize & 15]
        );
        if fr == 0 {
            if get(bits, 115, 117) == 0 {
                extra += &format!(
                    ", aircraft operator {}",
                    baudot5_unpack(get(bits, 118, 132), 3)
                );
            } else {
                extra += &format!(", rotating field type {}", get(bits, 115, 117));
            }
        } else {
            extra += &format!(", {}", FRESH[fr & 3]);
            let (lm, ls) = (get(bits, 116, 119), get(bits, 120, 123));
            let (om, os) = (get(bits, 125, 128), get(bits, 129, 132));
            if have_pos && ls <= 14 && os <= 14 {
                let dl = lm as f64 / 60.0 + ls as f64 * 4.0 / 3600.0;
                let dn = om as f64 / 60.0 + os as f64 * 4.0 / 3600.0;
                o.lat += if bits[114] != 0 { dl } else { -dl };
                o.lon += if bits[123] != 0 { dn } else { -dn };
                o.fine = true;
                o.pos_precision_deg = 2.0 / 3600.0;
            }
        }
        o.id_text += &extra;
    }
}

/// What a test beacon sends.
#[derive(Clone, Debug)]
pub struct Spec {
    pub long_msg: bool,
    pub self_test: bool,
    pub user_proto: bool,
    pub mid: i32,
    pub proto_code: i32,
    /// Location protocols: bits 41-64.
    pub ident: u32,
    /// User protocols: bits 40-85.
    pub user_bits: u64,
    pub has_pos: bool,
    pub lat: f64,
    pub lon: f64,
    pub fine: bool,
    pub homing: bool,
}

impl Default for Spec {
    fn default() -> Self {
        Spec {
            long_msg: true,
            self_test: false,
            user_proto: false,
            mid: 245,
            proto_code: 2,
            ident: 0,
            user_bits: 0,
            has_pos: true,
            lat: 0.0,
            lon: 0.0,
            fine: true,
            homing: false,
        }
    }
}

/// The whole burst message: sync bits, data, both BCH checks.
pub fn encode(s: &Spec) -> Vec<u8> {
    let mut b = vec![0u8; if s.long_msg { LONG_BITS } else { SHORT_BITS }];
    b[..SYNC_BITS].copy_from_slice(&sync_bits(s.self_test));
    b[24] = s.long_msg as u8;
    b[25] = s.user_proto as u8;
    put(&mut b, 27, 36, s.mid as u64);
    if s.user_proto {
        put(&mut b, 37, 39, s.proto_code as u64);
        put(&mut b, 40, 85, s.user_bits);
    } else {
        put(&mut b, 37, 40, s.proto_code as u64);
        put(&mut b, 41, 64, s.ident as u64);
        put(&mut b, 65, 85, 0);
        put(&mut b, 66, 74, 511);
        put(&mut b, 76, 85, 1023);
        if s.has_pos && standard_location(s.proto_code as u64) {
            let la = s.lat.clamp(-90.0, 90.0);
            let lo = s.lon.clamp(-180.0, 180.0);
            let cu = (la.abs() / 0.25).round() as u64;
            let ou = (lo.abs() / 0.25).round() as u64;
            let cl = if la < 0.0 { -1.0 } else { 1.0 } * cu as f64 * 0.25;
            let co = if lo < 0.0 { -1.0 } else { 1.0 } * ou as f64 * 0.25;
            b[64] = (la < 0.0) as u8;
            put(&mut b, 66, 74, cu);
            b[74] = (lo < 0.0) as u8;
            put(&mut b, 76, 85, ou);
            if s.long_msg && s.fine {
                let (dl, dn) = (la - cl, lo - co);
                let tl = (dl.abs() * 3600.0 / 4.0).round() as u64;
                let tn = (dn.abs() * 3600.0 / 4.0).round() as u64;
                b[112] = (dl >= 0.0) as u8;
                put(&mut b, 114, 118, tl / 15);
                put(&mut b, 119, 122, tl % 15);
                b[122] = (dn >= 0.0) as u8;
                put(&mut b, 124, 128, tn / 15);
                put(&mut b, 129, 132, tn % 15);
            } else if s.long_msg {
                put(&mut b, 113, 122, 0x20F);
                put(&mut b, 123, 132, 0x20F);
            }
        } else if s.long_msg {
            put(&mut b, 113, 122, 0x20F);
            put(&mut b, 123, 132, 0x20F);
        }
        if s.long_msg && s.proto_code != 9 && s.proto_code != 13 {
            put(&mut b, 107, 110, 0xD);
            b[110] = 1;
            b[111] = s.homing as u8;
        }
    }
    {
        let mut w = b[..85].to_vec();
        w.resize(106, 0);
        let r = bch_remainder(&w, 25, 106, GEN1, 21);
        put(&mut b, 86, 106, r as u64);
    }
    if s.long_msg {
        if s.user_proto {
            put(&mut b, 113, 132, 0);
        }
        let mut w = b[..132].to_vec();
        w.resize(144, 0);
        let r = bch_remainder(&w, 107, 144, GEN2, 12);
        put(&mut b, 133, 144, r as u64);
    }
    b
}

/// The messages of the test signal, in the order it plays them (made-up beacons).
pub fn test_beacons() -> Vec<Spec> {
    vec![
        // EPIRB with an MMSI, long message with the fine position: off the Lithuanian coast
        Spec {
            proto_code: 2,
            mid: 277,
            ident: 123_456 << 4 | 3,
            lat: 55.7041,
            lon: 20.9873,
            fine: true,
            homing: true,
            ..Spec::default()
        },
        // PLB with a serial number, short message
        Spec {
            long_msg: false,
            proto_code: 7,
            mid: 366,
            ident: 0x1A5 << 14 | 4021,
            lat: 37.7749,
            lon: -122.4194,
            ..Spec::default()
        },
        // ELT with a 24 bit aircraft address, long: over the Baltic Sea
        Spec {
            proto_code: 3,
            mid: 211,
            ident: 0x3C_6444,
            lat: 54.1310,
            lon: 12.0950,
            fine: true,
            homing: true,
            ..Spec::default()
        },
        // a maritime user protocol beacon (no position), short
        Spec {
            long_msg: false,
            user_proto: true,
            proto_code: 2,
            mid: 219,
            user_bits: baudot_pack("OXTEST", 6) << 10 | baudot_pack("1", 1) << 4,
            has_pos: false,
            ..Spec::default()
        },
        // an EPIRB in the southern hemisphere, long
        Spec {
            proto_code: 6,
            mid: 512,
            ident: 0x2B7 << 14 | 777,
            lat: -36.8485,
            lon: 174.7633,
            fine: true,
            ..Spec::default()
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_and_bch() {
        for s in test_beacons() {
            let b = encode(&s);
            let mut c = b.clone();
            let o = decode(&mut c).expect("decodes");
            assert_eq!(o.corrected, 0);
            assert_eq!(o.mid, s.mid);
            assert_eq!(o.long_msg, s.long_msg);
            if s.has_pos {
                assert!(o.has_pos);
                let tol = if s.long_msg { 0.002 } else { 0.13 };
                assert!(
                    (o.lat - s.lat).abs() < tol && (o.lon - s.lon).abs() < tol,
                    "{o:?}"
                );
            }
            // 3 errors in BCH-1, 2 in BCH-2
            let mut e = b.clone();
            for p in [30, 60, 99] {
                e[p] ^= 1;
            }
            if s.long_msg {
                e[110] ^= 1;
                e[140] ^= 1;
            }
            let o2 = decode(&mut e).expect("repairs");
            assert_eq!(e, b);
            assert_eq!(o2.hex_id, o.hex_id);
            assert_eq!(o2.corrected, if s.long_msg { 5 } else { 3 });
        }
        let mut c = encode(&test_beacons()[0]);
        let o = decode(&mut c).unwrap();
        assert_eq!(o.country, "Lithuania");
        assert!(o.id_text.contains("MMSI 277123456"), "{}", o.id_text);
        assert!(o.homing && o.fine);
        let mut u = encode(&test_beacons()[3]);
        let o = decode(&mut u).unwrap();
        assert!(o.id_text.contains("OXTEST"), "{}", o.id_text);
        assert_eq!(o.country, "Denmark");
        assert_eq!(o.hex_id.len(), 15);
    }
}
