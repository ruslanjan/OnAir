// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MMSI and MID: the country of a Maritime Identification Digits number and the kind of station an MMSI belongs to
//! (port of core/src/marine/marine_mmsi.cpp, the table and `mmsiInfo`).

/// ITU Maritime Identification Digits (Appendix 43 of the Radio Regulations / ITU Operational Bulletin).
const MIDS: &[(u16, &str)] = &[
    (201, "Albania"),
    (202, "Andorra"),
    (203, "Austria"),
    (204, "Azores (Portugal)"),
    (205, "Belgium"),
    (206, "Belarus"),
    (207, "Bulgaria"),
    (208, "Vatican"),
    (209, "Cyprus"),
    (210, "Cyprus"),
    (211, "Germany"),
    (212, "Cyprus"),
    (213, "Georgia"),
    (214, "Moldova"),
    (215, "Malta"),
    (216, "Armenia"),
    (218, "Germany"),
    (219, "Denmark"),
    (220, "Denmark"),
    (224, "Spain"),
    (225, "Spain"),
    (226, "France"),
    (227, "France"),
    (228, "France"),
    (229, "Malta"),
    (230, "Finland"),
    (231, "Faroe Islands (Denmark)"),
    (232, "United Kingdom"),
    (233, "United Kingdom"),
    (234, "United Kingdom"),
    (235, "United Kingdom"),
    (236, "Gibraltar"),
    (237, "Greece"),
    (238, "Croatia"),
    (239, "Greece"),
    (240, "Greece"),
    (241, "Greece"),
    (242, "Morocco"),
    (243, "Hungary"),
    (244, "Netherlands"),
    (245, "Netherlands"),
    (246, "Netherlands"),
    (247, "Italy"),
    (248, "Malta"),
    (249, "Malta"),
    (250, "Ireland"),
    (251, "Iceland"),
    (252, "Liechtenstein"),
    (253, "Luxembourg"),
    (254, "Monaco"),
    (255, "Madeira (Portugal)"),
    (256, "Malta"),
    (257, "Norway"),
    (258, "Norway"),
    (259, "Norway"),
    (261, "Poland"),
    (262, "Montenegro"),
    (263, "Portugal"),
    (264, "Romania"),
    (265, "Sweden"),
    (266, "Sweden"),
    (267, "Slovakia"),
    (268, "San Marino"),
    (269, "Switzerland"),
    (270, "Czech Republic"),
    (271, "Turkey"),
    (272, "Ukraine"),
    (273, "Russia"),
    (274, "North Macedonia"),
    (275, "Latvia"),
    (276, "Estonia"),
    (277, "Lithuania"),
    (278, "Slovenia"),
    (279, "Serbia"),
    (301, "Anguilla (UK)"),
    (303, "Alaska (USA)"),
    (304, "Antigua and Barbuda"),
    (305, "Antigua and Barbuda"),
    (306, "Netherlands Antilles"),
    (307, "Aruba"),
    (308, "Bahamas"),
    (309, "Bahamas"),
    (310, "Bermuda"),
    (311, "Bahamas"),
    (312, "Belize"),
    (314, "Barbados"),
    (316, "Canada"),
    (319, "Cayman Islands"),
    (321, "Costa Rica"),
    (323, "Cuba"),
    (325, "Dominica"),
    (327, "Dominican Republic"),
    (329, "Guadeloupe (France)"),
    (330, "Grenada"),
    (331, "Greenland (Denmark)"),
    (332, "Guatemala"),
    (334, "Honduras"),
    (336, "Haiti"),
    (338, "United States"),
    (339, "Jamaica"),
    (341, "Saint Kitts and Nevis"),
    (343, "Saint Lucia"),
    (345, "Mexico"),
    (347, "Martinique (France)"),
    (348, "Montserrat (UK)"),
    (350, "Nicaragua"),
    (351, "Panama"),
    (352, "Panama"),
    (353, "Panama"),
    (354, "Panama"),
    (355, "Panama"),
    (356, "Panama"),
    (357, "Panama"),
    (358, "Puerto Rico (USA)"),
    (359, "El Salvador"),
    (361, "Saint Pierre and Miquelon (France)"),
    (362, "Trinidad and Tobago"),
    (364, "Turks and Caicos Islands (UK)"),
    (366, "United States"),
    (367, "United States"),
    (368, "United States"),
    (369, "United States"),
    (370, "Panama"),
    (371, "Panama"),
    (372, "Panama"),
    (373, "Panama"),
    (374, "Panama"),
    (375, "Saint Vincent and the Grenadines"),
    (376, "Saint Vincent and the Grenadines"),
    (377, "Saint Vincent and the Grenadines"),
    (378, "British Virgin Islands (UK)"),
    (379, "US Virgin Islands (USA)"),
    (401, "Afghanistan"),
    (403, "Saudi Arabia"),
    (405, "Bangladesh"),
    (408, "Bahrain"),
    (410, "Bhutan"),
    (412, "China"),
    (413, "China"),
    (414, "China"),
    (416, "Taiwan"),
    (417, "Sri Lanka"),
    (419, "India"),
    (422, "Iran"),
    (423, "Azerbaijan"),
    (425, "Iraq"),
    (428, "Israel"),
    (431, "Japan"),
    (432, "Japan"),
    (434, "Turkmenistan"),
    (436, "Kazakhstan"),
    (437, "Uzbekistan"),
    (438, "Jordan"),
    (440, "South Korea"),
    (441, "South Korea"),
    (443, "Palestine"),
    (445, "North Korea"),
    (447, "Kuwait"),
    (450, "Lebanon"),
    (451, "Kyrgyzstan"),
    (453, "Macao (China)"),
    (455, "Maldives"),
    (457, "Mongolia"),
    (459, "Nepal"),
    (461, "Oman"),
    (463, "Pakistan"),
    (466, "Qatar"),
    (468, "Syria"),
    (470, "United Arab Emirates"),
    (471, "United Arab Emirates"),
    (472, "Tajikistan"),
    (473, "Yemen"),
    (475, "Yemen"),
    (477, "Hong Kong (China)"),
    (478, "Bosnia and Herzegovina"),
    (501, "Adelie Land (France)"),
    (503, "Australia"),
    (506, "Myanmar"),
    (508, "Brunei"),
    (510, "Micronesia"),
    (511, "Palau"),
    (512, "New Zealand"),
    (514, "Cambodia"),
    (515, "Cambodia"),
    (516, "Christmas Island (Australia)"),
    (518, "Cook Islands"),
    (520, "Fiji"),
    (523, "Cocos Islands (Australia)"),
    (525, "Indonesia"),
    (529, "Kiribati"),
    (531, "Laos"),
    (533, "Malaysia"),
    (536, "Northern Mariana Islands (USA)"),
    (538, "Marshall Islands"),
    (540, "New Caledonia (France)"),
    (542, "Niue"),
    (544, "Nauru"),
    (546, "French Polynesia"),
    (548, "Philippines"),
    (553, "Papua New Guinea"),
    (555, "Pitcairn Island (UK)"),
    (557, "Solomon Islands"),
    (559, "American Samoa (USA)"),
    (561, "Samoa"),
    (563, "Singapore"),
    (564, "Singapore"),
    (565, "Singapore"),
    (566, "Singapore"),
    (567, "Thailand"),
    (570, "Tonga"),
    (572, "Tuvalu"),
    (574, "Vietnam"),
    (576, "Vanuatu"),
    (577, "Vanuatu"),
    (578, "Wallis and Futuna (France)"),
    (601, "South Africa"),
    (603, "Angola"),
    (605, "Algeria"),
    (607, "Saint Paul and Amsterdam Islands (France)"),
    (608, "Ascension Island (UK)"),
    (609, "Burundi"),
    (610, "Benin"),
    (611, "Botswana"),
    (612, "Central African Republic"),
    (613, "Cameroon"),
    (615, "Congo"),
    (616, "Comoros"),
    (617, "Cape Verde"),
    (618, "Crozet Archipelago (France)"),
    (619, "Ivory Coast"),
    (620, "Comoros"),
    (621, "Djibouti"),
    (622, "Egypt"),
    (624, "Ethiopia"),
    (625, "Eritrea"),
    (626, "Gabon"),
    (627, "Ghana"),
    (629, "Gambia"),
    (630, "Guinea-Bissau"),
    (631, "Equatorial Guinea"),
    (632, "Guinea"),
    (633, "Burkina Faso"),
    (634, "Kenya"),
    (635, "Kerguelen Islands (France)"),
    (636, "Liberia"),
    (637, "Liberia"),
    (638, "South Sudan"),
    (642, "Libya"),
    (644, "Lesotho"),
    (645, "Mauritius"),
    (647, "Madagascar"),
    (649, "Mali"),
    (650, "Mozambique"),
    (654, "Mauritania"),
    (655, "Malawi"),
    (656, "Niger"),
    (657, "Nigeria"),
    (659, "Namibia"),
    (660, "Reunion (France)"),
    (661, "Rwanda"),
    (662, "Sudan"),
    (663, "Senegal"),
    (664, "Seychelles"),
    (665, "Saint Helena (UK)"),
    (666, "Somalia"),
    (667, "Sierra Leone"),
    (668, "Sao Tome and Principe"),
    (669, "Eswatini"),
    (670, "Chad"),
    (671, "Togo"),
    (672, "Tunisia"),
    (674, "Tanzania"),
    (675, "Uganda"),
    (676, "DR Congo"),
    (677, "Tanzania"),
    (678, "Zambia"),
    (679, "Zimbabwe"),
    (701, "Argentina"),
    (710, "Brazil"),
    (720, "Bolivia"),
    (725, "Chile"),
    (730, "Colombia"),
    (735, "Ecuador"),
    (740, "Falkland Islands (UK)"),
    (745, "Guiana (France)"),
    (750, "Guyana"),
    (755, "Paraguay"),
    (760, "Peru"),
    (765, "Suriname"),
    (770, "Uruguay"),
    (775, "Venezuela"),
];

/// The country of a MID, "" when it is not allocated.
pub fn mid_country(mid: u32) -> &'static str {
    MIDS.iter()
        .find(|(m, _)| u32::from(*m) == mid)
        .map(|(_, c)| *c)
        .unwrap_or("")
}

/// The kind of station an MMSI belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MmsiKind {
    #[default]
    Unknown,
    Ship,
    CoastStation,
    Group,
    SarAircraft,
    Handheld,
    CraftAssociated,
    AisSart,
    Mob,
    EpirbAis,
    AtoN,
}

impl MmsiKind {
    pub fn name(self) -> &'static str {
        match self {
            MmsiKind::Ship => "ship",
            MmsiKind::CoastStation => "coast station",
            MmsiKind::Group => "group",
            MmsiKind::SarAircraft => "SAR aircraft",
            MmsiKind::Handheld => "handheld VHF",
            MmsiKind::CraftAssociated => "craft of a parent ship",
            MmsiKind::AisSart => "AIS-SART",
            MmsiKind::Mob => "man overboard device",
            MmsiKind::EpirbAis => "EPIRB-AIS",
            MmsiKind::AtoN => "aid to navigation",
            MmsiKind::Unknown => "",
        }
    }
}

/// What an MMSI (nine digits, '~' for an unreadable one) says about its station.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MmsiInfo {
    pub kind: MmsiKind,
    pub mid: u32,
    pub country: &'static str,
    pub partial: bool,
}

pub fn mmsi_info(m: &str) -> MmsiInfo {
    let mut r = MmsiInfo::default();
    let b = m.as_bytes();
    if b.len() != 9 {
        return r;
    }
    for &c in b {
        if c == b'~' {
            r.partial = true;
        } else if !c.is_ascii_digit() {
            return r;
        }
    }
    let set_mid = |r: &mut MmsiInfo, a: usize| {
        let mut v = 0u32;
        for &c in &b[a..a + 3] {
            if c == b'~' {
                return;
            }
            v = v * 10 + u32::from(c - b'0');
        }
        r.mid = v;
        r.country = mid_country(v);
    };
    if m.starts_with("00") {
        r.kind = MmsiKind::CoastStation;
        set_mid(&mut r, 2);
    } else if b[0] == b'0' {
        r.kind = MmsiKind::Group;
        set_mid(&mut r, 1);
    } else if m.starts_with("111") {
        r.kind = MmsiKind::SarAircraft;
        set_mid(&mut r, 3);
    } else if m.starts_with("99") {
        r.kind = MmsiKind::AtoN;
        set_mid(&mut r, 2);
    } else if m.starts_with("98") {
        r.kind = MmsiKind::CraftAssociated;
        set_mid(&mut r, 2);
    } else if m.starts_with("970") {
        r.kind = MmsiKind::AisSart;
    } else if m.starts_with("972") {
        r.kind = MmsiKind::Mob;
    } else if m.starts_with("974") {
        r.kind = MmsiKind::EpirbAis;
    } else if b[0] == b'8' {
        r.kind = MmsiKind::Handheld;
        set_mid(&mut r, 1);
    } else if (b'2'..=b'7').contains(&b[0]) {
        r.kind = MmsiKind::Ship;
        set_mid(&mut r, 0);
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mids() {
        assert_eq!(mid_country(232), "United Kingdom");
        assert_eq!(mid_country(999), "");
        let i = mmsi_info("002320064");
        assert_eq!(
            (i.kind, i.country),
            (MmsiKind::CoastStation, "United Kingdom")
        );
        assert_eq!(mmsi_info("232123456").kind, MmsiKind::Ship);
        assert!(mmsi_info("23~123456").partial);
        assert_eq!(mmsi_info("x").kind, MmsiKind::Unknown);
    }
}
