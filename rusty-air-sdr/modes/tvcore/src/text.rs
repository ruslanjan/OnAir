// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Broadcast text to UTF-8 (ETSI EN 300 468 Annex A) over `rusty_air_sdr_dvbsi::charset::dvb_text`, with the character tables
//! the C++ took from iconv done here in Rust: ISO 8859-5 (Cyrillic), -7 (Greek), -9 (Turkish), -15 (Latin 9) and
//! UCS-2. GB 2312, Big5 and EUC-KR need large tables and are not converted (the bytes are kept).

pub use rusty_air_sdr_dvbsi::charset::Encoding;

fn put(out: &mut [u8], w: &mut usize, c: u32) -> bool {
    let mut b = [0u8; 4];
    let s = char::from_u32(c).unwrap_or('\u{FFFD}').encode_utf8(&mut b);
    if *w + s.len() > out.len() {
        return false;
    }
    out[*w..*w + s.len()].copy_from_slice(s.as_bytes());
    *w += s.len();
    true
}

fn latin(table: &[u8], p: &[u8], out: &mut [u8]) -> Option<usize> {
    let mut w = 0;
    for &b in p {
        let c = match table {
            b"ISO-8859-5" => match b {
                0xA0 => 0xA0,
                0xAD => 0xAD,
                0xF0 => 0x2116,
                0xFD => 0xA7,
                0xA1..=0xFF => 0x0360 + b as u32,
                _ => b as u32,
            },
            b"ISO-8859-7" => match b {
                0xA1 => 0x2018,
                0xA2 => 0x2019,
                0xAF => 0x2015,
                0xB4..=0xB6 | 0xB8..=0xBA | 0xBC | 0xBE..=0xFE => 0x02D0 + b as u32,
                _ => b as u32,
            },
            b"ISO-8859-9" => match b {
                0xD0 => 0x011E,
                0xDD => 0x0130,
                0xDE => 0x015E,
                0xF0 => 0x011F,
                0xFD => 0x0131,
                0xFE => 0x015F,
                _ => b as u32,
            },
            b"ISO-8859-15" => match b {
                0xA4 => 0x20AC,
                0xA6 => 0x0160,
                0xA8 => 0x0161,
                0xB4 => 0x017D,
                0xB8 => 0x017E,
                0xBC => 0x0152,
                0xBD => 0x0153,
                0xBE => 0x0178,
                _ => b as u32,
            },
            _ => return None,
        };
        if !put(out, &mut w, c) {
            return None;
        }
    }
    Some(w)
}

fn convert(name: &[u8], p: &[u8], out: &mut [u8]) -> Option<usize> {
    if name == b"UCS-2BE" {
        let mut w = 0;
        let mut i = 0;
        while i + 1 < p.len() {
            let c = ((p[i] as u32) << 8) | p[i + 1] as u32;
            i += 2;
            if (0xD800..0xE000).contains(&c) {
                if c < 0xDC00 && i + 1 < p.len() {
                    let lo = ((p[i] as u32) << 8) | p[i + 1] as u32;
                    if (0xDC00..0xE000).contains(&lo) {
                        i += 2;
                        if !put(out, &mut w, 0x10000 + ((c - 0xD800) << 10) + (lo - 0xDC00)) {
                            return None;
                        }
                    }
                }
                continue;
            }
            if !put(out, &mut w, c) {
                return None;
            }
        }
        return Some(w);
    }
    latin(name, p, out)
}

/// A DVB text field (with its optional character table prefix) to a UTF-8 string; `encoding` is the default for
/// fields without a prefix.
pub fn dvb_text(p: &[u8], encoding: Encoding) -> String {
    if p.is_empty() {
        return String::new();
    }
    let mut out = vec![0u8; p.len() * 4 + 16];
    let conv: rusty_air_sdr_dvbsi::charset::Convert = &convert;
    let n = rusty_air_sdr_dvbsi::charset::dvb_text(p, encoding, Some(conv), &mut out);
    if n == usize::MAX || n > out.len() {
        return String::from_utf8_lossy(p).into_owned();
    }
    String::from_utf8_lossy(&out[..n]).into_owned()
}

/// ISO 639-2 code (bibliographic or terminology, any case) to an English language name; "" for no code, the code in
/// upper case when it is not in the table.
pub fn language_name(code: &str) -> String {
    let c: String = code
        .chars()
        .take_while(|&c| c != '\0' && c != ' ')
        .map(|c| c.to_ascii_lowercase())
        .collect();
    if c.is_empty() {
        return String::new();
    }
    const NAMES: &[(&str, &str)] = &[
        ("chs", "Chinese (simplified)"),
        ("cht", "Chinese (traditional)"),
        ("chi", "Chinese"),
        ("zho", "Chinese"),
        ("cmn", "Chinese (Mandarin)"),
        ("yue", "Chinese (Cantonese)"),
        ("eng", "English"),
        ("jpn", "Japanese"),
        ("kor", "Korean"),
        ("fra", "French"),
        ("fre", "French"),
        ("deu", "German"),
        ("ger", "German"),
        ("rus", "Russian"),
        ("spa", "Spanish"),
        ("por", "Portuguese"),
        ("ita", "Italian"),
        ("nld", "Dutch"),
        ("dut", "Dutch"),
        ("pol", "Polish"),
        ("tur", "Turkish"),
        ("ara", "Arabic"),
        ("heb", "Hebrew"),
        ("hin", "Hindi"),
        ("tha", "Thai"),
        ("vie", "Vietnamese"),
        ("ind", "Indonesian"),
        ("msa", "Malay"),
        ("may", "Malay"),
        ("swe", "Swedish"),
        ("nor", "Norwegian"),
        ("nob", "Norwegian"),
        ("dan", "Danish"),
        ("fin", "Finnish"),
        ("ces", "Czech"),
        ("cze", "Czech"),
        ("slk", "Slovak"),
        ("slo", "Slovak"),
        ("hun", "Hungarian"),
        ("ron", "Romanian"),
        ("rum", "Romanian"),
        ("ell", "Greek"),
        ("gre", "Greek"),
        ("bul", "Bulgarian"),
        ("ukr", "Ukrainian"),
        ("hrv", "Croatian"),
        ("srp", "Serbian"),
        ("slv", "Slovenian"),
        ("lit", "Lithuanian"),
        ("lav", "Latvian"),
        ("est", "Estonian"),
        ("cat", "Catalan"),
        ("fas", "Persian"),
        ("per", "Persian"),
        ("urd", "Urdu"),
        ("ben", "Bengali"),
        ("tam", "Tamil"),
        ("tel", "Telugu"),
        ("fil", "Filipino"),
        ("tgl", "Tagalog"),
        ("und", "Undetermined"),
        ("qaa", "Original audio"),
    ];
    NAMES
        .iter()
        .find(|(k, _)| *k == c)
        .map(|(_, n)| (*n).to_owned())
        .unwrap_or_else(|| c.to_ascii_uppercase())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn texts() {
        assert_eq!(dvb_text(b"News 24", Encoding::Dvb), "News 24");
        assert_eq!(
            dvb_text(&[0x01, 0xBF, 0xD5, 0xE0, 0xD2, 0xEB, 0xD9], Encoding::Dvb),
            "Первый"
        );
        assert_eq!(
            dvb_text(&[0x11, 0x00, 0x41, 0x04, 0x10], Encoding::Dvb),
            "AА"
        );
        assert_eq!(dvb_text(&[0x15, b'h', 0xC3, 0xA9], Encoding::Dvb), "hé");
        assert_eq!(dvb_text(&[0x10, 0, 15, 0xA4], Encoding::Dvb), "€");
        assert_eq!(language_name("ENG"), "English");
        assert_eq!(language_name("xyz"), "XYZ");
        assert_eq!(language_name(""), "");
    }
}
