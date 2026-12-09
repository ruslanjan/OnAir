// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NDEF records in Type 2 tag memory.

#[derive(Clone, Debug, Default, PartialEq)]
pub struct NdefRecord {
    pub tnf: u8,
    pub typ: String,
    pub text: String,
    pub uri: String,
    pub lang: String,
    pub payload: Vec<u8>,
}

/// The NFC Forum URI identifier abbreviation for a prefix code, "" for 0 and unknown codes.
pub fn ndef_uri_prefix(code: u8) -> &'static str {
    const T: [&str; 36] = [
        "",
        "http://www.",
        "https://www.",
        "http://",
        "https://",
        "tel:",
        "mailto:",
        "ftp://anonymous:anonymous@",
        "ftp://ftp.",
        "ftps://",
        "sftp://",
        "smb://",
        "nfs://",
        "ftp://",
        "dav://",
        "news:",
        "telnet://",
        "imap:",
        "rtsp://",
        "urn:",
        "pop:",
        "sip:",
        "sips:",
        "tftp:",
        "btspp://",
        "btl2cap://",
        "btgoep://",
        "tcpobex://",
        "irdaobex://",
        "file://",
        "urn:epc:id:",
        "urn:epc:tag:",
        "urn:epc:pat:",
        "urn:epc:raw:",
        "urn:epc:",
        "urn:nfc:",
    ];
    T.get(code as usize).copied().unwrap_or("")
}

pub(super) fn parse_record(m: &[u8], p: &mut usize, end: usize) -> Option<NdefRecord> {
    let mut r = NdefRecord::default();
    let hdr = *m.get(*p).filter(|_| *p < end)?;
    *p += 1;
    r.tnf = hdr & 7;
    let sr = hdr & 0x10 != 0;
    let il = hdr & 0x08 != 0;
    if *p >= end {
        return None;
    }
    let type_len = m[*p] as usize;
    *p += 1;
    let mut pay_len = if sr {
        if *p >= end {
            return None;
        }
        *p += 1;
        m[*p - 1] as usize
    } else {
        if *p + 4 > end {
            return None;
        }
        *p += 4;
        u32::from_be_bytes([m[*p - 4], m[*p - 3], m[*p - 2], m[*p - 1]]) as usize
    };
    let id_len = if il {
        if *p >= end {
            return None;
        }
        *p += 1;
        m[*p - 1] as usize
    } else {
        0
    };
    if *p + type_len > end {
        return None;
    }
    r.typ = String::from_utf8_lossy(&m[*p..*p + type_len]).into_owned();
    *p += type_len + id_len;
    if *p > end {
        return None;
    }
    pay_len = pay_len.min(end - *p);
    r.payload = m[*p..*p + pay_len].to_vec();
    *p += pay_len;
    if r.tnf == 1 && r.typ == "T" && !r.payload.is_empty() {
        let ll = (r.payload[0] & 0x3F) as usize;
        if r.payload.len() > ll {
            r.lang = String::from_utf8_lossy(&r.payload[1..1 + ll]).into_owned();
            r.text = String::from_utf8_lossy(&r.payload[1 + ll..]).into_owned();
        }
    } else if r.tnf == 1 && r.typ == "U" && !r.payload.is_empty() {
        r.uri = format!(
            "{}{}",
            ndef_uri_prefix(r.payload[0]),
            String::from_utf8_lossy(&r.payload[1..])
        );
    }
    Some(r)
}

/// The NDEF message in NFC Forum Type 2 tag memory (the TLV stream from block 4), if there is one with records.
pub fn parse_type2_ndef(mem: &[u8]) -> Option<Vec<NdefRecord>> {
    let mut p = 0;
    while p < mem.len() {
        let tag = mem[p];
        p += 1;
        if tag == 0 {
            continue;
        }
        if tag == 0xFE || p >= mem.len() {
            break;
        }
        let mut len = mem[p] as usize;
        p += 1;
        if len == 0xFF {
            if p + 1 >= mem.len() {
                break;
            }
            len = (mem[p] as usize) << 8 | mem[p + 1] as usize;
            p += 2;
        }
        if tag == 0x03 {
            let end = (p + len).min(mem.len());
            let mut q = p;
            let mut recs = Vec::new();
            while q < end && recs.len() < 32 {
                let before = q;
                match parse_record(mem, &mut q, end) {
                    Some(r) if q > before => recs.push(r),
                    _ => break,
                }
            }
            return (!recs.is_empty()).then_some(recs);
        }
        p += len;
    }
    None
}
