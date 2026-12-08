// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! NFC / RFID at 13.56 MHz, the protocol layer: ISO/IEC 14443 Type A and Type B frames, ISO/IEC 15693, and NDEF in Type 2 tag
//! memory, with their CRCs. Receive only: nothing is transmitted, cloned or decrypted. Port of core/src/nfc/nfc_proto.cpp
//! (clean room from public summaries of ISO/IEC 14443-2/-3/-4, 15693 and the NFC Forum Type 2 / NDEF descriptions).

/// Both CRCs use the reflected CCITT polynomial 0x8408; they differ in the initial value and the final xor.
fn crc8408(d: &[u8], init: u16, xorout: u16) -> u16 {
    let mut c = init;
    for &b in d {
        c ^= b as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    c ^ xorout
}

/// CRC_A (ISO/IEC 14443-3 Type A): initial 0x6363, no final xor, sent low byte first.
pub fn crc_a(d: &[u8]) -> u16 {
    crc8408(d, 0x6363, 0)
}

/// CRC_B (Type B and ISO/IEC 15693): initial 0xFFFF, final xor 0xFFFF, low byte first.
pub fn crc_b(d: &[u8]) -> u16 {
    crc8408(d, 0xFFFF, 0xFFFF)
}

fn crc_ok_with(f: &[u8], crc: fn(&[u8]) -> u16) -> bool {
    if f.len() < 3 {
        return false;
    }
    let c = crc(&f[..f.len() - 2]);
    f[f.len() - 2] == c as u8 && f[f.len() - 1] == (c >> 8) as u8
}

pub fn crc_a_ok(f: &[u8]) -> bool {
    crc_ok_with(f, crc_a)
}

pub fn crc_b_ok(f: &[u8]) -> bool {
    crc_ok_with(f, crc_b)
}

/// `d` with its CRC appended (low byte first).
pub fn with_crc(d: &[u8], crc: fn(&[u8]) -> u16) -> Vec<u8> {
    let c = crc(d);
    let mut v = d.to_vec();
    v.push(c as u8);
    v.push((c >> 8) as u8);
    v
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum AKind {
    #[default]
    Unknown,
    Reqa,
    Wupa,
    Atqa,
    AnticollReq,
    AnticollResp,
    SelectReq,
    Sak,
    Hlta,
    Rats,
    Ats,
    Apdu,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct TypeA {
    pub kind: AKind,
    pub bits: usize,
    pub from_reader: bool,
    pub crc_present: bool,
    pub crc_ok: bool,
    pub cascade_level: u8,
    pub atqa: u16,
    /// The 4 UID bytes of this cascade level.
    pub uid_part: Vec<u8>,
    pub bcc_ok: bool,
    /// This level's first byte was the cascade tag 0x88 (more levels follow).
    pub cascade_tag: bool,
    pub sak: u8,
    pub uid_complete: bool,
    /// SAK bit 6: the tag supports ISO/IEC 14443-4.
    pub iso14443_4: bool,
    pub historical: Vec<u8>,
    pub raw: Vec<u8>,
    pub note: String,
}

/// The number of UID bytes an ATQA announces (4, 7 or 10).
pub fn atqa_uid_bytes(atqa: u16) -> usize {
    match (atqa >> 6) & 3 {
        0 => 4,
        1 => 7,
        _ => 10,
    }
}

fn sak_note(sak: u8) -> String {
    format!(
        "SAK 0x{sak:02X}{}{}",
        if sak & 0x04 == 0 {
            ", UID complete"
        } else {
            ", cascade"
        },
        if sak & 0x20 != 0 { ", ISO 14443-4" } else { "" }
    )
}

/// Classify one Type A frame. `bits` is the exact bit count (7 for the short frames).
pub fn parse_type_a(frame: &[u8], bits: usize, from_reader: bool) -> TypeA {
    let mut a = TypeA {
        from_reader,
        bits: if bits > 0 { bits } else { frame.len() * 8 },
        raw: frame.to_vec(),
        ..Default::default()
    };
    if frame.is_empty() {
        return a;
    }
    if a.bits == 7 && from_reader {
        match frame[0] {
            0x26 => {
                a.kind = AKind::Reqa;
                a.note = "REQA".into();
            }
            0x52 => {
                a.kind = AKind::Wupa;
                a.note = "WUPA".into();
            }
            _ => a.note = "7-bit short frame".into(),
        }
        return a;
    }
    if from_reader {
        let c = frame[0];
        if c == 0x50 && frame.get(1) == Some(&0) {
            a.kind = AKind::Hlta;
            a.crc_present = true;
            a.crc_ok = crc_a_ok(frame);
            a.note = "HLTA (halt)".into();
            return a;
        }
        if c == 0xE0 {
            a.kind = AKind::Rats;
            a.crc_present = frame.len() >= 4;
            a.crc_ok = a.crc_present && crc_a_ok(frame);
            a.note = "RATS".into();
            return a;
        }
        if c == 0x93 || c == 0x95 || c == 0x97 {
            a.cascade_level = match c {
                0x93 => 1,
                0x95 => 2,
                _ => 3,
            };
            let nvb = frame.get(1).copied().unwrap_or(0);
            if nvb == 0x70 && frame.len() >= 7 {
                a.kind = AKind::SelectReq;
                a.uid_part = frame[2..6].to_vec();
                a.bcc_ok = frame[6] == a.uid_part.iter().fold(0, |x, &v| x ^ v);
                a.cascade_tag = a.uid_part[0] == 0x88;
                a.crc_present = frame.len() >= 9;
                a.crc_ok = a.crc_present && crc_a_ok(frame);
                a.note = format!("SELECT CL{}", a.cascade_level);
            } else {
                a.kind = AKind::AnticollReq;
                a.note = format!("Anticollision CL{}", a.cascade_level);
            }
            return a;
        }
        a.kind = AKind::Apdu;
        a.crc_present = frame.len() >= 3;
        a.crc_ok = a.crc_present && crc_a_ok(frame);
        a.note = match frame[0] {
            0x30 if frame.len() >= 2 => format!("READ block {}", frame[1]),
            0x60 | 0x61 if frame.len() >= 2 => format!(
                "MIFARE Classic authentication request: key {}, block {}",
                if frame[0] == 0x60 { 'A' } else { 'B' },
                frame[1]
            ),
            _ => "APDU / block (reader)".into(),
        };
        return a;
    }
    // tag answers
    if a.bits == 16 || (frame.len() == 2 && frame[0] & 0xF0 != 0) {
        a.kind = AKind::Atqa;
        a.atqa = frame[0] as u16 | (frame.get(1).copied().unwrap_or(0) as u16) << 8;
        a.note = format!(
            "ATQA 0x{:04X} ({}-byte UID)",
            a.atqa,
            atqa_uid_bytes(a.atqa)
        );
        return a;
    }
    if frame.len() == 1 || (frame.len() == 3 && crc_a_ok(frame)) {
        a.kind = AKind::Sak;
        a.sak = frame[0];
        a.crc_present = frame.len() == 3;
        a.crc_ok = a.crc_present;
        a.uid_complete = a.sak & 0x04 == 0;
        a.iso14443_4 = a.sak & 0x20 != 0;
        a.note = sak_note(a.sak);
        return a;
    }
    if frame.len() == 5 {
        a.kind = AKind::AnticollResp;
        a.uid_part = frame[..4].to_vec();
        a.bcc_ok = frame[4] == a.uid_part.iter().fold(0, |x, &v| x ^ v);
        a.cascade_tag = a.uid_part[0] == 0x88;
        a.note = if a.cascade_tag {
            "UID (cascade tag, more follows)"
        } else {
            "UID"
        }
        .into();
        return a;
    }
    if frame[0] >= 2 && frame[0] as usize == frame.len() {
        a.kind = AKind::Ats;
        a.historical = frame[1..].to_vec();
        a.note = "ATS".into();
        return a;
    }
    a.kind = AKind::Apdu;
    a.crc_present = frame.len() >= 3;
    a.crc_ok = a.crc_present && crc_a_ok(frame);
    a.note = "APDU / block (tag)".into();
    a
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct TypeB {
    pub valid: bool,
    pub is_reqb: bool,
    pub is_atqb: bool,
    pub wup: bool,
    pub afi: u8,
    pub slots: u32,
    pub pupi: Vec<u8>,
    pub app_data: Vec<u8>,
    pub proto_info: Vec<u8>,
    pub crc_ok: bool,
    pub note: String,
}

pub fn parse_type_b(frame: &[u8], from_reader: bool) -> TypeB {
    let mut b = TypeB {
        slots: 1,
        ..Default::default()
    };
    if frame.is_empty() {
        return b;
    }
    if from_reader && frame[0] == 0x05 {
        b.valid = true;
        b.is_reqb = true;
        if frame.len() >= 3 {
            b.afi = frame[1];
            b.wup = frame[2] & 0x08 != 0;
            b.slots = 1 << (frame[2] & 7);
        }
        b.crc_ok = crc_b_ok(frame);
        b.note = format!(
            "{} AFI 0x{:02X}, {} slot(s)",
            if b.wup { "WUPB" } else { "REQB" },
            b.afi,
            b.slots
        );
    } else if !from_reader && frame[0] == 0x50 {
        b.valid = true;
        b.is_atqb = true;
        if frame.len() >= 5 {
            b.pupi = frame[1..5].to_vec();
        }
        if frame.len() >= 9 {
            b.app_data = frame[5..9].to_vec();
        }
        if frame.len() >= 12 {
            b.proto_info = frame[9..12].to_vec();
        }
        b.crc_ok = crc_b_ok(frame);
        b.note = "ATQB".into();
    }
    b
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum VKind {
    #[default]
    Unknown,
    InventoryReq,
    Response,
    GetSysInfoReq,
    ReadBlockReq,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Vicinity {
    pub kind: VKind,
    pub from_reader: bool,
    pub flags: u8,
    pub inventory_flag: bool,
    pub high_data_rate: bool,
    pub command: u8,
    pub error: bool,
    pub error_code: u8,
    /// 8 bytes, most significant (0xE0) first.
    pub uid: Vec<u8>,
    pub dsfid: Option<u8>,
    pub afi: Option<u8>,
    pub blocks: Option<(u32, u32)>,
    pub ic_reference: u8,
    pub manufacturer: u8,
    pub crc_ok: bool,
    pub note: String,
}

/// ISO/IEC 7816-6 manufacturer codes (a small public subset), "" when unknown.
pub fn vicinity_manufacturer(code: u8) -> &'static str {
    match code {
        0x01 => "Motorola",
        0x02 => "STMicroelectronics",
        0x04 => "NXP Semiconductors",
        0x05 => "Infineon",
        0x07 => "Texas Instruments",
        0x16 => "EM Microelectronic",
        0x2B => "Maxim",
        _ => "",
    }
}

pub fn parse_vicinity(frame: &[u8], from_reader: bool) -> Vicinity {
    let mut v = Vicinity {
        from_reader,
        ..Default::default()
    };
    if frame.len() < 3 {
        return v;
    }
    v.crc_ok = crc_b_ok(frame);
    v.flags = frame[0];
    if from_reader {
        v.inventory_flag = v.flags & 0x04 != 0;
        v.high_data_rate = v.flags & 0x02 != 0;
        v.command = frame[1];
        let (kind, note) = match v.command {
            0x01 => (VKind::InventoryReq, "Inventory"),
            0x2B => (VKind::GetSysInfoReq, "Get System Information"),
            0x20 | 0x23 => (VKind::ReadBlockReq, "Read block"),
            _ => (VKind::Unknown, "request"),
        };
        v.kind = kind;
        v.note = note.to_string();
        return v;
    }
    v.kind = VKind::Response;
    v.high_data_rate = v.flags & 0x02 != 0;
    v.error = v.flags & 0x01 != 0;
    if v.error {
        v.error_code = frame[1];
        v.note = "error response".into();
        return v;
    }
    let body = frame.len() - 2;
    if body == 10 {
        // inventory: flags, DSFID, UID (least significant byte first)
        v.dsfid = Some(frame[1]);
        v.uid = frame[2..10].iter().rev().copied().collect();
        v.manufacturer = v.uid[1];
        v.note = "inventory response".into();
    } else if body > 10 {
        // Get System Information: info flags, UID, then the optional fields
        let info = frame[1];
        v.uid = frame[2..10].iter().rev().copied().collect();
        v.manufacturer = v.uid[1];
        let mut q = 10;
        if info & 1 != 0 && q < body {
            v.dsfid = Some(frame[q]);
            q += 1;
        }
        if info & 2 != 0 && q < body {
            v.afi = Some(frame[q]);
            q += 1;
        }
        if info & 4 != 0 && q + 1 < body {
            v.blocks = Some((frame[q] as u32 + 1, (frame[q + 1] & 0x1F) as u32 + 1));
            q += 2;
        }
        if info & 8 != 0 && q < body {
            v.ic_reference = frame[q];
        }
        v.note = "system information".into();
    }
    v
}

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

fn parse_record(m: &[u8], p: &mut usize, end: usize) -> Option<NdefRecord> {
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
