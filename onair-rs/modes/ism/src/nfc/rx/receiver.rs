// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver: the tag table, the frames and the tables.

use super::*;

impl NfcReceiver {
    pub fn new(mode: ModeId, rate: f64) -> NfcReceiver {
        NfcReceiver {
            mode,
            rate,
            demod: Demod::new(rate),
            tags: Vec::new(),
            build: Tag::default(),
            uid_acc: Vec::new(),
            sel_acc: Vec::new(),
            crypto: false,
            ok: 0,
            bad: 0,
            level_db: -200.0,
            last_good: -1e9,
            changed: true,
        }
    }

    pub(super) fn upsert(&mut self, t: Tag) {
        if t.uid.is_empty() {
            return;
        }
        if let Some(e) = self.tags.iter_mut().find(|e| e.uid == t.uid) {
            e.last = t.last;
            e.seen += 1;
            if t.atqa.is_some() {
                e.atqa = t.atqa;
            }
            if t.sak.is_some() {
                e.sak = t.sak;
            }
            if !t.typ.is_empty() {
                e.typ = t.typ;
            }
            if !t.ats.is_empty() {
                e.ats = t.ats;
            }
            if !t.ndef.is_empty() {
                e.ndef = t.ndef;
            }
        } else {
            if self.tags.len() >= TAG_MAX {
                self.tags.remove(0);
            }
            self.tags.push(Tag { seen: 1, ..t });
        }
        self.changed = true;
    }

    pub(super) fn on_frame(&mut self, f: RawFrame, out: &mut RxOutput) {
        let t = f.time_sec;
        let dir = if f.from_reader { "reader" } else { "tag" };
        let mut fields: Vec<(String, String)> = Vec::new();
        let (protocol, note, good);
        let b = &f.bytes;
        let type_b = if f.proto == Proto::TypeA && b.len() >= 3 && proto::crc_b_ok(b) {
            let tb = proto::parse_type_b(b, f.from_reader);
            tb.valid.then_some(tb)
        } else {
            None
        };
        if let Some(tb) = type_b {
            // REQB / ATQB (the bytes come through the Type A physical layer, as in the C++)
            protocol = "ISO 14443-B";
            note = tb.note.clone();
            good = f.parity_ok;
            if good && tb.is_atqb && tb.pupi.len() == 4 {
                fields.push(("pupi".into(), hex(&tb.pupi)));
                fields.push(("application_data".into(), hex(&tb.app_data)));
                self.upsert(Tag {
                    uid: hex(&tb.pupi),
                    typ: "ISO 14443-B".into(),
                    last: t,
                    ..Default::default()
                });
            }
            if tb.is_reqb {
                fields.push(("afi".into(), format!("0x{:02X}", tb.afi)));
                fields.push(("slots".into(), tb.slots.to_string()));
            }
        } else if f.proto == Proto::TypeA {
            protocol = "ISO 14443-A";
            let a = proto::parse_type_a(b, f.bits, f.from_reader);
            let wake = matches!(
                a.kind,
                AKind::Reqa | AKind::Wupa | AKind::Hlta | AKind::AnticollReq | AKind::SelectReq
            );
            if wake {
                self.crypto = false;
            }
            let mut n = a.note.clone();
            let mut ok = f.parity_ok && (!a.crc_present || a.crc_ok);
            if matches!(a.kind, AKind::AnticollResp | AKind::SelectReq) && !a.bcc_ok {
                ok = false;
            }
            if f.from_reader && b.len() == 4 && (b[0] == 0x60 || b[0] == 0x61) && a.crc_ok {
                self.crypto = true;
            } else if self.crypto && !wake && !(a.crc_present && a.crc_ok) {
                // MIFARE Classic Crypto1: named, never decoded
                n = "encrypted (MIFARE Classic Crypto1), not decoded".into();
            }
            good = ok;
            if good {
                self.handle_a(&a, t, &mut fields);
            }
            note = n;
        } else {
            protocol = "ISO 15693";
            let v = proto::parse_vicinity(b, f.from_reader);
            note = if v.note.is_empty() {
                "ISO 15693 frame".into()
            } else {
                v.note.clone()
            };
            good = v.crc_ok;
            if good && !f.from_reader && v.uid.len() == 8 {
                let mf = proto::vicinity_manufacturer(v.manufacturer);
                fields.push(("uid".into(), hex(&v.uid)));
                if !mf.is_empty() {
                    fields.push(("manufacturer".into(), mf.into()));
                }
                if let Some(d) = v.dsfid {
                    fields.push(("dsfid".into(), format!("0x{d:02X}")));
                }
                self.upsert(Tag {
                    uid: hex(&v.uid),
                    typ: if mf.is_empty() {
                        "ISO 15693".into()
                    } else {
                        format!("ISO 15693 ({mf})")
                    },
                    last: t,
                    ..Default::default()
                });
            }
        }
        if !good {
            self.bad += 1;
            return;
        }
        self.ok += 1;
        self.last_good = t;
        self.level_db = f.level_db;
        let mut d = Decode::new(self.mode, format!("{protocol} {dir}: {note}: {}", hex(b)))
            .field("protocol", protocol)
            .field("direction", dir)
            .field("frame", &note)
            .field("bits", f.bits);
        for (k, v) in &fields {
            d = d.field(k, v);
        }
        d = d
            .field("level_db", format!("{:.1}", f.level_db))
            .field("time_s", format!("{t:.6}"))
            .field("hex", hex(b));
        out.decodes.push(d);
        self.changed = true;
    }

    pub(super) fn handle_a(
        &mut self,
        a: &proto::TypeA,
        t: f64,
        fields: &mut Vec<(String, String)>,
    ) {
        if a.from_reader {
            if matches!(a.kind, AKind::Reqa | AKind::Wupa) {
                self.build = Tag {
                    ..Default::default()
                };
                self.uid_acc.clear();
                self.sel_acc.clear();
            }
            // the reader's SELECT names the tag too
            if a.kind == AKind::SelectReq && a.crc_ok && a.uid_part.len() == 4 {
                if a.cascade_level == 1 {
                    self.sel_acc.clear();
                }
                if a.cascade_tag {
                    self.sel_acc.extend_from_slice(&a.uid_part[1..]);
                } else {
                    self.sel_acc.extend_from_slice(&a.uid_part);
                    let uid = hex(&self.sel_acc);
                    fields.push(("uid".into(), uid.clone()));
                    self.upsert(Tag {
                        uid,
                        typ: "ISO 14443-A".into(),
                        last: t,
                        ..Default::default()
                    });
                    self.sel_acc.clear();
                }
            }
            return;
        }
        match a.kind {
            AKind::Atqa => {
                self.build.atqa = Some(a.atqa);
                fields.push(("atqa".into(), format!("0x{:04X}", a.atqa)));
                fields.push((
                    "uid_bytes".into(),
                    proto::atqa_uid_bytes(a.atqa).to_string(),
                ));
            }
            AKind::AnticollResp => {
                if a.cascade_tag {
                    self.uid_acc.extend_from_slice(&a.uid_part[1..]);
                } else {
                    self.uid_acc.extend_from_slice(&a.uid_part);
                }
                self.uid_acc.truncate(10);
                fields.push(("uid_part".into(), hex(&a.uid_part)));
            }
            AKind::Sak => {
                self.build.sak = Some(a.sak);
                self.build.typ = if a.iso14443_4 {
                    "ISO 14443-A (ISO 14443-4)"
                } else {
                    "ISO 14443-A"
                }
                .into();
                self.build.uid = hex(&self.uid_acc);
                self.build.last = t;
                fields.push(("sak".into(), format!("0x{:02X}", a.sak)));
                if !self.build.uid.is_empty() {
                    fields.push(("uid".into(), self.build.uid.clone()));
                    self.upsert(self.build.clone());
                }
            }
            AKind::Ats => {
                self.build.ats = hex(&a.historical);
                fields.push(("ats".into(), self.build.ats.clone()));
                if !self.build.uid.is_empty() {
                    self.upsert(self.build.clone());
                }
            }
            AKind::Apdu if a.raw.len() >= 16 => {
                // a Type 2 READ answer: 16 bytes of tag memory, maybe an NDEF message
                let mem = &a.raw[..a.raw.len() - if a.crc_present { 2 } else { 0 }];
                if let Some(recs) = proto::parse_type2_ndef(mem) {
                    let mut text = Vec::new();
                    for (i, r) in recs.iter().enumerate() {
                        let v = if !r.uri.is_empty() {
                            fields.push((format!("ndef_{}_uri", i + 1), r.uri.clone()));
                            r.uri.clone()
                        } else if r.typ == "T" {
                            fields.push((format!("ndef_{}_text", i + 1), r.text.clone()));
                            fields.push((format!("ndef_{}_lang", i + 1), r.lang.clone()));
                            r.text.clone()
                        } else {
                            fields.push((format!("ndef_{}_type", i + 1), r.typ.clone()));
                            format!("type {}", r.typ)
                        };
                        text.push(v);
                    }
                    self.build.ndef = text.join("; ");
                    self.build.last = t;
                    if !self.build.uid.is_empty() {
                        self.upsert(self.build.clone());
                    }
                }
            }
            _ => {}
        }
    }

    pub(super) fn tables(&self, out: &mut RxOutput) {
        let col = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "tags".into(),
            title: "NFC / RFID tags".into(),
            columns: col(&[
                "UID", "Type", "ATQA", "SAK", "ATS", "NDEF", "Seen", "Last s",
            ]),
            rows: self
                .tags
                .iter()
                .map(|t| {
                    vec![
                        t.uid.clone(),
                        t.typ.clone(),
                        t.atqa.map_or(String::new(), |v| format!("0x{v:04X}")),
                        t.sak.map_or(String::new(), |v| format!("0x{v:02X}")),
                        t.ats.clone(),
                        t.ndef.clone(),
                        t.seen.to_string(),
                        format!("{:.3}", t.last),
                    ]
                })
                .collect(),
        });
    }
}
