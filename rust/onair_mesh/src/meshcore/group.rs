// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MeshCore group (channel) messages: the text of a decrypted group payload and the note for one that no known channel key opens.

use super::{clean_line, le32};
use crate::abi::{Message, S128, S2048, S256, S64};

/// What a decrypted GRP_TXT / GRP_DATA says (BaseChatMesh.cpp: time, flags byte, "name: text").
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct GroupOut {
    /// Packet type text ("GRP_TXT" / "GRP_DATA").
    pub type_name: S64,
    /// Note: empty when fully decoded, else why not.
    pub note: S128,
    pub detail: S2048,
    /// A text message was found (its sender and the channel go to the packet's from / to).
    pub has_message: u8,
    pub message: Message,
}

/// Interprets the decrypted bytes `d` of a group packet of `kind` (5 text, 6 data) that travelled `hcnt` hops; `via` is the hop text.
pub fn group_plain(kind: u8, hcnt: u8, via: &[u8], d: &[u8]) -> GroupOut {
    let mut g = GroupOut::default();
    g.type_name.set(if kind == 6 { b"GRP_DATA" } else { b"GRP_TXT" });
    if kind == 5 {
        if d.len() < 5 {
            g.note.set(b"short group text");
            return g;
        }
        let tt = d[4] >> 2;
        if tt != 0 {
            g.note.write(|w| {
                w.str("unsupported text type ");
                w.udec(tt as u64);
            });
            return g;
        }
        let mut line = S256::default();
        line.write(|w| clean_line(w, &d[5..]));
        let l = line.as_bytes();
        let mut t = Message::default();
        t.sender_time = le32(d);
        t.hops = hcnt as i32;
        match l.windows(2).position(|x| x == b": ") {
            Some(sep) => {
                t.from.set(&l[..sep]);
                t.text.set(&l[sep + 2..]);
            }
            None => t.text.set(l),
        }
        let (from, text) = (t.from, t.text);
        g.detail.write(|w| {
            if from.len != 0 {
                w.bytes(from.as_bytes());
                w.str(": ");
            }
            w.bytes(text.as_bytes());
            w.bytes(via);
        });
        g.has_message = 1;
        g.message = t;
    } else {
        if d.len() < 3 {
            g.note.set(b"short group data");
            return g;
        }
        let dt = d[0] as u32 | (d[1] as u32) << 8;
        g.detail.write(|w| {
            w.str("data type 0x");
            w.hex(dt as u64, 4, false);
            w.str(", ");
            w.udec(d[2] as u64);
            w.str(" bytes");
            w.bytes(via);
        });
    }
    g
}

/// The note when no channel decrypted a group packet: `any` says that a channel with the same hash exists (so the MAC was wrong).
pub fn group_fail_note(hash: u8, any: bool) -> S128 {
    let mut s = S128::default();
    s.write(|w| {
        if any {
            w.str("MAC mismatch (wrong key or damaged)");
        } else {
            w.str("unknown channel 0x");
            w.hex(hash as u64, 2, false);
        }
    });
    s
}
