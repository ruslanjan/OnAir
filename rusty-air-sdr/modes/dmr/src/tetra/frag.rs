// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Reassembly of fragmented TETRA signalling (MAC-RESOURCE, MAC-FRAG, MAC-END).

/// Joins the MAC-RESOURCE fragment, the MAC-FRAGs and the MAC-END of one timeslot into the whole TL-SDU.
#[derive(Default)]
pub struct FragReassembler {
    active: bool,
    have: Vec<u8>,
    meta: (i32, i32, i32),
    count: u32,
}

impl FragReassembler {
    /// `kind`: 1 the start, 2 a MAC-FRAG, 3 the MAC-END; `meta`: the address, the slots and the carrier of the
    /// start. Returns the TL-SDU and the start's `meta` when the last piece arrives.
    pub fn feed(
        &mut self,
        kind: i32,
        bits: &[u8],
        meta: (i32, i32, i32),
    ) -> Option<(Vec<u8>, (i32, i32, i32))> {
        if kind == 1 {
            self.active = true;
            self.have = bits.to_vec();
            self.meta = meta;
            self.count = 1;
            return None;
        }
        if !(kind == 2 || kind == 3) || !self.active {
            return None;
        }
        self.count += 1;
        if self.count > 40 || self.have.len() + bits.len() > 8192 {
            self.active = false;
            self.have.clear();
            return None;
        }
        self.have.extend_from_slice(bits);
        if kind == 2 {
            return None;
        }
        self.active = false;
        Some((std::mem::take(&mut self.have), self.meta))
    }
}
