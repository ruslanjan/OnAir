// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// VCDU (892 bytes): 6-byte primary header, 2-byte M_PDU header (11-bit first header pointer), 884
// bytes of packet zone; virtual channel 63 is fill. CP_PDUs (space packets, APID 2047 idle) carry user
// data ending in a CRC-16. A file is the user data of the packets of one APID from a "first" to a
// "last" segment flag: a 10-byte transport header, then the LRIT / HRIT file (primary header type 0,
// secondary headers 1 .. 131, data field). Rice images send one scan line a packet after the header
// packet; the segments of a full disk or mesoscale image (header 128) are put together here.

use super::*;

impl Mux {
    pub fn new(scid: u32) -> Self {
        Mux {
            scid,
            q: vec![Vec::new(); 64],
            starts: vec![Vec::new(); 64],
            counter: vec![0; 64],
            seq: HashMap::new(),
            order: VecDeque::new(),
            fill_counter: 0,
        }
    }
    pub fn add_file(&mut self, vcid: usize, f: &FileOut) {
        let vc = vcid & 63;
        let n = f.chunks.len();
        for (i, u) in f.chunks.iter().enumerate() {
            let flags = if n == 1 {
                3
            } else if i == 0 {
                1
            } else if i + 1 == n {
                2
            } else {
                0
            };
            let sq = self.seq.entry(f.apid & 2047).or_insert(0);
            let q = &mut self.q[vc];
            self.starts[vc].push(q.len());
            q.push((f.apid >> 8 & 7) as u8);
            q.push(f.apid as u8);
            q.push((flags << 6 | (*sq >> 8 & 0x3F)) as u8);
            q.push(*sq as u8);
            *sq = (*sq + 1) & 0x3FFF;
            put16(q, (u.len() + 2 - 1) as u32);
            q.extend_from_slice(u);
            put16(q, ccsds::crc16(u) as u32);
        }
        let q = &mut self.q[vc];
        let mut rem = (ZONE_BYTES - q.len() % ZONE_BYTES) % ZONE_BYTES;
        if rem != 0 {
            if rem < 7 {
                rem += ZONE_BYTES;
            }
            self.starts[vc].push(q.len());
            q.push((IDLE_APID >> 8 & 7) as u8);
            q.push(IDLE_APID as u8);
            q.push(0xC0);
            q.push(0);
            put16(q, (rem - 7) as u32);
            q.resize(q.len() + rem - 6, 0x55);
        }
        if !self.order.contains(&vc) {
            self.order.push_back(vc);
        }
    }
    pub(super) fn header(&self, vcid: usize, counter: u32, fhp: usize) -> Vec<u8> {
        let mut d = vec![0u8; VCDU_BYTES];
        d[0] = 0x40 | (self.scid >> 2 & 0x3F) as u8;
        d[1] = ((self.scid & 3) << 6) as u8 | (vcid & 63) as u8;
        d[2] = (counter >> 16) as u8;
        d[3] = (counter >> 8) as u8;
        d[4] = counter as u8;
        d[6] = (fhp >> 8 & 7) as u8;
        d[7] = fhp as u8;
        d
    }
    /// The next VCDU with data, None when nothing waits.
    pub fn next(&mut self) -> Option<Vec<u8>> {
        while self.order.front().is_some_and(|&v| self.q[v].is_empty()) {
            self.order.pop_front();
        }
        let id = *self.order.front()?;
        let fhp = self.starts[id]
            .iter()
            .copied()
            .find(|&s| s < ZONE_BYTES)
            .unwrap_or(0x7FF);
        let mut d = self.header(id, self.counter[id], fhp);
        self.counter[id] = (self.counter[id] + 1) & 0xFF_FFFF;
        d[8..8 + ZONE_BYTES].copy_from_slice(&self.q[id][..ZONE_BYTES]);
        self.q[id].drain(..ZONE_BYTES);
        self.starts[id] = self.starts[id]
            .iter()
            .filter(|&&s| s >= ZONE_BYTES)
            .map(|s| s - ZONE_BYTES)
            .collect();
        if self.q[id].is_empty() {
            self.order.pop_front();
        }
        Some(d)
    }
    pub fn fill(&mut self) -> Vec<u8> {
        let d = self.header(FILL_VCID, self.fill_counter, 0x7FF);
        self.fill_counter = (self.fill_counter + 1) & 0xFF_FFFF;
        d
    }
}
