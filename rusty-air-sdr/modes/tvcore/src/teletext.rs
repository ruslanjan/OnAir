// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EBU teletext (ETS 300 706) in DVB PES packets (EN 300 472): the page store of `TeletextDecoder`
//! (`core/src/tv/teletext.cpp`) over the data unit decoder and renderer of `rusty_air_sdr_dvbsi`.

use crate::ts::{PesAssembler, TS_PACKET};
use rusty_air_sdr_dvbsi::teletext::{
    UNIT_FASTEXT, UNIT_HEADER, UNIT_IGNORE, UNIT_ROW, decode_unit, pes_units,
};
use rusty_air_sdr_dvbsi::ttxrender::{COLS, Cell, ROWS, render};
use std::collections::BTreeMap;

/// Pages kept (a stream with ever-changing subcodes drops the oldest copies).
pub const MAX_PAGES: usize = 4096;

/// One teletext page.
#[derive(Clone, Debug, PartialEq)]
pub struct TtxPage {
    /// 100..899.
    pub number: u16,
    pub subcode: u16,
    /// C12..C14 national option subset.
    pub national: u8,
    pub subtitle: bool,
    pub newsflash: bool,
    pub inhibit: bool,
    pub serial: bool,
    /// The 25 rows of 40 characters (7 bit); row 0 holds the header in columns 8..39.
    pub rows: [[u8; COLS]; ROWS],
    /// Bit r: row r received.
    pub row_mask: u32,
    pub version: u64,
    /// The next header after this page's rows has been seen.
    pub complete: bool,
    /// Fastext links (red, green, yellow, cyan, index, spare): page numbers, 0 none.
    pub fastext: [u16; 6],
}

impl Default for TtxPage {
    fn default() -> Self {
        TtxPage {
            number: 0,
            subcode: 0,
            national: 0,
            subtitle: false,
            newsflash: false,
            inhibit: false,
            serial: false,
            rows: [[b' '; COLS]; ROWS],
            row_mask: 0,
            version: 0,
            complete: false,
            fastext: [0; 6],
        }
    }
}

impl TtxPage {
    /// The page laid out as cells (colours, mosaics, double height).
    pub fn render(&self) -> Box<[Cell; ROWS * COLS]> {
        let mut flat = [b' '; ROWS * COLS];
        for (r, row) in self.rows.iter().enumerate() {
            flat[r * COLS..(r + 1) * COLS].copy_from_slice(row);
        }
        let mut g = Box::new([Cell::blank(); ROWS * COLS]);
        render(&flat, self.row_mask, self.national as i32, &mut g);
        g
    }

    /// The text of rows 0..24 (mosaics and hidden cells as spaces), trailing spaces removed, one line per row.
    pub fn text(&self) -> String {
        self.lines(false).join("\n")
    }

    /// The visible text of a subtitle page: the boxed cells of rows 1..23, empty rows left out.
    pub fn subtitle_text(&self) -> String {
        self.lines(true)
            .into_iter()
            .skip(1)
            .take(23)
            .filter(|l| !l.is_empty())
            .collect::<Vec<_>>()
            .join("\n")
    }

    fn lines(&self, boxed_only: bool) -> Vec<String> {
        let g = self.render();
        (0..ROWS)
            .map(|r| {
                let s: String = g[r * COLS..(r + 1) * COLS]
                    .iter()
                    .map(|c| {
                        if c.mosaic != 0
                            || c.conceal != 0
                            || (boxed_only && c.boxed == 0)
                            || c.dh == 2
                        {
                            ' '
                        } else {
                            char::from_u32(c.ch).unwrap_or(' ')
                        }
                    })
                    .collect();
                let s = s.trim_end().to_owned();
                if boxed_only {
                    s.trim_start().to_owned()
                } else {
                    s
                }
            })
            .collect()
    }
}

#[derive(Clone, Debug, Default)]
struct Entry {
    live: TtxPage,
    done: Option<TtxPage>,
}

/// Decodes the teletext of one PID into a page store.
#[derive(Debug)]
pub struct TeletextDecoder {
    pes: PesAssembler,
    pages: BTreeMap<u32, Entry>,
    cur: [Option<u32>; 9],
    version: u64,
    /// Data units decoded.
    pub packets: u64,
    /// Pages completed (a counter for "something new").
    pub completed: u64,
}

impl TeletextDecoder {
    pub fn new(pid: u16) -> Self {
        TeletextDecoder {
            pes: PesAssembler::new(pid, 64 * 1024),
            pages: BTreeMap::new(),
            cur: [None; 9],
            version: 0,
            packets: 0,
            completed: 0,
        }
    }

    pub fn pid(&self) -> u16 {
        self.pes.pid()
    }

    pub fn reset(&mut self) {
        *self = TeletextDecoder::new(self.pid());
    }

    pub fn loss(&mut self) {
        self.pes.loss();
    }

    /// A transport packet (others PIDs are ignored).
    pub fn push(&mut self, p: &[u8; TS_PACKET]) {
        let mut done = Vec::new();
        self.pes.push(p, |pes| done.push(pes.to_vec()));
        for pes in done {
            self.feed_pes(&pes);
        }
    }

    /// A whole PES packet.
    pub fn feed_pes(&mut self, pes: &[u8]) {
        let mut off = vec![0u32; pes.len() / 46 + 2];
        let n = pes_units(pes, &mut off).min(off.len());
        for &o in &off[..n] {
            let o = o as usize;
            if let Some(u) = pes
                .get(o..o + 44)
                .and_then(|s| <&[u8; 44]>::try_from(s).ok())
            {
                self.data_unit(u);
            }
        }
    }

    fn close(&mut self, key: Option<u32>) {
        if let Some(e) = key.and_then(|k| self.pages.get_mut(&k)) {
            e.live.complete = true;
            e.done = Some(e.live.clone());
            self.completed += 1;
        }
    }

    fn data_unit(&mut self, u: &[u8; 44]) {
        let d = decode_unit(u);
        if d.kind == UNIT_IGNORE {
            return;
        }
        self.packets += 1;
        let mag = d.mag.clamp(1, 8) as usize;
        match d.kind {
            UNIT_HEADER => {
                if d.serial != 0 {
                    for m in 1..=8 {
                        let k = self.cur[m].take();
                        self.close(k);
                    }
                } else {
                    let k = self.cur[mag].take();
                    self.close(k);
                }
                if d.page_ok == 0 {
                    return;
                }
                let key = (d.number as u32) << 16 | d.subcode as u32;
                if self.pages.len() >= MAX_PAGES && !self.pages.contains_key(&key) {
                    let mut age: Vec<(u64, u32)> = self
                        .pages
                        .iter()
                        .map(|(k, e)| (e.live.version, *k))
                        .collect();
                    age.sort_unstable();
                    for (_, k) in age.iter().take(512) {
                        self.pages.remove(k);
                    }
                }
                self.version += 1;
                let v = self.version;
                let p = &mut self.pages.entry(key).or_default().live;
                if d.erase != 0 || p.number == 0 {
                    p.rows = [[b' '; COLS]; ROWS];
                    p.row_mask = 0;
                    p.fastext = [0; 6];
                }
                p.number = d.number as u16;
                p.subcode = d.subcode as u16;
                p.complete = false;
                p.serial = d.serial != 0;
                p.newsflash = d.newsflash != 0;
                p.subtitle = d.subtitle != 0;
                p.inhibit = d.inhibit != 0;
                p.national = d.national as u8;
                p.rows[0][..8].fill(b' ');
                p.rows[0][8..].copy_from_slice(&d.head);
                p.row_mask |= 1;
                p.version = v;
                self.cur[mag] = Some(key);
            }
            UNIT_ROW => {
                let Some(k) = self.cur[mag] else { return };
                self.version += 1;
                let v = self.version;
                if let Some(e) = self.pages.get_mut(&k) {
                    let r = (d.row as usize).min(ROWS - 1);
                    e.live.rows[r] = d.row_data;
                    e.live.row_mask |= 1 << r;
                    e.live.version = v;
                }
            }
            UNIT_FASTEXT => {
                let Some(k) = self.cur[mag] else { return };
                if let Some(e) = self.pages.get_mut(&k) {
                    for l in 0..6 {
                        match d.link_act[l] {
                            1 => e.live.fastext[l] = 0,
                            2 => e.live.fastext[l] = d.link_page[l].clamp(0, 899) as u16,
                            _ => {}
                        }
                    }
                }
            }
            _ => {}
        }
    }

    /// The newest completed copy of a page (the partial one while none has completed); `subcode` None: the subpage
    /// that arrived last.
    pub fn page(&self, number: u16, subcode: Option<u16>) -> Option<TtxPage> {
        let lo = (number as u32) << 16;
        let mut best: Option<&Entry> = None;
        let mut best_v = 0;
        for (k, e) in self.pages.range(lo..lo + 0x10000) {
            if subcode.is_some_and(|s| (k & 0xFFFF) as u16 != s) {
                continue;
            }
            let v = e.done.as_ref().unwrap_or(&e.live).version;
            if best.is_none() || v >= best_v {
                best = Some(e);
                best_v = v;
            }
        }
        best.map(|e| {
            let mut p = e.done.clone().unwrap_or_else(|| e.live.clone());
            p.fastext = e.live.fastext;
            p
        })
    }

    /// The page numbers seen so far.
    pub fn pages(&self) -> Vec<u16> {
        let mut v: Vec<u16> = self.pages.keys().map(|k| (k >> 16) as u16).collect();
        v.dedup();
        v
    }

    /// Subcodes held for a page number.
    pub fn subpages(&self, number: u16) -> Vec<u16> {
        let lo = (number as u32) << 16;
        self.pages
            .range(lo..lo + 0x10000)
            .map(|(k, _)| (k & 0xFFFF) as u16)
            .collect()
    }
}

/// Hamming 8/4 code words of the nibbles 0..15 (transmission order, EN 300 706 8.2).
pub const HAMMING84: [u8; 16] = [
    0x15, 0x02, 0x49, 0x5E, 0x64, 0x73, 0x38, 0x2F, 0xD0, 0xC7, 0x8C, 0x9B, 0xA1, 0xB6, 0xFD, 0xEA,
];

/// A 7 bit character with odd parity.
pub fn odd_parity(c: u8) -> u8 {
    let c = c & 0x7F;
    if c.count_ones().is_multiple_of(2) {
        c | 0x80
    } else {
        c
    }
}

/// Build the 44 byte data unit payload of a packet (as it is in the PES: bit reversed), for test signals.
/// `data` are the 40 bytes after the two address bytes, already coded (Hamming or parity).
pub fn encode_unit(mag: u8, row: u8, data: &[u8; 40]) -> [u8; 44] {
    let m = mag & 7;
    let addr = m | (row << 3);
    let mut u = [0u8; 44];
    u[0] = 0x2C; // field parity / line offset (ignored by the decoder)
    u[1] = 0xE4;
    u[2] = HAMMING84[(addr & 15) as usize].reverse_bits();
    u[3] = HAMMING84[(addr >> 4) as usize].reverse_bits();
    for i in 0..40 {
        u[4 + i] = data[i].reverse_bits();
    }
    u
}

/// The data of a page header (page number 100..899, subcode, control bits C4..C14 as in EN 300 706 table 2:
/// `erase`, `subtitle`) followed by 32 header characters.
pub fn header_data(page: u16, subcode: u16, erase: bool, subtitle: bool, text: &str) -> [u8; 40] {
    let pu = (page % 10) as usize;
    let pt = (page / 10 % 10) as usize;
    let mut d = [0u8; 40];
    d[0] = HAMMING84[pu];
    d[1] = HAMMING84[pt];
    let s = subcode as usize;
    d[2] = HAMMING84[s & 15];
    d[3] = HAMMING84[((s >> 4) & 7) | if erase { 8 } else { 0 }];
    d[4] = HAMMING84[(s >> 8) & 15];
    d[5] = HAMMING84[((s >> 12) & 3) | if subtitle { 8 } else { 0 }];
    d[6] = HAMMING84[0];
    d[7] = HAMMING84[0];
    let t = text.as_bytes();
    for i in 0..32 {
        d[8 + i] = odd_parity(*t.get(i).unwrap_or(&b' '));
    }
    d
}

/// The data of a display row.
pub fn row_data(text: &[u8]) -> [u8; 40] {
    let mut d = [0u8; 40];
    for (i, b) in d.iter_mut().enumerate() {
        *b = odd_parity(*text.get(i).unwrap_or(&b' '));
    }
    d
}

/// A teletext PES packet (data_identifier 0x10) carrying these units, padded to a whole number of 184 byte packets.
pub fn teletext_pes(units: &[[u8; 44]], pts: Option<f64>) -> Vec<u8> {
    let mut body = vec![0x10u8];
    for u in units {
        body.push(0x02);
        body.push(44);
        body.extend_from_slice(u);
    }
    // EN 300 472: the PES header length is 0x24 so that the whole packet is a multiple of 184 bytes
    let mut pes = crate::ts::make_pes(0xBD, pts, &[], false);
    let hl_now = pes[8] as usize;
    let pad = 0x24usize.saturating_sub(hl_now);
    pes[8] = (hl_now + pad) as u8;
    pes.extend(std::iter::repeat_n(0xFF, pad));
    pes.extend_from_slice(&body);
    // 45 header bytes + data_identifier = 46, then 46 per unit: stuffing units make it a multiple of 184
    while !pes.len().is_multiple_of(184) {
        pes.extend_from_slice(&[0xFF, 44]);
        pes.extend(std::iter::repeat_n(0xFF, 44));
    }
    let l = pes.len() - 6;
    pes[4] = (l >> 8) as u8;
    pes[5] = l as u8;
    pes
}

#[cfg(test)]
mod tests {
    use super::*;
    use rusty_air_sdr_dvbsi::teletext::hamming84;

    #[test]
    fn hamming_table() {
        for (n, &c) in HAMMING84.iter().enumerate() {
            assert_eq!(hamming84(c), n as i32);
        }
    }

    #[test]
    fn page_roundtrip() {
        let units = [
            encode_unit(
                1,
                0,
                &header_data(100, 0, true, false, "RustyAirSDR 100 Tue 08 Dec"),
            ),
            encode_unit(1, 1, &row_data(b"Hello teletext")),
            encode_unit(1, 0, &header_data(101, 0, true, false, "next")),
        ];
        let pes = teletext_pes(&units, Some(1.0));
        let mut d = TeletextDecoder::new(0x200);
        d.feed_pes(&pes);
        let p = d.page(100, None).unwrap();
        assert!(p.complete);
        assert!(p.text().contains("Hello teletext"), "{}", p.text());
        assert!(p.text().lines().next().unwrap().contains("RustyAirSDR 100"));
        assert_eq!(d.pages(), vec![100, 101]);
    }
}
