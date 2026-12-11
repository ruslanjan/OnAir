// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Instrument decoders of the links (port of core/src/xband/xband_instr.cpp), next to the packet builders
// of the test signal. Packet layouts from SatDump's plugins jpss_support, eos_support, noaa_metop_support,
// gcom_support, metopsg_support, landsat_support, proba_support, oceansat_support, kanopus_support and
// dmsp_support (GPL-3.0, Copyright Aang23 and contributors), as the C++ has them.

use super::*;

pub(super) fn ocm_mask() -> Vec<u8> {
    let pn = OS_PN.as_bytes();
    let mut mask = vec![0u8; 102_350];
    let (mut o, mut b, mut sh) = (0usize, 0, 0u8);
    'outer: for _ in 0..400 {
        for &c in pn.iter().take(2047) {
            sh = sh << 1 | (c - b'0');
            b += 1;
            if b == 8 {
                mask[o] = sh;
                o += 1;
                b = 0;
                if o >= mask.len() {
                    break 'outer;
                }
            }
        }
    }
    mask
}

pub(super) fn ocm_derand(mask: &[u8], d: &mut [u8]) {
    for i in 0..59 {
        d[i] ^= 0xFF - mask[i + 2047 - 59];
    }
    for i in 59..OCM_FRAME {
        d[i] ^= 0xFF - mask[i - 59];
    }
}

/// A frame of the test signal: the OCM reader's layout, randomised as the link sends it, the sync word over the first 34 bits.
pub fn ocm_frame(line: usize, mask: &[u8]) -> Vec<u8> {
    let mut f = vec![0u8; OCM_FRAME];
    let mut pos = OCM_START;
    let mut lb = vec![0u16; OCM_W * 10];
    for x in 0..OCM_W {
        for c in 0..8 {
            lb[x * 10 + c] = test_pixel(c, x, line);
        }
    }
    for i in (0..OCM_W * 10).step_by(2) {
        f[pos] = (lb[i] >> 4) as u8;
        f[pos + 1] = ((lb[i] & 15) << 4 | lb[i + 1] >> 8) as u8;
        f[pos + 2] = lb[i + 1] as u8;
        pos += 3;
    }
    ocm_derand(mask, &mut f);
    for i in 0..34 {
        let m = 0x80u8 >> (i & 7);
        if OCM_SYNC >> (33 - i) & 1 != 0 {
            f[i >> 3] |= m;
        } else {
            f[i >> 3] &= !m;
        }
    }
    f
}

impl OcmDec {
    pub(super) fn new(s: &mut Store) -> Self {
        let mut plane = [0; 8];
        for (i, p) in plane.iter_mut().enumerate() {
            *p = s.add(&format!("OCM {}", i + 1), 0.0, OCM_W);
        }
        OcmDec {
            plane,
            lines: 0,
            mask: ocm_mask(),
        }
    }
    pub(super) fn frame(&mut self, f: &[u8], s: &mut Store) {
        if f.len() < OCM_FRAME {
            return;
        }
        let mut d = f[..OCM_FRAME].to_vec();
        ocm_derand(&self.mask, &mut d);
        let mut pos = OCM_START;
        let mut lb = vec![0u16; OCM_W * 10];
        for i in (0..OCM_W * 10).step_by(2) {
            lb[i] = (d[pos] as u16) << 4 | (d[pos + 1] as u16) >> 4;
            lb[i + 1] = (d[pos + 1] as u16 & 15) << 8 | d[pos + 2] as u16;
            pos += 3;
        }
        let mut row = vec![0u16; OCM_W];
        for c in 0..8 {
            for (x, r) in row.iter_mut().enumerate() {
                *r = lb[x * 10 + c] << 4;
            }
            s.plane_mut(self.plane[c]).set_row(self.lines, &row);
        }
        self.lines += 1;
    }
}

impl KanopusDec {
    pub(super) fn new(s: &mut Store) -> Self {
        let mut plane = [0; 10];
        for (i, p) in plane.iter_mut().enumerate().take(6) {
            *p = s.add(&format!("PSS swath {}", i + 1), 0.64, 1920);
        }
        for i in 0..4 {
            plane[6 + i] = s.add(&format!("MSS {}", i + 1), 0.0, 1920);
        }
        KanopusDec {
            plane,
            lines: 0,
            global: 0,
            cnt: false,
            bad_cnt: 0,
            wip: vec![0; PMSS_PX * PMSS_LINES],
            wip_id: [0; 16],
            images: 0,
            n_lines: [0; 10],
        }
    }
    pub(super) fn frame(&mut self, f: &[u8], s: &mut Store) {
        if f.len() < PMSS_FRAME {
            return;
        }
        let mut counter = (((f[1946] as usize & 0xF) << 8) | f[1945] as usize) >> 1;
        if !self.cnt {
            if counter == (self.global + 1) % PMSS_LINES {
                self.cnt = true;
            } else {
                self.global = counter;
            }
        }
        if self.cnt {
            let orig = counter;
            counter = self.global + 1;
            self.global = counter;
            if orig != self.global {
                self.bad_cnt += 1;
            } else {
                self.bad_cnt = 0;
            }
            if self.bad_cnt > 2 {
                self.cnt = false;
            }
        }
        self.global %= PMSS_LINES;
        if !self.cnt {
            return;
        }
        let counter = self.global;
        let id = (f[1944] & 0xF) as usize;
        self.wip[PMSS_PX * counter..PMSS_PX * (counter + 1)].copy_from_slice(&f[16..16 + PMSS_PX]);
        self.wip_id[id] += 1;
        if counter == PMSS_LINES - 1 {
            let mut cid = 0;
            let mut best = 0;
            for (i, &n) in self.wip_id.iter().enumerate() {
                if n > best {
                    best = n;
                    cid = i;
                }
            }
            self.wip_id = [0; 16];
            let p = match cid {
                1..=6 => Some(cid - 1),
                7..=10 => Some(6 + cid - 7),
                _ => None,
            };
            if let Some(p) = p {
                let mut row = vec![0u16; 1920];
                for y in 30..493 {
                    for (x, r) in row.iter_mut().enumerate() {
                        *r = (self.wip[y * PMSS_PX + 4 + x] as u16) << 8;
                    }
                    s.plane_mut(self.plane[p]).set_row(self.n_lines[p], &row);
                    self.n_lines[p] += 1;
                }
                self.lines = self.n_lines.iter().copied().max().unwrap_or(0);
                self.images += 1;
            }
            self.wip.fill(0);
        }
    }
}

impl Instruments {
    pub fn new(profile: Profile) -> Self {
        let mut store = Store::default();
        use Profile::*;
        let dec = match profile {
            Npp | Jpss2 => Dec::Viirs(Box::new(ViirsDec::new(&mut store))),
            AquaAura | Terra => Dec::Modis(Box::new(ModisDec::new(&mut store))),
            MetopDump => Dec::Avhrr(Box::new(AvhrrDec::new(&mut store))),
            GcomW1 => Dec::Amsr2(Box::new(Amsr2Dec::new(&mut store))),
            LandsatX => Dec::Tirs(Box::new(TirsDec::new(&mut store))),
            MetopSg => Dec::Metimage(Box::new(MetimageDec::new(&mut store))),
            Dmsp => Dec::Dmsp(Box::new(DmspDec::new(&mut store))),
            ProbaS => Dec::Veg(Box::new(VegDec::new(&mut store))),
            Oceansat2 => Dec::Ocm(Box::new(OcmDec::new(&mut store))),
            Kanopus => Dec::Kanopus(Box::new(KanopusDec::new(&mut store))),
            _ => Dec::None,
        };
        Instruments {
            profile,
            link: *profile.link(),
            store,
            dec,
            demux: vec![Demux::default(); 64],
            pkts: Vec::new(),
            apids: BTreeMap::new(),
            sat: String::new(),
            scid: None,
        }
    }

    /// A CADU after `Cadu::decode`.
    pub fn frame(&mut self, c: &[u8]) {
        let Some(h): Option<Header> = parse_header(&self.link, c) else {
            return;
        };
        self.scid = Some(h.scid);
        if let Some(n) = self.profile.sat_name(h.scid) {
            self.sat = n.to_owned();
        }
        if let Dec::Avhrr(a) = &mut self.dec {
            a.cal.sat_index = if h.scid == 13 { 1 } else { 0 };
        }
        let m = self.link.mpdu;
        if m == 0 || !self.profile.wanted_vcid(h.vcid) || h.data + m > c.len() {
            return;
        }
        let mut pk = std::mem::take(&mut self.pkts);
        pk.clear();
        self.demux[(h.vcid & 63) as usize].push(
            &h,
            &c[h.data..h.data + m],
            !self.link.tm_frames,
            &mut pk,
        );
        for p in &pk {
            self.packet(p);
        }
        self.pkts = pk;
    }

    pub(super) fn packet(&mut self, p: &Packet) {
        if self.apids.len() < 2048 || self.apids.contains_key(&p.apid) {
            *self.apids.entry(p.apid).or_insert(0) += 1;
        }
        let s = &mut self.store;
        match &mut self.dec {
            Dec::Viirs(d) if (800..=823).contains(&p.apid) => d.packet(p, s),
            Dec::Modis(d) if p.apid == 64 => d.packet(p, s),
            Dec::Avhrr(d) => d.packet(p, s),
            Dec::Amsr2(d) => d.packet(p, s),
            Dec::Tirs(d) => d.packet(p, s),
            Dec::Metimage(d) => d.packet(p, s),
            Dec::Veg(d) => d.packet(p, s),
            _ => {}
        }
    }

    /// A DMSP RTD frame (150 bits from the sync word).
    pub fn raw_frame(&mut self, f: &[u8]) {
        if let Dec::Dmsp(d) = &mut self.dec {
            d.frame(f, &mut self.store);
        }
    }
    /// A 92220-byte Oceansat-2 frame, randomised.
    pub fn oceansat_frame(&mut self, f: &[u8]) {
        if let Dec::Ocm(d) = &mut self.dec {
            d.frame(f, &mut self.store);
        }
    }
    /// A 1960-byte Kanopus-V PMSS frame.
    pub fn kanopus_frame(&mut self, f: &[u8]) {
        if let Dec::Kanopus(d) = &mut self.dec {
            d.frame(f, &mut self.store);
        }
    }

    pub fn packets(&self) -> u64 {
        self.demux.iter().map(|d| d.packets).sum()
    }
    pub fn packets_dropped(&self) -> u64 {
        self.demux.iter().map(|d| d.dropped).sum()
    }
    pub fn lines(&self) -> u64 {
        match &self.dec {
            Dec::None => 0,
            Dec::Viirs(d) => d.lines,
            Dec::Modis(d) => d.lines as u64,
            Dec::Avhrr(d) => d.lines as u64 + d.last_ms.is_some() as u64,
            Dec::Amsr2(d) => d.lines as u64,
            Dec::Tirs(d) => d.lines.iter().copied().max().unwrap_or(0) as u64,
            Dec::Metimage(d) => d.line_count,
            Dec::Dmsp(d) => d.lines as u64,
            Dec::Veg(d) => d.lines.iter().copied().max().unwrap_or(0) as u64,
            Dec::Ocm(d) => d.lines as u64,
            Dec::Kanopus(d) => d.lines as u64,
        }
    }
    /// Frames of a MODIS packet that failed their checksum, Kanopus-V images.
    pub fn extra(&self) -> Option<(&'static str, u64)> {
        match &self.dec {
            Dec::Modis(d) => Some(("MODIS packets failing the checksum", d.bad)),
            Dec::Kanopus(d) => Some(("PMSS images", d.images)),
            _ => None,
        }
    }
    pub fn avhrr_cal(&self) -> Option<&AvhrrCal> {
        match &self.dec {
            Dec::Avhrr(d) => Some(&d.cal),
            _ => None,
        }
    }
    pub fn ocm_mask(&self) -> Option<&[u8]> {
        match &self.dec {
            Dec::Ocm(d) => Some(&d.mask),
            _ => None,
        }
    }
    /// The end of a pass: what is still buffered goes to the channels.
    pub fn finish(&mut self) {
        let s = &mut self.store;
        match &mut self.dec {
            Dec::Viirs(d) => d.flush_all(s),
            Dec::Metimage(d) if d.any => {
                d.flush(s);
                d.any = false;
            }
            _ => {}
        }
    }
    pub fn reset(&mut self) {
        for d in &mut self.demux {
            d.reset();
        }
    }
}

pub fn ocm_mask_table() -> Vec<u8> {
    ocm_mask()
}
