// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl AsmFramer {
    pub fn new(ccsds_len: usize) -> Self {
        AsmFramer {
            st: AsmSt::Hunt,
            sh: 0,
            nb: 0,
            inv: false,
            ccsds: false,
            acc: 0,
            acc_bits: 0,
            flags: 0,
            need: 0,
            body: Vec::new(),
            ccsds_len,
        }
    }
    pub fn reset(&mut self) {
        *self = AsmFramer::new(self.ccsds_len);
    }
    pub fn in_frame(&self) -> bool {
        self.st != AsmSt::Hunt
    }
    pub fn bit(&mut self, b: u8) -> Option<AsmEvent> {
        if self.st == AsmSt::Hunt {
            self.sh = (self.sh << 1) | (b as u32 & 1);
            self.nb += 1;
            if self.nb < 32 {
                return None;
            }
            for (k, a) in [ASM_AX100, ASM_CCSDS].into_iter().enumerate() {
                let e = (self.sh ^ a).count_ones();
                let ei = (!self.sh ^ a).count_ones();
                if e <= ASM_MAX_ERR || ei <= ASM_MAX_ERR {
                    self.inv = ei < e;
                    self.ccsds = k == 1;
                    self.acc = 0;
                    self.acc_bits = 0;
                    self.body.clear();
                    if self.ccsds {
                        self.st = AsmSt::Body;
                        self.need = self.ccsds_len;
                        self.flags = 0;
                    } else {
                        self.st = AsmSt::Golay;
                    }
                    return None;
                }
            }
            return None;
        }
        let v = (b ^ u8::from(self.inv)) & 1;
        self.acc = (self.acc << 1) | v as u32;
        self.acc_bits += 1;
        if self.st == AsmSt::Golay {
            if self.acc_bits < 24 {
                return None;
            }
            let d = golay_decode(self.acc & 0xFF_FFFF);
            self.acc = 0;
            self.acc_bits = 0;
            match d {
                Some(d) if (d & 0xFF) >= 5 => {
                    self.flags = d & 0xF00;
                    self.need = (d & 0xFF) as usize;
                    self.st = AsmSt::Body;
                    return None;
                }
                _ => {
                    self.st = AsmSt::Hunt;
                    self.nb = 0;
                    return Some(AsmEvent {
                        ccsds: false,
                        body: Vec::new(),
                        flags: 0,
                        golay_failed: true,
                    });
                }
            }
        }
        if self.acc_bits < 8 {
            return None;
        }
        self.body.push(self.acc as u8);
        self.acc = 0;
        self.acc_bits = 0;
        if self.body.len() >= self.need {
            self.st = AsmSt::Hunt;
            self.nb = 0;
            self.sh = 0;
            return Some(AsmEvent {
                ccsds: self.ccsds,
                body: std::mem::take(&mut self.body),
                flags: self.flags,
                golay_failed: false,
            });
        }
        None
    }
}

impl Default for MoreConfig {
    fn default() -> Self {
        MoreConfig {
            u482c: true,
            ngham: true,
            mobitex: true,
            usp: true,
            concat: true,
            concat_params: ConcatParams::default(),
            mobitex_variant: MobitexVariant::Default,
        }
    }
}

impl SyncScan {
    pub(super) fn new(sync: u64, len: u32, max_err: u32, need: usize, early_bits: usize) -> Self {
        let mut r = 1;
        while r < need + 128 {
            r <<= 1;
        }
        SyncScan {
            sync,
            mask: if len >= 64 { !0 } else { (1u64 << len) - 1 },
            len,
            max_err,
            need,
            ring: vec![0.0; r],
            pos: 0,
            sh: 0,
            pend: VecDeque::new(),
            early_bits,
            skip_until: 0,
        }
    }
    pub(super) fn busy(&self) -> bool {
        self.pend.iter().any(|p| p.checked || self.early_bits == 0)
    }
    pub(super) fn take(&self, p: &Pend, n: usize) -> Vec<f32> {
        let m = self.ring.len() - 1;
        (0..n)
            .map(|i| {
                let x = self.ring[((p.start + i as u64) as usize) & m];
                if p.inv { -x } else { x }
            })
            .collect()
    }
    /// `early`: the frame's length in bits from the first `early_bits` (0: not a frame). `done`: decodes; the bits the frame took (0: none).
    pub(super) fn push(
        &mut self,
        s: f32,
        early: &dyn Fn(&[f32]) -> usize,
        done: &mut dyn FnMut(&[f32], bool, u64) -> usize,
    ) {
        let m = self.ring.len() - 1;
        self.ring[(self.pos as usize) & m] = s;
        self.pos += 1;
        self.sh = (self.sh << 1) | u64::from(s > 0.0);
        if self.pos >= self.len as u64 && self.pos >= self.skip_until {
            let e = ((self.sh ^ self.sync) & self.mask).count_ones();
            if e <= self.max_err || self.len - e <= self.max_err {
                if self.pend.len() >= MAX_PEND {
                    self.pend.pop_front();
                }
                self.pend.push_back(Pend {
                    start: self.pos,
                    inv: e > self.max_err,
                    need: self.need,
                    checked: self.early_bits == 0,
                });
            }
        }
        let mut k = 0;
        while k < self.pend.len() {
            let p = self.pend[k];
            let have = (self.pos - p.start) as usize;
            if p.start < self.skip_until {
                self.pend.remove(k);
                continue;
            }
            let mut p = p;
            if !p.checked && have >= self.early_bits {
                let n = early(&self.take(&p, self.early_bits));
                if n == 0 {
                    self.pend.remove(k);
                    continue;
                }
                p.need = n.min(self.need);
                p.checked = true;
                self.pend[k] = p;
            }
            if p.checked && have >= p.need {
                self.pend.remove(k);
                let v = self.take(&p, p.need);
                let used = done(&v, p.inv, p.start);
                if used > 0 {
                    self.skip_until = p.start + used.min(p.need) as u64;
                }
                continue;
            }
            k += 1;
        }
    }
}

pub(super) fn hard_bytes(v: &[f32]) -> Vec<u8> {
    let mut b = vec![0u8; v.len() / 8];
    for i in 0..b.len() * 8 {
        if v[i] > 0.0 {
            b[i >> 3] |= 0x80 >> (i & 7);
        }
    }
    b
}

pub(super) fn word24(v: &[f32]) -> u32 {
    v.iter()
        .take(24)
        .fold(0u32, |w, &x| (w << 1) | u32::from(x > 0.0))
}
