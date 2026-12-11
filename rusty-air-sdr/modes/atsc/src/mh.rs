// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC-M/H (A/153) presence detector on the decoded main transport stream. An M/H Group is 118 consecutive packets
//! of one PID at the start of a 156-packet M/H Slot (A/153 part 2, 5.3.1): runs of exactly 118 whose starts are whole
//! multiples of 156 packets apart. This finds M/H and its share of the channel; the M/H services are not decoded.

const GROUP: u32 = 118;
const SLOT: u64 = 156;
const CONFIRM: u64 = 6;

/// What the detector found.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MhStatus {
    pub present: bool,
    pub pid: u16,
    pub groups: u64,
    /// Share of the M/H Slots that carry a Group (0..1).
    pub slot_share: f64,
}

#[derive(Default)]
pub struct MhDetector {
    st: MhStatus,
    pid: Option<u16>,
    run: u32,
    pos: u64,
    run_start: u64,
    cand: Option<u16>,
    last_start: u64,
    first_start: u64,
    cand_groups: u64,
}

impl MhDetector {
    pub fn status(&self) -> MhStatus {
        self.st
    }

    pub fn reset(&mut self) {
        *self = MhDetector::default();
    }

    fn end_run(&mut self) {
        if self.run == GROUP
            && let Some(pid) = self.pid
        {
            let again = Some(pid) == self.cand
                && self.run_start != self.last_start
                && (self.run_start - self.last_start).is_multiple_of(SLOT);
            if !again {
                self.cand = Some(pid);
                self.first_start = self.run_start;
                self.cand_groups = 0;
            }
            self.last_start = self.run_start;
            self.cand_groups += 1;
            if self.cand_groups >= CONFIRM {
                self.st = MhStatus {
                    present: true,
                    pid,
                    groups: self.cand_groups,
                    slot_share: self.cand_groups as f64
                        / ((self.last_start - self.first_start) / SLOT + 1) as f64,
                };
            }
        }
        self.run = 0;
    }

    /// One packet, in order; `ok`: it passed Reed-Solomon.
    pub fn feed(&mut self, p: &[u8; 188], ok: bool) {
        let pid = (((p[1] & 0x1F) as u16) << 8) | p[2] as u16;
        if !ok || p[0] != 0x47 || p[1] & 0x80 != 0 || pid == 0x1FFF {
            self.end_run();
            self.pid = None;
        } else {
            if Some(pid) != self.pid {
                self.end_run();
                self.pid = Some(pid);
                self.run_start = self.pos;
            }
            self.run += 1;
        }
        self.pos += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_groups() {
        let mut d = MhDetector::default();
        let pk = |pid: u16| {
            let mut p = [0u8; 188];
            p[0] = 0x47;
            p[1] = (pid >> 8) as u8;
            p[2] = pid as u8;
            p
        };
        for _ in 0..10 {
            for i in 0..SLOT {
                let p = if i < GROUP as u64 {
                    pk(0x50)
                } else {
                    pk(0x31 + (i % 2) as u16)
                };
                d.feed(&p, true);
            }
        }
        let s = d.status();
        assert!(s.present);
        assert_eq!(s.pid, 0x50);
        assert!((s.slot_share - 1.0).abs() < 1e-9);
    }
}
