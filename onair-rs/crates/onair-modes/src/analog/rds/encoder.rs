// SPDX-License-Identifier: GPL-3.0-or-later
//! The RDS group encoder of the test transmitter.

use super::{OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_D, encode_block};

/// Group sequence of the test transmitter: four 0A groups (PS) and one 2A
/// group (RT) per cycle, as the C++ generator.
#[derive(Debug, Clone)]
pub struct RdsEncoder {
    pi: u16,
    pty: u8,
    ps: [u8; 8],
    rt: Vec<u8>,
    k: u64,
    rt_seg: usize,
    last: bool,
}

impl RdsEncoder {
    pub fn new(pi: u16, pty: u8, ps: &str, rt: &str) -> Self {
        let mut p = [b' '; 8];
        for (d, s) in p.iter_mut().zip(ps.bytes()) {
            *d = s;
        }
        let mut r: Vec<u8> = rt.bytes().take(64).collect();
        if r.len() < 64 {
            r.push(0x0D);
        }
        while !r.len().is_multiple_of(4) {
            r.push(b' ');
        }
        RdsEncoder {
            pi,
            pty,
            ps: p,
            rt: r,
            k: 0,
            rt_seg: 0,
            last: false,
        }
    }

    /// The next group as 104 differentially encoded channel bits.
    pub fn next_group(&mut self, out: &mut Vec<bool>) {
        let k = self.k;
        self.k += 1;
        let common = (self.pty as u16 & 31) << 5;
        let b: [u16; 4] = if k % 5 < 4 {
            let seg = (k % 5) as usize;
            // TP 0, TA 0, music, DI bit, segment address
            let b1 = common | 8 | 4 | seg as u16;
            [
                self.pi,
                b1,
                0xCDCD,
                u16::from_be_bytes([self.ps[seg * 2], self.ps[seg * 2 + 1]]),
            ]
        } else {
            let nseg = self.rt.len() / 4;
            let seg = self.rt_seg % nseg.max(1);
            self.rt_seg = (seg + 1) % nseg.max(1);
            let r = &self.rt[seg * 4..seg * 4 + 4];
            [
                self.pi,
                0x2000 | common | seg as u16,
                u16::from_be_bytes([r[0], r[1]]),
                u16::from_be_bytes([r[2], r[3]]),
            ]
        };
        let offs = [OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_D];
        for (info, off) in b.into_iter().zip(offs) {
            let blk = encode_block(info, off);
            for j in (0..26).rev() {
                let d = ((blk >> j) & 1 == 1) ^ self.last;
                out.push(d);
                self.last = d;
            }
        }
    }
}
