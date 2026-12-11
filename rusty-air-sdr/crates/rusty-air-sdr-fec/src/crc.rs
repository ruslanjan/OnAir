// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Cyclic redundancy checks with parameters: one implementation for all mode crates.
//!
//! A [`Crc`] is a model: width (1 to 32 bits), polynomial, start value of the register, final XOR and the direction
//! of the shift. The two directions are the two forms that the mode crates used:
//!
//! - [`Crc::msb`]: the register shifts left and a byte enters with its highest bit first. The polynomial is in the
//!   normal form (for example `0x1021`).
//! - [`Crc::lsb`]: the register shifts right and a byte enters with its lowest bit first. The polynomial is in the
//!   reflected form (for example `0x8408`), and the start value is the value of the register as this form holds it.
//!
//! [`Crc::bytes`] is the checksum of bytes. [`Crc::bits`] is the checksum of a bit sequence with one bit in each
//! element (only the lowest bit of an element is used). [`Crc::start`], [`Crc::update`] and [`Crc::finish`] do the
//! same in steps, for data that comes in parts or for a start value that is not the one of the model.
//!
//! A [`CrcTable`] is a model with a table of 256 entries: one table look-up for each byte. The common models are
//! ready as statics, for example [`CRC16_X25`] and [`CRC32_IEEE`].

mod models;
#[cfg(test)]
mod tests;

pub use models::*;

/// The parameters of one CRC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crc {
    width: u32,
    poly: u32,
    init: u32,
    xorout: u32,
    lsb: bool,
}

const fn mask_of(width: u32) -> u32 {
    if width >= 32 {
        u32::MAX
    } else {
        (1u32 << width) - 1
    }
}

impl Crc {
    /// A model with a register that shifts left (data enters highest bit first). `poly` is in the normal form.
    /// Bits of `poly` and `init` above `width` are ignored. Panics when `width` is not 1 to 32.
    pub const fn msb(width: u32, poly: u32, init: u32, xorout: u32) -> Crc {
        assert!(width >= 1 && width <= 32);
        let m = mask_of(width);
        Crc {
            width,
            poly: poly & m,
            init: init & m,
            xorout: xorout & m,
            lsb: false,
        }
    }

    /// A model with a register that shifts right (data enters lowest bit first). `poly` is in the reflected form,
    /// and `init` is the start value of that register. Panics when `width` is not 1 to 32.
    pub const fn lsb(width: u32, poly: u32, init: u32, xorout: u32) -> Crc {
        assert!(width >= 1 && width <= 32);
        let m = mask_of(width);
        Crc {
            width,
            poly: poly & m,
            init: init & m,
            xorout: xorout & m,
            lsb: true,
        }
    }

    /// The width in bits.
    pub const fn width(&self) -> u32 {
        self.width
    }

    /// The start value of the register.
    pub const fn start(&self) -> u32 {
        self.init
    }

    /// The checksum for a register value: the final XOR.
    pub const fn finish(&self, reg: u32) -> u32 {
        (reg ^ self.xorout) & mask_of(self.width)
    }

    /// One bit into the register.
    #[inline]
    const fn step(&self, reg: u32, bit: u32) -> u32 {
        if self.lsb {
            let fb = (reg ^ bit) & 1;
            (reg >> 1) ^ (self.poly & fb.wrapping_neg())
        } else {
            let fb = ((reg >> (self.width - 1)) ^ bit) & 1;
            ((reg << 1) & mask_of(self.width)) ^ (self.poly & fb.wrapping_neg())
        }
    }

    /// One byte into the register.
    #[inline]
    const fn step_byte(&self, mut reg: u32, byte: u8) -> u32 {
        let mut k = 0;
        while k < 8 {
            let bit = if self.lsb {
                (byte >> k) & 1
            } else {
                (byte >> (7 - k)) & 1
            };
            reg = self.step(reg, bit as u32);
            k += 1;
        }
        reg
    }

    /// Bytes into the register `reg`. Returns the new register value (without the final XOR).
    pub fn update(&self, reg: u32, data: &[u8]) -> u32 {
        let reg = reg & mask_of(self.width);
        data.iter().fold(reg, |r, &b| self.step_byte(r, b))
    }

    /// Bits into the register `reg`, one bit in each element, in the sequence of the slice.
    pub fn update_bits(&self, reg: u32, bits: &[u8]) -> u32 {
        let reg = reg & mask_of(self.width);
        bits.iter().fold(reg, |r, &b| self.step(r, (b & 1) as u32))
    }

    /// The checksum of `data`.
    pub fn bytes(&self, data: &[u8]) -> u32 {
        self.finish(self.update(self.init, data))
    }

    /// The checksum of a bit sequence, one bit in each element.
    pub fn bits(&self, bits: &[u8]) -> u32 {
        self.finish(self.update_bits(self.init, bits))
    }
}

/// A [`Crc`] of 8 to 32 bits with its byte table.
#[derive(Clone, Debug)]
pub struct CrcTable {
    crc: Crc,
    table: [u32; 256],
}

impl CrcTable {
    /// The table of a model. Panics when the width is less than 8.
    pub const fn new(crc: Crc) -> CrcTable {
        assert!(crc.width >= 8);
        // the entry of a byte is the register after that byte entered an empty register
        let zero = Crc {
            init: 0,
            xorout: 0,
            ..crc
        };
        let mut table = [0u32; 256];
        let mut i = 0;
        while i < 256 {
            table[i] = zero.step_byte(0, i as u8);
            i += 1;
        }
        CrcTable { crc, table }
    }

    /// The model.
    pub const fn model(&self) -> Crc {
        self.crc
    }

    /// The start value of the register.
    pub const fn start(&self) -> u32 {
        self.crc.init
    }

    /// The checksum for a register value: the final XOR.
    pub const fn finish(&self, reg: u32) -> u32 {
        self.crc.finish(reg)
    }

    /// Bytes into the register `reg`. Returns the new register value (without the final XOR).
    pub fn update(&self, reg: u32, data: &[u8]) -> u32 {
        let w = self.crc.width;
        let mut reg = reg & mask_of(w);
        if self.crc.lsb {
            for &b in data {
                reg = (reg >> 8) ^ self.table[((reg ^ b as u32) & 0xFF) as usize];
            }
        } else {
            let m = mask_of(w);
            for &b in data {
                let i = ((reg >> (w - 8)) ^ b as u32) & 0xFF;
                // `<< 8` of a 32-bit register drops the high byte, which is the correct result
                reg = ((reg << 8) & m) ^ self.table[i as usize];
            }
        }
        reg
    }

    /// The checksum of `data`.
    pub fn bytes(&self, data: &[u8]) -> u32 {
        self.finish(self.update(self.crc.init, data))
    }

    /// The checksum of a bit sequence, one bit in each element.
    pub fn bits(&self, bits: &[u8]) -> u32 {
        self.crc.bits(bits)
    }

    /// Bits into the register `reg`, one bit in each element.
    pub fn update_bits(&self, reg: u32, bits: &[u8]) -> u32 {
        self.crc.update_bits(reg, bits)
    }
}
