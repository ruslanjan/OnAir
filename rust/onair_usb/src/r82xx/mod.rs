//! Rafael Micro R820T / R820T2 / R828D tuner driver, a translation of `src/tuner_r82xx.c` of the RTL-SDR Blog fork of librtlsdr 1.3.6.
//!
//! Rafael Micro R820T/R828D driver, Copyright (C) 2013 Mauro Carvalho Chehab and Copyright (C) 2013 Steve Markgraf; a heavily modified version of the
//! Linux kernel driver (drivers/media/tuners/r820t.c); GPL-2.0-or-later. The RTL-SDR Blog changes (maximum VCO current, L-band PLL drop out, the V4 input
//! switching and notch filters) are included. Register values, tables and integer conversions are those of the C.

use crate::rtl::{RtlSdr, R820T_I2C_ADDR, R828D_I2C_ADDR};
use crate::transfer::UsbTransfer;

mod pll;
mod standard;
mod tune;

const REG_SHADOW_START: i32 = 5;
const NUM_REGS: usize = 30;
const VER_NUM: u8 = 49;

const HF: u8 = 1;
const VHF: u8 = 2;
const UHF: u8 = 3;

/// `enum r82xx_chip`
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Chip {
    R820T,
    R828D,
}

/// `enum r82xx_xtal_cap_value`
#[derive(Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)] // the unused variants document the other capacitor settings of the C (`r82xx_xtal_check` is not used by the driver)
enum XtalCap {
    Low30p,
    Low20p,
    Low10p,
    Low0p,
    High0p,
}

/// State of the tuner (`struct r82xx_config` and `struct r82xx_priv`).
pub(crate) struct R82 {
    pub(crate) i2c_addr: u8,
    pub(crate) xtal: u32,
    pub(crate) chip: Chip,
    max_i2c_msg_len: u32,
    use_predetect: bool,
    regs: [u8; NUM_REGS],
    xtal_cap_sel: XtalCap,
    int_freq: u32,
    rf_freq: u32,
    fil_cal_code: u8,
    input: u8,
    has_lock: bool,
    init_done: bool,
}

impl R82 {
    pub(crate) fn new() -> Self {
        R82 {
            i2c_addr: R820T_I2C_ADDR,
            xtal: 0,
            chip: Chip::R820T,
            max_i2c_msg_len: 8,
            use_predetect: false,
            regs: [0; NUM_REGS],
            xtal_cap_sel: XtalCap::Low30p,
            int_freq: 0,
            rf_freq: 0,
            fil_cal_code: 0,
            input: 0,
            has_lock: false,
            init_done: false,
        }
    }
}

/// Those initial values start from REG_SHADOW_START.
const INIT_ARRAY: [u8; NUM_REGS] = [
    0x83, 0x30, 0x75, 0xc0, 0x40, 0xd6, 0x6c, 0xf5, 0x63, 0x75, 0x68, 0x6c, 0x83, 0x80, 0x00, 0x0f, 0x00, 0xc0, 0x30, 0x48, 0xcc, 0x60,
    0x00, 0x54, 0xae, 0x4a, 0xc0, // 05 .. 1f (the C array has 27 initialisers, the rest zero)
    0x00, 0x00, 0x00,
];

/// Tuner frequency range (`struct r82xx_freq_range`): start in MHz, open_d, rf_mux_ploy, tf_c, xtal_cap20p, xtal_cap10p, xtal_cap0p.
struct Range(u32, u8, u8, u8, u8, u8, u8);

const FREQ_RANGES: [Range; 21] = [
    Range(0, 0x08, 0x02, 0xdf, 0x02, 0x01, 0x00),
    Range(50, 0x08, 0x02, 0xbe, 0x02, 0x01, 0x00),
    Range(55, 0x08, 0x02, 0x8b, 0x02, 0x01, 0x00),
    Range(60, 0x08, 0x02, 0x7b, 0x02, 0x01, 0x00),
    Range(65, 0x08, 0x02, 0x69, 0x02, 0x01, 0x00),
    Range(70, 0x08, 0x02, 0x58, 0x02, 0x01, 0x00),
    Range(75, 0x00, 0x02, 0x44, 0x02, 0x01, 0x00),
    Range(80, 0x00, 0x02, 0x44, 0x02, 0x01, 0x00),
    Range(90, 0x00, 0x02, 0x34, 0x01, 0x01, 0x00),
    Range(100, 0x00, 0x02, 0x34, 0x01, 0x01, 0x00),
    Range(110, 0x00, 0x02, 0x24, 0x01, 0x01, 0x00),
    Range(120, 0x00, 0x02, 0x24, 0x01, 0x01, 0x00),
    Range(140, 0x00, 0x02, 0x14, 0x01, 0x01, 0x00),
    Range(180, 0x00, 0x02, 0x13, 0x00, 0x00, 0x00),
    Range(220, 0x00, 0x02, 0x13, 0x00, 0x00, 0x00),
    Range(250, 0x00, 0x02, 0x11, 0x00, 0x00, 0x00),
    Range(280, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00),
    Range(310, 0x00, 0x41, 0x00, 0x00, 0x00, 0x00),
    Range(450, 0x00, 0x41, 0x00, 0x00, 0x00, 0x00),
    Range(588, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00),
    Range(650, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00),
];

const LNA_GAIN_STEPS: [i32; 16] = [0, 9, 13, 40, 38, 13, 31, 22, 26, 31, 26, 14, 19, 5, 35, 13];
const MIXER_GAIN_STEPS: [i32; 16] = [0, 5, 10, 10, 19, 9, 10, 25, 17, 10, 8, 16, 13, 6, 3, -8];
/// Bandwidth contribution by the low-pass filter.
const IF_LOW_PASS_BW_TABLE: [i32; 10] =
    [1_700_000, 1_600_000, 1_550_000, 1_450_000, 1_200_000, 900_000, 700_000, 550_000, 450_000, 350_000];
const FILT_HP_BW1: i32 = 350_000;
const FILT_HP_BW2: i32 = 380_000;

/// Bit reversal of a byte (the chip returns its registers bit reversed).
fn bitrev(byte: u8) -> u8 {
    const LUT: [u8; 16] = [0x0, 0x8, 0x4, 0xc, 0x2, 0xa, 0x6, 0xe, 0x1, 0x9, 0x5, 0xd, 0x3, 0xb, 0x7, 0xf];
    (LUT[(byte & 0xf) as usize] << 4) | LUT[(byte >> 4) as usize]
}

impl<T: UsbTransfer> RtlSdr<T> {
    /// Writes `val` at register `reg`, split into I2C messages of at most `max_i2c_msg_len - 1` bytes, and keeps the shadow copy (`r82xx_write`).
    fn r82_write(&mut self, reg: u8, val: &[u8]) -> i32 {
        // shadow_store
        let mut r = reg as i32 - REG_SHADOW_START;
        let mut slen = val.len() as i32;
        if r < 0 {
            slen += r;
            r = 0;
        }
        if slen > 0 {
            if slen > NUM_REGS as i32 - r {
                slen = NUM_REGS as i32 - r;
            }
            self.r82.regs[r as usize..(r + slen) as usize].copy_from_slice(&val[..slen as usize]);
        }
        let mut len = val.len();
        let mut reg = reg;
        let mut pos = 0usize;
        let max = (self.r82.max_i2c_msg_len - 1) as usize;
        loop {
            let size = len.min(max);
            let mut buf = [0u8; NUM_REGS + 1];
            buf[0] = reg;
            buf[1..=size].copy_from_slice(&val[pos..pos + size]);
            let addr = self.r82.i2c_addr;
            let rc = self.i2c_write(addr, &buf[..size + 1]);
            if rc != size as i32 + 1 {
                return if rc < 0 { rc } else { -1 };
            }
            reg = reg.wrapping_add(size as u8);
            len -= size;
            pos += size;
            if len == 0 {
                break;
            }
        }
        0
    }

    fn r82_write_reg(&mut self, reg: u8, val: u8) -> i32 {
        self.r82_write(reg, &[val])
    }

    fn r82_read_cache_reg(&self, reg: i32) -> i32 {
        let r = reg - REG_SHADOW_START;
        if (0..NUM_REGS as i32).contains(&r) {
            self.r82.regs[r as usize] as i32
        } else {
            -1
        }
    }

    fn r82_write_reg_mask(&mut self, reg: u8, val: u8, bit_mask: u8) -> i32 {
        let rc = self.r82_read_cache_reg(reg as i32);
        if rc < 0 {
            return rc;
        }
        let v = (rc as u8 & !bit_mask) | (val & bit_mask);
        self.r82_write(reg, &[v])
    }

    /// Reads `val.len()` registers from `reg` (write the register number, then read); the bytes are bit reversed back (`r82xx_read`).
    fn r82_read(&mut self, reg: u8, val: &mut [u8]) -> i32 {
        let addr = self.r82.i2c_addr;
        let rc = self.i2c_write(addr, &[reg]);
        if rc != 1 {
            return if rc < 0 { rc } else { -1 };
        }
        let len = val.len();
        let mut p = [0u8; NUM_REGS];
        let n = len.min(NUM_REGS);
        let rc = self.i2c_read(addr, &mut p[..n]);
        if rc != len as i32 {
            return if rc < 0 { rc } else { -1 };
        }
        for i in 0..n {
            val[i] = bitrev(p[i]);
        }
        0
    }

    /// Puts the tuner in standby (`r82xx_standby`).
    pub(crate) fn r82_standby(&mut self) -> i32 {
        // If device was not initialized yet, don't need to standby
        if !self.r82.init_done {
            return 0;
        }
        const SEQ: [(u8, u8); 11] = [
            (0x06, 0xb1),
            (0x05, 0xa0),
            (0x07, 0x3a),
            (0x08, 0x40),
            (0x09, 0xc0),
            (0x0a, 0x36),
            (0x0c, 0x35),
            (0x0f, 0x68),
            (0x11, 0x03),
            (0x17, 0xf4),
            (0x19, 0x0c),
        ];
        let mut rc = 0;
        for (reg, val) in SEQ {
            rc = self.r82_write_reg(reg, val);
            if rc < 0 {
                return rc;
            }
        }
        rc
    }

    /// Initialises the tuner registers (`r82xx_init`).
    pub(crate) fn r82_init(&mut self) -> i32 {
        // TODO in the C: R828D might need r82xx_xtal_check()
        self.r82.xtal_cap_sel = XtalCap::High0p;
        // Initialize registers (the result is not checked in the C either)
        let _ = self.r82_write(0x05, &INIT_ARRAY);
        let rc = self.r82_set_tv_standard();
        if rc < 0 {
            return rc;
        }
        let rc = self.r82_sysfreq_sel();
        self.r82.init_done = true;
        rc
    }

    // ---- the entries of the tuner table (`r820t_*` in librtlsdr.c) ----------------------------------------------------------------------------------

    pub(crate) fn r820t_init(&mut self) -> i32 {
        if self.tuner_type == crate::rtl::Tuner::R828D {
            self.r82.i2c_addr = R828D_I2C_ADDR;
            self.r82.chip = Chip::R828D;
        } else {
            self.r82.i2c_addr = R820T_I2C_ADDR;
            self.r82.chip = Chip::R820T;
        }
        self.r82.xtal = self.get_xtal_freq().1;
        self.r82.max_i2c_msg_len = 8;
        self.r82.use_predetect = false;
        self.r82_init()
    }

    pub(crate) fn r820t_exit(&mut self) -> i32 {
        self.r82_standby()
    }

    pub(crate) fn r820t_set_freq(&mut self, freq: u32) -> i32 {
        self.r82_set_freq(freq)
    }

    pub(crate) fn r820t_set_bw(&mut self, bw: i32) -> i32 {
        let r = self.r82_set_bandwidth(bw);
        if r < 0 {
            return r;
        }
        let r = self.set_if_freq(r as u32);
        if r != 0 {
            return r;
        }
        self.set_center_freq(self.freq)
    }

    pub(crate) fn r820t_set_gain(&mut self, gain: i32) -> i32 {
        self.r82_set_gain(true, gain)
    }

    pub(crate) fn r820t_set_gain_mode(&mut self, manual: i32) -> i32 {
        self.r82_set_gain(manual != 0, 0)
    }
}
