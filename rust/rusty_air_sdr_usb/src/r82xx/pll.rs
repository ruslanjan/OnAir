//! The frequency synthesizer of the R820T / R828D: the tracking filter and input multiplexer for a frequency, and the PLL.

use super::{Chip, XtalCap, FREQ_RANGES};
use crate::rtl::RtlSdr;
use crate::transfer::UsbTransfer;

impl<T: UsbTransfer> RtlSdr<T> {
    pub(super) fn r82_set_mux(&mut self, freq: u32) -> i32 {
        // Get the proper frequency range
        let freq = freq / 1_000_000;
        let mut i = 0;
        while i < FREQ_RANGES.len() - 1 {
            if freq < FREQ_RANGES[i + 1].0 {
                break;
            }
            i += 1;
        }
        let range = &FREQ_RANGES[i];
        // Open Drain
        let mut rc = self.r82_write_reg_mask(0x17, range.1, 0x08);
        if rc < 0 {
            return rc;
        }
        // RF_MUX,Polymux
        rc = self.r82_write_reg_mask(0x1a, range.2, 0xc3);
        if rc < 0 {
            return rc;
        }
        // TF BAND
        rc = self.r82_write_reg(0x1b, range.3);
        if rc < 0 {
            return rc;
        }
        // XTAL CAP & Drive
        let val = match self.r82.xtal_cap_sel {
            XtalCap::Low30p | XtalCap::Low20p => range.4 | 0x08,
            XtalCap::Low10p => range.5 | 0x08,
            XtalCap::High0p => range.6,
            XtalCap::Low0p => range.6 | 0x08,
        };
        rc = self.r82_write_reg_mask(0x10, val, 0x0b);
        if rc < 0 {
            return rc;
        }
        rc = self.r82_write_reg_mask(0x08, 0x00, 0x3f);
        if rc < 0 {
            return rc;
        }
        self.r82_write_reg_mask(0x09, 0x00, 0x3f)
    }

    pub(super) fn r82_set_pll(&mut self, freq: u32) -> i32 {
        let vco_min: u32 = 1_770_000;
        let vco_max: u32 = vco_min * 2;
        let mut n_sdm: u16 = 2;
        let mut sdm: u16 = 0;
        let mut mix_div: u8 = 2;
        let mut div_num: u8 = 0;
        let mut vco_power_ref: u8 = 2;
        let refdiv2: u8 = 0;
        let mut data = [0u8; 5];

        // Frequency in kHz
        let freq_khz = freq.wrapping_add(500) / 1000;
        let pll_ref = self.r82.xtal;
        let pll_ref_khz = self.r82.xtal.wrapping_add(500) / 1000;

        let mut rc = self.r82_write_reg_mask(0x10, refdiv2, 0x10);
        if rc < 0 {
            return rc;
        }
        // set pll autotune = 128kHz
        rc = self.r82_write_reg_mask(0x1a, 0x00, 0x0c);
        if rc < 0 {
            return rc;
        }
        // RTL-SDR Blog Modification: Set VCO current to MAX
        rc = self.r82_write_reg_mask(0x12, 0x06, 0xff);
        if rc < 0 {
            return rc;
        }
        // Calculate divider
        while mix_div <= 64 {
            let p = freq_khz.wrapping_mul(mix_div as u32);
            if p >= vco_min && p < vco_max {
                let mut div_buf = mix_div;
                while div_buf > 2 {
                    div_buf >>= 1;
                    div_num = div_num.wrapping_add(1);
                }
                break;
            }
            mix_div = ((mix_div as u32) << 1) as u8;
        }
        rc = self.r82_read(0x00, &mut data);
        if rc < 0 {
            return rc;
        }
        if self.r82.chip == Chip::R828D || self.check_dongle_model("RTLSDRBlog", "Blog V4L") {
            vco_power_ref = 1;
        }
        let vco_fine_tune = (data[4] & 0x30) >> 4;
        if vco_fine_tune > vco_power_ref {
            div_num = div_num.wrapping_sub(1);
        } else if vco_fine_tune < vco_power_ref {
            div_num = div_num.wrapping_add(1);
        }
        rc = self.r82_write_reg_mask(0x10, ((div_num as u32) << 5) as u8, 0xe0);
        if rc < 0 {
            return rc;
        }
        let vco_freq: u64 = (freq as u64).wrapping_mul(mix_div as u64);
        let nint: u8 = (vco_freq / (pll_ref.wrapping_mul(2) as u64)) as u8;
        let mut vco_fra: u32 = (vco_freq.wrapping_sub(pll_ref.wrapping_mul(2).wrapping_mul(nint as u32) as u64) / 1000) as u32;
        if nint as i32 > (128 / vco_power_ref as i32) - 1 {
            // No valid PLL values
            return -1;
        }
        let ni: u8 = ((nint as i32 - 13) / 4) as u8;
        let si: u8 = (nint as i32 - 4 * ni as i32 - 13) as u8;
        rc = self.r82_write_reg(0x14, (ni as u32 + ((si as u32) << 6)) as u8);
        if rc < 0 {
            return rc;
        }
        // pw_sdm
        let val = if vco_fra == 0 { 0x08 } else { 0x00 };
        rc = self.r82_write_reg_mask(0x12, val, 0x08);
        if rc < 0 {
            return rc;
        }
        // sdm calculator
        while vco_fra > 1 {
            if n_sdm == 0 {
                break;
            }
            if vco_fra > (2 * pll_ref_khz) / n_sdm as u32 {
                sdm = sdm.wrapping_add((32768 / (n_sdm as u32 / 2)) as u16);
                vco_fra = vco_fra.wrapping_sub((2 * pll_ref_khz) / n_sdm as u32);
                if n_sdm >= 0x8000 {
                    break;
                }
            }
            n_sdm <<= 1;
        }
        rc = self.r82_write_reg(0x16, (sdm >> 8) as u8);
        if rc < 0 {
            return rc;
        }
        rc = self.r82_write_reg(0x15, (sdm & 0xff) as u8);
        if rc < 0 {
            return rc;
        }
        for i in 0..2 {
            // Check if PLL has locked
            rc = self.r82_read(0x00, &mut data[..3]);
            if rc < 0 {
                return rc;
            }
            if data[2] & 0x40 != 0 {
                break;
            }
            if i == 0 {
                // Didn't lock. RTL-SDR Blog Hack: Set max current
                rc = self.r82_write_reg_mask(0x12, 0x06, 0xff);
                if rc < 0 {
                    return rc;
                }
            }
        }
        if data[2] & 0x40 == 0 {
            // PLL not locked
            self.r82.has_lock = false;
            return 0;
        }
        self.r82.has_lock = true;
        // set pll autotune = 8kHz
        self.r82_write_reg_mask(0x1a, 0x08, 0x08)
    }
}
