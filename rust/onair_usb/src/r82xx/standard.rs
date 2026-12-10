//! The system set-up of the R820T / R828D: the system frequency selection and the TV standard (IF filter calibration).

use super::{INIT_ARRAY, VER_NUM};
use crate::rtl::RtlSdr;
use crate::transfer::UsbTransfer;

impl<T: UsbTransfer> RtlSdr<T> {
    /// `r82xx_sysfreq_sel` for the only call the driver makes: frequency 0, digital TV, DVB-T (the 8 MHz defaults).
    pub(super) fn r82_sysfreq_sel(&mut self) -> i32 {
        let mixer_top = 0x24u8; // mixer top:13 , top-1, low-discharge
        let lna_top = 0xe5u8; // detect bw 3, lna top:4, predet top:2
        let cp_cur = 0x38u8; // 111, auto
        let lna_vth_l = 0x53u8; // lna vth 0.84 , vtl 0.64
        let mixer_vth_l = 0x75u8; // mixer vth 1.04, vtl 0.84
        let air_cable1_in = 0x00u8;
        let cable2_in = 0x00u8;
        let pre_dect = 0x40u8;
        let lna_discharge = 14u8;
        let filter_cur = 0x40u8; // 10, low
        let mut rc;

        if self.r82.use_predetect {
            rc = self.r82_write_reg_mask(0x06, pre_dect, 0x40);
            if rc < 0 {
                return rc;
            }
        }
        rc = self.r82_write_reg_mask(0x1d, lna_top, 0xc7);
        if rc < 0 {
            return rc;
        }
        rc = self.r82_write_reg_mask(0x1c, mixer_top, 0xf8);
        if rc < 0 {
            return rc;
        }
        rc = self.r82_write_reg(0x0d, lna_vth_l);
        if rc < 0 {
            return rc;
        }
        rc = self.r82_write_reg(0x0e, mixer_vth_l);
        if rc < 0 {
            return rc;
        }
        self.r82.input = air_cable1_in;
        // Air-IN only for Astrometa
        rc = self.r82_write_reg_mask(0x05, air_cable1_in, 0x60);
        if rc < 0 {
            return rc;
        }
        rc = self.r82_write_reg_mask(0x06, cable2_in, 0x08);
        if rc < 0 {
            return rc;
        }
        rc = self.r82_write_reg_mask(0x11, cp_cur, 0x38);
        if rc < 0 {
            return rc;
        }
        // RTL-SDR Blog Hack. Improve L-band performance by setting PLL drop out to 2.0v
        let div_buf_cur = 0xa0u8;
        rc = self.r82_write_reg_mask(0x17, div_buf_cur, 0x30);
        if rc < 0 {
            return rc;
        }
        rc = self.r82_write_reg_mask(0x0a, filter_cur, 0x60);
        if rc < 0 {
            return rc;
        }
        // Set LNA (type is digital TV)
        // LNA TOP: lowest
        rc = self.r82_write_reg_mask(0x1d, 0, 0x38);
        if rc < 0 {
            return rc;
        }
        // 0: normal mode
        rc = self.r82_write_reg_mask(0x1c, 0, 0x04);
        if rc < 0 {
            return rc;
        }
        // 0: PRE_DECT off
        rc = self.r82_write_reg_mask(0x06, 0, 0x40);
        if rc < 0 {
            return rc;
        }
        // agc clk 250hz
        rc = self.r82_write_reg_mask(0x1a, 0x30, 0x30);
        if rc < 0 {
            return rc;
        }
        // write LNA TOP = 3
        rc = self.r82_write_reg_mask(0x1d, 0x18, 0x38);
        if rc < 0 {
            return rc;
        }
        // write discharge mode (the mask is "wrong" in the original driver as well)
        rc = self.r82_write_reg_mask(0x1c, mixer_top, 0x04);
        if rc < 0 {
            return rc;
        }
        // LNA discharge current
        rc = self.r82_write_reg_mask(0x1e, lna_discharge, 0x1f);
        if rc < 0 {
            return rc;
        }
        // agc clk 60hz
        rc = self.r82_write_reg_mask(0x1a, 0x20, 0x30);
        if rc < 0 {
            return rc;
        }
        0
    }

    /// `r82xx_set_tv_standard` for the only call the driver makes: bandwidth below 6 MHz, digital TV.
    pub(super) fn r82_set_tv_standard(&mut self) -> i32 {
        let if_khz: u32 = 3570;
        let filt_cal_lo: u32 = 56000; // 52000->56000
        let filt_gain = 0x30u8; // +3db, 6mhz on
        let img_r = 0x00u8; // image negative
        let filt_q = 0x10u8; // r10[4]:low q(1'b1)
        let hp_cor = 0x6bu8; // 1.7m disable, +2cap, 1.0mhz
        let ext_enable = 0x60u8; // r30[6]=1 ext enable; r30[5]:1 ext at lna max-1
        let loop_through = 0x80u8; // r5[7], lt off
        let lt_att = 0x00u8; // r31[7], lt att enable
        let flt_ext_widest = 0x00u8; // r15[7]: flt_ext_wide off
        let polyfil_cur = 0x60u8; // r25[6:5]:min
        let mut data = [0u8; 5];

        // Initialize the shadow registers
        self.r82.regs = INIT_ARRAY;
        // Init Flag & Xtal_check Result (inits VGA gain, needed?)
        let mut rc = self.r82_write_reg_mask(0x0c, 0x00, 0x0f);
        if rc < 0 {
            return rc;
        }
        // version
        rc = self.r82_write_reg_mask(0x13, VER_NUM, 0x3f);
        if rc < 0 {
            return rc;
        }
        // for LT Gain test (type is digital TV)
        rc = self.r82_write_reg_mask(0x1d, 0x00, 0x38);
        if rc < 0 {
            return rc;
        }
        self.r82.int_freq = if_khz * 1000;
        // The standard changed (we call this function only once): filter calibration is needed
        for _ in 0..2 {
            // Set filt_cap
            rc = self.r82_write_reg_mask(0x0b, hp_cor, 0x60);
            if rc < 0 {
                return rc;
            }
            // set cali clk =on
            rc = self.r82_write_reg_mask(0x0f, 0x04, 0x04);
            if rc < 0 {
                return rc;
            }
            // X'tal cap 0pF for PLL
            rc = self.r82_write_reg_mask(0x10, 0x00, 0x03);
            if rc < 0 {
                return rc;
            }
            rc = self.r82_set_pll(filt_cal_lo * 1000);
            if rc < 0 || !self.r82.has_lock {
                return rc;
            }
            // Start Trigger
            rc = self.r82_write_reg_mask(0x0b, 0x10, 0x10);
            if rc < 0 {
                return rc;
            }
            // Stop Trigger
            rc = self.r82_write_reg_mask(0x0b, 0x00, 0x10);
            if rc < 0 {
                return rc;
            }
            // set cali clk =off
            rc = self.r82_write_reg_mask(0x0f, 0x00, 0x04);
            if rc < 0 {
                return rc;
            }
            // Check if calibration worked
            rc = self.r82_read(0x00, &mut data);
            if rc < 0 {
                return rc;
            }
            self.r82.fil_cal_code = data[4] & 0x0f;
            if self.r82.fil_cal_code != 0 && self.r82.fil_cal_code != 0x0f {
                break;
            }
        }
        // narrowest
        if self.r82.fil_cal_code == 0x0f {
            self.r82.fil_cal_code = 0;
        }
        rc = self.r82_write_reg_mask(0x0a, filt_q | self.r82.fil_cal_code, 0x1f);
        if rc < 0 {
            return rc;
        }
        // Set BW, Filter_gain, & HP corner
        rc = self.r82_write_reg_mask(0x0b, hp_cor, 0xef);
        if rc < 0 {
            return rc;
        }
        // Set Img_R
        rc = self.r82_write_reg_mask(0x07, img_r, 0x80);
        if rc < 0 {
            return rc;
        }
        // Set filt_3dB, V6MHz
        rc = self.r82_write_reg_mask(0x06, filt_gain, 0x30);
        if rc < 0 {
            return rc;
        }
        // channel filter extension
        rc = self.r82_write_reg_mask(0x1e, ext_enable, 0x60);
        if rc < 0 {
            return rc;
        }
        // Loop through
        rc = self.r82_write_reg_mask(0x05, loop_through, 0x80);
        if rc < 0 {
            return rc;
        }
        // Loop through attenuation
        rc = self.r82_write_reg_mask(0x1f, lt_att, 0x80);
        if rc < 0 {
            return rc;
        }
        // filter extension widest
        rc = self.r82_write_reg_mask(0x0f, flt_ext_widest, 0x80);
        if rc < 0 {
            return rc;
        }
        // RF poly filter current
        rc = self.r82_write_reg_mask(0x19, polyfil_cur, 0x60);
        if rc < 0 {
            return rc;
        }
        0
    }
}
