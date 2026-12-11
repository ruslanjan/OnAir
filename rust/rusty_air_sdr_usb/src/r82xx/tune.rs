//! Tuning of the R820T / R828D: LNA, mixer and VGA gain, the IF bandwidth and the frequency.

use super::{Chip, FILT_HP_BW1, FILT_HP_BW2, HF, IF_LOW_PASS_BW_TABLE, LNA_GAIN_STEPS, MIXER_GAIN_STEPS, UHF, VHF};
use crate::rtl::RtlSdr;
use crate::transfer::UsbTransfer;

impl<T: UsbTransfer> RtlSdr<T> {
    /// Manual gain (`set_manual_gain`) with `gain` in tenths of a dB, or automatic gain (`r82xx_set_gain`).
    pub(crate) fn r82_set_gain(&mut self, set_manual_gain: bool, gain: i32) -> i32 {
        if set_manual_gain {
            let mut total_gain = 0i32;
            let mut mix_index = 0usize;
            let mut lna_index = 0usize;
            let mut data = [0u8; 4];
            // LNA auto off
            let mut rc = self.r82_write_reg_mask(0x05, 0x10, 0x10);
            if rc < 0 {
                return rc;
            }
            // Mixer auto off
            rc = self.r82_write_reg_mask(0x07, 0, 0x10);
            if rc < 0 {
                return rc;
            }
            rc = self.r82_read(0x00, &mut data);
            if rc < 0 {
                return rc;
            }
            rc = self.r82_set_vga_gain();
            if rc < 0 {
                return rc;
            }
            for _ in 0..15 {
                if total_gain >= gain {
                    break;
                }
                lna_index += 1;
                total_gain += LNA_GAIN_STEPS[lna_index];
                if total_gain >= gain {
                    break;
                }
                mix_index += 1;
                total_gain += MIXER_GAIN_STEPS[mix_index];
            }
            // set LNA gain
            rc = self.r82_write_reg_mask(0x05, lna_index as u8, 0x0f);
            if rc < 0 {
                return rc;
            }
            // set Mixer gain
            rc = self.r82_write_reg_mask(0x07, mix_index as u8, 0x0f);
            if rc < 0 {
                return rc;
            }
        } else {
            // LNA
            let mut rc = self.r82_write_reg_mask(0x05, 0, 0x10);
            if rc < 0 {
                return rc;
            }
            // Mixer
            rc = self.r82_write_reg_mask(0x07, 0x10, 0x10);
            if rc < 0 {
                return rc;
            }
            // set fixed VGA gain for now (26.5 dB)
            rc = self.r82_write_reg_mask(0x0c, 0x0b, 0x9f);
            if rc < 0 {
                return rc;
            }
        }
        0
    }

    /// The LNA, the mixer and the VGA by their steps 0..15, each by itself
    /// (not in librtlsdr, which gives one overall gain and a fixed VGA): the
    /// automatic gain of the LNA and of the mixer goes off, the VGA is set
    /// from its register and not from the demodulator's pin.
    pub(crate) fn r82_set_stage_gains(&mut self, lna: u8, mixer: u8, vga: u8) -> i32 {
        let writes = [(0x05, 0x10 | lna.min(15), 0x1f), (0x07, mixer.min(15), 0x1f), (0x0c, vga.min(15), 0x9f)];
        for (reg, val, mask) in writes {
            let rc = self.r82_write_reg_mask(reg, val, mask);
            if rc < 0 {
                return rc;
            }
        }
        0
    }

    /// (lna, mixer, vga) steps as last written (the register shadow).
    pub(crate) fn r82_stage_gains(&self) -> (u8, u8, u8) {
        let reg = |r: usize| self.r82.regs[r - super::REG_SHADOW_START as usize] & 0x0f;
        (reg(0x05), reg(0x07), reg(0x0c))
    }

    /// Fixed VGA gain (16.3 dB) (`r82xx_set_vga_gain`).
    fn r82_set_vga_gain(&mut self) -> i32 {
        self.r82_write_reg_mask(0x0c, 0x08, 0x9f)
    }

    /// IF filter bandwidth; returns the IF frequency in Hz the demodulator must use, or a negative error (`r82xx_set_bandwidth`).
    pub(crate) fn r82_set_bandwidth(&mut self, bw: i32) -> i32 {
        let mut bw = bw;
        let mut real_bw = 0i32;
        let reg_0a: u8;
        let mut reg_0b: u8;
        if bw > 7_000_000 {
            // BW: 8 MHz
            reg_0a = 0x10;
            reg_0b = 0x0b;
            self.r82.int_freq = 4_570_000;
        } else if bw > 6_000_000 {
            // BW: 7 MHz
            reg_0a = 0x10;
            reg_0b = 0x2a;
            self.r82.int_freq = 4_570_000;
        } else if bw > IF_LOW_PASS_BW_TABLE[0] + FILT_HP_BW1 + FILT_HP_BW2 {
            // BW: 6 MHz
            reg_0a = 0x10;
            reg_0b = 0x6b;
            self.r82.int_freq = 3_570_000;
        } else {
            reg_0a = 0x00;
            reg_0b = 0x80;
            self.r82.int_freq = 2_300_000;
            if bw > IF_LOW_PASS_BW_TABLE[0] + FILT_HP_BW1 {
                bw -= FILT_HP_BW2;
                self.r82.int_freq = self.r82.int_freq.wrapping_add(FILT_HP_BW2 as u32);
                real_bw += FILT_HP_BW2;
            } else {
                reg_0b |= 0x20;
            }
            if bw > IF_LOW_PASS_BW_TABLE[0] {
                bw -= FILT_HP_BW1;
                self.r82.int_freq = self.r82.int_freq.wrapping_add(FILT_HP_BW1 as u32);
                real_bw += FILT_HP_BW1;
            } else {
                reg_0b |= 0x40;
            }
            // find low-pass filter
            let mut i = 0usize;
            while i < IF_LOW_PASS_BW_TABLE.len() {
                if bw > IF_LOW_PASS_BW_TABLE[i] {
                    break;
                }
                i += 1;
            }
            // (the C decrements an unsigned index; a break at i == 0 cannot happen after the reductions above)
            let i = i.saturating_sub(1);
            reg_0b |= (15 - i) as u8;
            real_bw += IF_LOW_PASS_BW_TABLE[i];
            self.r82.int_freq = self.r82.int_freq.wrapping_sub((real_bw / 2) as u32);
        }
        let mut rc = self.r82_write_reg_mask(0x0a, reg_0a, 0x10);
        if rc < 0 {
            return rc;
        }
        rc = self.r82_write_reg_mask(0x0b, reg_0b, 0xef);
        if rc < 0 {
            return rc;
        }
        self.r82.int_freq as i32
    }

    /// Tunes to `freq` Hz, switching the inputs of an RTL-SDR Blog V4 or an R828D (`r82xx_set_freq`).
    pub(crate) fn r82_set_freq(&mut self, freq: u32) -> i32 {
        let is_v4 = self.check_dongle_model("RTLSDRBlog", "Blog V4");
        let is_v4l = self.check_dongle_model("RTLSDRBlog", "Blog V4L");
        // an RTL-SDR Blog V4 or V4 Lite (R820T / R828S tuner, USB product "Blog V4L") upconverts by 28.8 MHz when tuned to HF
        let upconvert_freq = if (is_v4 || is_v4l) && freq < 28_800_000 { freq.wrapping_add(28_800_000) } else { freq };
        let lo_freq = upconvert_freq.wrapping_add(self.r82.int_freq);

        let mut rc = self.r82_set_mux(lo_freq);
        if rc < 0 {
            return rc;
        }
        rc = self.r82_set_vga_gain();
        if rc < 0 {
            return rc;
        }
        rc = self.r82_set_pll(lo_freq);
        if rc < 0 || !self.r82.has_lock {
            return rc;
        }
        if is_v4 {
            // notches are OFF when tuned within the notch band and ON outside it
            let open_d = if freq <= 2_200_000 || (85_000_000..=112_000_000).contains(&freq) || (172_000_000..=242_000_000).contains(&freq) {
                0x00
            } else {
                0x08
            };
            rc = self.r82_write_reg_mask(0x17, open_d, 0x08);
            if rc < 0 {
                return rc;
            }
            // select tuner band based on frequency and only switch if there is a band change
            let band = if freq <= 28_800_000 {
                HF
            } else if freq > 28_800_000 && freq < 250_000_000 {
                VHF
            } else {
                UHF
            };
            // bypass the tracking filter on HF: the upconverter path does not use it (set_mux re-applies it on every frequency change)
            if band == HF {
                rc = self.r82_write_reg_mask(0x1a, 0x40, 0xc3);
                if rc < 0 {
                    return rc;
                }
                rc = self.r82_write_reg(0x1b, 0x00);
                if rc < 0 {
                    return rc;
                }
            }
            // switch between tuner inputs on the RTL-SDR Blog V4
            if band != self.r82.input {
                self.r82.input = band;
                // activate cable 2 (HF input)
                let cable_2_in = if band == HF { 0x08 } else { 0x00 };
                rc = self.r82_write_reg_mask(0x06, cable_2_in, 0x08);
                if rc < 0 {
                    return rc;
                }
                // Control upconverter GPIO switch on newer batches
                rc = self.set_bias_tee_gpio(5, cable_2_in == 0);
                if rc < 0 {
                    return rc;
                }
                // activate cable 1 (VHF input)
                let cable_1_in = if band == VHF { 0x40 } else { 0x00 };
                rc = self.r82_write_reg_mask(0x05, cable_1_in, 0x40);
                if rc < 0 {
                    return rc;
                }
                // activate air_in (UHF input)
                let air_in = if band == UHF { 0x00 } else { 0x20 };
                rc = self.r82_write_reg_mask(0x05, air_in, 0x20);
                if rc < 0 {
                    return rc;
                }
            }
        } else if is_v4l {
            // the V4 Lite has the HF input on cable 1 and the UHF input on air-in only
            let band = if freq <= 28_800_000 { HF } else { UHF };
            if band == HF {
                rc = self.r82_write_reg_mask(0x1a, 0x40, 0xc3);
                if rc < 0 {
                    return rc;
                }
                rc = self.r82_write_reg(0x1b, 0x00);
                if rc < 0 {
                    return rc;
                }
            }
            if band != self.r82.input {
                self.r82.input = band;
                let cable_1_in = if band == HF { 0x40 } else { 0x00 };
                // upconverter GPIO switch on newer batches
                rc = self.set_bias_tee_gpio(5, cable_1_in == 0);
                if rc < 0 {
                    return rc;
                }
                rc = self.r82_write_reg_mask(0x05, cable_1_in, 0x40);
                if rc < 0 {
                    return rc;
                }
                let air_in = if band == UHF { 0x00 } else { 0x20 };
                rc = self.r82_write_reg_mask(0x05, air_in, 0x20);
                if rc < 0 {
                    return rc;
                }
            }
        } else {
            // Standard R828D dongle: switch between 'Cable1' and 'Air-In' at 345 MHz
            let air_cable1_in = if freq > 345_000_000 { 0x00 } else { 0x60 };
            if self.r82.chip == Chip::R828D && air_cable1_in != self.r82.input {
                self.r82.input = air_cable1_in;
                rc = self.r82_write_reg_mask(0x05, air_cable1_in, 0x60);
            }
        }
        rc
    }
}
