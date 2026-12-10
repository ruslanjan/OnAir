//! The gain stages of the E4000: the LNA, the mixer, the six IF stages and the switch between manual and automatic gain.

use super::{
    Field, AGC1_MOD_MASK, AGC7_MIX_GAIN_AUTO, AGC_MOD_IF_SERIAL_LNA_AUTON, AGC_MOD_SERIAL, REG_AGC1, REG_AGC11, REG_AGC7, REG_GAIN1,
    REG_GAIN2, REG_GAIN3, REG_GAIN4, WIDTH2MASK,
};
use crate::rtl::{RtlSdr, EINVAL};
use crate::transfer::UsbTransfer;

const IF_STAGE1_GAIN: [i8; 2] = [-3, 6];
const IF_STAGE23_GAIN: [i8; 4] = [0, 3, 6, 9];
const IF_STAGE4_GAIN: [i8; 4] = [0, 1, 2, 2];
const IF_STAGE56_GAIN: [i8; 8] = [3, 6, 9, 12, 15, 15, 15, 15];
const IF_STAGE_GAIN_REGS: [Field; 7] = [
    Field(0, 0, 0),
    Field(REG_GAIN3, 0, 1),
    Field(REG_GAIN3, 1, 2),
    Field(REG_GAIN3, 3, 2),
    Field(REG_GAIN3, 5, 2),
    Field(REG_GAIN4, 0, 3),
    Field(REG_GAIN4, 3, 3),
];

/// (gain in 1/10 dB, register value) of the LNA.
const LNAGAIN: [(i32, u8); 13] =
    [(-50, 0), (-25, 1), (0, 4), (25, 5), (50, 6), (75, 7), (100, 8), (125, 9), (150, 10), (175, 11), (200, 12), (250, 13), (300, 14)];

impl<T: UsbTransfer> RtlSdr<T> {
    pub(super) fn e4k_set_lna_gain(&mut self, gain: i32) -> i32 {
        for &(g, v) in LNAGAIN.iter() {
            if g == gain {
                self.e4k_reg_set_mask(REG_GAIN1, 0xf, v);
                return gain;
            }
        }
        -EINVAL
    }

    pub(super) fn e4k_enable_manual_gain(&mut self, manual: u8) -> i32 {
        if manual != 0 {
            // Set LNA mode to manual
            self.e4k_reg_set_mask(REG_AGC1, AGC1_MOD_MASK, AGC_MOD_SERIAL);
            // Set Mixer Gain Control to manual
            self.e4k_reg_set_mask(REG_AGC7, AGC7_MIX_GAIN_AUTO, 0);
        } else {
            // Set LNA mode to auto
            self.e4k_reg_set_mask(REG_AGC1, AGC1_MOD_MASK, AGC_MOD_IF_SERIAL_LNA_AUTON);
            // Set Mixer Gain Control to auto
            self.e4k_reg_set_mask(REG_AGC7, AGC7_MIX_GAIN_AUTO, 1);
            self.e4k_reg_set_mask(REG_AGC11, 0x7, 0);
        }
        0
    }

    /// Index of `val` in the gain table of IF stage `stage`, or -EINVAL.
    fn find_stage_gain(stage: u8, val: i8) -> i32 {
        let arr: &[i8] = match stage {
            1 => &IF_STAGE1_GAIN,
            2 | 3 => &IF_STAGE23_GAIN,
            4 => &IF_STAGE4_GAIN,
            5 | 6 => &IF_STAGE56_GAIN,
            _ => return -EINVAL,
        };
        for (i, &a) in arr.iter().enumerate() {
            if a == val {
                return i as i32;
            }
        }
        -EINVAL
    }

    /// Gain of one IF stage (1..6) in dB (`e4k_if_gain_set`).
    pub(super) fn e4k_if_gain_set(&mut self, stage: u8, value: i8) -> i32 {
        let rc = Self::find_stage_gain(stage, value);
        if rc < 0 {
            return rc;
        }
        let f = &IF_STAGE_GAIN_REGS[stage as usize];
        let mask = WIDTH2MASK[f.2 as usize].wrapping_shl(f.1 as u32);
        self.e4k_reg_set_mask(f.0, mask, (rc as u8).wrapping_shl(f.1 as u32))
    }

    pub(super) fn e4k_mixer_gain_set(&mut self, value: i8) -> i32 {
        let bit = match value {
            4 => 0,
            12 => 1,
            _ => return -EINVAL,
        };
        self.e4k_reg_set_mask(REG_GAIN2, 1, bit)
    }
}
