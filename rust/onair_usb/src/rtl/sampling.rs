//! The sampling side of the device API: sample rate, test mode, digital AGC, direct sampling and offset tuning.

use super::{EINVAL, R82XX_IF_FREQ, TWO_POW_22};
use crate::transfer::UsbTransfer;
use crate::RtlSdr;
use crate::Tuner;

impl<T: UsbTransfer> RtlSdr<T> {
    /// Sample rate in Hz (225 001 .. 300 000 and 900 001 .. 3 200 000); -22 for others (`rtlsdr_set_sample_rate`).
    pub fn set_sample_rate(&mut self, samp_rate: u32) -> i32 {
        // check if the rate is supported by the resampler
        if samp_rate <= 225_000 || samp_rate > 3_200_000 || (samp_rate > 300_000 && samp_rate <= 900_000) {
            return -EINVAL;
        }
        let mut rsamp_ratio = ((self.rtl_xtal as f64 * TWO_POW_22) / samp_rate as f64) as u32;
        rsamp_ratio &= 0x0fff_fffc;
        let real_rsamp_ratio = rsamp_ratio | ((rsamp_ratio & 0x0800_0000) << 1);
        let real_rate = (self.rtl_xtal as f64 * TWO_POW_22) / real_rsamp_ratio as f64;
        self.rate = real_rate as u32;
        if self.t_has_tuner() {
            self.set_i2c_repeater(true);
            let b = if self.bw > 0 { self.bw } else { self.rate };
            self.t_set_bw(b as i32);
            self.set_i2c_repeater(false);
        }
        let mut r = self.demod_write_reg(1, 0x9f, (rsamp_ratio >> 16) as u16, 2);
        r |= self.demod_write_reg(1, 0xa1, (rsamp_ratio & 0xffff) as u16, 2);
        r |= self.set_sample_freq_correction(self.corr);
        // reset demod (bit 3, soft_rst)
        r |= self.demod_write_reg(1, 0x01, 0x14, 1);
        r |= self.demod_write_reg(1, 0x01, 0x10, 1);
        // recalculate offset frequency if offset tuning is enabled
        if self.offs_freq != 0 {
            self.set_offset_tuning(true);
        }
        r
    }

    /// The sample rate in effect, after rounding by the resampler (`rtlsdr_get_sample_rate`).
    pub fn get_sample_rate(&self) -> u32 {
        self.rate
    }

    /// Demodulator test mode (`rtlsdr_set_testmode`).
    pub fn set_testmode(&mut self, on: bool) -> i32 {
        self.demod_write_reg(0, 0x19, if on { 0x03 } else { 0x05 }, 1)
    }

    /// The RTL2832U's own AGC (`rtlsdr_set_agc_mode`).
    pub fn set_agc_mode(&mut self, on: bool) -> i32 {
        self.demod_write_reg(0, 0x19, if on { 0x25 } else { 0x05 }, 1)
    }

    /// Direct sampling: 0 = off (automatic switching below 24 MHz on an R820T), 1 = I branch, 2 = Q branch (`rtlsdr_set_direct_sampling`).
    pub fn set_direct_sampling(&mut self, on: i32) -> i32 {
        // remember the mode set by the user
        self.direct_sampling_mode = on;
        self.set_direct_sampling_inner(on)
    }

    /// `_rtlsdr_set_direct_sampling`.
    pub(super) fn set_direct_sampling_inner(&mut self, on: i32) -> i32 {
        let mut r = 0;
        if on != 0 {
            if self.t_has_tuner() {
                self.set_i2c_repeater(true);
                r = self.t_exit();
                self.set_i2c_repeater(false);
            }
            // disable Zero-IF mode
            r |= self.demod_write_reg(1, 0xb1, 0x1a, 1);
            // disable spectrum inversion
            r |= self.demod_write_reg(1, 0x15, 0x00, 1);
            // only enable In-phase ADC input
            r |= self.demod_write_reg(0, 0x08, 0x4d, 1);
            // swap I and Q ADC, this allows to select between two inputs
            r |= self.demod_write_reg(0, 0x06, if on > 1 { 0x90 } else { 0x80 }, 1);
            self.direct_sampling = on;
        } else {
            if self.t_has_tuner() {
                self.set_i2c_repeater(true);
                r |= self.t_init();
                self.set_i2c_repeater(false);
            }
            if self.tuner_type == Tuner::R820T || self.tuner_type == Tuner::R828D {
                r |= self.set_if_freq(R82XX_IF_FREQ);
                // enable spectrum inversion
                r |= self.demod_write_reg(1, 0x15, 0x01, 1);
            } else {
                r |= self.set_if_freq(0);
                // enable In-phase + Quadrature ADC input
                r |= self.demod_write_reg(0, 0x08, 0xcd, 1);
                // Enable Zero-IF mode
                r |= self.demod_write_reg(1, 0xb1, 0x1b, 1);
            }
            // opt_adc_iq = 0, default ADC_I/ADC_Q datapath
            r |= self.demod_write_reg(0, 0x06, 0x80, 1);
            self.direct_sampling = 0;
        }
        r |= self.set_center_freq(self.freq);
        r
    }

    /// The direct sampling state in effect (`rtlsdr_get_direct_sampling`).
    pub fn get_direct_sampling(&self) -> i32 {
        self.direct_sampling
    }

    /// Offset tuning (E4000 / FC00xx only). On an R820T / R828D the Blog fork turns the bias-T with it and returns -2 (`rtlsdr_set_offset_tuning`).
    pub fn set_offset_tuning(&mut self, on: bool) -> i32 {
        if self.tuner_type == Tuner::R820T || self.tuner_type == Tuner::R828D {
            // RTL-SDR Blog hack: "offset tuning" switches the bias tee on software without bias-T support
            self.set_bias_tee(on);
            return -2;
        }
        if self.direct_sampling != 0 {
            return -3;
        }
        // based on keenerds 1/f noise measurements
        self.offs_freq = if on { (self.rate / 2).wrapping_mul(170) / 100 } else { 0 };
        let mut r = self.set_if_freq(self.offs_freq);
        if self.t_has_tuner() {
            self.set_i2c_repeater(true);
            let bw = if on {
                self.offs_freq.wrapping_mul(2) as i32
            } else if self.bw > 0 {
                self.bw as i32
            } else {
                self.rate as i32
            };
            self.t_set_bw(bw);
            self.set_i2c_repeater(false);
        }
        if self.freq > self.offs_freq {
            r |= self.set_center_freq(self.freq);
        }
        r
    }

    /// 1 when offset tuning is on (`rtlsdr_get_offset_tuning`).
    pub fn get_offset_tuning(&self) -> i32 {
        i32::from(self.offs_freq != 0)
    }
}
