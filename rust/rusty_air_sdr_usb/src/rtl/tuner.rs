//! The tuner side of the device API: the dispatch to the tuner drivers, the centre frequency, the frequency correction, gains and bandwidth.

use crate::transfer::UsbTransfer;
use crate::RtlSdr;
use crate::Tuner;

impl<T: UsbTransfer> RtlSdr<T> {
    // ---- tuner dispatch (`tuners[]`) --------------------------------------------------------------------------------------------------------------

    /// True when the dongle has a tuner driver (E4000, FC0013, R820T, R828D; the unsupported FC0012 / FC2580 never get this far, see [`RtlSdr::open`]).
    pub(crate) fn t_has_tuner(&self) -> bool {
        matches!(self.tuner_type, Tuner::E4000 | Tuner::Fc0013 | Tuner::R820T | Tuner::R828D)
    }

    pub(super) fn t_init(&mut self) -> i32 {
        match self.tuner_type {
            Tuner::E4000 => self.e4000_init(),
            Tuner::Fc0013 => self.fc0013_init(),
            _ => self.r820t_init(),
        }
    }

    pub(super) fn t_exit(&mut self) -> i32 {
        match self.tuner_type {
            Tuner::E4000 => self.e4000_exit(),
            Tuner::Fc0013 => self.fc0013_exit(),
            _ => self.r820t_exit(),
        }
    }

    fn t_set_freq(&mut self, freq: u32) -> i32 {
        match self.tuner_type {
            Tuner::E4000 => self.e4000_set_freq(freq),
            Tuner::Fc0013 => self.fc0013_set_freq(freq),
            _ => self.r820t_set_freq(freq),
        }
    }

    pub(super) fn t_set_bw(&mut self, bw: i32) -> i32 {
        match self.tuner_type {
            Tuner::E4000 => self.e4000_set_bw(bw),
            Tuner::Fc0013 => self.fc0013_set_bw(bw),
            _ => self.r820t_set_bw(bw),
        }
    }

    fn t_set_gain(&mut self, gain: i32) -> i32 {
        match self.tuner_type {
            Tuner::E4000 => self.e4000_set_gain(gain),
            Tuner::Fc0013 => self.fc0013_set_gain(gain),
            _ => self.r820t_set_gain(gain),
        }
    }

    fn t_set_gain_mode(&mut self, manual: i32) -> i32 {
        match self.tuner_type {
            Tuner::E4000 => self.e4000_set_gain_mode(manual),
            Tuner::Fc0013 => self.fc0013_set_gain_mode(manual),
            _ => self.r820t_set_gain_mode(manual),
        }
    }

    // ---- the device API ----------------------------------------------------------------------------------------------------------------------------

    /// Tunes to `freq` Hz, switching direct sampling by itself for an R820T below 24 MHz (`rtlsdr_set_center_freq`). 0 on success.
    pub fn set_center_freq(&mut self, freq: u32) -> i32 {
        let mut r = -1;
        // the last direct sampling status
        let last_ds = self.direct_sampling;
        // automatic direct sampling only while the mode is 0 (standard)
        if self.direct_sampling_mode == 0 {
            self.direct_sampling =
                if freq < 24_000_000 && self.tuner_type == Tuner::R820T && !self.check_dongle_model("RTLSDRBlog", "Blog V4L") {
                    2
                } else {
                    0
                };
        }
        if self.direct_sampling != 0 {
            self.set_i2c_repeater(false);
            r = self.set_if_freq(freq);
        } else if self.t_has_tuner() {
            self.set_i2c_repeater(true);
            r = self.t_set_freq(freq.wrapping_sub(self.offs_freq));
        }
        self.freq = if r == 0 { freq } else { 0 };
        // after dev->freq is updated, so the previous frequency is not set back
        if last_ds != self.direct_sampling {
            return self.set_direct_sampling_inner(self.direct_sampling);
        }
        r
    }

    /// The frequency last set, 0 after a failed tune (`rtlsdr_get_center_freq`).
    pub fn get_center_freq(&self) -> u32 {
        self.freq
    }

    /// Frequency correction in ppm; -2 when unchanged (`rtlsdr_set_freq_correction`).
    pub fn set_freq_correction(&mut self, ppm: i32) -> i32 {
        if self.corr == ppm {
            return -2;
        }
        self.corr = ppm;
        let mut r = self.set_sample_freq_correction(ppm);
        // read corrected clock value into e4k and r82xx structure
        let (_, t) = self.get_xtal_freq();
        self.e4k.vco.fosc = t;
        self.r82.xtal = t;
        if self.freq != 0 {
            // retune to apply new correction value
            r |= self.set_center_freq(self.freq);
        }
        r
    }

    /// The ppm correction set (`rtlsdr_get_freq_correction`).
    pub fn get_freq_correction(&self) -> i32 {
        self.corr
    }

    /// The tuner found at open (`rtlsdr_get_tuner_type`).
    pub fn get_tuner_type(&self) -> Tuner {
        self.tuner_type
    }

    /// The discrete gains of the tuner in tenths of a dB; copies them into `gains` when given and returns the count (`rtlsdr_get_tuner_gains`).
    pub fn get_tuner_gains(&self, gains: Option<&mut [i32]>) -> i32 {
        const E4K_GAINS: [i32; 14] = [-10, 15, 40, 65, 90, 115, 140, 165, 190, 215, 240, 290, 340, 420];
        const FC0012_GAINS: [i32; 5] = [-99, -40, 71, 179, 192];
        const FC0013_GAINS: [i32; 23] =
            [-99, -73, -65, -63, -60, -58, -54, 58, 61, 63, 65, 67, 68, 70, 71, 179, 181, 182, 184, 186, 188, 191, 197];
        const R82XX_GAINS: [i32; 29] = [
            0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229, 254, 280, 297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445,
            480, 496,
        ];
        const NONE: [i32; 1] = [0];
        let ptr: &[i32] = match self.tuner_type {
            Tuner::E4000 => &E4K_GAINS,
            Tuner::Fc0012 => &FC0012_GAINS,
            Tuner::Fc0013 => &FC0013_GAINS,
            Tuner::R820T | Tuner::R828D => &R82XX_GAINS,
            Tuner::Fc2580 | Tuner::Unknown => &NONE,
        };
        if let Some(g) = gains {
            let n = ptr.len().min(g.len());
            g[..n].copy_from_slice(&ptr[..n]);
        }
        ptr.len() as i32
    }

    /// Tuner IF bandwidth in Hz, 0 = the sample rate (`rtlsdr_set_tuner_bandwidth`).
    pub fn set_tuner_bandwidth(&mut self, bw: u32) -> i32 {
        let mut r = 0;
        if self.t_has_tuner() {
            self.set_i2c_repeater(true);
            let b = if bw > 0 { bw } else { self.rate };
            r = self.t_set_bw(b as i32);
            self.set_i2c_repeater(false);
            if r != 0 {
                return r;
            }
            self.bw = bw;
        }
        r
    }

    /// Manual tuner gain in tenths of a dB (`rtlsdr_set_tuner_gain`).
    pub fn set_tuner_gain(&mut self, gain: i32) -> i32 {
        let mut r = 0;
        if self.t_has_tuner() {
            self.set_i2c_repeater(true);
            r = self.t_set_gain(gain);
        }
        self.gain = if r == 0 { gain } else { 0 };
        r
    }

    /// The gain last set (`rtlsdr_get_tuner_gain`).
    pub fn get_tuner_gain(&self) -> i32 {
        self.gain
    }

    /// IF stage gain of the E4000 (`rtlsdr_set_tuner_if_gain`); other tuners have none and return 0.
    pub fn set_tuner_if_gain(&mut self, stage: i32, gain: i32) -> i32 {
        if self.tuner_type == Tuner::E4000 {
            self.set_i2c_repeater(true);
            return self.e4000_set_if_gain(stage, gain);
        }
        0
    }

    /// True when the tuner has stages that can be set one by one (R820T, R828D).
    pub fn has_tuner_stage_gains(&self) -> bool {
        matches!(self.tuner_type, Tuner::R820T | Tuner::R828D)
    }

    /// The LNA, mixer and VGA steps (0..15 each) of an R820T / R828D, each by itself; -1 for another tuner. Not in librtlsdr.
    pub fn set_tuner_stage_gains(&mut self, lna: u8, mixer: u8, vga: u8) -> i32 {
        if !self.has_tuner_stage_gains() {
            return -1;
        }
        self.set_i2c_repeater(true);
        let r = self.r82_set_stage_gains(lna, mixer, vga);
        self.set_i2c_repeater(false);
        r
    }

    /// (lna, mixer, vga) steps as last written to an R820T / R828D.
    pub fn get_tuner_stage_gains(&self) -> Option<(u8, u8, u8)> {
        self.has_tuner_stage_gains().then(|| self.r82_stage_gains())
    }

    /// Tuner gain mode: 0 = automatic, 1 = manual (`rtlsdr_set_tuner_gain_mode`).
    pub fn set_tuner_gain_mode(&mut self, mode: i32) -> i32 {
        if self.t_has_tuner() {
            self.set_i2c_repeater(true);
            return self.t_set_gain_mode(mode);
        }
        0
    }
}
