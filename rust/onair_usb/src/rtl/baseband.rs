//! The baseband of the RTL2832U: the FIR filter, start and stop of the demodulator, the IF frequency and the sample clock correction.

use super::{DEMOD_CTL, DEMOD_CTL_1, SYSB, TWO_POW_22, TWO_POW_24, USBB, USB_EPA_CTL, USB_EPA_MAXPKT, USB_SYSCTL};
use crate::transfer::UsbTransfer;
use crate::RtlSdr;

impl<T: UsbTransfer> RtlSdr<T> {
    /// Programs the 16 FIR coefficients (`rtlsdr_set_fir`); -1 when one does not fit.
    fn set_fir(&mut self) -> i32 {
        let mut fir = [0u8; 20];
        for (f, &val) in fir.iter_mut().zip(self.fir.iter()).take(8) {
            if !(-128..=127).contains(&val) {
                return -1;
            }
            *f = val as u8;
        }
        let mut i = 0;
        while i < 8 {
            let val0 = self.fir[8 + i];
            let val1 = self.fir[8 + i + 1];
            if !(-2048..=2047).contains(&val0) || !(-2048..=2047).contains(&val1) {
                return -1;
            }
            let o = 8 + i * 3 / 2;
            fir[o] = (val0 >> 4) as u8;
            fir[o + 1] = ((val0 << 4) | ((val1 >> 8) & 0x0f)) as u8;
            fir[o + 2] = val1 as u8;
            i += 2;
        }
        for (i, &b) in fir.iter().enumerate() {
            if self.demod_write_reg(1, 0x1c + i as u16, b as u16, 1) != 0 {
                return -1;
            }
        }
        0
    }

    /// Power-on and default demodulator setup (`rtlsdr_init_baseband`).
    pub(super) fn init_baseband(&mut self) {
        // initialize USB
        self.write_reg(USBB, USB_SYSCTL, 0x09, 1);
        self.write_reg(USBB, USB_EPA_MAXPKT, 0x0002, 2);
        self.write_reg(USBB, USB_EPA_CTL, 0x1002, 2);
        // poweron demod
        self.write_reg(SYSB, DEMOD_CTL_1, 0x22, 1);
        self.write_reg(SYSB, DEMOD_CTL, 0xe8, 1);
        // reset demod (bit 3, soft_rst)
        self.demod_write_reg(1, 0x01, 0x14, 1);
        self.demod_write_reg(1, 0x01, 0x10, 1);
        // disable spectrum inversion and adjacent channel rejection
        self.demod_write_reg(1, 0x15, 0x00, 1);
        self.demod_write_reg(1, 0x16, 0x0000, 2);
        // clear both DDC shift and IF frequency registers
        for i in 0..6 {
            self.demod_write_reg(1, 0x16 + i, 0x00, 1);
        }
        self.set_fir();
        // enable SDR mode, disable DAGC (bit 5)
        self.demod_write_reg(0, 0x19, 0x05, 1);
        // init FSM state-holding register
        self.demod_write_reg(1, 0x93, 0xf0, 1);
        self.demod_write_reg(1, 0x94, 0x0f, 1);
        // disable AGC (en_dagc, bit 0)
        self.demod_write_reg(1, 0x11, 0x00, 1);
        // disable RF and IF AGC loop
        self.demod_write_reg(1, 0x04, 0x00, 1);
        // disable PID filter
        self.demod_write_reg(0, 0x61, 0x60, 1);
        // opt_adc_iq = 0, default ADC_I/ADC_Q datapath
        self.demod_write_reg(0, 0x06, 0x80, 1);
        // Zero-IF mode, DC cancellation, IQ estimation / compensation
        self.demod_write_reg(1, 0xb1, 0x1b, 1);
        // disable 4.096 MHz clock output on pin TP_CK0
        self.demod_write_reg(0, 0x0d, 0x83, 1);
    }

    /// Powers the tuner and the demodulator down (`rtlsdr_deinit_baseband`).
    pub(super) fn deinit_baseband(&mut self) -> i32 {
        let mut r = 0;
        if self.t_has_tuner() {
            self.set_i2c_repeater(true);
            r = self.t_exit();
            self.set_i2c_repeater(false);
        }
        // poweroff demodulator and ADCs
        self.write_reg(SYSB, DEMOD_CTL, 0x20, 1);
        r
    }

    /// Programs the IF frequency of the demodulator's DDC (`rtlsdr_set_if_freq`).
    pub(crate) fn set_if_freq(&mut self, freq: u32) -> i32 {
        let (rtl_xtal, _) = self.get_xtal_freq();
        let if_freq = (-((freq as f64 * TWO_POW_22) / rtl_xtal as f64)) as i32;
        let mut r = self.demod_write_reg(1, 0x19, ((if_freq >> 16) & 0x3f) as u16, 1);
        r |= self.demod_write_reg(1, 0x1a, ((if_freq >> 8) & 0xff) as u16, 1);
        r |= self.demod_write_reg(1, 0x1b, (if_freq & 0xff) as u16, 1);
        r
    }

    /// Sample clock correction in ppm (`rtlsdr_set_sample_freq_correction`).
    pub(super) fn set_sample_freq_correction(&mut self, ppm: i32) -> i32 {
        let offs = ((-(ppm as f64) * TWO_POW_24 / 1_000_000.0) as i32) as i16;
        let mut r = self.demod_write_reg(1, 0x3f, (offs & 0xff) as u16, 1);
        r |= self.demod_write_reg(1, 0x3e, ((offs >> 8) & 0x3f) as u16, 1);
        r
    }
}
