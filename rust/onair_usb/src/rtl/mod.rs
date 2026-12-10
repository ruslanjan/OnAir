//! RTL2832U register protocol and the librtlsdr-compatible device API, as pure logic over [`UsbTransfer`].
//!
//! This is a translation of `src/librtlsdr.c` of the RTL-SDR Blog fork of librtlsdr 1.3.6 (derived from osmocom rtl-sdr; GPL-2.0-or-later,
//! Copyright (C) 2012-2014 Steve Markgraf, Dimitri Stolnikov and others, see README.md). Control flow, register sequences and integer conversions follow
//! the C on purpose so the transfers are identical (the differential tests compare them byte for byte); the functions keep the C return convention
//! (0 / byte count on success, negative on failure) and the C names without the `rtlsdr_` prefix.
//!
//! Deliberate differences from the C: no `fprintf` diagnostics; scratch buffers are zero filled (the C leaves them uninitialised); an unreadable EEPROM
//! leaves the "force bias-T" hack off (the C would read stack garbage); USB device enumeration, open, claim and the async transfer machinery belong to the
//! platform layer (they are libusb calls, not protocol), so [`RtlSdr::open`] starts at the dummy register write that follows `libusb_claim_interface`.

use crate::e4k::E4k;
use crate::r82xx::R82;
use crate::transfer::{UsbString, UsbTransfer, BULK_ENDPOINT, BULK_TIMEOUT_MS};

mod baseband;
mod reg;
mod sampling;
mod tuner;

/// `-EINVAL` as librtlsdr returns it.
pub const EINVAL: i32 = 22;

/// Tuner chips (`enum rtlsdr_tuner`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tuner {
    /// No supported tuner found: the dongle runs in direct sampling mode.
    Unknown = 0,
    /// Elonics E4000
    E4000 = 1,
    /// Fitipower FC0012 (detected only)
    Fc0012 = 2,
    /// Fitipower FC0013
    Fc0013 = 3,
    /// FCI FC2580 (detected only)
    Fc2580 = 4,
    /// Rafael Micro R820T / R820T2
    R820T = 5,
    /// Rafael Micro R828D
    R828D = 6,
}

impl Tuner {
    /// The value of `enum rtlsdr_tuner` (what `rtlsdr_get_tuner_type` returns).
    pub fn code(self) -> i32 {
        self as i32
    }
}

/// Register blocks of the RTL2832U (`enum blocks`).
const USBB: u8 = 1;
const SYSB: u8 = 2;
const IICB: u8 = 6;

const USB_SYSCTL: u16 = 0x2000;
const USB_EPA_CTL: u16 = 0x2148;
const USB_EPA_MAXPKT: u16 = 0x2158;
const DEMOD_CTL: u16 = 0x3000;
const GPO: u16 = 0x3001;
const GPOE: u16 = 0x3003;
const GPD: u16 = 0x3004;
const DEMOD_CTL_1: u16 = 0x300b;

const EEPROM_ADDR: u8 = 0xa0;
/// Size of the dongle's EEPROM.
pub const EEPROM_SIZE: usize = 256;

/// Crystal frequency of the RTL2832U.
pub const DEF_RTL_XTAL_FREQ: u32 = 28_800_000;
const MIN_RTL_XTAL_FREQ: u32 = DEF_RTL_XTAL_FREQ - 1000;
const MAX_RTL_XTAL_FREQ: u32 = DEF_RTL_XTAL_FREQ + 1000;
/// Crystal of a plain R828D dongle (the RTL-SDR Blog V4 keeps 28.8 MHz).
pub const R828D_XTAL_FREQ: u32 = 16_000_000;
/// IF of the R82xx tuners.
pub const R82XX_IF_FREQ: u32 = 3_570_000;

const E4K_I2C_ADDR: u8 = 0xc8;
const E4K_CHECK_ADDR: u8 = 0x02;
const E4K_CHECK_VAL: u8 = 0x40;
const FC0013_I2C_ADDR: u8 = 0xc6;
const FC0013_CHECK_ADDR: u8 = 0x00;
const FC0013_CHECK_VAL: u8 = 0xa3;
const FC2580_I2C_ADDR: u8 = 0xac;
const FC2580_CHECK_ADDR: u8 = 0x01;
const FC2580_CHECK_VAL: u8 = 0x56;
const FC0012_I2C_ADDR: u8 = 0xc6;
const FC0012_CHECK_ADDR: u8 = 0x00;
const FC0012_CHECK_VAL: u8 = 0xa1;
/// I2C address of the R820T / R820T2.
pub const R820T_I2C_ADDR: u8 = 0x34;
/// I2C address of the R828D.
pub const R828D_I2C_ADDR: u8 = 0x74;
const R82XX_CHECK_ADDR: u8 = 0x00;
const R82XX_CHECK_VAL: u8 = 0x69;

/// Default FIR of the Windows driver (8 bit signed, then 12 bit signed coefficients).
const FIR_DEFAULT: [i32; 16] = [-54, -36, -41, -40, -32, -14, 14, 53, 101, 156, 215, 273, 327, 372, 404, 421];

const TWO_POW_22: f64 = 4_194_304.0;
const TWO_POW_24: f64 = 16_777_216.0;

/// An opened RTL-SDR (the Rust twin of `rtlsdr_dev_t`).
pub struct RtlSdr<T: UsbTransfer> {
    pub(crate) usb: T,
    pub(crate) rate: u32,
    pub(crate) rtl_xtal: u32,
    fir: [i32; 16],
    pub(crate) direct_sampling: i32,
    pub(crate) tuner_type: Tuner,
    pub(crate) tun_xtal: u32,
    pub(crate) freq: u32,
    pub(crate) bw: u32,
    pub(crate) offs_freq: u32,
    pub(crate) corr: i32,
    pub(crate) gain: i32,
    pub(crate) e4k: E4k,
    pub(crate) r82: R82,
    dev_lost: bool,
    manufact: [u8; 256],
    product: [u8; 256],
    force_bt: bool,
    direct_sampling_mode: i32,
}

/// Bytes of a NUL terminated buffer.
fn c_str(b: &[u8]) -> &[u8] {
    let n = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    &b[..n]
}

impl<T: UsbTransfer> RtlSdr<T> {
    /// Sets the crystal frequencies, 0 keeping the default (`rtlsdr_set_xtal_freq`).
    pub fn set_xtal_freq(&mut self, rtl_freq: u32, tuner_freq: u32) -> i32 {
        let mut r = 0;
        if rtl_freq > 0 && !(MIN_RTL_XTAL_FREQ..=MAX_RTL_XTAL_FREQ).contains(&rtl_freq) {
            return -2;
        }
        if rtl_freq > 0 && self.rtl_xtal != rtl_freq {
            self.rtl_xtal = rtl_freq;
            // update xtal-dependent settings
            if self.rate != 0 {
                r = self.set_sample_rate(self.rate);
            }
        }
        if self.tun_xtal != tuner_freq {
            self.tun_xtal = if tuner_freq == 0 { self.rtl_xtal } else { tuner_freq };
            // read corrected clock value into e4k and r82xx structure
            let (_, t) = self.get_xtal_freq();
            self.e4k.vco.fosc = t;
            self.r82.xtal = t;
            // update xtal-dependent settings
            if self.freq != 0 {
                r = self.set_center_freq(self.freq);
            }
        }
        r
    }

    /// The crystal frequencies with the ppm correction applied: (RTL2832U, tuner) (`rtlsdr_get_xtal_freq`).
    pub fn get_xtal_freq(&self) -> (u32, u32) {
        let k = 1.0 + (self.corr as f64) / 1e6;
        ((self.rtl_xtal as f64 * k) as u32, (self.tun_xtal as f64 * k) as u32)
    }

    /// Reads the manufacturer / product / serial strings into the buffers (zero filled, ASCII, at most 255 bytes) (`rtlsdr_get_usb_strings`).
    pub fn get_usb_strings(&mut self, manufact: Option<&mut [u8]>, product: Option<&mut [u8]>, serial: Option<&mut [u8]>) -> i32 {
        for (which, buf) in [(UsbString::Manufacturer, manufact), (UsbString::Product, product), (UsbString::Serial, serial)] {
            if let Some(b) = buf {
                b.fill(0);
                let n = b.len().saturating_sub(1).min(255);
                self.usb.string_descriptor(which, &mut b[..n]);
            }
        }
        0
    }

    /// Writes `data` into the EEPROM at `offset` (`rtlsdr_write_eeprom`).
    pub fn write_eeprom(&mut self, data: &[u8], offset: u8) -> i32 {
        if data.len() + offset as usize > 256 {
            return -2;
        }
        for (i, &d) in data.iter().enumerate() {
            let mut cmd = [(i as u8).wrapping_add(offset), 0];
            self.write_array(IICB, EEPROM_ADDR as u16, &cmd[..1]);
            let mut b = [0u8; 1];
            self.read_array(IICB, EEPROM_ADDR as u16, &mut b);
            cmd[1] = b[0];
            // only write the byte if it differs
            if cmd[1] == d {
                continue;
            }
            cmd[1] = d;
            let r = self.write_array(IICB, EEPROM_ADDR as u16, &cmd);
            if r != 2 {
                return -3;
            }
            // some EEPROMs need a delay between write operations
            self.usb.delay_ms(5);
        }
        0
    }

    /// Reads `data.len()` EEPROM bytes from `offset` (`rtlsdr_read_eeprom`).
    pub fn read_eeprom(&mut self, data: &mut [u8], offset: u8) -> i32 {
        if data.len() + offset as usize > 256 {
            return -2;
        }
        let r = self.write_array(IICB, EEPROM_ADDR as u16, &[offset]);
        if r < 0 {
            return -3;
        }
        let mut r = r;
        for i in 0..data.len() {
            r = self.read_array(IICB, EEPROM_ADDR as u16, &mut data[i..i + 1]);
            if r < 0 {
                return -3;
            }
        }
        r
    }

    /// True when the USB strings read at open are exactly these (`rtlsdr_check_dongle_model`, e.g. "RTLSDRBlog" / "Blog V4").
    pub fn check_dongle_model(&self, manufact: &str, product: &str) -> bool {
        c_str(&self.manufact) == manufact.as_bytes() && c_str(&self.product) == product.as_bytes()
    }

    /// The manufacturer and product strings read at open (NUL terminated buffers).
    pub fn usb_strings(&self) -> (&[u8], &[u8]) {
        (c_str(&self.manufact), c_str(&self.product))
    }

    /// Opens an RTL2832U whose USB interface 0 the platform layer has already claimed (`rtlsdr_open` from the dummy register write on): resets the
    /// baseband, probes the tuner (E4000, FC0013, R820T, R828D, then FC2580 and FC0012 after a GPIO reset) and initialises it.
    ///
    /// On success returns the device. A dongle whose tuner is an FC0012 or FC2580 is recognised but not driven (rare; the C++ build never
    /// supported them either): the transport comes back with the error -95.
    pub fn open(usb: T) -> Result<Self, (i32, T)> {
        let mut dev = RtlSdr {
            usb,
            rate: 0,
            rtl_xtal: DEF_RTL_XTAL_FREQ,
            fir: FIR_DEFAULT,
            direct_sampling: 0,
            tuner_type: Tuner::Unknown,
            tun_xtal: 0,
            freq: 0,
            bw: 0,
            offs_freq: 0,
            corr: 0,
            gain: 0,
            e4k: E4k::new(),
            r82: R82::new(),
            dev_lost: true,
            manufact: [0; 256],
            product: [0; 256],
            force_bt: false,
            direct_sampling_mode: 0,
        };
        // perform a dummy write, if it fails, reset the device
        if dev.write_reg(USBB, USB_SYSCTL, 0x09, 1) < 0 {
            dev.usb.reset_device();
        }
        dev.init_baseband();
        dev.dev_lost = false;
        // Get device manufacturer and product id
        let mut m = [0u8; 256];
        let mut p = [0u8; 256];
        dev.get_usb_strings(Some(&mut m), Some(&mut p), None);
        dev.manufact = m;
        dev.product = p;

        // Probe tuners
        dev.set_i2c_repeater(true);
        let mut found = Tuner::Unknown;
        if dev.i2c_read_reg(E4K_I2C_ADDR, E4K_CHECK_ADDR) == E4K_CHECK_VAL {
            found = Tuner::E4000;
        } else if dev.i2c_read_reg(FC0013_I2C_ADDR, FC0013_CHECK_ADDR) == FC0013_CHECK_VAL {
            found = Tuner::Fc0013;
        } else if dev.i2c_read_reg(R820T_I2C_ADDR, R82XX_CHECK_ADDR) == R82XX_CHECK_VAL {
            found = Tuner::R820T;
        } else if dev.i2c_read_reg(R828D_I2C_ADDR, R82XX_CHECK_ADDR) == R82XX_CHECK_VAL {
            found = Tuner::R828D;
        } else {
            // initialise GPIOs
            dev.set_gpio_output(4);
            // reset tuner before probing
            dev.set_gpio_bit(4, true);
            dev.set_gpio_bit(4, false);
            if dev.i2c_read_reg(FC2580_I2C_ADDR, FC2580_CHECK_ADDR) & 0x7f == FC2580_CHECK_VAL {
                found = Tuner::Fc2580;
            } else if dev.i2c_read_reg(FC0012_I2C_ADDR, FC0012_CHECK_ADDR) == FC0012_CHECK_VAL {
                dev.set_gpio_output(6);
                found = Tuner::Fc0012;
            }
        }
        dev.tuner_type = found;
        if matches!(found, Tuner::Fc0012 | Tuner::Fc2580) {
            dev.set_i2c_repeater(false);
            return Err((-95, dev.usb));
        }
        // use the rtl clock value by default
        dev.tun_xtal = dev.rtl_xtal;
        match found {
            Tuner::R828D | Tuner::R820T => {
                // If NOT an RTL-SDR Blog V4, set typical R828D 16 MHz freq. Otherwise, keep at 28.8 MHz.
                if found == Tuner::R828D && !dev.check_dongle_model("RTLSDRBlog", "Blog V4") {
                    dev.tun_xtal = R828D_XTAL_FREQ;
                }
                // disable Zero-IF mode
                dev.demod_write_reg(1, 0xb1, 0x1a, 1);
                // only enable In-phase ADC input
                dev.demod_write_reg(0, 0x08, 0x4d, 1);
                // the R82XX use 3.57 MHz IF for the DVB-T 6 MHz mode, and 4.57 MHz for the 8 MHz mode
                dev.set_if_freq(R82XX_IF_FREQ);
                // enable spectrum inversion
                dev.demod_write_reg(1, 0x15, 0x01, 1);
            }
            Tuner::Unknown => {
                dev.set_direct_sampling(1);
            }
            _ => {}
        }
        // Hack to force the Bias T to always be on if the IR-Endpoint bit in the EEPROM is 0 (default 1). An unreadable EEPROM leaves it off.
        let mut buf = [0u8; EEPROM_SIZE];
        let r = dev.read_eeprom(&mut buf, 0);
        dev.force_bt = r >= 0 && buf[7] & 0x02 == 0;
        if dev.force_bt {
            dev.set_bias_tee(true);
        }
        if dev.t_has_tuner() {
            dev.t_init();
        }
        dev.set_i2c_repeater(false);
        Ok(dev)
    }

    /// Powers the tuner and demodulator down and gives the transport back (`rtlsdr_close` without the libusb release).
    pub fn close(mut self) -> T {
        if !self.dev_lost {
            self.deinit_baseband();
        }
        self.usb
    }

    /// Flushes the sample FIFO before streaming (`rtlsdr_reset_buffer`).
    pub fn reset_buffer(&mut self) -> i32 {
        self.write_reg(USBB, USB_EPA_CTL, 0x1002, 2);
        self.write_reg(USBB, USB_EPA_CTL, 0x0000, 2);
        0
    }

    /// Reads raw 8 bit I/Q bytes from the bulk endpoint; returns the byte count or a negative error (`rtlsdr_read_sync`).
    pub fn read_sync(&mut self, buf: &mut [u8]) -> i32 {
        self.usb.bulk_read(BULK_ENDPOINT, buf, BULK_TIMEOUT_MS)
    }

    /// Bias-T GPIO `gpio` (0 is the antenna power) (`rtlsdr_set_bias_tee_gpio`). GPIO 0 stays on when the EEPROM forces the bias tee.
    pub fn set_bias_tee_gpio(&mut self, gpio: u8, on: bool) -> i32 {
        let on = if gpio == 0 && self.force_bt { true } else { on };
        self.set_gpio_output(gpio);
        self.set_gpio_bit(gpio, on);
        0
    }

    /// Antenna power (bias-T) on GPIO 0 (`rtlsdr_set_bias_tee`).
    pub fn set_bias_tee(&mut self, on: bool) -> i32 {
        self.set_bias_tee_gpio(0, on)
    }

    /// The transport (for tests and platform code).
    pub fn transport(&mut self) -> &mut T {
        &mut self.usb
    }
}
