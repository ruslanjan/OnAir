//! Register access of the RTL2832U: USB and system registers, the I2C bus, the demodulator pages and the GPIO pins.

use super::{GPD, GPO, GPOE, IICB, SYSB};
use crate::transfer::{UsbTransfer, CTRL_TIMEOUT_MS, REQ_VENDOR_IN, REQ_VENDOR_OUT};
use crate::RtlSdr;

impl<T: UsbTransfer> RtlSdr<T> {
    // ---- register access -------------------------------------------------------------------------------------------------------------------------

    /// Reads `buf.len()` bytes of `block` at `addr` (`rtlsdr_read_array`).
    pub(crate) fn read_array(&mut self, block: u8, addr: u16, buf: &mut [u8]) -> i32 {
        let index = (block as u16) << 8;
        self.usb.control_in(REQ_VENDOR_IN, 0, addr, index, buf, CTRL_TIMEOUT_MS)
    }

    /// Writes `buf` to `block` at `addr` (`rtlsdr_write_array`).
    pub(crate) fn write_array(&mut self, block: u8, addr: u16, buf: &[u8]) -> i32 {
        let index = ((block as u16) << 8) | 0x10;
        self.usb.control_out(REQ_VENDOR_OUT, 0, addr, index, buf, CTRL_TIMEOUT_MS)
    }

    /// I2C read of one tuner register: a write of the register number, then a one byte read (`rtlsdr_i2c_read_reg`). 0 when the read fails.
    pub(super) fn i2c_read_reg(&mut self, i2c_addr: u8, reg: u8) -> u8 {
        let mut data = [0u8; 1];
        self.write_array(IICB, i2c_addr as u16, &[reg]);
        self.read_array(IICB, i2c_addr as u16, &mut data);
        data[0]
    }

    /// I2C write of raw bytes (`rtlsdr_i2c_write_fn`), used by the tuner drivers.
    pub(crate) fn i2c_write(&mut self, i2c_addr: u8, buf: &[u8]) -> i32 {
        self.write_array(IICB, i2c_addr as u16, buf)
    }

    /// I2C read of raw bytes (`rtlsdr_i2c_read_fn`).
    pub(crate) fn i2c_read(&mut self, i2c_addr: u8, buf: &mut [u8]) -> i32 {
        self.read_array(IICB, i2c_addr as u16, buf)
    }

    /// Reads a 1 or 2 byte register of the USB / SYS blocks (`rtlsdr_read_reg`).
    fn read_reg(&mut self, block: u8, addr: u16, len: u8) -> u16 {
        let mut data = [0u8; 2];
        let n = (len as usize).min(2);
        let index = (block as u16) << 8;
        self.usb.control_in(REQ_VENDOR_IN, 0, addr, index, &mut data[..n], CTRL_TIMEOUT_MS);
        ((data[1] as u16) << 8) | data[0] as u16
    }

    /// Writes a 1 or 2 byte register (`rtlsdr_write_reg`); the two byte form is big endian.
    pub(super) fn write_reg(&mut self, block: u8, addr: u16, val: u16, len: u8) -> i32 {
        let index = ((block as u16) << 8) | 0x10;
        let data = [if len == 1 { (val & 0xff) as u8 } else { (val >> 8) as u8 }, (val & 0xff) as u8];
        let n = (len as usize).min(2);
        self.usb.control_out(REQ_VENDOR_OUT, 0, addr, index, &data[..n], CTRL_TIMEOUT_MS)
    }

    /// Reads a demodulator register (`rtlsdr_demod_read_reg`).
    fn demod_read_reg(&mut self, page: u8, addr: u16, len: u8) -> u16 {
        let mut data = [0u8; 2];
        let n = (len as usize).min(2);
        let a = (addr << 8) | 0x20;
        self.usb.control_in(REQ_VENDOR_IN, 0, a, page as u16, &mut data[..n], CTRL_TIMEOUT_MS);
        ((data[1] as u16) << 8) | data[0] as u16
    }

    /// Writes a demodulator register, then does the dummy read the chip needs to latch it (`rtlsdr_demod_write_reg`).
    pub(super) fn demod_write_reg(&mut self, page: u8, addr: u16, val: u16, len: u8) -> i32 {
        let index = 0x10 | page as u16;
        let a = (addr << 8) | 0x20;
        let data = [if len == 1 { (val & 0xff) as u8 } else { (val >> 8) as u8 }, (val & 0xff) as u8];
        let n = (len as usize).min(2);
        let r = self.usb.control_out(REQ_VENDOR_OUT, 0, a, index, &data[..n], CTRL_TIMEOUT_MS);
        self.demod_read_reg(0x0a, 0x01, 1);
        if r == len as i32 {
            0
        } else {
            -1
        }
    }

    /// Sets or clears one GPIO output bit (`rtlsdr_set_gpio_bit`).
    pub(crate) fn set_gpio_bit(&mut self, gpio: u8, val: bool) {
        let g = 1u8.wrapping_shl(gpio as u32) as u16;
        let mut r = self.read_reg(SYSB, GPO, 1);
        r = if val { r | g } else { r & !g };
        self.write_reg(SYSB, GPO, r, 1);
    }

    /// Makes a GPIO an output (`rtlsdr_set_gpio_output`).
    pub(crate) fn set_gpio_output(&mut self, gpio: u8) {
        let g = 1u8.wrapping_shl(gpio as u32) as u16;
        let r = self.read_reg(SYSB, GPD, 1);
        self.write_reg(SYSB, GPD, r & !g, 1);
        let r = self.read_reg(SYSB, GPOE, 1);
        self.write_reg(SYSB, GPOE, r | g, 1);
    }

    /// Opens or closes the I2C repeater to the tuner (`rtlsdr_set_i2c_repeater`).
    pub(crate) fn set_i2c_repeater(&mut self, on: bool) {
        self.demod_write_reg(1, 0x01, if on { 0x18 } else { 0x10 }, 1);
    }
}
