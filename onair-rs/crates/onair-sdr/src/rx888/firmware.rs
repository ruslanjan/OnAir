// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// The RX888 protocol is that of the MIT-licensed SDDC_Driver (ik1xpv's
// ExtIO_sddc / libsddc).

use super::*;

/// The product name of the application firmware. 04b4:00f1 is also a
/// LimeSDR-USB, so this name decides.
pub fn product_is_mk2(product: &str) -> bool {
    product.contains("RX888mk2")
}

fn word(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// None when the image has the format the FX3 boot loader takes ("CY"
/// header, normal image, sections within the file, checksum correct);
/// else what is wrong.
pub fn firmware_problem(im: &[u8]) -> Option<String> {
    if im.len() < 16 {
        return Some("the file is too short to be a firmware image".into());
    }
    if &im[..2] != b"CY" {
        return Some("it has no Cypress \"CY\" signature".into());
    }
    match im[3] {
        0xB0 => {}
        0xB1 => return Some("security binary images are not supported".into()),
        0xB2 => return Some("VID:PID images are not supported".into()),
        t => {
            return Some(format!(
                "it is not a normal firmware binary image (type {t})"
            ));
        }
    }
    let mut at = 4;
    let mut sum = 0u32;
    loop {
        if at + 8 > im.len() {
            return Some("the section list ends inside the file".into());
        }
        let len = word(im, at) as usize;
        at += 8;
        if len == 0 {
            break;
        }
        if len * 4 > im.len() - at {
            return Some("a section runs past the end of the file".into());
        }
        for i in 0..len {
            sum = sum.wrapping_add(word(im, at + i * 4));
        }
        at += len * 4;
    }
    if at + 4 > im.len() {
        return Some("the checksum is missing".into());
    }
    (word(im, at) != sum).then(|| "the checksum does not match (damaged download?)".into())
}

/// Writes the image to the RAM of an FX3 in boot loader mode (each 4 KiB
/// read back and compared) and jumps to it. The radio then leaves the bus
/// and comes back as 04b4:00f1.
pub fn load_firmware(ctl: &mut dyn Control, im: &[u8]) -> Result<()> {
    if let Some(bad) = firmware_problem(im) {
        return Err(Error::Format(format!(
            "the firmware image is not usable: {bad}"
        )));
    }
    let mut at = 4;
    let entry = loop {
        let len = word(im, at) as usize;
        let mut addr = word(im, at + 4);
        at += 8;
        if len == 0 {
            break addr;
        }
        for chunk in im[at..at + len * 4].chunks(4096) {
            let (lo, hi) = ((addr & 0xffff) as u16, (addr >> 16) as u16);
            ctl.vendor_out(req::EZUSB_RW, lo, hi, chunk).map_err(|e| {
                Error::Device(format!(
                    "the firmware could not be written to the FX3's RAM: {e}"
                ))
            })?;
            let back = ctl
                .vendor_in(req::EZUSB_RW, lo, hi, chunk.len())
                .map_err(|e| Error::Device(format!("the FX3's RAM could not be read back: {e}")))?;
            if back != chunk {
                return Err(Error::Device(
                    "the firmware read back from the FX3's RAM differs from what was written"
                        .into(),
                ));
            }
            addr = addr.wrapping_add(chunk.len() as u32);
        }
        at += len * 4;
    };
    // the radio leaves the bus as it starts: an error here is the normal case
    let _ = ctl.vendor_out(
        req::EZUSB_RW,
        (entry & 0xffff) as u16,
        (entry >> 16) as u16,
        &[],
    );
    Ok(())
}

/// `want`: the rate asked for (0: 8 Msps); `mode`: "auto", "64", "128" or
/// "exact".
pub fn rate_plan(want: f64, mode: &str) -> RatePlan {
    let want = (if want > 0.0 { want } else { 8e6 }).max(MIN_OUT);
    let floor_decim =
        |adc: f64, lo: f64| (adc / want * 1.001).floor().clamp(lo, MAX_DECIM as f64) as usize;
    let (adc, decim) = match mode {
        "exact" => {
            let mut d = ((ADC_LOW / want * (1.0 - 1e-9)).ceil() as usize).max(1);
            while want * d as f64 > ADC_MAX && d > 1 {
                d -= 1;
            }
            let d = d.min(MAX_DECIM);
            (want * d as f64, d)
        }
        "64" => (ADC_LOW, floor_decim(ADC_LOW, 1.0)),
        "128" => (ADC_HIGH, floor_decim(ADC_HIGH, 1.0)),
        _ if want <= 32e6 * 1.001 => (ADC_LOW, floor_decim(ADC_LOW, 2.0)),
        _ if want <= 64e6 * 1.001 => (ADC_HIGH, floor_decim(ADC_HIGH, 2.0)),
        _ if want <= ADC_RATED / 2.0 => (want * 2.0, 2),
        _ if want <= ADC_HIGH => (ADC_HIGH, 1),
        _ => (want, 1),
    };
    let adc_hz = adc.min(ADC_MAX).round() as u32;
    RatePlan {
        adc_hz,
        decim,
        out_hz: f64::from(adc_hz) / decim as f64,
    }
}

/// The HF IF gain (AD8340) of table position `index` in dB.
pub fn hf_if_gain_db(index: i32) -> f64 {
    let i = index.clamp(0, AD8340_STEPS - 1);
    if i > SWEET {
        20.0 * (0.409 * f64::from(i - SWEET + 3)).log10()
    } else {
        20.0 * (0.059 * f64::from(i + 1)).log10()
    }
}

fn nearest(t: &[f64], want: f64) -> usize {
    (0..t.len())
        .min_by(|&a, &b| (t[a] - want).abs().total_cmp(&(t[b] - want).abs()))
        .unwrap_or(0)
}

/// Slider (dB; below 0 the HF attenuator takes over) and the attenuator
/// setting (the least it uses) to the radio settings.
pub fn gains(slider: f64, hf_att: f64) -> Gains {
    let att = hf_att.max(if slider < 0.0 { -slider } else { 0.0 });
    let att = ((att * 2.0).round() / 2.0).clamp(0.0, 31.5);
    let s = slider.clamp(0.0, GAIN_MAX_DB);
    let target = hf_if_gain_db(0) + s;
    let if_index = (0..AD8340_STEPS)
        .min_by(|&a, &b| {
            (hf_if_gain_db(a) - target)
                .abs()
                .total_cmp(&(hf_if_gain_db(b) - target).abs())
        })
        .unwrap_or(0);
    let ad8340 = if if_index > SWEET {
        0x80 | (if_index - SWEET + 3)
    } else {
        if_index + 1
    } as u16;
    let lna = nearest(&VHF_RF_DB, s.min(VHF_RF_DB[28]));
    let vga = nearest(&VHF_IF_DB, VHF_IF_DB[0] + (s - VHF_RF_DB[28]).max(0.0));
    Gains {
        dat31: (att * 2.0).round() as u16,
        ad8340,
        if_index,
        lna: lna as u16,
        vga: vga as u16,
    }
}

impl Config {
    pub fn from_args(a: &Args, rate: f64) -> Result<Config> {
        let input = match a.str_or("input", "auto") {
            "auto" => Input::Auto,
            "hf" => Input::Hf,
            "vhf" => Input::Vhf,
            o => return Err(Error::Format(format!("input={o}: use auto, hf or vhf"))),
        };
        Ok(Config {
            plan: rate_plan(a.num_or("rate", rate)?, a.str_or("adc", "auto")),
            input,
            hf_att: a.num_or("hfatt", 0.0)?,
            gain: a.num_or("gain", 30.0)?,
            dither: a.flag_or("dither", false)?,
            rand: a.flag_or("rand", false)?,
            pga: a.flag_or("pga", false)?,
            bias: a.flag_or("bias", false)?,
            ppm: a.num_or("ppm", 0.0)?,
            center: a.num_or("freq", 7.1e6)?,
        })
    }

    pub(super) fn vhf_for(&self, f: f64) -> bool {
        match self.input {
            Input::Hf => false,
            Input::Vhf => true,
            Input::Auto => f > f64::from(self.plan.adc_hz) / 2.0,
        }
    }

    pub(super) fn gpio(&self, vhf: bool) -> u32 {
        let mut w = 0;
        if self.dither {
            w |= GPIO_DITHER;
        }
        if self.rand {
            w |= GPIO_RAND;
        }
        if self.pga {
            w |= GPIO_PGA_EN;
        }
        if self.bias {
            w |= if vhf { GPIO_BIAS_VHF } else { GPIO_BIAS_HF };
        }
        if vhf {
            w |= GPIO_VHF_EN;
        }
        w
    }
}

pub(super) fn out(
    c: &mut dyn Control,
    request: u8,
    value: u16,
    index: u16,
    data: &[u8],
    what: &str,
) -> Result<()> {
    c.vendor_out(request, value, index, data)
        .map_err(|e| Error::Device(format!("RX888 MkII: {what} ({e})")))
}
