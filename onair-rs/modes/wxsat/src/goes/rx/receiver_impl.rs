// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GOES-R HRIT receiver (port of core/src/goes/goes_rx.cpp; GOES-16 / 18 / 19 on 1694.1 MHz, BPSK
// 927 ksym/s). BPSK demodulator (FFT carrier search on the squared signal, root raised cosine 0.5,
// Gardner, Costas); the frame start is found from the coded sync word in the soft symbols over three
// frames, which also gives the pairing of the code symbols, whether G2 is inverted and whether the
// frame bits are NRZ-M coded (GOES-19); then Viterbi, sync word, randomiser, Reed-Solomon (dual or
// conventional basis, found out), and the transport layer and the files (proto.rs).

use super::*;

pub(super) fn grey_image(p: &Product) -> ImageOut {
    let step = p.w.max(p.h).div_ceil(MAX_SIDE).max(1);
    let (w, h) = (p.w.div_ceil(step), p.h.div_ceil(step));
    let mut rgba = Vec::with_capacity(w * h * 4);
    for y in 0..h {
        for x in 0..w {
            let v = p.pix[(y * step) * p.w + x * step];
            rgba.extend_from_slice(&[v, v, v, 255]);
        }
    }
    let scale = if step > 1 {
        format!(" (1:{step})")
    } else {
        String::new()
    };
    ImageOut {
        key: format!("goes_{}", p.id),
        title: format!("{}: {}{scale}", p.kind.name(), p.name),
        width: w as u32,
        height: h as u32,
        rgba,
        partial: !p.complete,
    }
}

/// A relayed JPEG picture as an image; None when it does not decode.
pub(super) fn jpeg_image(data: &[u8], key: &str, title: &str) -> Option<ImageOut> {
    let r = std::panic::catch_unwind(|| {
        let mut d = jpeg_decoder::Decoder::new(data);
        d.set_max_decoding_buffer_size(64 << 20);
        let px = d.decode().ok()?;
        let info = d.info()?;
        Some((px, info))
    });
    let (px, info) = r.ok()??;
    let (w, h) = (info.width as usize, info.height as usize);
    if w == 0 || h == 0 || w * h > 4096 * 4096 {
        return None;
    }
    let mut rgba = Vec::with_capacity(w * h * 4);
    for i in 0..w * h {
        let p = match info.pixel_format {
            jpeg_decoder::PixelFormat::L8 => [px.get(i).copied()?; 3],
            jpeg_decoder::PixelFormat::L16 => [px.get(2 * i).copied()?; 3],
            jpeg_decoder::PixelFormat::RGB24 => [
                px.get(3 * i).copied()?,
                px.get(3 * i + 1).copied()?,
                px.get(3 * i + 2).copied()?,
            ],
            jpeg_decoder::PixelFormat::CMYK32 => {
                let c = px.get(4 * i..4 * i + 4)?;
                let k = 255 - c[3] as u32;
                [
                    ((255 - c[0] as u32) * k / 255) as u8,
                    ((255 - c[1] as u32) * k / 255) as u8,
                    ((255 - c[2] as u32) * k / 255) as u8,
                ]
            }
        };
        rgba.extend_from_slice(&[p[0], p[1], p[2], 255]);
    }
    Some(ImageOut {
        key: key.into(),
        title: title.into(),
        width: w as u32,
        height: h as u32,
        rgba,
        partial: false,
    })
}

impl Receiver for GoesReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut syms = std::mem::take(&mut self.syms);
        for chunk in iq.chunks(8192) {
            syms.clear();
            self.dem.feed(chunk, &mut |i, q| syms.push((i, q)));
            for &(i, _) in &syms {
                self.code_sym(-i);
            }
            self.n_in += chunk.len() as u64;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + (PUB_SEC * self.rate) as u64;
                self.supervise();
                self.publish(out, false);
            }
        }
        self.syms = syms;
    }
    fn status(&self) -> RxStatus {
        let locked = self.ok > 0 && self.n_in - self.last_good < (2.0 * self.rate) as u64;
        let state = if locked {
            "decoding"
        } else if self.fstate != 0 {
            "frame sync"
        } else if self.dem.acquired {
            "carrier, searching for frames"
        } else {
            "searching"
        };
        let mut text = format!(
            "{state}: {} frames ({} bad), RS corrected {}, {} files ({} with errors), {} packets ({} CRC errors), carrier {:+.0} Hz",
            self.ok,
            self.bad,
            self.corrected,
            self.asmb.files_done,
            self.asmb.file_errors,
            self.asmb.packets,
            self.asmb.crc_errors,
            self.dem.current_cfo()
        );
        if self.sym_sync {
            text.push_str(&format!(
                "; G2 {}, {}, RS {} basis",
                if self.g2inv { "inverted" } else { "plain" },
                if self.nrzm { "NRZ-M" } else { "NRZ-L" },
                if self.rs_dual { "dual" } else { "conventional" }
            ));
        }
        if let Some(s) = self.asmb.scid {
            text.push_str(&format!(", spacecraft {s:#x}"));
        }
        let products = self.asmb.products().count();
        text.push_str(&format!(", {products} products"));
        RxStatus {
            locked,
            level_db: 10.0
                * self
                    .dem
                    .agc
                    .max(1e-10)
                    .recip()
                    .powi(2)
                    .log10()
                    .clamp(-200.0, 100.0),
            snr_db: Some(self.dem.snr_db()),
            text,
            decodes: self.ok,
        }
    }
    fn reset(&mut self) {
        // the products stay through a reset (as in the C++): only "clear" empties them
        let asmb = std::mem::take(&mut self.asmb);
        let reported = std::mem::take(&mut self.reported);
        *self = GoesReceiver::new(self.rate);
        self.asmb = asmb;
        self.asmb.reset();
        self.reported = reported;
    }
    fn params(&self) -> Vec<Param> {
        vec![Param::bool("clear", "Clear products", false)]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "clear" => {
                if parse_bool(value)? {
                    self.asmb.clear();
                    self.reported.clear();
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
