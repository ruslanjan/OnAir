// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// This file is included in `runtime::interp` and in `runtime::jit` (see runtime.rs): the
// same text is compiled one time for each WebAssembly runtime, with `vm` as that runtime.
//
// The functions that a plugin can import from the module `rusty_air_sdr`
// (plugins made for OnAir SDR import the same functions from `onair`)
// (`docs/PLUGINS.md`, "Functions of the host"). Each pointer and length
// from the plugin is checked against the memory of the plugin; a bad one
// stops the instance (the call returns an error, which is a trap).
//
// Interface version 1 can get more functions later. A function is never
// removed and its types never change in the same version.

use crate::output::{MAX_CELL, MAX_KEY, clean};
use vm::{Caller, Error, Linker};

const MAX_TEXT: usize = 4096;
const MAX_CODED: usize = 4096;
const MAX_DECODERS: usize = 8;

type Ctx<'a> = Caller<'a, State>;

/// `len` bytes at `ptr` of the plugin's memory (at most `max` of them are copied).
fn bytes(c: &mut Ctx<'_>, ptr: i32, len: i32, max: usize) -> Result<Vec<u8>, Error> {
    let bad = || host_err("a pointer from the plugin is outside its memory");
    let mem = c
        .get_export("memory")
        .and_then(|e| e.into_memory())
        .ok_or_else(bad)?;
    let (ptr, len) = (ptr as u32 as usize, len as u32 as usize);
    let data = mem.data(&*c);
    let all = data
        .get(ptr..ptr.checked_add(len).ok_or_else(bad)?)
        .ok_or_else(bad)?;
    Ok(all[..len.min(max)].to_vec())
}

fn text(c: &mut Ctx<'_>, ptr: i32, len: i32, max: usize) -> Result<String, Error> {
    Ok(String::from_utf8_lossy(&bytes(c, ptr, len, max)?).into_owned())
}

/// Adds all host functions to the linker, under the module `rusty_air_sdr` and
/// under the module `onair` of plugins made for OnAir SDR.
pub fn define(l: &mut Linker<State>) -> Result<(), Error> {
    define_module(l, crate::runtime::HOST_MODULE)?;
    define_module(l, crate::runtime::LEGACY_HOST_MODULE)
}

fn define_module(l: &mut Linker<State>, m: &str) -> Result<(), Error> {
    l.func_wrap(
        m,
        "log",
        |mut c: Ctx<'_>, level: i32, p: i32, n: i32| -> Result<(), Error> {
            let line = clean(&text(&mut c, p, n, MAX_CELL)?, MAX_CELL);
            let h = &mut c.data_mut().host;
            if h.out.log_ok() {
                let level = match level {
                    0 => log::Level::Error,
                    1 => log::Level::Warn,
                    2 => log::Level::Info,
                    _ => log::Level::Debug,
                };
                log::log!(level, "plugin {}: {line}", h.name);
            }
            Ok(())
        },
    )?;
    l.func_wrap(
        m,
        "status",
        |mut c: Ctx<'_>, p: i32, n: i32, locked: i32, snr_db: f32| -> Result<(), Error> {
            let t = clean(&text(&mut c, p, n, 200)?, 200);
            let o = &mut c.data_mut().host.out;
            o.status = t;
            o.locked = locked != 0;
            o.snr_db = snr_db.is_finite().then_some(snr_db);
            Ok(())
        },
    )?;
    l.func_wrap(
        m,
        "decode_begin",
        |mut c: Ctx<'_>, p: i32, n: i32| -> Result<(), Error> {
            let t = text(&mut c, p, n, MAX_CELL)?;
            let h = &mut c.data_mut().host;
            h.out.decode_begin(h.mode, &t);
            Ok(())
        },
    )?;
    l.func_wrap(
        m,
        "decode_field",
        |mut c: Ctx<'_>, kp: i32, kn: i32, vp: i32, vn: i32| -> Result<(), Error> {
            let (k, v) = (
                text(&mut c, kp, kn, MAX_KEY)?,
                text(&mut c, vp, vn, MAX_CELL)?,
            );
            c.data_mut().host.out.decode_field(&k, &v);
            Ok(())
        },
    )?;
    l.func_wrap(
        m,
        "decode_position",
        |mut c: Ctx<'_>, lat: f64, lon: f64| {
            c.data_mut().host.out.decode_position(lat, lon);
        },
    )?;
    l.func_wrap(m, "decode_end", |mut c: Ctx<'_>| {
        c.data_mut().host.out.decode_end();
    })?;
    l.func_wrap(
        m,
        "text",
        |mut c: Ctx<'_>, cp: i32, cn: i32, p: i32, n: i32| -> Result<(), Error> {
            let (ch, t) = (
                text(&mut c, cp, cn, MAX_KEY)?,
                text(&mut c, p, n, MAX_TEXT)?,
            );
            c.data_mut().host.out.text(&ch, &t);
            Ok(())
        },
    )?;
    l.func_wrap(
        m,
        "audio",
        |mut c: Ctx<'_>, p: i32, n: i32, rate: i32| -> Result<(), Error> {
            let n = (n.max(0) as usize).min(1 << 20);
            let raw = bytes(&mut c, p, (n * 4) as i32, n * 4)?;
            let samples = raw
                .chunks_exact(4)
                .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]));
            c.data_mut().host.out.audio(samples, rate.max(0) as u32);
            Ok(())
        },
    )?;
    l.func_wrap(
        m,
        "table_define",
        |mut c: Ctx<'_>,
         kp: i32,
         kn: i32,
         tp: i32,
         tn: i32,
         cp: i32,
         cn: i32|
         -> Result<(), Error> {
            let (k, t, cols) = (
                text(&mut c, kp, kn, MAX_KEY)?,
                text(&mut c, tp, tn, 128)?,
                text(&mut c, cp, cn, MAX_TEXT)?,
            );
            c.data_mut().host.out.table_define(&k, &t, &cols);
            Ok(())
        },
    )?;
    l.func_wrap(
        m,
        "table_row",
        |mut c: Ctx<'_>, kp: i32, kn: i32, p: i32, n: i32| -> Result<(), Error> {
            let (k, cells) = (
                text(&mut c, kp, kn, MAX_KEY)?,
                text(&mut c, p, n, 16 << 10)?,
            );
            c.data_mut().host.out.table_row(&k, &cells);
            Ok(())
        },
    )?;
    l.func_wrap(
        m,
        "table_clear",
        |mut c: Ctx<'_>, kp: i32, kn: i32| -> Result<(), Error> {
            let k = text(&mut c, kp, kn, MAX_KEY)?;
            c.data_mut().host.out.table_clear(&k);
            Ok(())
        },
    )?;
    l.func_wrap(
        m,
        "image",
        |mut c: Ctx<'_>,
         kp: i32,
         kn: i32,
         tp: i32,
         tn: i32,
         w: i32,
         h: i32,
         px: i32,
         partial: i32|
         -> Result<(), Error> {
            let Some(size) = c.data().host.out.image_ok(w, h) else {
                c.data_mut().host.out.dropped += 1;
                return Ok(());
            };
            let (k, t) = (text(&mut c, kp, kn, MAX_KEY)?, text(&mut c, tp, tn, 128)?);
            let rgba = bytes(&mut c, px, size as i32, size)?;
            c.data_mut()
                .host
                .out
                .image(&k, &t, w as u32, h as u32, rgba, partial != 0);
            Ok(())
        },
    )?;
    codecs(l, m)
}

/// The speech codecs of the program, for a mode of a plugin that has coded voice frames.
fn codecs(l: &mut Linker<State>, m: &str) -> Result<(), Error> {
    l.func_wrap(
        m,
        "codec_open",
        |mut c: Ctx<'_>, p: i32, n: i32| -> Result<i32, Error> {
            let id = text(&mut c, p, n, 24)?;
            let h = &mut c.data_mut().host;
            let free = h.decoders.iter().position(Option::is_none);
            if free.is_none() && h.decoders.len() >= MAX_DECODERS {
                return Ok(0);
            }
            let Some(d) = rusty_air_sdr_core::codec::decoder(&id) else {
                return Ok(0);
            };
            let slot = free.unwrap_or_else(|| {
                h.decoders.push(None);
                h.decoders.len() - 1
            });
            h.decoders[slot] = Some(d);
            Ok(slot as i32 + 1)
        },
    )?;
    l.func_wrap(
        m,
        "codec_sample_rate",
        |c: Ctx<'_>, handle: i32| -> i32 {
            let d = c
                .data()
                .host
                .decoders
                .get((handle as usize).wrapping_sub(1));
            d.and_then(Option::as_ref)
                .map_or(0, |d| d.sample_rate() as i32)
        },
    )?;
    l.func_wrap(
        m,
        "codec_decode",
        |mut c: Ctx<'_>, handle: i32, p: i32, n: i32, out: i32, max: i32| -> Result<i32, Error> {
            let coded = bytes(&mut c, p, n, MAX_CODED)?;
            let slot = (handle as usize).wrapping_sub(1);
            let Some(Some(d)) = c.data_mut().host.decoders.get_mut(slot) else {
                return Ok(0);
            };
            let pcm = d.decode(&coded);
            let n = pcm
                .len()
                .min(max.max(0) as usize)
                .min(crate::runtime::MAX_PCM);
            let raw: Vec<u8> = pcm[..n].iter().flat_map(|s| s.to_le_bytes()).collect();
            let mem = c
                .get_export("memory")
                .and_then(|e| e.into_memory())
                .ok_or_else(|| host_err("the plugin has no memory"))?;
            mem.write(&mut c, out as u32 as usize, &raw)
                .map_err(|_| host_err("the PCM buffer of the plugin is outside its memory"))?;
            Ok(n as i32)
        },
    )?;
    l.func_wrap(m, "codec_close", |mut c: Ctx<'_>, handle: i32| {
        if let Some(d) = c
            .data_mut()
            .host
            .decoders
            .get_mut((handle as usize).wrapping_sub(1))
        {
            *d = None;
        }
    })?;
    Ok(())
}
