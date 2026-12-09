// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Reader {
    pub fn open(path: &Path) -> Result<Reader> {
        let info = probe(path)?;
        let f = File::open(path)?;
        let mut r = Reader {
            left: info.samples,
            info,
            f,
            raw: Vec::new(),
        };
        r.rewind()?;
        Ok(r)
    }

    pub fn info(&self) -> &Info {
        &self.info
    }

    /// Go back to the first sample.
    pub fn rewind(&mut self) -> Result<()> {
        self.f.seek(SeekFrom::Start(self.info.data_start))?;
        self.left = self.info.samples;
        Ok(())
    }

    /// Read up to `dst.len()` atoms; 0 at the end. A real file gives
    /// samples with a zero imaginary part.
    pub fn read(&mut self, dst: &mut [Complex32]) -> Result<usize> {
        let want = (dst.len() as u64).min(self.left) as usize;
        if want == 0 {
            return Ok(0);
        }
        let ab = self.info.atom_bytes();
        self.raw.resize(want * ab, 0);
        let mut got_bytes = 0;
        while got_bytes < self.raw.len() {
            match self.f.read(&mut self.raw[got_bytes..])? {
                0 => break,
                n => got_bytes += n,
            }
        }
        let got = got_bytes / ab;
        self.left = if got < want {
            0
        } else {
            self.left - got as u64
        };
        let (bs, big, kind) = (
            self.info.bytes_per_scalar,
            self.info.data_big,
            self.info.kind,
        );
        let scalar = |p: &[u8]| -> f32 {
            match kind {
                b'B' => p[0] as i8 as f32 / 128.0,
                b'O' => (p[0] as i32 - 128) as f32 / 128.0,
                b'I' => get_u(&p[..2], big) as u16 as i16 as f32 / 32768.0,
                b'L' => (get_u(&p[..4], big) as u32 as i32 as f64 / 2_147_483_648.0) as f32,
                b'X' => (get_u(&p[..8], big) as i64 as f64 / 9_223_372_036_854_775_808.0) as f32,
                b'F' => get_f32(p, big),
                _ => get_f64(p, big) as f32,
            }
        };
        for (i, d) in dst[..got].iter_mut().enumerate() {
            let p = &self.raw[i * ab..];
            *d = if self.info.complex {
                Complex32::new(scalar(p), scalar(&p[bs..]))
            } else {
                Complex32::new(scalar(p), 0.0)
            };
        }
        Ok(got)
    }
}

impl Default for WriteSpec {
    fn default() -> Self {
        WriteSpec {
            complex: true,
            kind: b'F',
            big_endian: false,
            sample_rate: 0.0,
            center_hz: 0.0,
            description: String::new(),
            timecode: 0.0,
        }
    }
}

fn kind_bytes(k: u8) -> usize {
    match k {
        b'B' => 1,
        b'I' => 2,
        b'L' | b'F' => 4,
        _ => 8,
    }
}

impl Writer {
    pub fn create(path: &Path, s: WriteSpec) -> Result<Writer> {
        if !b"BILFD".contains(&s.kind) {
            return Err(Error::Unsupported("BLUE writer: sample type".into()));
        }
        if s.sample_rate.is_nan() || s.sample_rate <= 0.0 {
            return Err(Error::Unsupported(
                "BLUE writer: the sample rate is not known".into(),
            ));
        }
        if let Some(p) = path.parent()
            && !p.as_os_str().is_empty()
        {
            std::fs::create_dir_all(p)?;
        }
        let mut f = BufWriter::new(File::create(path)?);
        let big = s.big_endian;
        let mut h = [0u8; 512];
        h[..4].copy_from_slice(b"BLUE");
        let rep = if big { b"IEEE" } else { b"EEEI" };
        h[4..8].copy_from_slice(rep);
        h[8..12].copy_from_slice(rep);
        put_u(&mut h[32..40], 512f64.to_bits(), big);
        put_u(&mut h[48..52], 1000, big);
        h[52] = if s.complex { b'C' } else { b'S' };
        h[53] = s.kind;
        put_u(&mut h[56..64], s.timecode.to_bits(), big);
        put_u(&mut h[256..264], 0f64.to_bits(), big);
        put_u(&mut h[264..272], (1.0 / s.sample_rate).to_bits(), big);
        put_u(&mut h[272..276], 1, big); // xunits 1 = time in seconds
        f.write_all(&h)?;
        Ok(Writer {
            f: Some(f),
            s,
            samples: 0,
            buf: Vec::new(),
        })
    }

    /// Samples written.
    pub fn samples(&self) -> u64 {
        self.samples
    }

    /// Write samples. A real file takes the real part.
    pub fn write(&mut self, x: &[Complex32]) -> Result<()> {
        let Some(f) = self.f.as_mut() else {
            return Err(Error::Device("BLUE writer is closed".into()));
        };
        let (big, kind) = (self.s.big_endian, self.s.kind);
        let bs = kind_bytes(kind);
        self.buf.clear();
        let mut put = |v: f32| {
            let mut b = [0u8; 8];
            match kind {
                b'B' => b[0] = (v * 127.0).round().clamp(-127.0, 127.0) as i8 as u8,
                b'I' => put_u(
                    &mut b[..2],
                    (v * 32767.0).round().clamp(-32767.0, 32767.0) as i16 as u16 as u64,
                    big,
                ),
                b'L' => put_u(
                    &mut b[..4],
                    (v as f64 * 2_147_483_647.0)
                        .round()
                        .clamp(-2_147_483_647.0, 2_147_483_647.0) as i32 as u32
                        as u64,
                    big,
                ),
                b'F' => put_u(&mut b[..4], v.to_bits() as u64, big),
                _ => put_u(&mut b[..8], (v as f64).to_bits(), big),
            }
            self.buf.extend_from_slice(&b[..bs]);
        };
        for c in x {
            put(c.re);
            if self.s.complex {
                put(c.im);
            }
        }
        f.write_all(&self.buf)?;
        self.samples += x.len() as u64;
        Ok(())
    }

    /// Write the size and the extended header, and close the file.
    pub fn close(&mut self) -> Result<()> {
        let Some(bw) = self.f.take() else {
            return Ok(());
        };
        let mut f = bw.into_inner().map_err(|e| Error::Io(e.into_error()))?;
        let big = self.s.big_endian;
        let atom = kind_bytes(self.s.kind) as u64 * if self.s.complex { 2 } else { 1 };
        let data_bytes = self.samples * atom;
        // keywords; each record is padded to a multiple of 8 bytes
        let mut ext = Vec::new();
        let mut add_kw = |tag: &str, typ: u8, val: &[u8]| {
            let total = (8 + val.len() + tag.len() + 7) & !7;
            let o = ext.len();
            ext.resize(o + total, 0);
            put_u(&mut ext[o..o + 4], total as u64, big);
            put_u(&mut ext[o + 4..o + 6], (total - val.len()) as u64, big);
            ext[o + 6] = tag.len() as u8;
            ext[o + 7] = typ;
            ext[o + 8..o + 8 + val.len()].copy_from_slice(val);
            ext[o + 8 + val.len()..o + 8 + val.len() + tag.len()].copy_from_slice(tag.as_bytes());
        };
        let d8 = |v: f64| {
            let mut b = [0u8; 8];
            put_u(&mut b, v.to_bits(), big);
            b
        };
        if self.s.center_hz > 0.0 {
            add_kw("RF_FREQ", b'D', &d8(self.s.center_hz));
        }
        add_kw("SAMPLE_RATE", b'D', &d8(self.s.sample_rate));
        if !self.s.description.is_empty() {
            let d: String = self.s.description.chars().take(200).collect();
            add_kw("DESCRIPTION", b'A', d.as_bytes());
        }
        // the data is padded to a 512-byte block, then the extended header
        let padded = (512 + data_bytes).div_ceil(512) * 512;
        f.seek(SeekFrom::Start(512 + data_bytes))?;
        f.write_all(&vec![0u8; (padded - 512 - data_bytes) as usize])?;
        f.write_all(&ext)?;
        let mut u = [0u8; 4];
        put_u(&mut u, padded / 512, big);
        f.seek(SeekFrom::Start(24))?;
        f.write_all(&u)?;
        put_u(&mut u, ext.len() as u64, big);
        f.write_all(&u)?;
        f.seek(SeekFrom::Start(40))?;
        f.write_all(&d8(data_bytes as f64))?;
        f.sync_all().ok();
        Ok(())
    }
}

impl Drop for Writer {
    fn drop(&mut self) {
        if let Err(e) = self.close() {
            log::warn!("BLUE file: {e}");
        }
    }
}

fn path_arg(a: &Args) -> Result<PathBuf> {
    a.get("path")
        .filter(|p| !p.is_empty())
        .map(PathBuf::from)
        .ok_or_else(|| Error::Format("bluefile: give path=<file>".into()))
}

impl BlueFileSource {
    pub fn open(a: &Args, _rate: f64) -> Result<BlueFileSource> {
        let path = path_arg(a)?;
        let r = Reader::open(&path)?;
        if r.info().sample_rate <= 0.0 {
            return Err(Error::Format(
                "BLUE file has no sample rate (xdelta or SAMPLE_RATE)".into(),
            ));
        }
        let center = match a.num("freq")? {
            Some(f) => f,
            None => r.info().center_hz,
        };
        Ok(BlueFileSource {
            looped: a.flag_or("loop", false)?,
            r,
            path,
            center,
        })
    }

    pub fn info(&self) -> &Info {
        self.r.info()
    }
}

impl Source for BlueFileSource {
    fn sample_rate(&self) -> f64 {
        self.r.info().sample_rate
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, _f: Hz) -> Result<Hz> {
        Ok(self.center) // a file cannot retune
    }
    fn set_gain(&mut self, _db: Option<f32>) -> Result<()> {
        Ok(())
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        let n = self.r.read(out)?;
        if n > 0 || out.is_empty() {
            return Ok(n);
        }
        if self.looped && self.r.info().samples > 0 {
            self.r.rewind()?;
            return self.r.read(out);
        }
        Err(Error::EndOfStream)
    }
    fn is_realtime(&self) -> bool {
        false
    }
    fn describe(&self) -> String {
        format!(
            "BLUE file {} ({}, {:.0} S/s)",
            self.path.display(),
            self.r.info().format(),
            self.r.info().sample_rate
        )
    }
}

impl BlueFileSink {
    pub fn open(a: &Args, rate: f64) -> Result<BlueFileSink> {
        let path = path_arg(a)?;
        let kind = a.get("kind").unwrap_or("F").to_ascii_uppercase();
        let kind = match kind.as_bytes() {
            [k] if b"BILFD".contains(k) => *k,
            _ => {
                return Err(Error::Format(format!(
                    "bluefile: kind={kind} (B, I, L, F, D)"
                )));
            }
        };
        let center = a.num_or("freq", 0.0)?;
        let w = Writer::create(
            &path,
            WriteSpec {
                kind,
                big_endian: a.flag_or("big", false)?,
                sample_rate: rate,
                center_hz: center,
                description: a.get("description").unwrap_or("").to_owned(),
                ..WriteSpec::default()
            },
        )?;
        Ok(BlueFileSink {
            w,
            path,
            center,
            rate,
        })
    }
}

impl Sink for BlueFileSink {
    fn sample_rate(&self) -> f64 {
        self.rate
    }
    fn center_frequency(&self) -> Hz {
        self.center
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        // the keyword is written at the end; the last value is kept
        self.center = f;
        self.w.s.center_hz = f;
        Ok(f)
    }
    fn set_gain(&mut self, _db: f32) -> Result<()> {
        Ok(())
    }
    fn write(&mut self, iq: &[Complex32]) -> Result<usize> {
        self.w.write(iq)?;
        Ok(iq.len())
    }
    fn finish(&mut self) -> Result<()> {
        self.w.close()
    }
    fn describe(&self) -> String {
        format!("BLUE file {}", self.path.display())
    }
}
