// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Info {
    /// The format letters, as "CF".
    pub fn format(&self) -> String {
        format!("{}{}", self.spa as char, self.kind as char)
    }
    /// Bytes in one atom.
    pub fn atom_bytes(&self) -> usize {
        self.bytes_per_scalar * if self.complex { 2 } else { 1 }
    }
}

pub(super) fn get_u(p: &[u8], big: bool) -> u64 {
    let n = p.len();
    let mut v = 0u64;
    for i in 0..n {
        v |= (p[if big { n - 1 - i } else { i }] as u64) << (8 * i);
    }
    v
}

pub(super) fn put_u(p: &mut [u8], v: u64, big: bool) {
    let n = p.len();
    for i in 0..n {
        p[if big { n - 1 - i } else { i }] = (v >> (8 * i)) as u8;
    }
}

pub(super) fn get_f64(p: &[u8], big: bool) -> f64 {
    f64::from_bits(get_u(&p[..8], big))
}

pub(super) fn get_f32(p: &[u8], big: bool) -> f32 {
    f32::from_bits(get_u(&p[..4], big) as u32)
}

fn ok_double(d: f64) -> bool {
    d.is_finite() && (0.0..9.0e15).contains(&d)
}

fn trim_text(p: &[u8]) -> String {
    let e = p.iter().position(|&c| c == 0).unwrap_or(p.len());
    let s = String::from_utf8_lossy(&p[..e]);
    s.trim_end_matches([' ', '\r', '\n']).to_owned()
}

/// A number as the C++ `%.12g` gives it, for the usual values.
fn num_text(v: f64) -> String {
    if v == v.trunc() && v.abs() < 1e12 {
        format!("{}", v as i64)
    } else {
        let s = format!("{v:.12e}");
        let x: f64 = s.parse().unwrap_or(v);
        format!("{x}")
    }
}

fn kw_number(t: u8, p: &[u8], big: bool) -> Option<f64> {
    let need = match t {
        b'B' | b'O' => 1,
        b'I' => 2,
        b'L' | b'F' => 4,
        b'X' | b'D' => 8,
        _ => return None,
    };
    if p.len() < need {
        return None;
    }
    Some(match t {
        b'B' => p[0] as i8 as f64,
        b'O' => p[0] as f64,
        b'I' => get_u(&p[..2], big) as u16 as i16 as f64,
        b'L' => get_u(&p[..4], big) as u32 as i32 as f64,
        b'X' => get_u(&p[..8], big) as i64 as f64,
        b'F' => get_f32(p, big) as f64,
        _ => get_f64(p, big),
    })
}

pub(super) fn parse_keywords(e: &[u8], big: bool) -> Vec<(String, String)> {
    let n = e.len();
    let mut out = Vec::new();
    let mut o = 0usize;
    let mut guard = 0;
    while o + 8 <= n && guard < 100_000 {
        guard += 1;
        let lkey = get_u(&e[o..o + 4], big) as usize;
        let lextra = get_u(&e[o + 4..o + 6], big) as u16 as i16 as i64;
        let ltag = e[o + 6] as i8 as i64;
        let typ = e[o + 7];
        if lkey < 8 || lkey > n - o {
            break; // a damaged record: stop, keep what was read
        }
        let vlen = lkey as i64 - lextra;
        if lextra < 8 || vlen < 0 || ltag < 0 || 8 + vlen + ltag > lkey as i64 {
            o += lkey;
            continue;
        }
        let (vlen, ltag) = (vlen as usize, ltag as usize);
        let value = &e[o + 8..o + 8 + vlen];
        let tag = trim_text(&e[o + 8 + vlen..o + 8 + vlen + ltag]);
        let val = if typ == b'A' {
            trim_text(value)
        } else if let Some(d) = kw_number(typ, value, big) {
            num_text(d)
        } else {
            o += lkey;
            continue;
        };
        if !tag.is_empty() {
            out.push((tag, val));
        }
        o += lkey;
    }
    out
}

fn keyword_number(kw: &[(String, String)], names: &[&str]) -> Option<f64> {
    for nm in names {
        for (k, v) in kw {
            if k.eq_ignore_ascii_case(nm)
                && let Ok(d) = v.trim().parse::<f64>()
                && d.is_finite()
            {
                return Some(d);
            }
        }
    }
    None
}

/// True for the BLUE file extensions (.tmp .prm .blue .bluefile).
pub fn is_blue_extension(path: &str) -> bool {
    Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| {
            matches!(
                e.to_ascii_lowercase().as_str(),
                "tmp" | "prm" | "blue" | "bluefile"
            )
        })
}

/// True when the file starts with "BLUE".
pub fn has_magic(path: &Path) -> bool {
    let mut m = [0u8; 4];
    File::open(path)
        .and_then(|mut f| f.read_exact(&mut m))
        .is_ok()
        && &m == b"BLUE"
}

fn bad(s: impl Into<String>) -> Error {
    Error::Format(s.into())
}

/// Read a header (`h`, at least 512 bytes) and the extended header.
/// `file_size` 0 means not known.
pub fn parse(h: &[u8], ext: &[u8], file_size: u64) -> Result<Info> {
    if h.len() < 512 {
        return Err(bad("BLUE header is shorter than 512 bytes"));
    }
    if &h[..4] != b"BLUE" {
        return Err(bad("not an X-Midas BLUE file (no BLUE tag)"));
    }
    let rep = |p: &[u8]| match p {
        b"EEEI" => Some(false),
        b"IEEE" => Some(true),
        _ => None,
    };
    let head_big = rep(&h[4..8])
        .ok_or_else(|| bad("BLUE header byte order (head_rep) is neither EEEI nor IEEE"))?;
    let data_big = rep(&h[8..12])
        .ok_or_else(|| bad("BLUE data byte order (data_rep) is neither EEEI nor IEEE"))?;
    let hb = head_big;
    if get_u(&h[12..16], hb) as u32 != 0 {
        return Err(bad("BLUE file with a detached header is not supported"));
    }
    let ext_size = get_u(&h[28..32], hb) as usize;
    let d_start = get_f64(&h[32..], hb);
    let d_size = get_f64(&h[40..], hb);
    let file_type = get_u(&h[48..52], hb) as u32 as i32;
    if file_type != 1000 && file_type != 2000 {
        return Err(bad(format!(
            "BLUE file type {file_type} is not supported (1000 and 2000 are)"
        )));
    }
    let spa = h[52].to_ascii_uppercase();
    let kind = h[53].to_ascii_uppercase();
    if spa != b'S' && spa != b'C' {
        return Err(bad(format!(
            "BLUE data format {}{} is not scalar or complex samples",
            h[52] as char, h[53] as char
        )));
    }
    let bytes_per_scalar = match kind {
        b'B' | b'O' => 1,
        b'I' => 2,
        b'L' | b'F' => 4,
        b'X' | b'D' => 8,
        _ => {
            return Err(bad(format!(
                "BLUE sample type '{}' is not supported (B, O, I, L, X, F, D are)",
                h[53] as char
            )));
        }
    };
    if !ok_double(d_start) || d_start < 512.0 {
        return Err(bad("BLUE data_start is not valid"));
    }
    let data_start = d_start as u64;
    if file_size != 0 && data_start > file_size {
        return Err(bad("BLUE data_start is past the end of the file"));
    }
    let avail = file_size.saturating_sub(data_start);
    let mut size_from_file = false;
    let mut bytes = if ok_double(d_size) && d_size > 0.0 {
        d_size as u64
    } else {
        size_from_file = true;
        avail
    };
    let mut truncated = false;
    if file_size != 0 && bytes > avail {
        bytes = avail;
        truncated = !size_from_file;
    }
    let complex = spa == b'C';
    let ab = bytes_per_scalar * if complex { 2 } else { 1 };
    let samples = bytes / ab as u64;
    let xdelta = get_f64(&h[264..], hb);
    let xunits = get_u(&h[272..276], hb) as u32 as i32;
    let keywords = if ext_size > 0 && !ext.is_empty() {
        parse_keywords(&ext[..ext.len().min(ext_size)], hb)
    } else {
        Vec::new()
    };
    // the rate: 1/xdelta when the axis is time (1) or not given (0); a
    // frequency axis (3) is a spectrum, not a rate
    let mut sample_rate = 0.0;
    if xdelta.is_finite() && xdelta > 0.0 && (xunits == 1 || xunits == 0) {
        sample_rate = 1.0 / xdelta;
    }
    if sample_rate <= 0.0
        && let Some(v) = keyword_number(
            &keywords,
            &["SAMPLE_RATE", "SAMPLERATE", "SAMPLE_RATE_HZ", "SRATE", "FS"],
        )
        && v > 0.0
    {
        sample_rate = v;
    }
    let center_hz = keyword_number(
        &keywords,
        &[
            "RF_FREQ",
            "RF_FREQUENCY",
            "RFFREQ",
            "CENTER_FREQ",
            "CENTER_FREQUENCY",
            "CENTERFREQ",
            "CENTRE_FREQ",
            "COL_FREQ",
            "COLLECT_FREQ",
            "CHAN_FREQ",
            "FREQ",
        ],
    )
    .filter(|v| *v > 0.0)
    .unwrap_or(0.0);
    let description = keywords
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case("DESCRIPTION") || k.eq_ignore_ascii_case("COMMENT"))
        .map(|(_, v)| v.clone())
        .unwrap_or_default();
    Ok(Info {
        head_big,
        data_big,
        file_type,
        spa,
        kind,
        complex,
        bytes_per_scalar,
        data_start,
        data_bytes: samples * ab as u64,
        samples,
        truncated,
        size_from_file,
        xstart: get_f64(&h[256..], hb),
        xdelta,
        xunits,
        subsize: if file_type == 2000 {
            get_u(&h[276..280], hb) as u32 as i32
        } else {
            0
        },
        timecode: get_f64(&h[56..], hb),
        sample_rate,
        center_hz,
        description,
        keywords,
    })
}

/// Read the header of a file.
pub fn probe(path: &Path) -> Result<Info> {
    let mut f = File::open(path)?;
    let size = f.metadata()?.len();
    let mut h = [0u8; 512];
    f.read_exact(&mut h).map_err(|_| {
        bad(format!(
            "file is too short to be a BLUE file: {}",
            path.display()
        ))
    })?;
    // the extended header is optional: read it only when it is inside the
    // file and of a sane size
    let hb = &h[4..8] == b"IEEE";
    let es = get_u(&h[24..28], hb) * 512;
    let en = get_u(&h[28..32], hb);
    let mut ext = Vec::new();
    if es != 0 && en != 0 && en <= 4 << 20 && es + en <= size {
        ext.resize(en as usize, 0);
        if f.seek(SeekFrom::Start(es)).is_err() || f.read_exact(&mut ext).is_err() {
            ext.clear();
        }
    }
    parse(&h, &ext, size)
}
