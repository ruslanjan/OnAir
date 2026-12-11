// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Helpers of the plugin protocol (see README.md): base64, packing samples as little-endian f32,
//! and bounded text. Plugins written in Rust may use them; the protocol needs nothing but JSON
//! and base64.

/// The protocol version this host speaks.
pub const PROTOCOL: u64 = 1;

const B64: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

/// Standard base64 with padding.
pub fn b64_encode(data: &[u8]) -> String {
    let mut s = String::with_capacity(data.len().div_ceil(3) * 4);
    for c in data.chunks(3) {
        let b = [c[0], *c.get(1).unwrap_or(&0), *c.get(2).unwrap_or(&0)];
        let v = (u32::from(b[0]) << 16) | (u32::from(b[1]) << 8) | u32::from(b[2]);
        s.push(B64[(v >> 18) as usize & 63] as char);
        s.push(B64[(v >> 12) as usize & 63] as char);
        s.push(if c.len() > 1 {
            B64[(v >> 6) as usize & 63] as char
        } else {
            '='
        });
        s.push(if c.len() > 2 {
            B64[v as usize & 63] as char
        } else {
            '='
        });
    }
    s
}

/// Standard base64 (padding optional, whitespace ignored); None on any other character.
pub fn b64_decode(s: &str) -> Option<Vec<u8>> {
    let mut out = Vec::with_capacity(s.len() / 4 * 3);
    let mut acc = 0u32;
    let mut n = 0;
    for ch in s.bytes() {
        let v = match ch {
            b'A'..=b'Z' => ch - b'A',
            b'a'..=b'z' => ch - b'a' + 26,
            b'0'..=b'9' => ch - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            b'=' | b' ' | b'\n' | b'\r' | b'\t' => continue,
            _ => return None,
        };
        acc = (acc << 6) | u32::from(v);
        n += 1;
        if n == 4 {
            out.extend_from_slice(&[(acc >> 16) as u8, (acc >> 8) as u8, acc as u8]);
            acc = 0;
            n = 0;
        }
    }
    match n {
        0 => {}
        2 => out.push((acc >> 4) as u8),
        3 => out.extend_from_slice(&[(acc >> 10) as u8, (acc >> 2) as u8]),
        _ => return None,
    }
    Some(out)
}

/// Floats as little-endian bytes, base64.
pub fn pack_f32(x: &[f32]) -> String {
    let mut b = Vec::with_capacity(x.len() * 4);
    for v in x {
        b.extend_from_slice(&v.to_le_bytes());
    }
    b64_encode(&b)
}

/// The reverse of [`pack_f32`]; None when the text is not base64 of whole floats.
pub fn unpack_f32(s: &str) -> Option<Vec<f32>> {
    let b = b64_decode(s)?;
    if b.len() % 4 != 0 {
        return None;
    }
    Some(
        b.chunks_exact(4)
            .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect(),
    )
}

/// At most `max` bytes (on a character boundary), control characters as spaces.
pub fn clean(s: &str, max: usize) -> String {
    let mut end = s.len().min(max);
    while !s.is_char_boundary(end) {
        end -= 1;
    }
    s[..end]
        .chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect()
}

/// Splits a command line into the program and its arguments, without a shell. White space
/// separates the parts. A part between double quotes or between single quotes keeps its
/// spaces, and the quotes are removed: `"C:\Program Files\x.exe" --name 'a b'`. A
/// backslash is a usual character (Windows paths). A quote that is not closed is an error.
pub fn split_command(command: &str) -> Result<Vec<String>, String> {
    let mut parts = Vec::new();
    let mut part = String::new();
    // true when the current part exists, also when it is empty ("")
    let mut started = false;
    let mut quote: Option<char> = None;
    for c in command.chars() {
        match quote {
            Some(q) if c == q => quote = None,
            Some(_) => part.push(c),
            None if c == '"' || c == '\'' => {
                quote = Some(c);
                started = true;
            }
            None if c.is_whitespace() => {
                if started {
                    parts.push(std::mem::take(&mut part));
                    started = false;
                }
            }
            None => {
                part.push(c);
                started = true;
            }
        }
    }
    if let Some(q) = quote {
        return Err(format!("the plugin command has a {q} that is not closed"));
    }
    if started {
        parts.push(part);
    }
    Ok(parts)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_with_spaces_in_a_path() {
        let split = |s: &str| split_command(s).unwrap();
        assert_eq!(split("python3 plugin.py --fast"), ["python3", "plugin.py", "--fast"]);
        assert_eq!(split("  a \t b\n"), ["a", "b"]);
        assert_eq!(
            split(r#""C:\Program Files\RustyAirSDR\plugin.exe" --name "two words" x"#),
            [r"C:\Program Files\RustyAirSDR\plugin.exe", "--name", "two words", "x"]
        );
        assert_eq!(split("'/opt/my plugins/run' --say=\"it's\" ''"), ["/opt/my plugins/run", "--say=it's", ""]);
        assert_eq!(split(r#"pre"fix and"post"#), ["prefix andpost"]);
        assert!(split("").is_empty() && split("   ").is_empty());
        assert!(split_command("\"C:\\Program Files\\x").unwrap_err().contains("not closed"));
    }

    #[test]
    fn base64_round_trip() {
        assert_eq!(b64_encode(b"Man"), "TWFu");
        assert_eq!(b64_encode(b"Ma"), "TWE=");
        assert_eq!(b64_encode(b"M"), "TQ==");
        for n in 0..40u8 {
            let d: Vec<u8> = (0..n).map(|i| i.wrapping_mul(37)).collect();
            assert_eq!(b64_decode(&b64_encode(&d)).unwrap(), d);
        }
        assert!(b64_decode("T").is_none());
        assert!(b64_decode("TW*u").is_none());
        let f = [1.5f32, -2.0, f32::MAX];
        assert_eq!(unpack_f32(&pack_f32(&f)).unwrap(), f);
        assert!(unpack_f32("TWE=").is_none());
        assert_eq!(clean("a\nbé", 3), "a b");
    }
}
