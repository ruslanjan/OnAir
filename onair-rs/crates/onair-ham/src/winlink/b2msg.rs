// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Winlink B2 message format, MID, date, secure login answer, Q word encoding. Ported from the OnAir C++ `core/src/winlink/b2msg.cpp`,
// after the public B2F notes and wl2k-go's fbb package (Copyright 2015-2016 Martin Hebnes Pedersen LA5NTA, MIT licence; see
// THIRD_PARTY.md).
//
// Parts ported from wl2k-go (https://github.com/la5nta/wl2k-go), under this notice:
//
// The MIT License (MIT)
// Copyright (c) 2014-2017 Martin Hebnes Pedersen (LA5NTA)
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the
// "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish,
// distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to
// the following conditions:
// The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
// MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
// CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
// SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

//! The Winlink B2 message: header lines (Mid first, then the others), a blank line, the body, then each attached file. Every part
//! ends with CR LF. Also the MID, the date form, the secure login answer, and RFC 2047 "Q" words for titles that are not ASCII.

use std::sync::atomic::{AtomicU32, Ordering};

/// An attached file.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct B2File {
    pub name: String,
    pub data: Vec<u8>,
}

/// A B2 message.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct B2Message {
    /// Header fields in the order read.
    pub headers: Vec<(String, String)>,
    pub body: Vec<u8>,
    pub files: Vec<B2File>,
}

impl B2Message {
    /// The first value of a field (the name is not case-sensitive), or "".
    pub fn get(&self, key: &str) -> &str {
        self.headers
            .iter()
            .find(|h| h.0.eq_ignore_ascii_case(key))
            .map(|h| h.1.as_str())
            .unwrap_or("")
    }
    pub fn get_all(&self, key: &str) -> Vec<&str> {
        self.headers
            .iter()
            .filter(|h| h.0.eq_ignore_ascii_case(key))
            .map(|h| h.1.as_str())
            .collect()
    }
    /// Replaces every value of the field.
    pub fn set(&mut self, key: &str, value: &str) {
        self.headers.retain(|h| !h.0.eq_ignore_ascii_case(key));
        self.headers.push((key.to_string(), value.to_string()));
    }
    pub fn add(&mut self, key: &str, value: &str) {
        self.headers.push((key.to_string(), value.to_string()));
    }
    pub fn mid(&self) -> &str {
        self.get("Mid")
    }
    /// The decoded subject.
    pub fn subject(&self) -> String {
        q_decode_title(self.get("Subject"))
    }
    pub fn from(&self) -> &str {
        self.get("From")
    }
    pub fn to(&self) -> Vec<&str> {
        self.get_all("To")
    }
    pub fn date(&self) -> &str {
        self.get("Date")
    }
    /// The body as text (ISO-8859-1 bytes are shown as Latin-1 characters).
    pub fn body_text(&self) -> String {
        match std::str::from_utf8(&self.body) {
            Ok(s) => s.to_string(),
            Err(_) => self.body.iter().map(|&b| b as char).collect(),
        }
    }
}

/// textproto canonical form: the first letter and each letter after '-' upper case, the other letters lower case.
fn canonical_key(k: &str) -> String {
    let mut up = true;
    k.chars()
        .map(|c| {
            let o = if up {
                c.to_ascii_uppercase()
            } else {
                c.to_ascii_lowercase()
            };
            up = o == '-';
            o
        })
        .collect()
}

fn trim(s: &str) -> &str {
    s.trim_start_matches([' ', '\t'])
        .trim_end_matches([' ', '\t', '\r', '\n'])
}

/// MD5 (RFC 1321).
pub fn md5(msg: &[u8]) -> [u8; 16] {
    const K: [u32; 64] = [
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613,
        0xfd469501, 0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193,
        0xa679438e, 0x49b40821, 0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d,
        0x02441453, 0xd8a1e681, 0xe7d3fbc8, 0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed,
        0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a, 0xfffa3942, 0x8771f681, 0x6d9d6122,
        0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70, 0x289b7ec6, 0xeaa127fa,
        0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665, 0xf4292244,
        0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
        0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb,
        0xeb86d391,
    ];
    const S: [u32; 64] = [
        7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 5, 9, 14, 20, 5, 9, 14, 20, 5,
        9, 14, 20, 5, 9, 14, 20, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 6, 10,
        15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21,
    ];
    let mut h = [0x67452301u32, 0xefcdab89, 0x98badcfe, 0x10325476];
    let mut m = msg.to_vec();
    m.push(0x80);
    while m.len() % 64 != 56 {
        m.push(0);
    }
    m.extend_from_slice(&((msg.len() as u64).wrapping_mul(8)).to_le_bytes());
    for blk in m.chunks_exact(64) {
        let mut w = [0u32; 16];
        for (i, x) in w.iter_mut().enumerate() {
            *x = u32::from_le_bytes([blk[4 * i], blk[4 * i + 1], blk[4 * i + 2], blk[4 * i + 3]]);
        }
        let [mut a, mut b, mut c, mut d] = h;
        for i in 0..64 {
            let (f, g) = match i {
                0..16 => ((b & c) | (!b & d), i),
                16..32 => ((d & b) | (!d & c), (5 * i + 1) % 16),
                32..48 => (b ^ c ^ d, (3 * i + 5) % 16),
                _ => (c ^ (b | !d), (7 * i) % 16),
            };
            let t = d;
            d = c;
            c = b;
            let x = a.wrapping_add(f).wrapping_add(K[i]).wrapping_add(w[g]);
            b = b.wrapping_add(x.rotate_left(S[i]));
            a = t;
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
    }
    let mut out = [0u8; 16];
    for i in 0..4 {
        out[4 * i..4 * i + 4].copy_from_slice(&h[i].to_le_bytes());
    }
    out
}

/// "YYYY/MM/DD HH:MM" in UTC.
pub fn b2_date(when: i64) -> String {
    let (y, mo, d, h, mi, _) = crate::adif::civil(when as f64);
    format!("{y:04}/{mo:02}/{d:02} {h:02}:{mi:02}")
}

/// MID: base32 (RFC 4648) of MD5("<time>.<salt>-<callsign>"), first 12 characters.
pub fn generate_mid(callsign: &str, when: i64, salt: u32) -> String {
    let d = md5(format!("{when}.{salt}-{callsign}").as_bytes());
    const A: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZ234567";
    let mut o = String::new();
    let (mut acc, mut bits) = (0u32, 0);
    for &b in &d {
        if o.len() >= 12 {
            break;
        }
        acc = (acc << 8) | b as u32;
        bits += 8;
        while bits >= 5 && o.len() < 12 {
            bits -= 5;
            o.push(A[((acc >> bits) & 31) as usize] as char);
        }
    }
    o
}

/// The answer to a gateway's secure login challenge (";PQ: <challenge>"): eight digits from the MD5 of challenge + password + the
/// published Winlink salt.
pub fn secure_login_response(challenge: &str, password: &str) -> String {
    const SALT: [u8; 64] = [
        77, 197, 101, 206, 190, 249, 93, 200, 51, 243, 93, 237, 71, 94, 239, 138, 68, 108, 70, 185,
        225, 137, 217, 16, 51, 122, 193, 48, 194, 195, 198, 175, 172, 169, 70, 84, 61, 62, 104,
        186, 114, 52, 61, 168, 66, 129, 192, 208, 187, 249, 232, 193, 41, 113, 41, 45, 240, 16, 29,
        228, 208, 228, 61, 20,
    ];
    let mut p = challenge.as_bytes().to_vec();
    p.extend_from_slice(password.as_bytes());
    p.extend_from_slice(&SALT);
    let d = md5(&p);
    let pr =
        (((d[3] & 0x3F) as u32) << 24) | ((d[2] as u32) << 16) | ((d[1] as u32) << 8) | d[0] as u32;
    let s = format!("{pr:08}");
    s[s.len() - 8..].to_string()
}

/// RFC 2047 Q encoding (UTF-8) of a title with bytes outside printable ASCII. A plain title is returned unchanged.
pub fn q_encode_title(t: &str) -> String {
    if t.bytes().all(|c| (0x20..=0x7E).contains(&c)) {
        return t.to_string();
    }
    let mut o = String::from("=?utf-8?q?");
    for c in t.bytes() {
        if c == b' ' {
            o.push('_');
        } else if c > 0x20 && c < 0x7F && c != b'=' && c != b'?' && c != b'_' {
            o.push(c as char);
        } else {
            o.push_str(&format!("={c:02X}"));
        }
    }
    o + "?="
}

fn hexv(c: u8) -> Option<u8> {
    (c as char).to_digit(16).map(|v| v as u8)
}

fn b64dec(s: &str) -> Vec<u8> {
    const A: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut o = Vec::new();
    let (mut acc, mut bits) = (0u32, 0);
    for c in s.bytes() {
        let Some(p) = A.iter().position(|&x| x == c) else {
            continue;
        };
        acc = (acc << 6) | p as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            o.push((acc >> bits) as u8);
        }
    }
    o
}

/// Decodes RFC 2047 words ("Q" and "B"; UTF-8 and Latin-1).
pub fn q_decode_title(t: &str) -> String {
    let b = t.as_bytes();
    let mut o: Vec<u8> = Vec::new();
    let mut i = 0;
    let mut last_word = false;
    while i < b.len() {
        if b[i..].starts_with(b"=?") {
            let q1 = t[i + 2..].find('?').map(|x| x + i + 2);
            let q2 = q1.and_then(|q1| t[q1 + 1..].find('?').map(|x| x + q1 + 1));
            let end = q2.and_then(|q2| t[q2 + 1..].find("?=").map(|x| x + q2 + 1));
            if let (Some(q1), Some(q2), Some(end)) = (q1, q2, end) {
                let cs = t[i + 2..q1].to_ascii_lowercase();
                let enc = b[q1 + 1].to_ascii_lowercase();
                let txt = &b[q2 + 1..end];
                let mut raw = Vec::new();
                if enc == b'q' {
                    let mut k = 0;
                    while k < txt.len() {
                        if txt[k] == b'_' {
                            raw.push(b' ');
                        } else if txt[k] == b'=' {
                            match (
                                txt.get(k + 1).and_then(|&c| hexv(c)),
                                txt.get(k + 2).and_then(|&c| hexv(c)),
                            ) {
                                (Some(h), Some(l)) => {
                                    raw.push(h * 16 + l);
                                    k += 2;
                                }
                                _ => raw.push(txt[k]),
                            }
                        } else {
                            raw.push(txt[k]);
                        }
                        k += 1;
                    }
                } else {
                    raw = b64dec(&t[q2 + 1..end]);
                }
                if matches!(cs.as_str(), "iso-8859-1" | "latin1" | "windows-1252") {
                    raw = raw
                        .iter()
                        .map(|&c| c as char)
                        .collect::<String>()
                        .into_bytes();
                }
                // white space between two encoded words is dropped (RFC 2047)
                if last_word {
                    while matches!(o.last(), Some(b' ' | b'\t')) {
                        o.pop();
                    }
                }
                o.extend_from_slice(&raw);
                i = end + 2;
                last_word = true;
                continue;
            }
        }
        if b[i] != b' ' && b[i] != b'\t' {
            last_word = false;
        }
        o.push(b[i]);
        i += 1;
    }
    String::from_utf8_lossy(&o).into_owned()
}

static MID_COUNTER: AtomicU32 = AtomicU32::new(0);

/// A new private message with Mid, Date, Type, From, Mbo, To, Subject, Body (text/plain ISO-8859-1, 8bit) and the files. A body with
/// LF only gets CR LF.
pub fn make_message(
    from: &str,
    to: &[&str],
    cc: &[&str],
    subject: &str,
    body: &str,
    files: Vec<B2File>,
    when: i64,
) -> B2Message {
    let mut m = B2Message::default();
    let salt = MID_COUNTER.fetch_add(1, Ordering::Relaxed) + 1;
    m.set("Mid", &generate_mid(from, when, salt));
    m.set("Date", &b2_date(when));
    m.set("Type", "Private");
    m.set("From", from);
    for t in to {
        m.add("To", t);
    }
    for c in cc {
        m.add("Cc", c);
    }
    m.set(
        "Subject",
        &q_encode_title(if subject.is_empty() {
            "No subject"
        } else {
            subject
        }),
    );
    m.set("Mbo", from);
    m.set("Content-Type", "text/plain; charset=ISO-8859-1");
    m.set("Content-Transfer-Encoding", "8bit");
    let bb = body.as_bytes();
    for (i, &c) in bb.iter().enumerate() {
        if c == b'\n' && (i == 0 || bb[i - 1] != b'\r') {
            m.body.push(b'\r');
        }
        m.body.push(c);
    }
    m.files = files;
    m
}

/// The bytes of a message: Mid first, the other fields sorted by name (as wl2k-go writes them), CR LF, body, then the files. Body and
/// File fields are set from the real sizes.
pub fn encode_message(input: &B2Message) -> Vec<u8> {
    let mut m = input.clone();
    m.set("Body", &m.body.len().to_string());
    m.headers.retain(|h| !h.0.eq_ignore_ascii_case("File"));
    for f in &input.files {
        m.add(
            "File",
            &format!("{} {}", f.data.len(), q_encode_title(&f.name)),
        );
    }
    let mut rest: Vec<(String, String)> = m
        .headers
        .iter()
        .filter(|h| !h.0.eq_ignore_ascii_case("Mid"))
        .map(|h| (canonical_key(&h.0), trim(&h.1).to_string()))
        .collect();
    rest.sort_by(|a, b| a.0.cmp(&b.0));
    let mut head = format!("Mid: {}\r\n", m.mid());
    for h in &rest {
        head += &format!("{}: {}\r\n", h.0, h.1);
    }
    head += "\r\n";
    let mut o = head.into_bytes();
    o.extend_from_slice(&m.body);
    if !m.files.is_empty() {
        o.extend_from_slice(b"\r\n");
    }
    for f in &m.files {
        o.extend_from_slice(&f.data);
        o.extend_from_slice(b"\r\n");
    }
    o
}

/// Parses message bytes. An error when the header or a section length is wrong.
pub fn parse_message(d: &[u8]) -> Result<B2Message, String> {
    let mut m = B2Message::default();
    let n = d.len();
    let mut p = 0;
    while p < n && matches!(d[p], b' ' | b'\t' | b'\r' | b'\n') {
        p += 1;
    }
    loop {
        let Some(e) = d[p..].iter().position(|&c| c == b'\n').map(|x| x + p) else {
            return Err("header not ended".into());
        };
        let mut line = String::from_utf8_lossy(&d[p..e]).into_owned();
        p = e + 1;
        if line.ends_with('\r') {
            line.pop();
        }
        if line.is_empty() {
            break;
        }
        if (line.starts_with(' ') || line.starts_with('\t')) && !m.headers.is_empty() {
            let last = m.headers.last_mut().expect("not empty");
            last.1.push(' ');
            last.1.push_str(trim(&line));
            continue;
        }
        match line.find(':') {
            Some(c) if c > 0 => m.headers.push((
                canonical_key(trim(&line[..c])),
                trim(&line[c + 1..]).to_string(),
            )),
            _ => return Err(format!("bad header line: {line}")),
        }
    }
    if m.mid().is_empty() {
        return Err("no Mid".into());
    }
    let section = |p: &mut usize, len: usize| -> Option<Vec<u8>> {
        if *p + len > n {
            return None;
        }
        let out = d[*p..*p + len].to_vec();
        *p += len;
        if *p + 1 < n && d[*p] == b'\r' && d[*p + 1] == b'\n' {
            *p += 2;
        } else if *p < n && d[*p] == b'\n' {
            *p += 1;
        }
        Some(out)
    };
    let body_len = crate::util::atoi(m.get("Body"));
    if body_len < 0 {
        return Err("body shorter than its Body field".into());
    }
    m.body = section(&mut p, body_len as usize).ok_or("body shorter than its Body field")?;
    let fields: Vec<String> = m.get_all("File").into_iter().map(String::from).collect();
    for v in fields {
        let Some(sp) = v.find(' ') else {
            return Err(format!("bad File field: {v}"));
        };
        let name = q_decode_title(&v[sp + 1..]);
        let len = crate::util::atoi(&v[..sp]);
        if len < 0 {
            return Err(format!("file shorter than its File field: {name}"));
        }
        let data = section(&mut p, len as usize)
            .ok_or_else(|| format!("file shorter than its File field: {name}"))?;
        m.files.push(B2File { name, data });
    }
    Ok(m)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(d: &[u8]) -> String {
        d.iter().map(|b| format!("{b:02x}")).collect()
    }

    #[test]
    fn md5_known_answers() {
        assert_eq!(hex(&md5(b"")), "d41d8cd98f00b204e9800998ecf8427e");
        assert_eq!(
            hex(&md5(b"The quick brown fox jumps over the lazy dog")),
            "9e107d9d372bb6826bd81d3542a419d6"
        );
        assert_eq!(hex(&md5(&[b'a'; 1000])), "cabe45dcc9ae5b66ba86600cca6b8ba8");
    }

    #[test]
    fn mid_and_date() {
        let a = generate_mid("LY1ABC", 1_700_000_000, 1);
        assert_eq!(a.len(), 12);
        assert!(
            a.bytes()
                .all(|c| c.is_ascii_uppercase() || (b'2'..=b'7').contains(&c))
        );
        assert_ne!(a, generate_mid("LY1ABC", 1_700_000_000, 2));
        assert_eq!(b2_date(1_700_000_000), "2023/11/14 22:13");
    }

    #[test]
    fn secure_login_is_eight_digits_and_stable() {
        let r = secure_login_response("23753528", "FOOBAR");
        assert_eq!(r.len(), 8);
        assert!(r.bytes().all(|c| c.is_ascii_digit()));
        assert_eq!(r, secure_login_response("23753528", "FOOBAR"));
        assert_ne!(r, secure_login_response("23753528", "FOOBAZ"));
    }

    #[test]
    fn q_words() {
        assert_eq!(q_encode_title("Hello"), "Hello");
        let e = q_encode_title("Labas, Kaunasė?");
        assert!(e.starts_with("=?utf-8?q?") && e.is_ascii());
        assert_eq!(q_decode_title(&e), "Labas, Kaunasė?");
        assert_eq!(
            q_decode_title("=?ISO-8859-1?Q?K=F8benhavn?= =?utf-8?b?w6Y=?="),
            "Københavnæ"
        );
        assert_eq!(q_decode_title("a =?x?q?bad"), "a =?x?q?bad");
    }

    #[test]
    fn message_round_trip() {
        let files = vec![
            B2File {
                name: "a.txt".into(),
                data: b"file\r\ndata".to_vec(),
            },
            B2File {
                name: "ė.bin".into(),
                data: vec![0, 1, 2],
            },
        ];
        let m = make_message(
            "LY1ABC",
            &["LY2XYZ", "x@example.com"],
            &["LY3Q"],
            "Test ė",
            "line 1\nline 2\r\n",
            files,
            1_700_000_000,
        );
        assert_eq!(m.body, b"line 1\r\nline 2\r\n");
        let raw = encode_message(&m);
        let s = String::from_utf8_lossy(&raw);
        assert!(s.starts_with(&format!("Mid: {}\r\n", m.mid())));
        assert!(s.contains("Body: 16\r\n") && s.contains("File: 10 a.txt\r\n"));
        let p = parse_message(&raw).expect("parses");
        assert_eq!(p.mid(), m.mid());
        assert_eq!(p.subject(), "Test ė");
        assert_eq!(p.to(), vec!["LY2XYZ", "x@example.com"]);
        assert_eq!(p.body, m.body);
        assert_eq!(p.files, m.files);
        assert!(parse_message(&raw[..raw.len() - 6]).is_err());
        assert!(parse_message(b"Subject: x\r\n\r\n").is_err());
    }
}
