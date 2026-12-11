// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The messages between OnAir and a codec helper process (`host`), on the
//! helper's standard input and output. All numbers are little-endian.
//!
//! * The helper starts with one hello: [`MAGIC`], a kind (one byte), a
//!   value (i32: the PCM rate, or the wrong interface version), the length
//!   of a text (u32) and the text.
//! * A request: the operation (one byte), a decoder handle (u32), the
//!   length of the data (u32, at most [`MAX_CODED`]) and the data.
//! * An answer: a status (one byte, [`OK`] or [`FAIL`]), the length of the
//!   data (u32) and the data.
//!
//! Every length has a limit, so a side that sends rubbish cannot make the
//! other side allocate without bound: the reader gives an error instead.

use std::io::{self, Read, Write};

/// The first bytes of the hello.
pub const MAGIC: &[u8; 6] = b"OACH1\n";

/// Hello kinds.
pub const HELLO_READY: u8 = 0;
pub const HELLO_WRONG_ABI: u8 = 1;
pub const HELLO_LOAD_ERROR: u8 = 2;

/// Operations.
pub const OP_OPEN: u8 = 1;
pub const OP_DECODE: u8 = 2;
pub const OP_CLOSE: u8 = 3;

/// Answer statuses.
pub const OK: u8 = 0;
pub const FAIL: u8 = 1;

/// The most coded bytes of one frame (speech frames have tens of bytes).
pub const MAX_CODED: usize = 16 * 1024;
/// The most bytes of a hello text.
pub const MAX_TEXT: usize = 4096;

fn bad(msg: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg)
}

fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// What the helper says when it has loaded (or not loaded) the plug-in.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Hello {
    pub kind: u8,
    pub value: i32,
    pub text: String,
}

pub fn write_hello(w: &mut impl Write, h: &Hello) -> io::Result<()> {
    let text = &h.text.as_bytes()[..h.text.len().min(MAX_TEXT)];
    let mut m = MAGIC.to_vec();
    m.push(h.kind);
    m.extend_from_slice(&h.value.to_le_bytes());
    m.extend_from_slice(&(text.len() as u32).to_le_bytes());
    m.extend_from_slice(text);
    w.write_all(&m)?;
    w.flush()
}

pub fn read_hello(r: &mut impl Read) -> io::Result<Hello> {
    let mut head = [0u8; 15];
    r.read_exact(&mut head)?;
    if &head[..6] != MAGIC {
        return Err(bad("not the hello of a codec helper"));
    }
    let n = u32_at(&head, 11) as usize;
    if n > MAX_TEXT || head[6] > HELLO_LOAD_ERROR {
        return Err(bad("a damaged hello"));
    }
    let mut text = vec![0; n];
    r.read_exact(&mut text)?;
    Ok(Hello {
        kind: head[6],
        value: u32_at(&head, 7) as i32,
        text: String::from_utf8_lossy(&text).into_owned(),
    })
}

pub fn write_request(w: &mut impl Write, op: u8, handle: u32, data: &[u8]) -> io::Result<()> {
    if data.len() > MAX_CODED {
        return Err(bad("the frame is too long"));
    }
    let mut m = Vec::with_capacity(9 + data.len());
    m.push(op);
    m.extend_from_slice(&handle.to_le_bytes());
    m.extend_from_slice(&(data.len() as u32).to_le_bytes());
    m.extend_from_slice(data);
    w.write_all(&m)?;
    w.flush()
}

/// The next request, or None when the other side closed the pipe between
/// two requests (RustyAirSDR ended: the helper ends too).
pub fn read_request(r: &mut impl Read) -> io::Result<Option<(u8, u32, Vec<u8>)>> {
    let mut head = [0u8; 9];
    match r.read(&mut head[..1])? {
        0 => return Ok(None),
        _ => r.read_exact(&mut head[1..])?,
    }
    let n = u32_at(&head, 5) as usize;
    if n > MAX_CODED {
        return Err(bad("the frame is too long"));
    }
    let mut data = vec![0; n];
    r.read_exact(&mut data)?;
    Ok(Some((head[0], u32_at(&head, 1), data)))
}

pub fn write_reply(w: &mut impl Write, status: u8, data: &[u8]) -> io::Result<()> {
    let mut m = Vec::with_capacity(5 + data.len());
    m.push(status);
    m.extend_from_slice(&(data.len() as u32).to_le_bytes());
    m.extend_from_slice(data);
    w.write_all(&m)?;
    w.flush()
}

/// One answer with at most `max` bytes of data.
pub fn read_reply(r: &mut impl Read, max: usize) -> io::Result<(u8, Vec<u8>)> {
    let mut head = [0u8; 5];
    r.read_exact(&mut head)?;
    let n = u32_at(&head, 1) as usize;
    if head[0] > FAIL || n > max {
        return Err(bad("not an answer of a codec helper"));
    }
    let mut data = vec![0; n];
    r.read_exact(&mut data)?;
    Ok((head[0], data))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn messages_round_trip() {
        let mut b = Vec::new();
        let h = Hello {
            kind: HELLO_WRONG_ABI,
            value: -7,
            text: "why".into(),
        };
        write_hello(&mut b, &h).unwrap();
        assert_eq!(read_hello(&mut &b[..]).unwrap(), h);
        let mut b = Vec::new();
        write_request(&mut b, OP_DECODE, 0xABCD_0123, &[1, 2, 3]).unwrap();
        write_request(&mut b, OP_CLOSE, 5, &[]).unwrap();
        let mut r = &b[..];
        assert_eq!(
            read_request(&mut r).unwrap(),
            Some((OP_DECODE, 0xABCD_0123, vec![1, 2, 3]))
        );
        assert_eq!(read_request(&mut r).unwrap(), Some((OP_CLOSE, 5, vec![])));
        assert_eq!(read_request(&mut r).unwrap(), None);
        let mut b = Vec::new();
        write_reply(&mut b, OK, &[9; 40]).unwrap();
        assert_eq!(read_reply(&mut &b[..], 40).unwrap(), (OK, vec![9; 40]));
    }

    #[test]
    fn rubbish_is_an_error_not_an_allocation() {
        // an answer that says it has 4 GB of data, a wrong status, a text of a plug-in on the pipe
        assert!(read_reply(&mut &[OK, 0xFF, 0xFF, 0xFF, 0xFF][..], 32_000).is_err());
        assert!(read_reply(&mut &[7, 0, 0, 0, 0][..], 32_000).is_err());
        assert!(read_reply(&mut &b"codec v1.2 init\n"[..], 32_000).is_err());
        assert!(read_reply(&mut &[OK, 4, 0, 0, 0, 1][..], 32_000).is_err()); // cut off
        assert!(read_hello(&mut &b"Hello from a library!!"[..]).is_err());
        let mut b = Vec::new();
        assert!(write_request(&mut b, OP_DECODE, 1, &vec![0; MAX_CODED + 1]).is_err());
        let mut long = vec![OP_DECODE, 0, 0, 0, 0];
        long.extend_from_slice(&(MAX_CODED as u32 + 1).to_le_bytes());
        assert!(read_request(&mut &long[..]).is_err());
        assert!(read_request(&mut &[OP_OPEN, 0, 0][..]).is_err()); // cut off in a request
    }
}
