// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Vectors for `parse_media` that do not come from the fragment writer of the generator. Each segment is written
//! here box by box from ISO/IEC 14496-12 (8.8.7 `tfhd`, 8.8.8 `trun`, 8.8.12 `tfdt`), so the parser is not checked
//! against a writer that could share its mistake. The tests give the exact samples that must come out (or that no
//! sample may come out), not only that nothing panics.

use super::*;

/// The tfhd flags (8.8.7).
const BASE_DATA_OFFSET: u32 = 0x1;
const DEFAULT_DURATION: u32 = 0x8;
const DEFAULT_SIZE: u32 = 0x10;
const DEFAULT_FLAGS: u32 = 0x20;
const BASE_IS_MOOF: u32 = 0x02_0000;
/// The trun flags (8.8.8).
const ROW_DURATION: u32 = 0x100;
const ROW_SIZE: u32 = 0x200;
/// sample_is_non_sync_sample of the sample flags.
const NON_SYNC: u32 = 0x1_0000;
const TRACK: u32 = 7;

fn bx(ty: &[u8; 4], body: &[u8]) -> Vec<u8> {
    let mut v = ((body.len() + 8) as u32).to_be_bytes().to_vec();
    v.extend_from_slice(ty);
    v.extend_from_slice(body);
    v
}

fn fbx(ty: &[u8; 4], version: u8, flags: u32, body: &[u8]) -> Vec<u8> {
    let mut b = vec![version];
    b.extend_from_slice(&flags.to_be_bytes()[1..]);
    b.extend_from_slice(body);
    bx(ty, &b)
}

/// Where the data of a run starts.
#[derive(Clone, Copy)]
enum At {
    /// No data_offset field: at the base, or after the run before.
    Follow,
    /// data_offset points at this byte of the mdat payload (may be negative or past the end).
    Mdat(i64),
    /// This number in the data_offset field.
    Raw(i32),
}

#[derive(Clone)]
struct Run {
    at: At,
    first_flags: Option<u32>,
    /// The flags of the fields each row has, and the rows.
    row_flags: u32,
    rows: Vec<u32>,
    count: u32,
}

impl Run {
    /// `count` samples with no field of their own.
    fn defaults(at: At, count: u32) -> Run {
        Run {
            at,
            first_flags: None,
            row_flags: 0,
            rows: Vec::new(),
            count,
        }
    }
}

#[derive(Clone)]
struct Seg {
    tfhd_flags: u32,
    /// The optional fields of tfhd, in the order of the standard.
    tfhd_fields: Vec<u8>,
    tfdt: u64,
    runs: Vec<Run>,
    mdat: Vec<u8>,
}

impl Seg {
    fn new(runs: Vec<Run>, mdat_len: usize) -> Seg {
        Seg {
            tfhd_flags: BASE_IS_MOOF,
            tfhd_fields: Vec::new(),
            tfdt: 9000,
            runs,
            // every byte of the payload says its own place
            mdat: (0..mdat_len).map(|i| i as u8).collect(),
        }
    }

    fn moof(&self, moof_len: usize) -> Vec<u8> {
        let mut tfhd = TRACK.to_be_bytes().to_vec();
        tfhd.extend_from_slice(&self.tfhd_fields);
        let mut traf = fbx(b"tfhd", 0, self.tfhd_flags, &tfhd);
        traf.extend(fbx(b"tfdt", 1, 0, &self.tfdt.to_be_bytes()));
        for r in &self.runs {
            let mut body = r.count.to_be_bytes().to_vec();
            let mut flags = r.row_flags;
            let off = match r.at {
                At::Follow => None,
                At::Mdat(n) => Some((moof_len as i64 + 8 + n) as i32),
                At::Raw(v) => Some(v),
            };
            if let Some(o) = off {
                flags |= 0x1;
                body.extend_from_slice(&o.to_be_bytes());
            }
            if let Some(f) = r.first_flags {
                flags |= 0x4;
                body.extend_from_slice(&f.to_be_bytes());
            }
            for v in &r.rows {
                body.extend_from_slice(&v.to_be_bytes());
            }
            traf.extend(fbx(b"trun", 0, flags, &body));
        }
        let mut moof = fbx(b"mfhd", 0, 0, &1u32.to_be_bytes());
        moof.extend(bx(b"traf", &traf));
        bx(b"moof", &moof)
    }

    /// (the segment, the length of its moof box)
    fn bytes(&self) -> (Vec<u8>, usize) {
        let n = self.moof(0).len();
        let mut out = self.moof(n);
        out.extend(bx(b"mdat", &self.mdat));
        (out, n)
    }

    fn parse(&self, t: &TrackInfo) -> Vec<Sample> {
        parse_media(&self.bytes().0, t)
    }
}

/// A track with these `trex` defaults.
fn track(duration: u32, size: u32, flags: u32) -> TrackInfo {
    TrackInfo {
        track_id: TRACK,
        timescale: 48000,
        codec: Codec::MpegAudio,
        fourcc: "mp4a".into(),
        asc: Vec::new(),
        param_sets: Vec::new(),
        nal_len: 4,
        default_duration: duration,
        default_size: size,
        default_flags: flags,
        lang: String::new(),
    }
}

/// (dts, sync, first byte, length) of each sample: the first byte is the place in the mdat payload.
fn brief(s: &[Sample]) -> Vec<(u64, bool, u8, usize)> {
    s.iter()
        .map(|x| (x.dts, x.sync, x.data[0], x.data.len()))
        .collect()
}

#[test]
fn all_properties_from_trex() {
    // four samples, no field in the rows and no default in tfhd: all from trex
    let seg = Seg::new(vec![Run::defaults(At::Mdat(0), 4)], 12);
    let s = seg.parse(&track(1024, 3, NON_SYNC));
    assert_eq!(
        brief(&s),
        [
            (9000, false, 0, 3),
            (10024, false, 3, 3),
            (11048, false, 6, 3),
            (12072, false, 9, 3)
        ]
    );
    assert_eq!(s[2].data, [6, 7, 8]);
    // more samples than bytes in the trun box: still valid, there are no rows (the old check refused this)
    let seg = Seg::new(vec![Run::defaults(At::Mdat(0), 200)], 200);
    let s = seg.parse(&track(1, 1, 0));
    assert_eq!(s.len(), 200);
    assert!(
        s.iter()
            .enumerate()
            .all(|(i, x)| x.data == [i as u8] && x.sync)
    );
}

#[test]
fn tfhd_defaults_override_trex() {
    // every combination of the three tfhd defaults; the others come from trex
    for combo in 0..8u32 {
        let (has_d, has_s, has_f) = (combo & 1 != 0, combo & 2 != 0, combo & 4 != 0);
        let mut seg = Seg::new(vec![Run::defaults(At::Mdat(0), 3)], 12);
        for (has, flag, v) in [
            (has_d, DEFAULT_DURATION, 500u32),
            (has_s, DEFAULT_SIZE, 4),
            (has_f, DEFAULT_FLAGS, 0),
        ] {
            if has {
                seg.tfhd_flags |= flag;
                seg.tfhd_fields.extend_from_slice(&v.to_be_bytes());
            }
        }
        let s = seg.parse(&track(1024, 2, NON_SYNC));
        let (dur, size) = (if has_d { 500 } else { 1024 }, if has_s { 4 } else { 2 });
        let want: Vec<_> = (0..3)
            .map(|k| (9000 + k * dur, has_f, (k * size) as u8, size as usize))
            .collect();
        assert_eq!(brief(&s), want, "tfhd defaults {combo:03b}");
    }
    // a default that tfhd says it has but that is cut off: no sample, and not the trex value in its place
    let mut seg = Seg::new(vec![Run::defaults(At::Mdat(0), 3)], 12);
    seg.tfhd_flags |= DEFAULT_SIZE;
    assert!(seg.parse(&track(1024, 2, 0)).is_empty());
}

#[test]
fn data_position_with_no_rows() {
    // first_sample_flags, a second run that follows the first, and a third that jumps back with data_offset
    let mut first = Run::defaults(At::Mdat(2), 2);
    first.first_flags = Some(0);
    let runs = vec![
        first,
        Run::defaults(At::Follow, 2),
        Run::defaults(At::Mdat(0), 1),
    ];
    let s = Seg::new(runs, 10).parse(&track(10, 2, NON_SYNC));
    assert_eq!(
        brief(&s),
        [
            (9000, true, 2, 2),
            (9010, false, 4, 2),
            (9020, false, 6, 2),
            (9030, false, 8, 2),
            (9040, false, 0, 2)
        ]
    );
    // rows with their own size and duration still work, and mix with a run of defaults
    let rows = Run {
        at: At::Mdat(0),
        first_flags: None,
        row_flags: ROW_DURATION | ROW_SIZE,
        rows: vec![7, 1, 8, 5],
        count: 2,
    };
    let s = Seg::new(vec![rows, Run::defaults(At::Follow, 1)], 10).parse(&track(10, 2, 0));
    assert_eq!(
        brief(&s),
        [(9000, true, 0, 1), (9007, true, 1, 5), (9015, true, 6, 2)]
    );
    // a 64-bit box size on the moof: the base is still the first byte of the moof
    let seg = Seg::new(vec![Run::defaults(At::Mdat(8), 2)], 6);
    let (bytes, n) = seg.bytes();
    let mut big = 1u32.to_be_bytes().to_vec();
    big.extend_from_slice(b"moof");
    big.extend_from_slice(&(n as u64 + 8).to_be_bytes());
    big.extend_from_slice(&bytes[8..]);
    assert_eq!(
        brief(&parse_media(&big, &track(10, 3, 0))),
        [(9000, true, 0, 3), (9010, true, 3, 3)]
    );
}

#[test]
fn offsets_that_overflow_are_refused() {
    let t = track(10, 4, 0);
    let with_base = |base: u64, at: At| {
        let mut seg = Seg::new(vec![Run::defaults(at, 2)], 8);
        seg.tfhd_flags = BASE_DATA_OFFSET;
        seg.tfhd_fields = base.to_be_bytes().to_vec();
        seg
    };
    // an absolute base at the mdat payload works
    let (_, moof_len) = with_base(0, At::Follow).bytes();
    let payload = moof_len as u64 + 8;
    let s = with_base(payload, At::Follow).parse(&t);
    assert_eq!(brief(&s), [(9000, true, 0, 4), (9010, true, 4, 4)]);
    // (the data_offset field makes the moof four bytes longer)
    let s = with_base(payload + 4 + 100, At::Raw(-100)).parse(&t);
    assert_eq!(brief(&s), [(9000, true, 0, 4), (9010, true, 4, 4)]);
    // start + size wraps past 2^64 (the old code then sliced a wrapped range and panicked)
    for base in [u64::MAX, u64::MAX - 1, u64::MAX - 3, u64::MAX - 4] {
        assert!(
            with_base(base, At::Follow).parse(&t).is_empty(),
            "{base:#x}"
        );
        assert!(
            with_base(base, At::Raw(0)).parse(&t).is_empty(),
            "{base:#x}"
        );
    }
    // base + data_offset wraps, in both directions
    assert!(with_base(u64::MAX, At::Raw(1)).parse(&t).is_empty());
    assert!(
        with_base(u64::MAX - 5, At::Raw(i32::MAX))
            .parse(&t)
            .is_empty()
    );
    assert!(with_base(3, At::Raw(-4)).parse(&t).is_empty());
    assert!(with_base(0, At::Raw(i32::MIN)).parse(&t).is_empty());
    // offsets that do not fit the address size of a 32-bit computer, and far past the file
    for base in [
        1u64 << 32,
        (1 << 32) + payload,
        1 << 40,
        1 << 63,
        usize::MAX as u64,
    ] {
        assert!(
            with_base(base, At::Follow).parse(&t).is_empty(),
            "{base:#x}"
        );
    }
    // the largest sample size with a start near the top
    assert!(
        with_base(u64::MAX - 2, At::Follow)
            .parse(&track(10, u32::MAX, 0))
            .is_empty()
    );
    assert!(
        with_base(payload, At::Follow)
            .parse(&track(10, u32::MAX, 0))
            .is_empty()
    );
    // a tfdt near the top and a large duration: the time wraps, nothing panics
    let mut seg = with_base(payload, At::Follow);
    seg.tfdt = u64::MAX - 1;
    assert_eq!(seg.parse(&track(u32::MAX, 4, 0)).len(), 2);
}

#[test]
fn ranges_at_the_edges_of_mdat() {
    let t = track(10, 4, 0);
    let run = |at, count| Seg::new(vec![Run::defaults(at, count)], 8).parse(&t);
    // ends exactly at the end of the payload
    assert_eq!(
        brief(&run(At::Mdat(0), 2)),
        [(9000, true, 0, 4), (9010, true, 4, 4)]
    );
    assert_eq!(brief(&run(At::Mdat(4), 1)), [(9000, true, 4, 4)]);
    // one byte past the end: the samples before it are kept, that one is not
    assert_eq!(brief(&run(At::Mdat(1), 2)), [(9000, true, 1, 4)]);
    assert!(run(At::Mdat(5), 1).is_empty());
    assert_eq!(run(At::Mdat(0), 3).len(), 2);
    // starts before the payload: in the mdat header, in the moof, before the file
    assert!(run(At::Mdat(-1), 1).is_empty());
    assert!(run(At::Mdat(-8), 1).is_empty());
    assert!(run(At::Raw(0), 1).is_empty());
    assert!(run(At::Raw(-1), 1).is_empty());
    // no data_offset and no base: the base is the moof, which is not media
    assert!(run(At::Follow, 1).is_empty());
    // the limit on the count of a run holds with and without rows
    assert!(
        Seg::new(vec![Run::defaults(At::Mdat(0), 100_001)], 8)
            .parse(&track(1, 0, 0))
            .is_empty()
    );
    assert!(
        Seg::new(vec![Run::defaults(At::Mdat(0), u32::MAX)], 8)
            .parse(&t)
            .is_empty()
    );
    let cut = Run {
        at: At::Mdat(0),
        first_flags: None,
        row_flags: ROW_SIZE,
        rows: vec![4],
        count: 2, // two rows promised, one in the box
    };
    assert!(Seg::new(vec![cut], 8).parse(&t).is_empty());
    // samples of no bytes give nothing to play and do not move the place
    assert!(
        Seg::new(vec![Run::defaults(At::Mdat(0), 50)], 8)
            .parse(&track(1, 0, 0))
            .is_empty()
    );
    // a segment with a moof and no mdat has no media
    let (bytes, n) = Seg::new(vec![Run::defaults(At::Mdat(0), 1)], 8).bytes();
    assert!(parse_media(&bytes[..n], &t).is_empty());
}

#[test]
fn damaged_fragments_give_only_real_media() {
    // Every byte of the moof is set to several values, then random groups of bytes are changed. Whatever the
    // parser accepts must be bytes that are in the mdat payload, in their order: a sample is never made from
    // the boxes or from another place, and nothing panics.
    let rows = Run {
        at: At::Mdat(0),
        first_flags: Some(0),
        row_flags: ROW_DURATION | ROW_SIZE,
        rows: vec![10, 5, 10, 6],
        count: 2,
    };
    let mut seg = Seg::new(vec![rows, Run::defaults(At::Follow, 3)], 40);
    seg.tfhd_flags |= DEFAULT_SIZE | DEFAULT_DURATION;
    seg.tfhd_fields = [20u32.to_be_bytes(), 7u32.to_be_bytes()].concat();
    let t = track(10, 2, NON_SYNC);
    let (good, moof_len) = seg.bytes();
    assert_eq!(
        brief(&parse_media(&good, &t)),
        [
            (9000, true, 0, 5),
            (9010, false, 5, 6),
            (9020, false, 11, 7),
            (9040, false, 18, 7),
            (9060, false, 25, 7)
        ]
    );
    let check = |d: &[u8]| {
        for s in parse_media(d, &t) {
            assert!(!s.data.is_empty() && s.data.len() <= 40);
            let first = s.data[0] as usize;
            assert!(first + s.data.len() <= 40);
            assert!(
                s.data
                    .iter()
                    .enumerate()
                    .all(|(i, &b)| b as usize == first + i)
            );
        }
    };
    let mut accepted = 0;
    for i in 0..moof_len {
        for v in [
            0x00,
            0x01,
            0x7F,
            0x80,
            0xFF,
            good[i] ^ 0x01,
            good[i].wrapping_add(1),
        ] {
            let mut d = good.clone();
            d[i] = v;
            check(&d);
            accepted += usize::from(!parse_media(&d, &t).is_empty());
        }
    }
    // most single-byte changes leave a readable fragment: the check above saw real samples
    assert!(accepted > moof_len);
    let mut seed = 0x1234_5678u32;
    let mut rnd = move || {
        seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
        (seed >> 16) as usize
    };
    for _ in 0..20_000 {
        let mut d = good.clone();
        for _ in 0..1 + rnd() % 4 {
            let i = rnd() % moof_len;
            d[i] = rnd() as u8;
        }
        check(&d);
    }
}
