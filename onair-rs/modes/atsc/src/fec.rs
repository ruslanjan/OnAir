// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ATSC 1.0 (A/53 part 2, 8-VSB): constants, framing and the channel coding chain: randomiser, Reed-Solomon (207,187),
//! convolutional byte interleaver and the 12-way interleaved trellis code. The transmit side feeds the test generator,
//! the receive side (Viterbi decoding of a whole data field, de-interleaving, Reed-Solomon, de-randomising) the receiver.

use onair_fec::rs::ATSC as RS;

/// Symbol rate: 4.5 MHz / 286 * 684 = 10.762238 Msymbol/s.
pub const SYMBOL_RATE: f64 = 4.5e6 / 286.0 * 684.0;
/// Symbols per data segment (the first four are the segment sync).
pub const SEG_SYMS: usize = 832;
/// Segments per field: the field sync segment and 312 data segments.
pub const FIELD_SEGS: usize = 313;
pub const DATA_SEGS: usize = 312;
/// Bytes per data segment after Reed-Solomon coding.
pub const SEG_BYTES: usize = 207;
pub const TS_BYTES: usize = 188;
pub const FIELD_SYMS: usize = FIELD_SEGS * SEG_SYMS;
/// Interleaved trellis encoders.
pub const NUM_ENC: usize = 12;
/// Byte interleaver branches.
pub const INTERLEAVE: usize = 52;
/// End-to-end delay of interleaver and de-interleaver, in segments.
pub const DELAY_SEGS: usize = 52;
/// Trellis symbols per encoder in a block of 12 segments.
const PER_ENC: usize = 828;

/// The PN511 sequence of the field sync.
pub const PN511: [u8; 511] = [
    0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 1, 1, 0,
    0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0, 1, 1, 1, 0, 1,
    0, 1, 1, 1, 1, 1, 0, 1, 0, 0, 1, 1, 0, 1, 0, 1, 0, 0, 1, 1, 1, 0, 1, 1, 0, 0, 1, 1, 1, 0, 1, 0,
    0, 1, 0, 0, 0, 1, 0, 1, 1, 0, 0, 0, 1, 1, 1, 1, 0, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 1, 1, 1,
    1, 1, 0, 0, 1, 1, 1, 1, 0, 1, 0, 1, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1,
    0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0,
    1, 1, 0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0,
    0, 0, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 0, 0, 1, 0, 0, 1, 1, 1, 0,
    0, 1, 1, 1, 0, 0, 0, 1, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 0, 0, 1, 1, 1, 1, 1, 0, 1, 1,
    0, 0, 0, 1, 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0, 0, 1, 1, 0, 1, 1, 0, 1, 0, 1, 1, 1, 0, 1, 1, 0, 1,
    1, 0, 0, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0, 1, 1,
    1, 0, 0, 1, 0, 1, 1, 1, 1, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 0, 0, 0, 1, 0, 0, 1, 1, 0, 1,
    1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 0, 1, 1, 1, 1, 0, 0, 0, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0,
    1, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 1, 0, 1, 0, 1, 0,
    1, 1, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0, 0, 0, 1, 1, 1, 0, 1, 1, 1, 0, 0, 0, 0, 1, 0, 1, 1, 0, 1,
    0, 0, 0, 0, 0, 1, 1, 0, 1, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0,
];
/// The PN63 sequence of the field sync (three times, the middle one inverted in even fields).
pub const PN63: [u8; 63] = [
    1, 1, 1, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0, 1, 1, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 1, 0, 1, 1, 1, 1,
    1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 1, 1, 0, 1, 0, 0, 0,
];

/// Symbol 0..7 to its level -7..+7.
#[inline]
pub fn level_of(sym: u8) -> f32 {
    (2 * sym as i32 - 7) as f32
}

/// The 832 symbols (0..7) of a field sync segment. `field2` inverts the middle PN63; `prev12` are the last 12 symbols
/// of the data segment before it.
pub fn field_sync_symbols(field2: bool, prev12: &[u8; 12]) -> [u8; SEG_SYMS] {
    const BIN: [u8; 2] = [1, 6]; // -5 / +5
    let mut p = [0u8; SEG_SYMS];
    let mut i = 0;
    let mut put = |p: &mut [u8; SEG_SYMS], v: u8| {
        p[i] = v;
        i += 1;
    };
    for b in [1, 0, 0, 1] {
        put(&mut p, BIN[b]);
    }
    for &b in PN511.iter() {
        put(&mut p, BIN[b as usize]);
    }
    for &b in PN63.iter() {
        put(&mut p, BIN[b as usize]);
    }
    for &b in PN63.iter() {
        put(&mut p, BIN[(b ^ field2 as u8) as usize]);
    }
    for &b in PN63.iter() {
        put(&mut p, BIN[b as usize]);
    }
    // VSB mode (8-VSB): 0000 1010 0101 1111 0101 1010
    const MODE: [u8; 24] = [
        0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 0, 1, 1, 1, 1, 1, 0, 1, 0, 1, 1, 0, 1, 0,
    ];
    for &b in MODE.iter() {
        put(&mut p, BIN[b as usize]);
    }
    for j in 0..92 {
        put(&mut p, BIN[PN63[j % 63] as usize]);
    }
    for &s in prev12.iter() {
        put(&mut p, s);
    }
    p
}

/// The levels of a field sync segment whose last 12 symbols are unknown (left at 0).
pub fn field_sync_levels(field2: bool) -> [f32; SEG_SYMS] {
    let s = field_sync_symbols(field2, &[0; 12]);
    let mut l = [0f32; SEG_SYMS];
    for (o, &v) in l.iter_mut().zip(s.iter()) {
        *o = level_of(v);
    }
    l
}

// ---------------------------------------------------------------- randomiser
/// Energy dispersal: the LFSR restarts at the first data segment of every field.
#[derive(Clone)]
pub struct Randomizer {
    state: u32,
}

impl Default for Randomizer {
    fn default() -> Self {
        Self::new()
    }
}

impl Randomizer {
    pub fn new() -> Self {
        Randomizer { state: 0x018f }
    }
    pub fn reset(&mut self) {
        self.state = 0x018f;
    }
    /// XOR with the sequence (the same to scramble and to descramble).
    pub fn apply(&mut self, data: &mut [u8]) {
        for b in data.iter_mut() {
            let st = self.state;
            let mut o = 0u8;
            for (mask, bit) in [
                (0x8000, 0x01),
                (0x2000, 0x02),
                (0x1000, 0x04),
                (0x0200, 0x08),
                (0x0020, 0x10),
                (0x0010, 0x20),
                (0x0008, 0x40),
                (0x0004, 0x80),
            ] {
                if st & mask != 0 {
                    o |= bit;
                }
            }
            *b ^= o;
            self.state = if st & 1 != 0 {
                ((st ^ 0xa638) >> 1) | 0x8000
            } else {
                st >> 1
            };
        }
    }
}

// ---------------------------------------------------------------- byte interleaver
#[derive(Clone, Default)]
struct Fifo {
    v: Vec<u8>,
    pos: usize,
}

impl Fifo {
    fn new(n: usize) -> Self {
        Fifo {
            v: vec![0; n],
            pos: 0,
        }
    }
    #[inline]
    fn stuff(&mut self, b: u8) -> u8 {
        if self.v.is_empty() {
            return b;
        }
        let r = self.v[self.pos];
        self.v[self.pos] = b;
        self.pos += 1;
        if self.pos >= self.v.len() {
            self.pos = 0;
        }
        r
    }
}

/// The convolutional byte interleaver (52 branches, steps of 4 bytes). Interleaver and de-interleaver (with an
/// alignment delay of 156 bytes) together delay the stream by exactly 52 segments.
#[derive(Clone)]
pub struct ByteInterleaver {
    inverse: bool,
    comm: usize,
    fifo: Vec<Fifo>,
    align: Fifo,
}

impl ByteInterleaver {
    pub fn new(inverse: bool) -> Self {
        let fifo = (0..INTERLEAVE)
            .map(|c| {
                Fifo::new(if inverse {
                    (INTERLEAVE - 1 - c) * 4
                } else {
                    c * 4
                })
            })
            .collect();
        ByteInterleaver {
            inverse,
            comm: 0,
            fifo,
            align: Fifo::new(if inverse { 156 } else { 0 }),
        }
    }
    pub fn reset(&mut self) {
        *self = ByteInterleaver::new(self.inverse);
    }
    /// At the first data segment of every field.
    pub fn sync_commutator(&mut self) {
        self.comm = 0;
    }
    pub fn process(&mut self, inp: &[u8], out: &mut [u8]) {
        for (o, &b) in out.iter_mut().zip(inp.iter()) {
            let v = self.fifo[self.comm].stuff(b);
            self.comm += 1;
            if self.comm >= INTERLEAVE {
                self.comm = 0;
            }
            *o = if self.inverse { self.align.stuff(v) } else { v };
        }
    }
}

// ---------------------------------------------------------------- trellis
/// One encoder: next state and output symbol for (state << 2) + dibit. 8 states (with the pre-coder bit).
const TR_NEXT: [u8; 32] = [
    0, 1, 4, 5, 2, 3, 6, 7, 1, 0, 5, 4, 3, 2, 7, 6, 4, 5, 0, 1, 6, 7, 2, 3, 5, 4, 1, 0, 7, 6, 3, 2,
];
const TR_OUT: [u8; 32] = [
    0, 2, 4, 6, 1, 3, 5, 7, 0, 2, 4, 6, 1, 3, 5, 7, 4, 6, 0, 2, 5, 7, 1, 3, 4, 6, 0, 2, 5, 7, 1, 3,
];

/// Where each trellis symbol of a 12-segment block comes from: per encoder, the symbol position inside the block
/// (all 832 symbols of each segment counted) and the byte index / bit shift of the dibit it carries.
pub struct TrellisMap {
    pub sym_pos: Vec<[u16; PER_ENC]>,
    pub byte_idx: Vec<[u16; PER_ENC]>,
    pub shift: Vec<[u8; PER_ENC]>,
}

impl TrellisMap {
    fn build() -> Self {
        let mut t = TrellisMap {
            sym_pos: vec![[0; PER_ENC]; NUM_ENC],
            byte_idx: vec![[0; PER_ENC]; NUM_ENC],
            shift: vec![[0; PER_ENC]; NUM_ENC],
        };
        let inp = 12 * SEG_BYTES;
        let mut encoder = NUM_ENC - 4;
        let mut skip = false;
        let mut outpos = 0usize;
        let mut next_seg = 0usize;
        let mut buf_byte = [0usize; NUM_ENC];
        let mut cnt = [0usize; NUM_ENC];
        let mut chunk = 0;
        while chunk < inp {
            if outpos >= next_seg {
                encoder = (encoder + 4) % NUM_ENC;
                skip = true;
            }
            for i in 0..NUM_ENC {
                buf_byte[encoder] = chunk + i;
                encoder = (encoder + 1) % NUM_ENC;
            }
            for shift in [6u8, 4, 2, 0] {
                if outpos >= next_seg {
                    outpos += 4;
                    next_seg = outpos + 828;
                    if !skip {
                        encoder = (encoder + 4) % NUM_ENC;
                    }
                    skip = false;
                }
                for _ in 0..NUM_ENC {
                    let k = cnt[encoder];
                    cnt[encoder] += 1;
                    t.sym_pos[encoder][k] = outpos as u16;
                    t.byte_idx[encoder][k] = buf_byte[encoder] as u16;
                    t.shift[encoder][k] = shift;
                    outpos += 1;
                    encoder = (encoder + 1) % NUM_ENC;
                }
            }
            chunk += NUM_ENC;
        }
        t
    }
}

/// The trellis map (built once).
pub fn trellis_map() -> &'static TrellisMap {
    static M: std::sync::OnceLock<TrellisMap> = std::sync::OnceLock::new();
    M.get_or_init(TrellisMap::build)
}

// ---------------------------------------------------------------- field encoder
/// One data field (transmit): 312 transport packets (188 bytes, sync byte first) to 313 * 832 symbols (0..7), field
/// sync first.
pub struct FieldEncoder {
    il: ByteInterleaver,
    enc_state: [u8; NUM_ENC],
    last12: [u8; 12],
}

impl Default for FieldEncoder {
    fn default() -> Self {
        Self::new()
    }
}

impl FieldEncoder {
    pub fn new() -> Self {
        FieldEncoder {
            il: ByteInterleaver::new(false),
            enc_state: [0; NUM_ENC],
            last12: [0; 12],
        }
    }

    /// `ts`: 312 * 188 bytes. `field2` selects the polarity of the field sync. `symbols`: FIELD_SYMS entries.
    pub fn encode(&mut self, ts: &[u8], field2: bool, symbols: &mut [u8]) {
        if ts.len() < DATA_SEGS * TS_BYTES || symbols.len() < FIELD_SYMS {
            return;
        }
        let mut rnd = Randomizer::new();
        let mut rs = vec![0u8; DATA_SEGS * SEG_BYTES];
        let mut il = vec![0u8; DATA_SEGS * SEG_BYTES];
        for p in 0..DATA_SEGS {
            let mut m = [0u8; 187];
            m.copy_from_slice(&ts[p * TS_BYTES + 1..(p + 1) * TS_BYTES]);
            rnd.apply(&mut m);
            RS.encode(&m, &mut rs[p * SEG_BYTES..(p + 1) * SEG_BYTES]);
        }
        self.il.sync_commutator();
        self.il.process(&rs, &mut il);
        symbols[..SEG_SYMS].copy_from_slice(&field_sync_symbols(field2, &self.last12));
        let tm = trellis_map();
        for blk in 0..DATA_SEGS / 12 {
            let out = &mut symbols[(1 + blk * 12) * SEG_SYMS..(13 + blk * 12) * SEG_SYMS];
            for s in 0..12 {
                out[s * SEG_SYMS..s * SEG_SYMS + 4].copy_from_slice(&[6, 1, 1, 6]);
            }
            let inp = &il[blk * 12 * SEG_BYTES..(blk + 1) * 12 * SEG_BYTES];
            for e in 0..NUM_ENC {
                let mut st = self.enc_state[e];
                for k in 0..PER_ENC {
                    let dibit = (inp[tm.byte_idx[e][k] as usize] >> tm.shift[e][k]) & 3;
                    let idx = ((st << 2) + dibit) as usize;
                    st = TR_NEXT[idx];
                    out[tm.sym_pos[e][k] as usize] = TR_OUT[idx];
                }
                self.enc_state[e] = st;
            }
        }
        let tail = (FIELD_SEGS - 1) * SEG_SYMS + SEG_SYMS - 12;
        self.last12.copy_from_slice(&symbols[tail..tail + 12]);
    }
}

// ---------------------------------------------------------------- field decoder
/// Reed-Solomon results of one field.
#[derive(Clone, Copy, Default, Debug)]
pub struct FieldStats {
    pub segments: u32,
    pub rs_clean: u32,
    pub rs_corrected: u32,
    pub rs_failed: u32,
    pub bytes_corrected: u32,
}

/// Incoming transitions of every state: source state, input dibit and the symbol sent (four per state).
struct VitTab {
    from: [[u8; 4]; 8],
    inp: [[u8; 4]; 8],
    sym: [[u8; 4]; 8],
}

const VIT: VitTab = {
    let mut t = VitTab {
        from: [[0; 4]; 8],
        inp: [[0; 4]; 8],
        sym: [[0; 4]; 8],
    };
    let mut cnt = [0usize; 8];
    let mut s = 0;
    while s < 8 {
        let mut u = 0;
        while u < 4 {
            let ns = TR_NEXT[s * 4 + u] as usize;
            t.from[ns][cnt[ns]] = s as u8;
            t.inp[ns][cnt[ns]] = u as u8;
            t.sym[ns][cnt[ns]] = TR_OUT[s * 4 + u];
            cnt[ns] += 1;
            u += 1;
        }
        s += 1;
    }
    t
};

/// Viterbi decoding of the twelve encoders side by side. `xt[t * 12 + l]`: the level of encoder l at step t.
/// `dec[(t * 8 + ns) * 12 + l]`: the winning incoming transition. Returns the best end state per lane.
fn viterbi_lanes(xt: &[f32], n: usize, dec: &mut [u8]) -> [usize; NUM_ENC] {
    const L: usize = NUM_ENC;
    let mut pm = [[0f32; L]; 8];
    for t in 0..n {
        let xv: &[f32; L] = xt[t * L..t * L + L].try_into().unwrap_or(&[0.0; L]);
        let mut d = [[0f32; L]; 8];
        for (s, ds) in d.iter_mut().enumerate() {
            let lv = (2 * s as i32 - 7) as f32;
            for l in 0..L {
                let v = xv[l] - lv;
                ds[l] = v * v;
            }
        }
        let dp = &mut dec[t * 8 * L..(t + 1) * 8 * L];
        let mut nm = [[0f32; L]; 8];
        let mut mn = [1e30f32; L];
        for ns in 0..8 {
            let p0 = &pm[VIT.from[ns][0] as usize];
            let p1 = &pm[VIT.from[ns][1] as usize];
            let p2 = &pm[VIT.from[ns][2] as usize];
            let p3 = &pm[VIT.from[ns][3] as usize];
            let d0 = &d[VIT.sym[ns][0] as usize];
            let d1 = &d[VIT.sym[ns][1] as usize];
            let d2 = &d[VIT.sym[ns][2] as usize];
            let d3 = &d[VIT.sym[ns][3] as usize];
            for l in 0..L {
                let m0 = p0[l] + d0[l];
                let m1 = p1[l] + d1[l];
                let m2 = p2[l] + d2[l];
                let m3 = p3[l] + d3[l];
                let b01 = m1 < m0;
                let b23 = m3 < m2;
                let a = if b01 { m1 } else { m0 };
                let c = if b23 { m3 } else { m2 };
                let cw = c < a;
                let v = if cw { c } else { a };
                nm[ns][l] = v;
                dp[ns * L + l] = if cw { 2 + b23 as u8 } else { b01 as u8 };
                mn[l] = if v < mn[l] { v } else { mn[l] };
            }
        }
        for s in 0..8 {
            for l in 0..L {
                pm[s][l] = nm[s][l] - mn[l];
            }
        }
    }
    let mut fin = [0usize; L];
    for (l, f) in fin.iter_mut().enumerate() {
        let mut st = 0;
        for s in 1..8 {
            if pm[s][l] < pm[st][l] {
                st = s;
            }
        }
        *f = st;
    }
    fin
}

/// One data field (receive): soft symbol levels in, transport packets out.
#[derive(Clone)]
pub struct FieldDecoder {
    dil: ByteInterleaver,
    rnd: Randomizer,
    warm: usize,
    xt: Vec<f32>,
    dec: Vec<u8>,
}

impl Default for FieldDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl FieldDecoder {
    pub fn new() -> Self {
        FieldDecoder {
            dil: ByteInterleaver::new(true),
            rnd: Randomizer::new(),
            warm: DELAY_SEGS,
            xt: Vec::new(),
            dec: Vec::new(),
        }
    }

    /// The de-interleaver and randomiser state (without the scratch buffers), for a second try of a field.
    pub fn save(&self) -> (ByteInterleaver, Randomizer, usize) {
        (self.dil.clone(), self.rnd.clone(), self.warm)
    }

    pub fn restore(&mut self, s: (ByteInterleaver, Randomizer, usize)) {
        self.dil = s.0;
        self.rnd = s.1;
        self.warm = s.2;
    }

    /// After losing field sync: flush the de-interleaver.
    pub fn reset(&mut self) {
        self.dil.reset();
        self.rnd.reset();
        self.warm = DELAY_SEGS;
    }

    /// `levels`: FIELD_SYMS soft values around -7..+7 (the field sync segment is skipped). Appends up to 312 packets
    /// (188 bytes, 0x47 first) and whether each passed Reed-Solomon to `out`. `symbols_out` (FIELD_SYMS entries,
    /// optional) gets the symbols of the decoded trellis path for the data segments.
    pub fn decode(
        &mut self,
        levels: &[f32],
        out: &mut Vec<([u8; TS_BYTES], bool)>,
        st: &mut FieldStats,
        mut symbols_out: Option<&mut [u8]>,
    ) -> usize {
        if levels.len() < FIELD_SYMS {
            return 0;
        }
        let tm = trellis_map();
        let per = 26 * PER_ENC;
        self.xt.resize(per * NUM_ENC, 0.0);
        self.dec.resize(per * 8 * NUM_ENC, 0);
        for blk in 0..26 {
            let src = &levels[(1 + blk * 12) * SEG_SYMS..];
            for e in 0..NUM_ENC {
                let sp = &tm.sym_pos[e];
                for k in 0..PER_ENC {
                    let v = src[sp[k] as usize];
                    self.xt[(blk * PER_ENC + k) * NUM_ENC + e] = if v.is_finite() {
                        v.clamp(-20.0, 20.0)
                    } else {
                        0.0
                    };
                }
            }
        }
        let mut state = viterbi_lanes(&self.xt, per, &mut self.dec);
        let mut bytes = vec![0u8; DATA_SEGS * SEG_BYTES];
        for t in (0..per).rev() {
            let blk = t / PER_ENC;
            let k = t % PER_ENC;
            let dp = &self.dec[t * 8 * NUM_ENC..(t + 1) * 8 * NUM_ENC];
            for e in 0..NUM_ENC {
                let ns = state[e];
                let j = (dp[ns * NUM_ENC + e] & 3) as usize;
                let dibit = VIT.inp[ns][j];
                if let Some(so) = symbols_out.as_deref_mut()
                    && so.len() >= FIELD_SYMS
                {
                    so[(1 + blk * 12) * SEG_SYMS + tm.sym_pos[e][k] as usize] = VIT.sym[ns][j];
                }
                let sh = tm.shift[e][k];
                let b = &mut bytes[blk * 12 * SEG_BYTES + tm.byte_idx[e][k] as usize];
                *b = (*b & !(3 << sh)) | (dibit << sh);
                state[e] = VIT.from[ns][j] as usize;
            }
        }
        self.dil.sync_commutator();
        let mut de = vec![0u8; bytes.len()];
        self.dil.process(&bytes, &mut de);
        let mut written = 0;
        for j in 0..DATA_SEGS {
            if self.warm > 0 {
                self.warm -= 1;
                continue;
            }
            let mut blk = [0u8; SEG_BYTES];
            blk.copy_from_slice(&de[j * SEG_BYTES..(j + 1) * SEG_BYTES]);
            let r = RS.decode(&mut blk, true);
            st.segments += 1;
            match r {
                0 => st.rs_clean += 1,
                r if r > 0 => {
                    st.rs_corrected += 1;
                    st.bytes_corrected += r as u32;
                }
                _ => st.rs_failed += 1,
            }
            if j == DELAY_SEGS {
                self.rnd.reset(); // the packet that was first in its field
            }
            let mut p = [0u8; TS_BYTES];
            p[0] = 0x47;
            p[1..].copy_from_slice(&blk[..187]);
            self.rnd.apply(&mut p[1..]);
            if r < 0 {
                p[1] |= 0x80;
            }
            out.push((p, r >= 0));
            written += 1;
        }
        written
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn field_round_trip() {
        let mut enc = FieldEncoder::new();
        let mut dec = FieldDecoder::new();
        let mut sent = Vec::new();
        let mut got = Vec::new();
        let mut sym = vec![0u8; FIELD_SYMS];
        let mut lv = vec![0f32; FIELD_SYMS];
        let mut seed = 1u32;
        for f in 0..4 {
            let mut ts = vec![0u8; DATA_SEGS * TS_BYTES];
            for p in 0..DATA_SEGS {
                ts[p * TS_BYTES] = 0x47;
                for b in &mut ts[p * TS_BYTES + 1..(p + 1) * TS_BYTES] {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    *b = (seed >> 24) as u8;
                }
                ts[p * TS_BYTES + 1] &= 0x7F;
                sent.push(ts[p * TS_BYTES..(p + 1) * TS_BYTES].to_vec());
            }
            enc.encode(&ts, f & 1 == 1, &mut sym);
            for (l, &s) in lv.iter_mut().zip(sym.iter()) {
                *l = level_of(s) + 0.3;
            }
            let mut st = FieldStats::default();
            dec.decode(&lv, &mut got, &mut st, None);
            assert_eq!(st.rs_failed, 0);
        }
        assert_eq!(got.len(), 4 * DATA_SEGS - DELAY_SEGS);
        for (i, (p, ok)) in got.iter().enumerate() {
            assert!(ok);
            assert_eq!(&p[..], &sent[i][..], "packet {i}");
        }
    }
}
