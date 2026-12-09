// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Reed-Solomon over GF(2^m) (Berlekamp-Massey, Chien, Forney).

/// Reed-Solomon over GF(2^m). Code words are highest degree first: data then parity.
#[derive(Debug, Clone)]
pub struct ReedSolomon {
    n: usize,
    k: usize,
    fcr: u32,
    prim: u32,
    nn: usize,
    ok: bool,
    exp: Vec<u32>,
    log: Vec<i32>,
    gen_poly: Vec<u32>,
}

fn gcd(a: usize, b: usize) -> usize {
    if b == 0 { a } else { gcd(b, a % b) }
}

impl ReedSolomon {
    pub fn new(m: u32, poly: u32, n: usize, k: usize, fcr: u32, prim: u32) -> Self {
        let nn = if (2..=12).contains(&m) {
            (1usize << m) - 1
        } else {
            0
        };
        let mut rs = ReedSolomon {
            n,
            k,
            fcr,
            prim,
            nn,
            ok: false,
            exp: Vec::new(),
            log: Vec::new(),
            gen_poly: Vec::new(),
        };
        if nn == 0 || n > nn || k < 1 || k >= n || prim < 1 || gcd(prim as usize, nn) != 1 {
            return rs;
        }
        rs.exp = vec![0; nn * 2 + 2];
        rs.log = vec![-1; nn + 1];
        let mut x: u32 = 1;
        for i in 0..nn {
            if rs.log[x as usize] >= 0 {
                return rs; // repeats: not primitive
            }
            rs.exp[i] = x;
            rs.log[x as usize] = i as i32;
            x <<= 1;
            if x & (1 << m) != 0 {
                x ^= poly;
            }
            x &= (1 << m) - 1;
            if x == 0 {
                return rs;
            }
        }
        if x != 1 {
            return rs;
        }
        for i in nn..rs.exp.len() {
            rs.exp[i] = rs.exp[i - nn];
        }
        let nk = n - k;
        let mut g = vec![0u32; nk + 1];
        g[0] = 1;
        for i in 0..nk {
            let root = rs.exp[((fcr as usize + i) * prim as usize) % nn];
            for j in (1..=i + 1).rev() {
                g[j] = g[j - 1] ^ rs.mul(g[j], root);
            }
            g[0] = rs.mul(g[0], root);
        }
        rs.gen_poly = g;
        rs.ok = true;
        rs
    }

    pub fn valid(&self) -> bool {
        self.ok
    }

    fn mul(&self, a: u32, b: u32) -> u32 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[(self.log[a as usize] + self.log[b as usize]) as usize]
        }
    }

    fn pw(&self, e: i64) -> u32 {
        self.exp[e.rem_euclid(self.nn as i64) as usize]
    }

    fn inv(&self, a: u32) -> u32 {
        self.exp[(self.nn - self.log[a as usize] as usize) % self.nn]
    }

    /// `data.len() <= k` (shortened); returns data + parity.
    pub fn encode(&self, data: &[u32]) -> Vec<u32> {
        let nk = self.n - self.k;
        let mut r = vec![0u32; nk];
        if self.ok {
            for &dv in data {
                let fb = (dv & self.nn as u32) ^ r[0];
                for j in 0..nk - 1 {
                    r[j] = r[j + 1] ^ self.mul(fb, self.gen_poly[nk - 1 - j]);
                }
                r[nk - 1] = self.mul(fb, self.gen_poly[0]);
            }
        }
        let mut cw = data.to_vec();
        cw.extend(r);
        cw
    }

    fn syndromes(&self, cw: &[u32]) -> Vec<u32> {
        let nk = self.n - self.k;
        (0..nk)
            .map(|j| {
                let root = self.pw((self.fcr as i64 + j as i64) * self.prim as i64);
                cw.iter()
                    .fold(0, |s, &c| self.mul(s, root) ^ (c & self.nn as u32))
            })
            .collect()
    }

    /// In place; `cw.len()` = data + n - k. Returns the corrected symbols, or None.
    pub fn decode(&self, cw: &mut [u32]) -> Option<usize> {
        if !self.ok {
            return None;
        }
        let nk = self.n - self.k;
        let l = cw.len();
        if l <= nk || l > self.n {
            return None;
        }
        let s = self.syndromes(cw);
        if s.iter().all(|&x| x == 0) {
            return Some(0);
        }
        // Berlekamp-Massey
        let mut lam = vec![1u32];
        let mut bb = vec![1u32];
        let (mut ldeg, mut mm, mut b) = (0usize, 1usize, 1u32);
        for r in 0..nk {
            let mut dd = s[r];
            for i in 1..=ldeg.min(lam.len() - 1) {
                dd ^= self.mul(lam[i], s[r - i]);
            }
            if dd == 0 {
                mm += 1;
                continue;
            }
            let coef = self.mul(dd, self.inv(b));
            let t = lam.clone();
            if lam.len() < bb.len() + mm {
                lam.resize(bb.len() + mm, 0);
            }
            for (i, &bv) in bb.iter().enumerate() {
                lam[i + mm] ^= self.mul(coef, bv);
            }
            if 2 * ldeg <= r {
                ldeg = r + 1 - ldeg;
                bb = t;
                b = dd;
                mm = 1;
            } else {
                mm += 1;
            }
        }
        while lam.len() > 1 && *lam.last()? == 0 {
            lam.pop();
        }
        let nerr = lam.len() - 1;
        if nerr != ldeg || nerr == 0 || 2 * nerr > nk {
            return None;
        }
        // Chien search over the positions that exist
        let mut where_ = Vec::new();
        for i in 0..l {
            let p = (l - 1 - i) as i64;
            let xinv = self.pw(-p * self.prim as i64);
            let (mut v, mut xp) = (0, 1);
            for &c in &lam {
                v ^= self.mul(c, xp);
                xp = self.mul(xp, xinv);
            }
            if v == 0 {
                where_.push(i);
            }
        }
        if where_.len() != nerr {
            return None;
        }
        // Forney
        let mut om = vec![0u32; nk];
        for (i, &lv) in lam.iter().enumerate() {
            for j in 0..nk {
                if i + j < nk {
                    om[i + j] ^= self.mul(lv, s[j]);
                }
            }
        }
        for &i in &where_ {
            let p = (l - 1 - i) as i64;
            let xinv = self.pw(-p * self.prim as i64);
            let (mut o, mut xp) = (0, 1);
            for &c in &om {
                o ^= self.mul(c, xp);
                xp = self.mul(xp, xinv);
            }
            let mut dl = 0;
            xp = 1;
            let x2 = self.mul(xinv, xinv);
            for j in (1..lam.len()).step_by(2) {
                dl ^= self.mul(lam[j], xp);
                xp = self.mul(xp, x2);
            }
            if dl == 0 {
                return None;
            }
            let mut e = self.mul(o, self.inv(dl));
            e = self.mul(e, self.pw(p * self.prim as i64 * (1 - self.fcr as i64)));
            cw[i] ^= e;
        }
        if self.syndromes(cw).iter().any(|&x| x != 0) {
            return None;
        }
        Some(nerr)
    }
}
