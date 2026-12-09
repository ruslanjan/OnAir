// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl KeyerMode {
    pub const ALL: [KeyerMode; 5] = [
        KeyerMode::Straight,
        KeyerMode::IambicA,
        KeyerMode::IambicB,
        KeyerMode::Ultimatic,
        KeyerMode::Bug,
    ];
    pub fn name(self) -> &'static str {
        match self {
            KeyerMode::Straight => "Straight key",
            KeyerMode::IambicA => "Iambic A",
            KeyerMode::IambicB => "Iambic B",
            KeyerMode::Ultimatic => "Ultimatic",
            KeyerMode::Bug => "Bug",
        }
    }
}

impl Default for KeyerCfg {
    fn default() -> Self {
        KeyerCfg {
            mode: KeyerMode::IambicB,
            wpm: 20.0,
            weight: 50.0,
            swap: false,
            dash_ratio: 3.0,
        }
    }
}

impl KeyerCfg {
    pub(super) fn dot(&self) -> f64 {
        1200.0 / self.wpm.clamp(5.0, 60.0)
    }
    /// (dot, weight shift, dash ratio)
    fn shape(&self) -> (f64, f64, f64) {
        let dot = self.dot();
        let w = self.weight.clamp(25.0, 75.0);
        (
            dot,
            dot * (w - 50.0) / 50.0,
            self.dash_ratio.clamp(2.5, 4.5),
        )
    }
}

impl CwKeyer {
    pub fn new(c: KeyerCfg) -> Self {
        CwKeyer {
            c,
            dit: false,
            dah: false,
            dit_mem: false,
            dah_mem: false,
            squeeze_seen: false,
            cur: El::None,
            last_pressed: El::None,
            el_end: 0.0,
            sp_end: 0.0,
            in_el: false,
            now: 0.0,
            key: false,
            edges: Vec::new(),
        }
    }
    pub fn config(&mut self) -> &mut KeyerCfg {
        &mut self.c
    }
    pub fn dot_ms(&self) -> f64 {
        self.c.dot()
    }
    pub fn key_down(&self) -> bool {
        self.key
    }
    /// The edges since the last call.
    pub fn take_edges(&mut self) -> Vec<KeyEdge> {
        std::mem::take(&mut self.edges)
    }
    pub fn reset(&mut self) {
        self.dit = false;
        self.dah = false;
        self.dit_mem = false;
        self.dah_mem = false;
        self.squeeze_seen = false;
        self.cur = El::None;
        self.last_pressed = El::None;
        self.in_el = false;
        if self.key {
            self.edge(self.now, false);
        }
        self.edges.clear();
    }

    fn edge(&mut self, ms: f64, down: bool) {
        if down == self.key {
            return;
        }
        self.key = down;
        self.edges.push(KeyEdge { ms, down });
    }

    fn start_element(&mut self, ms: f64, e: El) {
        let (dot, d, ratio) = self.c.shape();
        self.cur = e;
        self.in_el = true;
        self.el_end = ms + if e == El::Dit { dot } else { ratio * dot } + d;
        self.sp_end = self.el_end + dot - d;
        if e == El::Dit {
            self.dit_mem = false;
        } else {
            self.dah_mem = false;
        }
        // a squeeze at the start: the other paddle is already down (iambic B remembers it)
        self.squeeze_seen = self.dit && self.dah;
        if self.c.mode == KeyerMode::IambicB && self.squeeze_seen {
            if e == El::Dit {
                self.dah_mem = true;
            } else {
                self.dit_mem = true;
            }
        }
        self.edge(ms, true);
    }

    fn next_element(&mut self) -> El {
        use El::*;
        // a squeeze from idle starts with the paddle pressed first (the one not pressed last)
        let prev = if self.cur != None {
            self.cur
        } else if self.last_pressed == Dit {
            Dah
        } else {
            Dit
        };
        let other = |p: El| if p == Dit { Dah } else { Dit };
        let (dit, dah) = (self.dit, self.dah);
        let n = match self.c.mode {
            KeyerMode::IambicA => {
                if dit && dah {
                    other(prev)
                } else if dit {
                    Dit
                } else if dah {
                    Dah
                } else {
                    None
                }
            }
            KeyerMode::IambicB => {
                if dit && dah {
                    other(prev)
                } else if prev == Dit && self.dah_mem {
                    Dah
                } else if (prev == Dah && self.dit_mem) || dit {
                    Dit
                } else if dah {
                    Dah
                } else if self.dit_mem {
                    Dit
                } else if self.dah_mem {
                    Dah
                } else {
                    None
                }
            }
            KeyerMode::Ultimatic => {
                if dit && dah {
                    if self.last_pressed == Dah { Dah } else { Dit }
                } else if dit {
                    Dit
                } else if dah || (prev == Dit && self.dah_mem) {
                    Dah
                } else if prev == Dah && self.dit_mem {
                    Dit
                } else {
                    None
                }
            }
            KeyerMode::Bug => {
                if dit {
                    Dit
                } else {
                    None
                }
            }
            KeyerMode::Straight => None,
        };
        if n == None {
            self.dit_mem = false;
            self.dah_mem = false;
        }
        n
    }

    /// Moves the keyer's clock on to `ms` (call it often, for example every 1 ms or at each audio block).
    pub fn run(&mut self, ms: f64) {
        if self.c.mode == KeyerMode::Straight {
            self.now = self.now.max(ms);
            return;
        }
        while self.now < ms || (!self.in_el && self.now <= ms) {
            if !self.in_el {
                let n = self.next_element();
                if n == El::None {
                    self.cur = El::None;
                    self.now = self.now.max(ms);
                    break;
                }
                self.start_element(self.now, n);
                continue;
            }
            if self.key && ms >= self.el_end {
                self.edge(self.el_end, false);
            }
            if ms >= self.sp_end {
                self.in_el = false;
                self.now = self.sp_end;
                continue;
            }
            self.now = ms;
            break;
        }
    }

    /// The paddle contacts at `ms` (before the swap).
    pub fn paddles(&mut self, ms: f64, dit_in: bool, dah_in: bool) {
        self.run(ms);
        let (d, a) = if self.c.swap {
            (dah_in, dit_in)
        } else {
            (dit_in, dah_in)
        };
        if d && !self.dit {
            self.last_pressed = El::Dit;
        }
        if a && !self.dah {
            self.last_pressed = El::Dah;
        }
        if self.c.mode == KeyerMode::Bug {
            // the dah paddle is a straight key
            self.dit = d;
            if a != self.dah {
                self.dah = a;
                if !self.in_el {
                    self.edge(ms, a);
                }
            }
            if !self.in_el && !self.dah {
                self.now = ms;
                self.run(ms);
            }
            return;
        }
        if self.in_el && self.c.mode != KeyerMode::IambicA {
            // memories: the opposite paddle pressed during the element or its gap
            if self.cur == El::Dit && a && !self.dah {
                self.dah_mem = true;
            }
            if self.cur == El::Dah && d && !self.dit {
                self.dit_mem = true;
            }
        }
        self.dit = d;
        self.dah = a;
        if self.dit && self.dah {
            self.squeeze_seen = true;
        }
        if !self.in_el {
            self.now = ms;
            self.run(ms);
        }
    }

    /// A straight key at `ms`.
    pub fn straight(&mut self, ms: f64, down: bool) {
        self.run(ms);
        if self.c.mode == KeyerMode::Straight {
            self.edge(ms, down);
        }
    }
}

/// The edges as keyed audio at `rate` (raised-cosine edges of `rise_ms`, no clicks), from 10 ms before the first edge to 50 ms after
/// the last.
pub fn keyer_audio(e: &[KeyEdge], hz: f64, rate: f64, rise_ms: f64) -> Vec<f32> {
    let (Some(first), Some(last)) = (e.first(), e.last()) else {
        return Vec::new();
    };
    let t0 = first.ms - 10.0;
    let t1 = last.ms + 50.0;
    let n = ((t1 - t0) / 1000.0 * rate).max(0.0) as usize;
    let mut a = vec![0f32; n];
    let rise = rise_ms.max(1.0) / 1000.0 * rate;
    let mut k = 0;
    let mut down = false;
    let (mut edge_at, mut g0, mut g) = (-1e18, 0.0, 0.0);
    let pi = std::f64::consts::PI;
    for (i, out) in a.iter_mut().enumerate() {
        let t = t0 + i as f64 * 1000.0 / rate;
        while k < e.len() && e[k].ms <= t {
            down = e[k].down;
            edge_at = i as f64;
            g0 = g;
            k += 1;
        }
        let x = ((i as f64 - edge_at) / rise).min(1.0);
        let r = 0.5 - 0.5 * (pi * x).cos();
        g = if down {
            g0 + (1.0 - g0) * r
        } else {
            g0 * (1.0 - r)
        };
        *out = (g * (2.0 * pi * hz * i as f64 / rate).sin()) as f32;
    }
    a
}

/// The text as the keyer sends it (a word gap for spaces), from `start_ms`: the "send memory" path.
pub fn keyer_text(text: &str, c: &KeyerCfg, start_ms: f64) -> Vec<KeyEdge> {
    let (dot, d, ratio) = c.shape();
    let mut t = start_ms;
    let mut e = Vec::new();
    let mut any = false;
    for tok in tokenize(text) {
        if tok == " " {
            if any {
                t += 4.0 * dot;
            }
            continue;
        }
        let code = encode_symbol(&tok).as_bytes();
        for (i, &ch) in code.iter().enumerate() {
            e.push(KeyEdge { ms: t, down: true });
            t += if ch == b'-' { ratio * dot } else { dot } + d;
            e.push(KeyEdge { ms: t, down: false });
            t += if i + 1 < code.len() { dot } else { 3.0 * dot } - d;
        }
        any |= !code.is_empty();
    }
    e
}

/// The edges back to text with the timing decoder; also the speed it read (WPM).
pub fn keyer_decode(e: &[KeyEdge]) -> (String, f64) {
    let mut tm = Timing::new();
    for w in e.windows(2) {
        let ms = w[1].ms - w[0].ms;
        if w[0].down && !w[1].down {
            tm.mark(ms);
        } else if !w[0].down && w[1].down {
            tm.space(ms);
        }
    }
    tm.idle(5000.0);
    let wpm = tm.wpm();
    (tm.take(), wpm)
}
