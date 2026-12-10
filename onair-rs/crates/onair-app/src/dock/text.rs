// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The text form of a tree, for the settings file. It is the form of the
//! C++ app: a leaf is `T(active|name|name)`, a split `H(ratio,first,second)`
//! or `V(...)`, the ratio in ten-thousandths. `|`, `(`, `)`, `,` and `\` in
//! a name have a `\` before them. The empty text is the empty tree.

use super::tree::{Kind, Node, clamp_ratio};

/// Deepest tree that [`parse`] reads.
const MAX_DEPTH: usize = 64;

pub fn serialise(n: &Node) -> String {
    let mut s = String::new();
    if !n.is_empty() {
        write(n, &mut s);
    }
    s
}

fn write(n: &Node, s: &mut String) {
    if n.kind == Kind::Leaf {
        s.push_str(&format!("T({}", n.active));
        for t in &n.tabs {
            s.push('|');
            for c in t.chars() {
                if matches!(c, '|' | '(' | ')' | ',' | '\\') {
                    s.push('\\');
                }
                s.push(c);
            }
        }
        s.push(')');
        return;
    }
    if n.kids.len() != 2 {
        return;
    }
    s.push_str(if n.kind == Kind::SplitH { "H(" } else { "V(" });
    s.push_str(&((clamp_ratio(n.ratio) * 10000.0).round() as i64).to_string());
    s.push(',');
    write(&n.kids[0], s);
    s.push(',');
    write(&n.kids[1], s);
    s.push(')');
}

/// Read the text of [`serialise`]. None when the text is malformed.
pub fn parse(s: &str) -> Option<Node> {
    if s.is_empty() {
        return Some(Node::default());
    }
    let mut p = Parser {
        s: s.chars().collect(),
        i: 0,
    };
    let mut n = p.node(0)?;
    if p.i != p.s.len() {
        return None;
    }
    n.normalise();
    // a panel is in one place only
    let mut names = n.panels();
    names.sort();
    if names.windows(2).any(|w| w[0] == w[1]) {
        return None;
    }
    Some(n)
}

struct Parser {
    s: Vec<char>,
    i: usize,
}

impl Parser {
    fn eat(&mut self, c: char) -> bool {
        let ok = self.s.get(self.i) == Some(&c);
        if ok {
            self.i += 1;
        }
        ok
    }

    fn num(&mut self) -> Option<u32> {
        let start = self.i;
        while self.s.get(self.i).is_some_and(char::is_ascii_digit) && self.i - start < 9 {
            self.i += 1;
        }
        self.s[start..self.i]
            .iter()
            .collect::<String>()
            .parse()
            .ok()
    }

    fn name(&mut self) -> Option<String> {
        let mut out = String::new();
        while let Some(&c) = self.s.get(self.i) {
            if c == '\\' {
                out.push(*self.s.get(self.i + 1)?);
                self.i += 2;
                continue;
            }
            if matches!(c, '|' | '(' | ')' | ',') {
                break;
            }
            out.push(c);
            self.i += 1;
        }
        (!out.is_empty()).then_some(out)
    }

    fn node(&mut self, depth: usize) -> Option<Node> {
        if depth > MAX_DEPTH {
            return None;
        }
        if self.eat('T') {
            if !self.eat('(') {
                return None;
            }
            let active = self.num()? as usize;
            let mut tabs = Vec::new();
            while self.eat('|') {
                tabs.push(self.name()?);
            }
            if !self.eat(')') || tabs.is_empty() {
                return None;
            }
            let active = if active < tabs.len() { active } else { 0 };
            return Some(Node {
                tabs,
                active,
                ..Node::default()
            });
        }
        let kind = if self.eat('H') {
            Kind::SplitH
        } else if self.eat('V') {
            Kind::SplitV
        } else {
            return None;
        };
        if !self.eat('(') {
            return None;
        }
        let ratio = clamp_ratio(self.num()? as f32 / 10000.0);
        if !self.eat(',') {
            return None;
        }
        let a = self.node(depth + 1)?;
        if !self.eat(',') {
            return None;
        }
        let b = self.node(depth + 1)?;
        if !self.eat(')') {
            return None;
        }
        Some(Node {
            kind,
            ratio,
            kids: vec![a, b],
            tabs: Vec::new(),
            active: 0,
        })
    }
}
