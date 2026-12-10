// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tree and its changes: dock, undock, show a tab, move a split.

/// Where a panel is dropped on a leaf or on the dock space.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Zone {
    Left,
    Right,
    Top,
    Bottom,
    /// As a tab of the leaf.
    Centre,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Kind {
    #[default]
    Leaf,
    /// `kids[0]` is on the left of `kids[1]`.
    SplitH,
    /// `kids[0]` is above `kids[1]`.
    SplitV,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Node {
    pub kind: Kind,
    /// The share of the first child (0.05 to 0.95).
    pub ratio: f32,
    /// Two for a split, none for a leaf.
    pub kids: Vec<Node>,
    /// The panels of a leaf, in tab order.
    pub tabs: Vec<String>,
    /// The tab that is shown.
    pub active: usize,
}

pub(super) fn clamp_ratio(r: f32) -> f32 {
    if r.is_finite() {
        r.clamp(0.05, 0.95)
    } else {
        0.5
    }
}

impl Node {
    fn leaf(name: &str) -> Node {
        Node {
            tabs: vec![name.to_owned()],
            ..Node::default()
        }
    }

    /// A leaf without tabs: the empty tree.
    pub fn is_empty(&self) -> bool {
        self.kind == Kind::Leaf && self.tabs.is_empty()
    }

    /// The leaf that holds the panel.
    pub fn leaf_of(&self, name: &str) -> Option<&Node> {
        if self.kind == Kind::Leaf {
            return self.tabs.iter().any(|t| t == name).then_some(self);
        }
        self.kids.iter().find_map(|k| k.leaf_of(name))
    }

    fn leaf_of_mut(&mut self, name: &str) -> Option<&mut Node> {
        if self.kind == Kind::Leaf {
            return self.tabs.iter().any(|t| t == name).then_some(self);
        }
        self.kids.iter_mut().find_map(|k| k.leaf_of_mut(name))
    }

    pub fn contains(&self, name: &str) -> bool {
        self.leaf_of(name).is_some()
    }

    /// Every docked panel, depth first.
    pub fn panels(&self) -> Vec<String> {
        let mut out = Vec::new();
        self.collect(&mut out);
        out
    }

    fn collect(&self, out: &mut Vec<String>) {
        out.extend(self.tabs.iter().cloned());
        for k in &self.kids {
            k.collect(out);
        }
    }

    /// True when a panel of this subtree is alive.
    pub(super) fn any_alive(&self, alive: &dyn Fn(&str) -> bool) -> bool {
        self.tabs.iter().any(|t| alive(t)) || self.kids.iter().any(|k| k.any_alive(alive))
    }

    /// A split with an empty child becomes its other child.
    pub(super) fn normalise(&mut self) {
        if self.kind == Kind::Leaf {
            self.kids.clear();
            if self.active >= self.tabs.len() {
                self.active = 0;
            }
            return;
        }
        self.tabs.clear();
        self.ratio = clamp_ratio(self.ratio);
        if self.kids.len() != 2 {
            *self = Node::default();
            return;
        }
        for k in &mut self.kids {
            k.normalise();
        }
        if self.kids[0].is_empty() {
            *self = self.kids.swap_remove(1);
        } else if self.kids[1].is_empty() {
            *self = self.kids.swap_remove(0);
        }
    }

    /// Undock: an emptied leaf goes and its sibling takes the space.
    pub fn remove(&mut self, name: &str) -> bool {
        let Some(l) = self.leaf_of_mut(name) else {
            return false;
        };
        let Some(idx) = l.tabs.iter().position(|t| t == name) else {
            return false;
        };
        l.tabs.remove(idx);
        if l.active > idx || l.active >= l.tabs.len() {
            l.active = l.active.saturating_sub(1);
        }
        self.normalise();
        true
    }

    /// Dock `name` next to the leaf that holds `target` ([`Zone::Centre`]:
    /// as a tab of it). An empty target, or a target that is not docked,
    /// docks against the whole tree (an edge of the dock space). `share` is
    /// the part of the split that the new panel gets. A panel that is in the
    /// tree moves. Returns false when nothing changed.
    pub fn dock_at(&mut self, target: &str, z: Zone, name: &str, share: f32) -> bool {
        if name.is_empty() || name == target {
            return false;
        }
        if let Some(own) = self.leaf_of(name) {
            // a drop on its own leaf is no move
            let same = !target.is_empty() && own.tabs.iter().any(|t| t == target);
            if same && (z == Zone::Centre || own.tabs.len() == 1) {
                return false;
            }
            self.remove(name);
        }
        if self.is_empty() {
            *self = Node::leaf(name);
            return true;
        }
        let mut at: &mut Node = if !target.is_empty() && self.contains(target) {
            match self.leaf_of_mut(target) {
                Some(l) => l,
                None => return false,
            }
        } else {
            self
        };
        if z == Zone::Centre {
            // a tab of the whole tree: its first leaf
            while at.kind != Kind::Leaf {
                at = &mut at.kids[0];
            }
            at.tabs.push(name.to_owned());
            at.active = at.tabs.len() - 1;
            return true;
        }
        let first = matches!(z, Zone::Left | Zone::Top);
        let s = clamp_ratio(share);
        let old = std::mem::take(at);
        let fresh = Node::leaf(name);
        *at = Node {
            kind: if matches!(z, Zone::Left | Zone::Right) {
                Kind::SplitH
            } else {
                Kind::SplitV
            },
            ratio: if first { s } else { 1.0 - s },
            kids: if first {
                vec![fresh, old]
            } else {
                vec![old, fresh]
            },
            tabs: Vec::new(),
            active: 0,
        };
        true
    }

    /// Show that tab of its leaf. False when it was shown already.
    pub fn set_active(&mut self, name: &str) -> bool {
        let Some(l) = self.leaf_of_mut(name) else {
            return false;
        };
        let idx = l.tabs.iter().position(|t| t == name).unwrap_or(0);
        if l.active == idx {
            return false;
        }
        l.active = idx;
        true
    }

    /// The next (`dir` > 0) or the previous alive tab in the leaf of `name`; it wraps.
    pub fn cycle_tab(&self, name: &str, dir: i32, alive: &dyn Fn(&str) -> bool) -> String {
        let Some(l) = self.leaf_of(name) else {
            return name.to_owned();
        };
        let n = l.tabs.len();
        let mut idx = l.tabs.iter().position(|t| t == name).unwrap_or(0);
        for _ in 0..n {
            idx = if dir < 0 {
                (idx + n - 1) % n
            } else {
                (idx + 1) % n
            };
            if alive(&l.tabs[idx]) {
                return l.tabs[idx].clone();
            }
        }
        name.to_owned()
    }

    /// Set the ratio of the split at `path` (child indices from the root).
    pub fn set_ratio(&mut self, path: &[u8], ratio: f32) -> bool {
        let mut n = self;
        for &k in path {
            if n.kind == Kind::Leaf || k > 1 || n.kids.len() != 2 {
                return false;
            }
            n = &mut n.kids[k as usize];
        }
        if n.kind == Kind::Leaf {
            return false;
        }
        n.ratio = clamp_ratio(ratio);
        true
    }
}
