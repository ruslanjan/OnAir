// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The pass scheduler: one radio, many satellite passes. The plan gives each
//! pass a slot that does not overlap another slot or a busy window. A higher
//! priority wins an overlap, then the higher elevation, then the earlier
//! rise. A pass that loses an overlap keeps the longest free part, if that
//! part is long enough. Port of `core/src/geo/pass_sched.cpp`.

use crate::passes::Pass;

/// A pass to plan.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SchedPass {
    /// The index the caller uses for the satellite.
    pub sat: usize,
    /// A higher value wins an overlap.
    pub priority: i32,
    pub pass: Pass,
}

/// Unix seconds when the radio does another job.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BusyWindow {
    pub start: f64,
    pub end: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SchedParams {
    /// The radio is claimed this long before a slot starts (tune, start the decoder).
    pub lead_sec: f64,
    /// A slot shorter than this is not worth taking.
    pub min_useful_sec: f64,
    /// Passes with a lower maximum elevation are not planned.
    pub min_el_deg: f64,
}

impl Default for SchedParams {
    fn default() -> Self {
        Self {
            lead_sec: 20.0,
            min_useful_sec: 120.0,
            min_el_deg: 0.0,
        }
    }
}

/// The part of a pass that the plan takes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SchedSlot {
    pub sp: SchedPass,
    /// `start >= aos`, `end <= los`.
    pub start: f64,
    pub end: f64,
    /// The slot is shorter than the pass.
    pub trimmed: bool,
}

/// Why a pass has no slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DropReason {
    /// Passes with a higher rank took the time.
    Conflict,
    /// A busy window took the time.
    Busy,
    /// The pass (or what is left of it after now) is too short.
    TooShort,
    /// The maximum elevation is below the limit.
    LowElevation,
}

impl DropReason {
    pub fn text(self) -> &'static str {
        match self {
            DropReason::Conflict => "overlaps a better pass",
            DropReason::Busy => "radio busy",
            DropReason::TooShort => "too short",
            DropReason::LowElevation => "too low",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SchedDropped {
    pub sp: SchedPass,
    pub why: DropReason,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct SchedPlan {
    /// By start time; no two overlap (lead time included).
    pub slots: Vec<SchedSlot>,
    /// By rise time.
    pub dropped: Vec<SchedDropped>,
}

#[derive(Clone, Copy)]
struct Iv {
    a: f64,
    b: f64,
}

/// The longest part of `[a, b]` that no blocked interval touches.
fn longest_free(a: f64, b: f64, mut blocked: Vec<Iv>) -> Iv {
    blocked.sort_by(|x, y| x.a.total_cmp(&y.a));
    let mut best = Iv { a, b: a };
    let mut cur = a;
    for v in &blocked {
        if v.b <= cur {
            continue;
        }
        if v.a >= b {
            break;
        }
        if v.a - cur > best.b - best.a {
            best = Iv { a: cur, b: v.a };
        }
        cur = cur.max(v.b);
        if cur >= b {
            break;
        }
    }
    if cur < b && b - cur > best.b - best.a {
        best = Iv { a: cur, b };
    }
    best
}

/// Plan the passes. Passes that end before `now` are ignored; a pass under
/// way starts at `now`.
pub fn plan_passes(
    passes: &[SchedPass],
    busy: &[BusyWindow],
    now: f64,
    prm: &SchedParams,
) -> SchedPlan {
    let mut plan = SchedPlan::default();
    let mut order = Vec::new();
    for (i, p) in passes.iter().enumerate() {
        if p.pass.los <= now || p.pass.los <= p.pass.aos {
            continue;
        }
        if p.pass.max_el_deg < prm.min_el_deg {
            plan.dropped.push(SchedDropped {
                sp: *p,
                why: DropReason::LowElevation,
            });
        } else {
            order.push(i);
        }
    }
    order.sort_by(|&x, &y| {
        let (p, q) = (&passes[x], &passes[y]);
        q.priority
            .cmp(&p.priority)
            .then(q.pass.max_el_deg.total_cmp(&p.pass.max_el_deg))
            .then(p.pass.aos.total_cmp(&q.pass.aos))
    });
    // Claimed intervals, lead time included.
    let mut taken: Vec<Iv> = busy
        .iter()
        .filter(|b| b.end > b.start)
        .map(|b| Iv {
            a: b.start,
            b: b.end,
        })
        .collect();
    let n_busy = taken.len();
    let widen = |v: &[Iv]| -> Vec<Iv> {
        v.iter()
            .map(|t| Iv {
                a: t.a,
                b: t.b + prm.lead_sec,
            })
            .collect()
    };
    for i in order {
        let sp = passes[i];
        let a = sp.pass.aos.max(now);
        // The lead time comes before the slot: widen each claimed interval by it.
        let f = longest_free(a, sp.pass.los, widen(&taken));
        if f.b - f.a < prm.min_useful_sec {
            let g = longest_free(a, sp.pass.los, widen(&taken[..n_busy]));
            let why = if sp.pass.los - a < prm.min_useful_sec {
                DropReason::TooShort
            } else if g.b - g.a < prm.min_useful_sec {
                DropReason::Busy
            } else {
                DropReason::Conflict
            };
            plan.dropped.push(SchedDropped { sp, why });
            continue;
        }
        let s = SchedSlot {
            sp,
            start: f.a,
            end: f.b,
            trimmed: f.a > sp.pass.aos + 0.5 || f.b < sp.pass.los - 0.5,
        };
        // A slot claims the lead before its start.
        taken.push(Iv {
            a: s.start - prm.lead_sec,
            b: s.end,
        });
        plan.slots.push(s);
    }
    plan.slots.sort_by(|x, y| x.start.total_cmp(&y.start));
    plan.dropped
        .sort_by(|x, y| x.sp.pass.aos.total_cmp(&y.sp.pass.aos));
    plan
}

/// The daily window `[from_min, to_min)` (minutes after local midnight; it
/// can go past midnight) as busy windows between `t0` and `t1` (unix
/// seconds). `utc_offset_sec` is local time minus UTC.
pub fn daily_busy(
    from_min: i32,
    to_min: i32,
    t0: f64,
    t1: f64,
    utc_offset_sec: f64,
) -> Vec<BusyWindow> {
    let mut out = Vec::new();
    if from_min == to_min
        || from_min < 0
        || to_min < 0
        || from_min >= 1440
        || to_min > 1440
        || !t0.is_finite()
        || !t1.is_finite()
        || t1 <= t0
    {
        return out;
    }
    if t1 - t0 > 400.0 * 86400.0 {
        return out;
    }
    let day0 = ((t0 + utc_offset_sec) / 86400.0).floor() * 86400.0 - utc_offset_sec - 86400.0;
    let mut d = day0;
    while d < t1 {
        let a = d + f64::from(from_min) * 60.0;
        let b = d + f64::from(to_min) * 60.0 + if to_min < from_min { 86400.0 } else { 0.0 };
        if b > t0 && a < t1 {
            out.push(BusyWindow { start: a, end: b });
        }
        d += 86400.0;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sp(sat: usize, priority: i32, aos: f64, los: f64, el: f64) -> SchedPass {
        SchedPass {
            sat,
            priority,
            pass: Pass {
                aos,
                los,
                tca: (aos + los) / 2.0,
                max_el_deg: el,
                ..Pass::default()
            },
        }
    }

    // The cases of the C++ test tests/geo/test_pass_sched.cpp.
    #[test]
    fn priority_trimming_and_conflicts() {
        let prm = SchedParams::default();
        let pl = plan_passes(
            &[
                sp(1, 0, 2000.0, 2600.0, 40.0),
                sp(0, 0, 1000.0, 1600.0, 30.0),
            ],
            &[],
            0.0,
            &prm,
        );
        assert_eq!(pl.slots.len(), 2);
        assert_eq!((pl.slots[0].sp.sat, pl.slots[1].sp.sat), (0, 1));
        assert!(!pl.slots[0].trimmed);

        // The higher priority wins with a lower elevation; the other is trimmed.
        let pl = plan_passes(
            &[
                sp(0, 1, 1000.0, 1600.0, 20.0),
                sp(1, 5, 1300.0, 2100.0, 80.0),
            ],
            &[],
            0.0,
            &prm,
        );
        assert_eq!(pl.slots.len(), 2);
        assert_eq!((pl.slots[0].sp.sat, pl.slots[1].sp.sat), (0, 1));
        assert!(
            pl.slots[0].end <= 1280.0 + 1e-6 && pl.slots[0].trimmed && pl.slots[0].start == 1000.0
        );
        assert!(!pl.slots[1].trimmed);

        // Too little left: Conflict.
        let pl = plan_passes(
            &[
                sp(0, 1, 1000.0, 1400.0, 20.0),
                sp(1, 5, 1100.0, 1900.0, 80.0),
            ],
            &[],
            0.0,
            &prm,
        );
        assert_eq!(pl.slots.len(), 1);
        assert_eq!(pl.slots[0].sp.sat, 1);
        assert_eq!(pl.dropped.len(), 1);
        assert_eq!(pl.dropped[0].why, DropReason::Conflict);

        // Equal priority: the higher elevation wins.
        let pl = plan_passes(
            &[
                sp(0, 0, 1000.0, 1700.0, 25.0),
                sp(1, 0, 1000.0, 1700.0, 70.0),
            ],
            &[],
            0.0,
            &prm,
        );
        assert_eq!(pl.slots.len(), 1);
        assert_eq!(pl.slots[0].sp.sat, 1);

        // Lead time after the first slot.
        let pl = plan_passes(
            &[
                sp(0, 9, 1000.0, 1500.0, 50.0),
                sp(1, 0, 1500.0, 2200.0, 50.0),
            ],
            &[],
            0.0,
            &prm,
        );
        assert_eq!(pl.slots.len(), 2);
        assert!((pl.slots[1].start - 1520.0).abs() < 1e-6 && pl.slots[1].trimmed);
    }

    #[test]
    fn busy_now_short_and_low() {
        let prm = SchedParams::default();
        let busy = [
            BusyWindow {
                start: 900.0,
                end: 1700.0,
            },
            BusyWindow {
                start: 3000.0,
                end: 3300.0,
            },
        ];
        let pl = plan_passes(
            &[
                sp(0, 0, 1000.0, 1500.0, 50.0),
                sp(1, 0, 3000.0, 3600.0, 50.0),
            ],
            &busy,
            0.0,
            &prm,
        );
        assert_eq!(pl.dropped.len(), 1);
        assert_eq!(
            (pl.dropped[0].sp.sat, pl.dropped[0].why),
            (0, DropReason::Busy)
        );
        assert_eq!(pl.slots.len(), 1);
        assert!(
            (pl.slots[0].start - 3320.0).abs() < 1e-6 && (pl.slots[0].end - 3600.0).abs() < 1e-6
        );

        let prm = SchedParams {
            lead_sec: 20.0,
            min_useful_sec: 120.0,
            min_el_deg: 10.0,
        };
        let pl = plan_passes(
            &[
                sp(0, 0, 100.0, 500.0, 50.0),
                sp(1, 0, 900.0, 1500.0, 50.0),
                sp(2, 0, 2000.0, 2060.0, 50.0),
                sp(3, 0, 3000.0, 3600.0, 4.0),
            ],
            &[],
            1000.0,
            &prm,
        );
        assert_eq!(pl.slots.len(), 1);
        assert_eq!(pl.slots[0].sp.sat, 1);
        assert!(pl.slots[0].start == 1000.0 && pl.slots[0].trimmed);
        assert!(
            pl.dropped
                .iter()
                .any(|d| d.sp.sat == 2 && d.why == DropReason::TooShort)
        );
        assert!(
            pl.dropped
                .iter()
                .any(|d| d.sp.sat == 3 && d.why == DropReason::LowElevation)
        );
        assert!(!pl.dropped.iter().any(|d| d.sp.sat == 0));
    }

    #[test]
    fn daily_windows() {
        // UTC+3, 23:00-01:00 local, from day 0 of the epoch.
        let b = daily_busy(23 * 60, 60, 0.0, 2.0 * 86400.0, 3.0 * 3600.0);
        assert!(b.len() >= 2);
        assert!(
            b.iter().any(|w| (w.start - 20.0 * 3600.0).abs() < 1e-6
                && (w.end - w.start - 7200.0).abs() < 1e-6)
        );
        assert!(daily_busy(5, 5, 0.0, 1e5, 0.0).is_empty());
        assert!(daily_busy(0, 60, 0.0, f64::NAN, 0.0).is_empty());
    }
}
