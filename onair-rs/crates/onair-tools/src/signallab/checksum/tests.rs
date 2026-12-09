// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn catalogue_check_values() {
    for (i, a) in CHECK_ALGOS.iter().enumerate() {
        assert_eq!(checksum(i, b"123456789"), a.check, "{}", a.name);
    }
}
