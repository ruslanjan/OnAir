#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# Reads the output of "cargo test" on its input, prints it unchanged, and at the end writes the count of tests
# under a title: to the summary of the GitHub run when there is one, and to the output.
#   cargo test --workspace 2>&1 | tools/test_summary.sh "Application (rusty-air-sdr), Linux"
# Exits 1 when the text shows a failure: a "test result: FAILED" line, a compile error, or no result line at all.
# (With "set -o pipefail", as in the workflows, the failure of cargo itself also fails the step.)
set -u
title=${1:-Tests}
log=$(mktemp)
trap 'rm -f "$log"' EXIT
tee "$log"
read -r passed failed ignored suites < <(awk '
    /^test result:/ { p += $4; f += $6; i += $8; n++ }
    END { printf "%d %d %d %d\n", p, f, i, n }' "$log")
bad=0
grep -qE '^test result: FAILED|^error(\[E[0-9]+\])?:|^error: test failed' "$log" && bad=1
[ "$suites" -eq 0 ] && bad=1
line="$title: $passed passed, $failed failed, $ignored ignored (not run), in $suites test programs"
echo "$line"
if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then
    echo "- $line" >> "$GITHUB_STEP_SUMMARY"
fi
exit $bad
