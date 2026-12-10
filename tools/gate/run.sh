#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# The quick gate of RustyAirSDR: the checks that need no Rust build, in seconds.
# CI runs it on every push and pull request (.github/workflows/gate.yml). It works the same on a laptop:
#   tools/gate/run.sh
# Exits 1 when a check fails; the failing checks are listed at the end.
# The Rust build, tests and clippy are in .github/workflows/rust.yml.
# The gate of the upstream C++ program (web schema, Android JNI, FFI widths, socket timeouts, C++ test programs) is in
# legacy/tools/gate/run.sh. It does not run: legacy/ is the porting reference only (legacy/README.md).
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
for a in "$@"; do echo "unknown argument: $a"; exit 2; done

FAILED=""
step() {   # step <name> <command...>
    local name=$1; shift
    local t0=$SECONDS
    echo "::group::$name" 2>/dev/null
    if "$@"; then echo "::endgroup::"; printf 'ok   %3ds  %s\n' $((SECONDS - t0)) "$name"
    else echo "::endgroup::"; printf 'FAIL %3ds  %s\n' $((SECONDS - t0)) "$name"; FAILED="$FAILED
  $name"; fi
}

# the tracked files of the fork (legacy/ is not checked)
tracked() { git ls-files -- "$@" ':!:legacy/**'; }

shell_syntax() {
    local f
    for f in $(tracked '*.sh'); do bash -n "$f" || return 1; done
}
workflow_yaml() {
    if ! python3 -c 'import yaml' 2>/dev/null; then
        [ -z "${CI:-}" ] && { echo "note: no PyYAML here, workflows not parsed"; return 0; }
        echo "PyYAML is missing"; return 1
    fi
    # shellcheck disable=SC2046
    python3 -c "import sys,yaml;[yaml.safe_load(open(f)) for f in sys.argv[1:]]" $(tracked '.github/*.yml' '.github/*.yaml' '.codacy.yml')
}
python_syntax() {
    local out; out=$(mktemp -d)
    # compile into a temporary folder, so no __pycache__ is left in the tree
    # shellcheck disable=SC2046
    python3 - "$out" $(tracked '*.py') <<'PY'
import py_compile, sys, os
out = sys.argv[1]
for i, f in enumerate(sys.argv[2:]):
    py_compile.compile(f, cfile=os.path.join(out, "%d.pyc" % i), doraise=True)
PY
    local rc=$?; rm -rf "$out"; return $rc
}
credits() {
    python3 -B tools/gen_credits.py > /dev/null || return 1
    git diff --exit-code --stat -- THIRD_PARTY.md CONTRIBUTORS.md legacy/app/panels/credits_data.h legacy/app/panels/contributors_data.h \
        legacy/docs/credits-for-website.md \
        || { echo "credits out of date: run python3 tools/gen_credits.py and commit"; return 1; }
}
spdx_headers() {   # warns only, so a merged branch with new files does not stop CI; RUSTYAIRSDR_SPDX_STRICT=1 makes it fail
    python3 -B tools/release/add_spdx.py --check && return 0
    [ "${RUSTYAIRSDR_SPDX_STRICT:-0}" = 1 ] && return 1
    echo "warning only (set RUSTYAIRSDR_SPDX_STRICT=1 to fail)"; return 0
}
no_legacy_inputs() {   # the Rust build must not read the upstream C++ program
    local hits
    hits=$(git grep -nE '(include_str|include_bytes|include)!\(.*legacy/|path *= *"[^"]*legacy/' -- 'rusty-air-sdr' 'rust' ':!:*.md')
    [ -z "$hits" ] && return 0
    echo "$hits"; echo "the Rust build reads a file under legacy/: move the file into the crate that uses it"; return 1
}

step "shell syntax" shell_syntax
step "workflow YAML" workflow_yaml
step "python syntax" python_syntax
step "code files in all folders have at most 512 lines (rusty-air-sdr/tools/check_line_limit.py)" python3 -B rusty-air-sdr/tools/check_line_limit.py
step "the Rust build reads nothing under legacy/" no_legacy_inputs
step "credits generator" credits
step "licences: every tracked file covered (tools/release/check_spdx.py)" python3 -B tools/release/check_spdx.py
step "SPDX headers on the fork's source files (tools/release/add_spdx.py --check)" spdx_headers

if [ -n "$FAILED" ]; then echo; echo "The gate failed:$FAILED"; exit 1; fi
echo; echo "The gate passed."
