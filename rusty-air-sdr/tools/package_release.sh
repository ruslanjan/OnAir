#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# Makes one release archive in dist/ from the programs that Cargo built
# (.github/workflows/release.yml runs it from the repository root).
#   rusty-air-sdr/tools/package_release.sh <tag> <target> <build-dir> <zip|tar.gz> [<suffix>]
# <build-dir> is the folder with the programs, for example
# rusty-air-sdr/target/release or rusty-air-sdr/target/<target>/small.
# <suffix> is added to the archive name, for example "-lite".
set -euo pipefail
[ $# -ge 4 ] || { echo "usage: $0 <tag> <target> <build-dir> <zip|tar.gz> [<suffix>]"; exit 2; }
tag=$1; target=$2; build=$3; archive=$4; suffix=${5:-}
root="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$root"
# the program names come from Cargo, so a rename of a [[bin]] needs no change here
meta=$(cd rusty-air-sdr && cargo metadata --no-deps --format-version 1)
bins=$(echo "$meta" | jq -r '.packages[] | select(.name=="rusty-air-sdr-app" or .name=="rusty-air-sdr-cli" or .name=="rusty-air-sdr-remote")
         | .targets[] | select(.kind[]=="bin") | .name' | tr -d '\r')
app=$(echo "$meta" | jq -r '.packages[] | select(.name=="rusty-air-sdr-app") | .targets[] | select(.kind[]=="bin") | .name' | tr -d '\r' | head -1)
# (tr: jq on Windows ends each line with CR LF, and the CR must not be a part of a file name)
exe=""; case "$target" in *windows*) exe=".exe" ;; esac
name="${app}-${tag}-${target}${suffix}"
mkdir -p "dist/$name"
for b in $bins; do cp "$build/$b$exe" "dist/$name/"; done
for f in README.md LICENSE ADDITIONAL-TERMS.md NOTICE.md THIRD_PARTY.md TRADEMARKS.md CONTRIBUTORS.md; do
    [ -f "$f" ] && cp "$f" "dist/$name/"
done
[ -f rusty-air-sdr/THIRD_PARTY.md ] && cp rusty-air-sdr/THIRD_PARTY.md "dist/$name/THIRD_PARTY-rust.md"
[ -n "$suffix" ] && [ -f rusty-air-sdr/docs/BUILD_FEATURES.md ] && cp rusty-air-sdr/docs/BUILD_FEATURES.md "dist/$name/"
[ -d LICENSES ] && cp -r LICENSES "dist/$name/"
cd dist
if [ "$archive" = zip ]; then
    7z a -tzip "$name.zip" "$name" >/dev/null; out="$name.zip"
else
    tar czf "$name.tar.gz" "$name"; out="$name.tar.gz"
fi
rm -rf "$name"
if command -v sha256sum >/dev/null; then sha256sum "$out" > "$out.sha256"; else shasum -a 256 "$out" > "$out.sha256"; fi
ls -l
