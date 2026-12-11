#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# Prepares a Debian / Ubuntu computer (x86-64 or arm64) for the armv7 build
# (armv7-unknown-linux-gnueabihf): the armhf package source, the C cross
# compiler and the armhf ALSA library. docs/BUILD_FEATURES.md has the build
# commands. The release workflow runs this script. Run it as root or with sudo.
set -euo pipefail
SUDO=""; [ "$(id -u)" = 0 ] || SUDO="sudo"
arch=$(dpkg --print-architecture)
if [ "$arch" != armhf ]; then
    # shellcheck disable=SC1091
    . /etc/os-release
    if [ "${ID:-}" = ubuntu ] && [ "$arch" = amd64 ]; then
        # The usual Ubuntu servers have no armhf packages. Keep the sources
        # that are there for this computer only, and add the ports server.
        for f in /etc/apt/sources.list.d/*.sources; do
            [ -f "$f" ] || continue
            grep -q '^Architectures:' "$f" || $SUDO sed -i "/^Types:/a Architectures: $arch" "$f"
        done
        $SUDO tee /etc/apt/sources.list.d/armhf-ports.sources >/dev/null <<SRC
Types: deb
URIs: http://ports.ubuntu.com/ubuntu-ports
Suites: $VERSION_CODENAME $VERSION_CODENAME-updates $VERSION_CODENAME-security
Components: main universe
Architectures: armhf
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg
SRC
    fi
    $SUDO dpkg --add-architecture armhf
fi
$SUDO apt-get update -o Acquire::Retries=5
$SUDO apt-get install -y -o Acquire::Retries=5 gcc-arm-linux-gnueabihf libc6-dev-armhf-cross libasound2-dev:armhf pkg-config
