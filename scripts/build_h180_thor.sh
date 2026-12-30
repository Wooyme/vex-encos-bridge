#!/usr/bin/env bash
# Cross-build and stage the H180 runtime on Ubuntu 24.04 x86_64.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
tools="$PWD/build/thor-tools"
build="$PWD/build/h180-thor"
root="$PWD/build/thor-sysroot"

# Keep a locally extracted toolchain usable on machines without sudo.
if ! command -v aarch64-linux-gnu-g++-13 >/dev/null && [[ ! -f "$tools/.ready" ]]; then
    mkdir -p "$tools"
    (
        cd "$(mktemp -d "$tools/packages.XXXXXXXX")"
        apt-get download gcc-13-aarch64-linux-gnu g++-13-aarch64-linux-gnu \
            cpp-13-aarch64-linux-gnu binutils-aarch64-linux-gnu \
            libgcc-13-dev-arm64-cross libstdc++-13-dev-arm64-cross libstdc++6-arm64-cross \
            libgcc-s1-arm64-cross libc6-arm64-cross libc6-dev-arm64-cross linux-libc-dev-arm64-cross
        for deb in *.deb; do
            dpkg-deb --extract "$deb" "$tools"
        done
        touch "$tools/.ready"
    )
fi
if [[ -f "$tools/.ready" ]]; then
    export PATH="$tools/usr/bin:$PATH"
    export LD_LIBRARY_PATH="$tools/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
if [[ ! -f "$root/.ready" ]]; then
    ./scripts/prepare_thor_sysroot.sh
fi

cmake --preset h180-thor
cmake --build --preset h180-thor
DESTDIR="$build/stage" cmake --install "$build"
archive="$build/vex-encos-h180-thor.tar.gz"
tar -C "$build/stage/opt" -czf "$archive" vex-encos
echo "Thor deployment archive: $archive"
