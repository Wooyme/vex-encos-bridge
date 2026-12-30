#!/usr/bin/env bash
# Download Ubuntu 24.04 ARM64 headers and libraries without changing host APT.
set -euo pipefail
project="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
work="$project/build/thor-apt"
root="$project/build/thor-sysroot"
mirror="${UBUNTU_PORTS_MIRROR:-https://ports.ubuntu.com/ubuntu-ports}"
mkdir -p "$work/lists/partial" "$root"
cd "$work"

for suite in noble noble-updates noble-security; do
    echo "deb [arch=arm64 signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] $mirror $suite main"
done > sources.list
apt=(apt-get -o APT::Architecture=arm64
    -o Dir::Etc::sourcelist="$work/sources.list" -o Dir::Etc::sourceparts=-
    -o Dir::State::lists="$work/lists" -o Dir::Cache::pkgcache= -o Dir::Cache::srcpkgcache=
    -o Acquire::Languages=none -o Acquire::IndexTargets::deb::DEP-11::DefaultEnabled=false)
"${apt[@]}" update --error-on=any
cd "$(mktemp -d "$work/packages.XXXXXXXX")"
"${apt[@]}" download libc6 libc6-dev linux-libc-dev libgcc-s1 libstdc++6 \
    libxdp-dev libbpf-dev libcap-dev libelf-dev zlib1g-dev libzstd-dev libsystemd-dev libsystemd0 \
    libcap2 libgcrypt20 libgpg-error0 liblz4-1 liblzma5 libzstd1 zlib1g
for deb in *_arm64.deb; do
    dpkg-deb --extract "$deb" "$root"
done
# Recreate the merged /usr layout expected by the ELF interpreter and glibc.
if [[ ! -e "$root/lib" ]]; then
    ln -s usr/lib "$root/lib"
fi
touch "$root/.ready"
echo "Thor sysroot ready in $root"
