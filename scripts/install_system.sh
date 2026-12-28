#!/usr/bin/env bash
set -euo pipefail

# Standalone build & install script for vex_encos_bridge (ZERO ROS2, ZERO closed-source libunitree_sdk2.a).
# Usage:
#   ./scripts/install_system.sh [options]
# Options:
#   --prefix <dir>           Install prefix (default: /usr/local)
#   --encos-prefix <dir>     CMake prefix containing encos_driver & joint_sdk (default: /home/wooyme/robot/Encos/install)
#   --unitree-sdk2-dir <dir> Path to unitree_sdk2 for open-source CycloneDDS & 5 BSD-3-Clause HG IDL headers
#                            (default: /home/wooyme/robot/unitree_sdk2)
#   --install-service        Also install deploy/vex-encos-daemon.service into /etc/systemd/system/ (requires root)
#   --skip-tests             Skip running ctest before install

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_DIR="${PROJECT_DIR}/build"

INSTALL_PREFIX="/usr/local"
ENCOS_PREFIX="/home/wooyme/robot/Encos/install"
UNITREE_SDK2_DIR="/home/wooyme/robot/unitree_sdk2"
INSTALL_SERVICE=0
SKIP_TESTS=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        --prefix)
            INSTALL_PREFIX="$2"
            shift 2
            ;;
        --encos-prefix)
            ENCOS_PREFIX="$2"
            shift 2
            ;;
        --unitree-sdk2-dir)
            UNITREE_SDK2_DIR="$2"
            shift 2
            ;;
        --install-service)
            INSTALL_SERVICE=1
            shift
            ;;
        --skip-tests)
            SKIP_TESTS=1
            shift
            ;;
        -h|--help)
            sed -n '3,14p' "$0"
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

ARCH="$(uname -m)"
CYCLONE_LIB_DIR="${UNITREE_SDK2_DIR}/thirdparty/lib/${ARCH}"

echo "[install_system] Configuring vex_encos_bridge..."
cmake -S "${PROJECT_DIR}" -B "${BUILD_DIR}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="${ENCOS_PREFIX}" \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
    -DUNITREE_SDK2_DIR="${UNITREE_SDK2_DIR}" \
    -DVEX_ENCOS_BUILD_TESTS=ON

echo "[install_system] Building vex_encos_bridge..."
cmake --build "${BUILD_DIR}" -j"$(nproc)"

if [[ "${SKIP_TESTS}" -eq 0 ]]; then
    echo "[install_system] Running offline unit & integration tests..."
    ctest --test-dir "${BUILD_DIR}" --output-on-failure
fi

echo "[install_system] Installing into ${INSTALL_PREFIX}..."
cmake --install "${BUILD_DIR}"

# Install open-source Eclipse CycloneDDS shared libraries into prefix/lib so
# $ORIGIN/../lib RPATH resolves cleanly even if unitree_sdk2 is moved.
if [[ -f "${CYCLONE_LIB_DIR}/libddsc.so" && -f "${CYCLONE_LIB_DIR}/libddscxx.so" ]]; then
    mkdir -p "${INSTALL_PREFIX}/lib"
    cp -a "${CYCLONE_LIB_DIR}"/libddsc.so* "${INSTALL_PREFIX}/lib/"
    cp -a "${CYCLONE_LIB_DIR}"/libddscxx.so* "${INSTALL_PREFIX}/lib/"
fi

if [[ "${INSTALL_SERVICE}" -eq 1 ]]; then
    echo "[install_system] Installing systemd service unit..."
    install -Dm644 "${PROJECT_DIR}/deploy/vex-encos-daemon.service" \
        /etc/systemd/system/vex-encos-daemon.service
    echo "[install_system] Remember to:"
    echo "  1. Copy control.json to /etc/vex_encos/control.json"
    echo "  2. Run Encos capability scripts in ${ENCOS_PREFIX}/lib/encosPlugins/set_*_capability*.sh"
    echo "  3. Run: systemctl daemon-reload && systemctl enable --now vex-encos-daemon.service"
fi

echo "[install_system] Done."
