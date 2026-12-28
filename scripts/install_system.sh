#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${PROJECT_DIR}/build"
INSTALL_PREFIX="/usr/local"
INSTALL_SERVICE=0
BUILD_TESTS=ON

while [[ $# -gt 0 ]]; do
    case "$1" in
        --prefix)
            INSTALL_PREFIX="$2"
            shift 2
            ;;
        --install-service)
            INSTALL_SERVICE=1
            shift
            ;;
        --skip-tests)
            BUILD_TESTS=OFF
            shift
            ;;
        -h|--help)
            cat <<'HELP'
Usage: ./scripts/install_system.sh [options]
  --prefix <dir>     Install prefix (default: /usr/local)
  --install-service  Copy the systemd unit into /etc/systemd/system (requires root)
  --skip-tests       Skip downloading GoogleTest, building tests and running CTest
HELP
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

cmake -S "${PROJECT_DIR}" -B "${BUILD_DIR}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
    -DVEX_ENCOS_BUILD_TESTS="${BUILD_TESTS}"
cmake --build "${BUILD_DIR}" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-4}"

if [[ "${BUILD_TESTS}" == ON ]]; then
    ctest --test-dir "${BUILD_DIR}" --output-on-failure
fi

cmake --install "${BUILD_DIR}"

if [[ "${INSTALL_SERVICE}" -eq 1 ]]; then
    install -Dm644 "${BUILD_DIR}/vex-encos-daemon.service" \
        /etc/systemd/system/vex-encos-daemon.service
    echo "[install_system] Remember to:"
    echo "  1. Copy the machine's control.json to /etc/vex_encos/control.json"
    echo "  2. Run the required Encos capability scripts in ${INSTALL_PREFIX}/lib/encosPlugins with the install prefix as argument"
    echo "  3. Run: systemctl daemon-reload && systemctl enable --now vex-encos-daemon.service"
fi

echo "[install_system] Done."
