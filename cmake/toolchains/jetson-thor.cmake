include("${CMAKE_CURRENT_LIST_DIR}/aarch64-linux-gnu.cmake")

if(NOT EXISTS "${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu/pkgconfig/libxdp.pc")
    message(FATAL_ERROR "Missing ARM64 Ethernet dependencies. Run ./scripts/prepare_thor_sysroot.sh or set -DCMAKE_SYSROOT=/path/to/arm64-rootfs.")
endif()

# Prefer the target's glibc linker scripts over the cross compiler's fallback.
set(CMAKE_EXE_LINKER_FLAGS_INIT "-L=/usr/lib/aarch64-linux-gnu")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "-L=/usr/lib/aarch64-linux-gnu")

# Host pkg-config must only see target metadata, including static dependencies.
set(ENV{PKG_CONFIG_PATH} "")
set(ENV{PKG_CONFIG_SYSROOT_DIR} "${CMAKE_SYSROOT}")
set(ENV{PKG_CONFIG_LIBDIR} "${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu/pkgconfig:${CMAKE_SYSROOT}/usr/lib/pkgconfig:${CMAKE_SYSROOT}/usr/share/pkgconfig")
set(PKG_CONFIG_USE_CMAKE_PREFIX_PATH FALSE)

# The driver invokes host Clang separately for its eBPF object.
find_program(VEX_BPF_CLANG NAMES clang clang-20 clang-19 clang-18 clang-17 clang-16 REQUIRED)
set(BPF_CLANG "${VEX_BPF_CLANG}" "--sysroot=${CMAKE_SYSROOT}" "-I${CMAKE_SYSROOT}/usr/include/aarch64-linux-gnu")
