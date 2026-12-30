# Build dependencies in a separate directory scope. The parent excludes this
# directory from installation, in particular the driver's setcap/ldconfig hooks.
include(FetchContent)
set(BUILD_TESTING OFF)
set(BUILD_SHARED_LIBS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# joint_sdk and its bundled solver call find_package(... CONFIG). Redirect
# those lookups to the same targets used by the bridge.
FetchContent_Declare(Eigen3
    URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
    URL_HASH SHA256=8586084f71f9bde545ee7fa6d00288b264a2b7ac3607b974e54d13e7162c1c72
    SOURCE_SUBDIR headers-only
    OVERRIDE_FIND_PACKAGE
)
FetchContent_MakeAvailable(Eigen3)
add_library(Eigen3::Eigen INTERFACE IMPORTED GLOBAL)
target_include_directories(Eigen3::Eigen INTERFACE "${eigen3_SOURCE_DIR}")

FetchContent_Declare(zstd
    URL https://codeload.github.com/facebook/zstd/tar.gz/refs/tags/v1.5.6
    URL_HASH SHA256=30f35f71c1203369dc979ecde0400ffea93c27391bfd2ac5a9715d2173d92ff7
    SOURCE_SUBDIR build/cmake
    OVERRIDE_FIND_PACKAGE
)
set(ZSTD_LEGACY_SUPPORT OFF)
set(ZSTD_BUILD_SHARED OFF)
set(ZSTD_BUILD_PROGRAMS OFF)
set(ZSTD_BUILD_TESTS OFF)
FetchContent_MakeAvailable(zstd)
add_library(zstd::libzstd_static ALIAS libzstd_static)

# libcap's own makefile generates the capability tables from its Linux headers.
FetchContent_Declare(libcap
    URL https://www.kernel.org/pub/linux/libs/security/linux-privs/libcap2/libcap-2.73.tar.xz
    URL_HASH SHA256=6405f6089cf4cdd8c271540cd990654d78dd0b1989b2d9bda20f933a75a795a5
)
FetchContent_MakeAvailable(libcap)
find_program(GNU_MAKE NAMES gmake make REQUIRED)
if(CMAKE_CROSSCOMPILING)
    find_program(VEX_HOST_CC NAMES cc gcc clang NO_CMAKE_FIND_ROOT_PATH REQUIRED)
else()
    set(VEX_HOST_CC "${CMAKE_C_COMPILER}")
endif()
set(cap_cc "${CMAKE_C_COMPILER}")
if(CMAKE_SYSROOT)
    string(APPEND cap_cc " --sysroot=${CMAKE_SYSROOT}")
endif()

# libcap builds in place. Keep generated files private to this build even
# when FETCHCONTENT_SOURCE_DIR_LIBCAP points to a shared source tree.
set(cap_dir "${libcap_BINARY_DIR}/libcap")
add_custom_command(OUTPUT "${cap_dir}/libcap.a"
    COMMAND "${CMAKE_COMMAND}" -E copy_directory "${libcap_SOURCE_DIR}/libcap" "${cap_dir}"
    COMMAND "${CMAKE_COMMAND}" -E copy "${libcap_SOURCE_DIR}/Make.Rules" "${libcap_BINARY_DIR}"
    COMMAND "${CMAKE_COMMAND}" -E env --unset=MAKEFLAGS
            "${GNU_MAKE}" -B -C "${cap_dir}" "BUILD_CC=${VEX_HOST_CC}" "CC=${cap_cc}"
            "AR=${CMAKE_AR}" "RANLIB=${CMAKE_RANLIB}" USE_GPERF=no GOLANG=no libcap.a
    VERBATIM
)
add_custom_target(build_libcap DEPENDS "${cap_dir}/libcap.a")
add_library(vex_cap STATIC IMPORTED)
set_target_properties(vex_cap PROPERTIES
    IMPORTED_LOCATION "${cap_dir}/libcap.a"
    INTERFACE_INCLUDE_DIRECTORIES "${libcap_SOURCE_DIR}/libcap/include"
)
add_dependencies(vex_cap build_libcap)

# encos_driver 4.5.2. Keep the adapters dynamic, with standalone broker
# executables so they do not need to load project libraries with capabilities.
FetchContent_Declare(encos_driver
    URL https://codeload.github.com/EncosTech/encos_driver/tar.gz/145483b381c3392a70003ffa3d6a1193bef31c10
    URL_HASH SHA256=2dc23f5cae71bd18c5f998bc5dfc9b07a37aac70c9493d60aa410e3654def849
    OVERRIDE_FIND_PACKAGE
)
set(ENCOS_CAP_LIBRARY vex_cap)
set(ENCOS_PORTABLE_LINUX ON)
set(ENCOS_ENABLE_INSTALL OFF)
set(ENCOS_ENABLE_SPDLOG OFF)
set(ENCOS_ENABLE_RELAY OFF)
set(ENCOS_PLUGINS_LIST ethercat can fake)
if(VEX_ENCOS_H180)
    list(APPEND ENCOS_PLUGINS_LIST ethernet)
endif()
FetchContent_MakeAvailable(encos_driver)
# CanHandle includes the generated motor header without linking the driver base.
# Order both consumers after the generator, including in parallel Make builds.
add_dependencies(CanHandle motor_params_generated)
add_dependencies(EncosMotorDriverBase motor_params_generated)

# joint_sdk expects an imported driver in its install export.
add_library(Encos::encos_driver INTERFACE IMPORTED GLOBAL)
target_link_libraries(Encos::encos_driver INTERFACE EncosMotorDriver)

# joint_sdk 1.6.8 includes couple_joint_solver and Boost.Preprocessor.
FetchContent_Declare(joint_sdk
    URL https://codeload.github.com/EncosTech/joint_sdk/tar.gz/24da6b484320860ef6569ba6157df4eafaa22ee4
    URL_HASH SHA256=2c89b1a86b872757971b64349e05b5308735f410cb14f983604222280690b3e8
)
FetchContent_MakeAvailable(joint_sdk)

# Populate only. Never configure the SDK project or link libunitree_sdk2.a.
FetchContent_Declare(unitree_sdk2
    URL https://codeload.github.com/amazon-far/unitree_sdk2/tar.gz/e7102a437270a7a3a46faffb9895a6f936019f9f
    URL_HASH SHA256=54714cccd10b430757d81b2030a1c139b043c1909e4bea4b6c7bc4781f1b344a
    SOURCE_SUBDIR thirdparty-assets-only
)
FetchContent_MakeAvailable(unitree_sdk2)
set(UNITREE_SDK2_DIR "${unitree_sdk2_SOURCE_DIR}" PARENT_SCOPE)

if(VEX_ENCOS_BUILD_TESTS)
    FetchContent_Declare(googletest
        URL https://codeload.github.com/google/googletest/tar.gz/refs/tags/v1.14.0
        URL_HASH SHA256=8ad598c73ad796e0d8280b082cebd82a630d73e73cd3c70057938a6501bba5d7
    )
    set(BUILD_GMOCK OFF)
    set(INSTALL_GTEST OFF)
    FetchContent_MakeAvailable(googletest)
endif()
