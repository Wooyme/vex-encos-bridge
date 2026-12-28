cmake_minimum_required(VERSION 3.20)
project(vex_encos_bridge VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(GNUInstallDirs)

option(VEX_ENCOS_BUILD_TESTS "Build offline unit and integration tests" ON)

set(UNITREE_SDK2_DIR "/home/wooyme/robot/unitree_sdk2" CACHE PATH
    "Path to unitree_sdk2 source tree (ONLY open-source CycloneDDS thirdparty libs and 5 BSD-3-Clause HG IDL headers are used; libunitree_sdk2.a is NEVER linked)")

# ---------------------------------------------------------------------------
# Strict open-source dependencies:
#   1. Encos::encos_driver (MIT core + dynamic plugins)
#   2. joint_sdk::joint_sdk (MIT)
#   3. Threads::Threads
#   4. Eigen3::Eigen (MPL-2.0)
#   5. Eclipse CycloneDDS ddsc / ddscxx (EPL-2.0 OR EDL-1.0 / BSD-3-Clause)
#   6. 5 generated BSD-3-Clause unitree_hg IDL headers ONLY
# NEVER link closed-source libunitree_sdk2.a!
# ---------------------------------------------------------------------------
find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(encos_driver REQUIRED CONFIG)
find_package(joint_sdk REQUIRED CONFIG)

set(VEX_CYCLONEDDS_ROOT "${UNITREE_SDK2_DIR}/thirdparty" CACHE PATH
    "Root directory containing open-source Eclipse CycloneDDS include/ and lib/")
set(VEX_CYCLONEDDS_LIB_DIR "${VEX_CYCLONEDDS_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}")
set(VEX_CYCLONEDDS_INCLUDE_DIR "${VEX_CYCLONEDDS_ROOT}/include")
set(VEX_CYCLONEDDS_CXX_INCLUDE_DIR "${VEX_CYCLONEDDS_ROOT}/include/ddscxx")

if(NOT EXISTS "${VEX_CYCLONEDDS_LIB_DIR}/libddsc.so" OR NOT EXISTS "${VEX_CYCLONEDDS_LIB_DIR}/libddscxx.so")
    message(FATAL_ERROR
        "Open-source CycloneDDS libraries (libddsc.so, libddscxx.so) not found in '${VEX_CYCLONEDDS_LIB_DIR}'. "
        "Set -DUNITREE_SDK2_DIR=... or -DVEX_CYCLONEDDS_ROOT=...")
endif()

add_library(vex_cyclonedds_c SHARED IMPORTED)
set_target_properties(vex_cyclonedds_c PROPERTIES
    IMPORTED_LOCATION "${VEX_CYCLONEDDS_LIB_DIR}/libddsc.so"
    IMPORTED_SONAME "libddsc.so.0"
    INTERFACE_INCLUDE_DIRECTORIES "${VEX_CYCLONEDDS_INCLUDE_DIR}"
)
target_link_libraries(vex_cyclonedds_c INTERFACE Threads::Threads)

add_library(vex_cyclonedds_cxx SHARED IMPORTED)
set_target_properties(vex_cyclonedds_cxx PROPERTIES
    IMPORTED_LOCATION "${VEX_CYCLONEDDS_LIB_DIR}/libddscxx.so"
    IMPORTED_SONAME "libddscxx.so.0"
    INTERFACE_INCLUDE_DIRECTORIES "${VEX_CYCLONEDDS_INCLUDE_DIR};${VEX_CYCLONEDDS_CXX_INCLUDE_DIR}"
)
target_link_libraries(vex_cyclonedds_cxx INTERFACE vex_cyclonedds_c Threads::Threads)

# Stage ONLY the 5 open-source BSD-3-Clause unitree_hg IDL headers into an isolated
# build include directory so closed-source unitree/robot/* headers can NEVER be
# accidentally included.
set(VEX_HG_IDL_STAGE_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated_idl_include")
set(VEX_HG_IDL_HEADERS
    IMUState_.hpp
    LowCmd_.hpp
    LowState_.hpp
    MotorCmd_.hpp
    MotorState_.hpp
)
foreach(_hdr IN LISTS VEX_HG_IDL_HEADERS)
    set(_src "${UNITREE_SDK2_DIR}/include/unitree/idl/hg/${_hdr}")
    if(NOT EXISTS "${_src}")
        message(FATAL_ERROR "Missing open-source BSD-3-Clause unitree_hg IDL header: ${_src}")
    endif()
    configure_file("${_src}" "${VEX_HG_IDL_STAGE_DIR}/unitree/idl/hg/${_hdr}" COPYONLY)
endforeach()

add_library(vex_unitree_hg_idl INTERFACE)
target_include_directories(vex_unitree_hg_idl INTERFACE
    $<BUILD_INTERFACE:${VEX_HG_IDL_STAGE_DIR}>
)
target_link_libraries(vex_unitree_hg_idl INTERFACE vex_cyclonedds_cxx)

# Compute clean RPATH list so daemon & tests find libddsc/libddscxx and
# libencosdriver/libcouple_joint_solver without manual LD_LIBRARY_PATH.
set(VEX_ENCOS_RPATH_DIRS "${VEX_CYCLONEDDS_LIB_DIR}")
if(TARGET Encos::encos_driver)
    get_target_property(_encos_loc Encos::encos_driver IMPORTED_LOCATION_RELEASE)
    if(NOT _encos_loc)
        get_target_property(_encos_loc Encos::encos_driver IMPORTED_LOCATION)
    endif()
    if(_encos_loc)
        get_filename_component(_encos_lib_dir "${_encos_loc}" DIRECTORY)
        list(APPEND VEX_ENCOS_RPATH_DIRS "${_encos_lib_dir}")
    endif()
endif()
if(DEFINED encos_driver_DIR)
    get_filename_component(_encos_cmake_dir "${encos_driver_DIR}" DIRECTORY)
    get_filename_component(_encos_prefix_lib "${_encos_cmake_dir}" DIRECTORY)
    if(IS_DIRECTORY "${_encos_prefix_lib}")
        list(APPEND VEX_ENCOS_RPATH_DIRS "${_encos_prefix_lib}")
    endif()
endif()
list(REMOVE_DUPLICATES VEX_ENCOS_RPATH_DIRS)

set(VEX_INSTALL_RPATH_LIST
    "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}"
    "${CMAKE_INSTALL_FULL_LIBDIR}"
    "${VEX_ENCOS_RPATH_DIRS}"
)
list(REMOVE_DUPLICATES VEX_INSTALL_RPATH_LIST)

# ---------------------------------------------------------------------------
# libvex_encos_core: ROS2-free C++17 Encos hardware & safety runtime
# ---------------------------------------------------------------------------
add_library(vex_encos_core STATIC
    src/config_loader.cpp
    src/imu_math.cpp
    src/encos_runtime.cpp
)
add_library(vex_encos::core ALIAS vex_encos_core)

target_compile_features(vex_encos_core PUBLIC cxx_std_17)
target_compile_options(vex_encos_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(vex_encos_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(vex_encos_core
    PUBLIC
        Encos::encos_driver
        joint_sdk::joint_sdk
        Eigen3::Eigen
        Threads::Threads
)

# ---------------------------------------------------------------------------
# libvex_encos_dds: Pure open-source CycloneDDS bridge for rt/lowstate & rt/lowcmd
# ---------------------------------------------------------------------------
add_library(vex_encos_dds STATIC
    src/unitree_hg_type_props.cpp
    src/dds_bridge.cpp
)
add_library(vex_encos::dds ALIAS vex_encos_dds)

target_compile_features(vex_encos_dds PUBLIC cxx_std_17)
target_compile_options(vex_encos_dds PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(vex_encos_dds
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(vex_encos_dds
    PUBLIC
        vex_encos_core
        vex_unitree_hg_idl
        vex_cyclonedds_cxx
        vex_cyclonedds_c
        Threads::Threads
)

# ---------------------------------------------------------------------------
# vex_encos_dds_daemon: Standalone 500 Hz RT daemon executable
# ---------------------------------------------------------------------------
add_executable(vex_encos_dds_daemon
    src/vex_encos_dds_daemon.cpp
)
target_compile_features(vex_encos_dds_daemon PRIVATE cxx_std_17)
target_compile_options(vex_encos_dds_daemon PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(vex_encos_dds_daemon
    PRIVATE
        vex_encos_dds
        vex_encos_core
        Threads::Threads
)
set_target_properties(vex_encos_dds_daemon PROPERTIES
    BUILD_RPATH "${VEX_ENCOS_RPATH_DIRS}"
    INSTALL_RPATH "${VEX_INSTALL_RPATH_LIST}"
    INSTALL_RPATH_USE_LINK_PATH TRUE
)

# ---------------------------------------------------------------------------
# Install rules
# ---------------------------------------------------------------------------
install(TARGETS vex_encos_dds_daemon
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(TARGETS vex_encos_core vex_encos_dds
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/vex_encos
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(FILES deploy/vex-encos-daemon.service
    DESTINATION ${CMAKE_INSTALL_DATADIR}/vex_encos_bridge
)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(VEX_ENCOS_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
