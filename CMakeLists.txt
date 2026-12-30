cmake_minimum_required(VERSION 3.24)
project(vex_encos_bridge VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_BUILD_RPATH_USE_ORIGIN ON)

include(GNUInstallDirs)
include(cmake/Architecture.cmake)

option(VEX_ENCOS_BUILD_TESTS "Build offline unit and integration tests" ON)
option(VEX_ENCOS_H180 "Build the H180 Ethernet plugin and launcher" OFF)

find_package(Threads REQUIRED)
add_subdirectory(cmake EXCLUDE_FROM_ALL)

set(VEX_CYCLONEDDS_ROOT "${UNITREE_SDK2_DIR}/thirdparty")
set(VEX_CYCLONEDDS_LIB_DIR "${VEX_CYCLONEDDS_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}")
set(VEX_CYCLONEDDS_INCLUDE_DIR "${VEX_CYCLONEDDS_ROOT}/include")
set(VEX_CYCLONEDDS_CXX_INCLUDE_DIR "${VEX_CYCLONEDDS_ROOT}/include/ddscxx")

vex_check_dds_libraries("${VEX_CYCLONEDDS_LIB_DIR}")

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

# ---------------------------------------------------------------------------
# libvex_encos_core: ROS2-free C++17 Encos hardware & safety runtime
# ---------------------------------------------------------------------------
add_library(vex_encos_core STATIC
    src/config_loader.cpp
    src/imu_math.cpp
    src/encos_runtime.cpp
    src/encos_backend.cpp
    src/mujoco_backend.cpp
    src/sim_channel.cpp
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
    INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}"
)

# ---------------------------------------------------------------------------
# Install rules
# ---------------------------------------------------------------------------
include(cmake/InstallRuntime.cmake)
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
if(VEX_ENCOS_H180)
    set(H180_CONTROL_JSON "${CMAKE_CURRENT_SOURCE_DIR}/data/h180_control.json")
    set(H180_PLUGIN_DIR "$bin_dir/plugins")
    configure_file(scripts/run_h180.sh.in run_h180 @ONLY)
    install(FILES "${H180_CONTROL_JSON}" DESTINATION "${CMAKE_INSTALL_DATADIR}/vex_encos_bridge")

    set(H180_CONTROL_JSON "$bin_dir/../${CMAKE_INSTALL_DATADIR}/vex_encos_bridge/h180_control.json")
    set(H180_PLUGIN_DIR "$bin_dir/../${ENCOS_PLUGIN_INSTALL_LIBDIR}")
    configure_file(scripts/run_h180.sh.in install/run_h180 @ONLY)
    install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/install/run_h180" DESTINATION "${CMAKE_INSTALL_BINDIR}")
    set(VEX_SERVICE_COMMAND "run_h180")
else()
    set(VEX_SERVICE_COMMAND "vex_encos_dds_daemon --control-json /etc/vex_encos/control.json --adapter Ethercat --ethercat-interface enp86s0")
endif()
configure_file(deploy/vex-encos-daemon.service.in vex-encos-daemon.service @ONLY)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/vex-encos-daemon.service"
    DESTINATION ${CMAKE_INSTALL_DATADIR}/vex_encos_bridge
)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(VEX_ENCOS_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
