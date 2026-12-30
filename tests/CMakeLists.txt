set(VEX_HUNTER130_CONTROL_JSON "${CMAKE_CURRENT_SOURCE_DIR}/data/control.json" CACHE FILEPATH
    "Hunter130 control configuration used by the offline tests")

function(vex_add_gtest target_name source_file)
    add_executable(${target_name} ${source_file})
    target_compile_features(${target_name} PRIVATE cxx_std_17)
    target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_definitions(${target_name} PRIVATE
        VEX_H180_CONTROL_JSON="${PROJECT_SOURCE_DIR}/data/h180_control.json"
        VEX_HUNTER130_CONTROL_JSON="${VEX_HUNTER130_CONTROL_JSON}"
    )
    target_link_libraries(${target_name}
        PRIVATE
            ${ARGN}
            GTest::gtest_main
            Threads::Threads
    )
    add_test(NAME ${target_name} COMMAND ${target_name})
endfunction()

vex_add_gtest(test_config_loader test_config_loader.cpp vex_encos_core)
vex_add_gtest(test_imu_math test_imu_math.cpp vex_encos_core)
vex_add_gtest(test_crc32 test_crc32.cpp vex_encos_dds vex_encos_core)
vex_add_gtest(test_encos_runtime test_encos_runtime.cpp vex_encos_core)
vex_add_gtest(test_dds_loopback test_dds_loopback.cpp vex_encos_dds vex_encos_core)

set_tests_properties(test_encos_runtime test_dds_loopback PROPERTIES
    ENVIRONMENT "ENCOS_PLUGIN_PATH=$<TARGET_FILE_DIR:FakePlugin>"
)

# Driven by vex-sim/tests/test_encos_bridge.py with actual Python wire packets.
add_executable(mujoco_protocol_probe mujoco_protocol_probe.cpp)
target_compile_definitions(mujoco_protocol_probe PRIVATE VEX_H180_CONTROL_JSON="${PROJECT_SOURCE_DIR}/data/h180_control.json")
target_link_libraries(mujoco_protocol_probe PRIVATE vex_encos_dds vex_encos_core)
