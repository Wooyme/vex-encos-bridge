if(NOT DEFINED GTest_DIR AND EXISTS "/usr/lib/x86_64-linux-gnu/cmake/GTest/GTestConfig.cmake")
    set(GTest_DIR "/usr/lib/x86_64-linux-gnu/cmake/GTest")
endif()
find_package(GTest REQUIRED)

set(VEX_DEFAULT_HUNTER130_CONTROL_JSON
    "/home/wooyme/robot/Encos/hunter130_deploy/src/ec_description/config/control.json")

function(vex_add_gtest target_name source_file)
    add_executable(${target_name} ${source_file})
    target_compile_features(${target_name} PRIVATE cxx_std_17)
    target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_definitions(${target_name} PRIVATE
        VEX_HUNTER130_CONTROL_JSON="${VEX_DEFAULT_HUNTER130_CONTROL_JSON}"
    )
    target_link_libraries(${target_name}
        PRIVATE
            ${ARGN}
            GTest::gtest_main
            Threads::Threads
    )
    set_target_properties(${target_name} PROPERTIES
        BUILD_RPATH "${VEX_ENCOS_RPATH_DIRS}"
    )
    add_test(NAME ${target_name} COMMAND ${target_name})
endfunction()

vex_add_gtest(test_config_loader test_config_loader.cpp vex_encos_core)
vex_add_gtest(test_imu_math test_imu_math.cpp vex_encos_core)
vex_add_gtest(test_crc32 test_crc32.cpp vex_encos_dds vex_encos_core)
vex_add_gtest(test_encos_runtime test_encos_runtime.cpp vex_encos_core)
vex_add_gtest(test_dds_loopback test_dds_loopback.cpp vex_encos_dds vex_encos_core)
