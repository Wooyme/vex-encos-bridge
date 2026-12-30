# Install just the runtime from the dependency builds, without running
# upstream packaging, ldconfig or capability-setting commands.
install(TARGETS EncosMotorDriver EncosMotorDriverBase
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
)
install(FILES
    "${VEX_CYCLONEDDS_LIB_DIR}/libddsc.so"
    "${VEX_CYCLONEDDS_LIB_DIR}/libddsc.so.0"
    "${VEX_CYCLONEDDS_LIB_DIR}/libddscxx.so"
    "${VEX_CYCLONEDDS_LIB_DIR}/libddscxx.so.0"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}"
)
set_target_properties(FakePlugin EthercatPlugin CanPlugin PROPERTIES INSTALL_RPATH "$ORIGIN/..")
install(TARGETS FakePlugin EthercatPlugin CanPlugin
    EthercatFdBrokerExecutable CanFdBrokerExecutable ThreadPriorityHelper
    LIBRARY DESTINATION "${ENCOS_PLUGIN_INSTALL_LIBDIR}"
    RUNTIME DESTINATION "${ENCOS_PLUGIN_INSTALL_LIBDIR}"
)

function(install_capability_script template filename PLUGIN_EXECUTABLE_BASENAME)
    set(PLUGIN_CAPABILITIES "${ARGV3}")
    configure_file("${encos_driver_SOURCE_DIR}/cmake/${template}.sh.in"
                   "${CMAKE_CURRENT_BINARY_DIR}/${filename}.sh" @ONLY)
    install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/${filename}.sh"
            DESTINATION "${ENCOS_PLUGIN_INSTALL_LIBDIR}")
endfunction()

include(FetchContent)
FetchContent_GetProperties(encos_driver)
install_capability_script(set_socket_capabilities set_ethercat_capabilities EthercatFdBrokerExecutable)
install_capability_script(set_socket_capabilities set_socketcan_capabilities CanFdBrokerExecutable)
install_capability_script(set_thread_priority_capability set_thread_priority_capability ThreadPriorityHelper)

if(VEX_ENCOS_H180)
    set_target_properties(EthernetPlugin PROPERTIES INSTALL_RPATH "$ORIGIN/..")
    install(TARGETS EthernetPlugin EthernetXdpBrokerExecutable EthernetNetworkHelperExecutable
            EthernetPinClockExecutable
        LIBRARY DESTINATION "${ENCOS_PLUGIN_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${ENCOS_PLUGIN_INSTALL_LIBDIR}")
    install(FILES "${CMAKE_BINARY_DIR}/plugins/ethernet_xdp.bpf.o"
        DESTINATION "${ENCOS_PLUGIN_INSTALL_LIBDIR}")
    install_capability_script(set_socket_capabilities set_ethernet_capabilities
        EthernetXdpBrokerExecutable "cap_net_raw,cap_net_admin,cap_bpf+ep")
    install_capability_script(set_socket_capabilities set_ethernet_network_capabilities
        EthernetNetworkHelperExecutable "cap_net_admin+ep")
    install_capability_script(set_pin_clock_capabilities set_pin_clock_capabilities
        EthernetPinClockExecutable)
endif()

set(license_dir "${CMAKE_INSTALL_DATADIR}/vex_encos_bridge/licenses")
foreach(dep IN ITEMS encos_driver joint_sdk zstd)
    FetchContent_GetProperties(${dep})
    install(FILES "${${dep}_SOURCE_DIR}/LICENSE" DESTINATION "${license_dir}/${dep}")
endforeach()
FetchContent_GetProperties(libcap)
FetchContent_GetProperties(Eigen3)
install(FILES "${libcap_SOURCE_DIR}/License" DESTINATION "${license_dir}/libcap")
install(FILES "${eigen3_SOURCE_DIR}/COPYING.MPL2" DESTINATION "${license_dir}/eigen3")
install(FILES "${encos_driver_SOURCE_DIR}/COPYING"
              "${encos_driver_SOURCE_DIR}/include/external/LICENSE.MIT"
              "${encos_driver_SOURCE_DIR}/external/SOEM/LICENSE.md"
        DESTINATION "${license_dir}/encos_driver")
install(FILES "${encos_driver_SOURCE_DIR}/external/dylib/LICENSE"
        DESTINATION "${license_dir}/dylib")
install(DIRECTORY "${UNITREE_SDK2_DIR}/licenses/eclipse-cyclonedds"
    DESTINATION "${license_dir}")
