if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "vex_encos_bridge requires Linux.")
endif()

if(CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
    set(_arch_macro __x86_64__)
    set(_elf_machine 3e00)
elseif(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
    set(_arch_macro __aarch64__)
    set(_elf_machine b700)
else()
    message(FATAL_ERROR "Unsupported processor '${CMAKE_SYSTEM_PROCESSOR}'. Expected x86_64 or aarch64.")
endif()

include(CheckSourceCompiles)
foreach(lang IN ITEMS C CXX)
    if(VEX_REQUIRE_GCC_13 AND (NOT CMAKE_${lang}_COMPILER_ID STREQUAL "GNU"
            OR NOT CMAKE_${lang}_COMPILER_VERSION MATCHES "^13[.]"))
        message(FATAL_ERROR "The AArch64 toolchain requires GCC 13. Check ${CMAKE_${lang}_COMPILER}.")
    endif()
    check_source_compiles(${lang} "
        #if !defined(__linux__) || !defined(${_arch_macro}) || !defined(__LP64__)
        #error Unexpected target ABI
        #endif
        #if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
        #error Unexpected target ABI
        #endif
        int main(void) { return 0; }
    " VEX_${lang}_TARGET_${CMAKE_SYSTEM_PROCESSOR})
    if(NOT VEX_${lang}_TARGET_${CMAKE_SYSTEM_PROCESSOR})
        message(FATAL_ERROR "${CMAKE_${lang}_COMPILER} cannot build for Linux ${CMAKE_SYSTEM_PROCESSOR}. Check the toolchain and sysroot.")
    endif()
endforeach()

if(VEX_USE_QEMU AND NOT CMAKE_CROSSCOMPILING_EMULATOR)
    find_program(VEX_QEMU_AARCH64 NAMES qemu-aarch64 qemu-aarch64-static REQUIRED)
    set(CMAKE_CROSSCOMPILING_EMULATOR "${VEX_QEMU_AARCH64};-L;/usr/aarch64-linux-gnu")
endif()

function(vex_check_dds_libraries directory)
    foreach(name IN ITEMS libddsc.so libddsc.so.0 libddscxx.so libddscxx.so.0)
        set(path "${directory}/${name}")
        if(NOT EXISTS "${path}")
            message(FATAL_ERROR "Missing CycloneDDS library: ${path}")
        endif()
        # ELF64 little-endian magic, then e_type (ET_DYN) and e_machine.
        file(READ "${path}" ident LIMIT 6 HEX)
        file(READ "${path}" type_machine OFFSET 16 LIMIT 4 HEX)
        if(NOT ident STREQUAL "7f454c460201" OR NOT type_machine STREQUAL "0300${_elf_machine}")
            message(FATAL_ERROR "Expected a Linux ${CMAKE_SYSTEM_PROCESSOR} shared library: ${path}")
        endif()
    endforeach()
endfunction()
