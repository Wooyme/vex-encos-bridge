set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

# Use the Ubuntu 24.04 cross packages by default. Allow absolute paths via -D.
set(CMAKE_C_COMPILER aarch64-linux-gnu-gcc-13 CACHE FILEPATH "AArch64 C compiler")
set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++-13 CACHE FILEPATH "AArch64 C++ compiler")
set(VEX_REQUIRE_GCC_13 ON)

# Python, GNU Make and code generators run on the build host.
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
