cmake_minimum_required(VERSION 3.25)

project(scan135
    VERSION 0.1.0
    DESCRIPTION "Native driver library for the Plustek OpticFilm 135i film scanner"
    LANGUAGES CXX)

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
option(SCAN135_WITH_LIBUSB          "Build the libusb based USB transport"         ON)
option(SCAN135_WITH_TIFF            "Build the TIFF writer (needs zlib)"           ON)
option(SCAN135_BUILD_TOOLS          "Build command line tools (needs libusb)"      ${PROJECT_IS_TOP_LEVEL})
option(SCAN135_BUILD_TESTS          "Build unit tests (fetches GoogleTest)"    ${PROJECT_IS_TOP_LEVEL})
option(SCAN135_WARNINGS_AS_ERRORS   "Treat compiler warnings as errors"            OFF)
option(SCAN135_ENABLE_HARDENING     "Enable compiler/linker hardening flags"       ON)
option(SCAN135_ENABLE_SANITIZERS    "Enable AddressSanitizer + UBSan"              OFF)
option(SCAN135_ENABLE_CLANG_TIDY    "Run clang-tidy during the build"              OFF)

# ---------------------------------------------------------------------------
# Global settings
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
    message(STATUS "No build type given, defaulting to ${CMAKE_BUILD_TYPE}")
endif()

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")
include(GNUInstallDirs)
include(ProjectOptions)

# ---------------------------------------------------------------------------
# Targets
# ---------------------------------------------------------------------------
add_subdirectory(src)

if(SCAN135_BUILD_TOOLS)
    if(NOT SCAN135_WITH_LIBUSB)
        message(FATAL_ERROR "SCAN135_BUILD_TOOLS requires SCAN135_WITH_LIBUSB")
    endif()
    if(NOT SCAN135_WITH_TIFF)
        message(FATAL_ERROR "SCAN135_BUILD_TOOLS requires SCAN135_WITH_TIFF")
    endif()
    add_subdirectory(tools)
endif()

if(SCAN135_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# ---------------------------------------------------------------------------
# Install
# ---------------------------------------------------------------------------
install(DIRECTORY include/scan135 DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
