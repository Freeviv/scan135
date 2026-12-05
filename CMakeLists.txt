cmake_minimum_required(VERSION 3.25)

project(scan135
    VERSION 0.1.0
    DESCRIPTION "Native driver library for the Plustek OpticFilm 135i film scanner"
    LANGUAGES CXX)

# Pre-release suffix of this version ("" for a final release); the git tag is v<version><suffix>.
set(SCAN135_VERSION_SUFFIX "-beta.1")
set(SCAN135_VERSION_FULL "${PROJECT_VERSION}${SCAN135_VERSION_SUFFIX}")
configure_file(cmake/version.hpp.in ${PROJECT_BINARY_DIR}/include/scan135/version.hpp @ONLY)

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
option(SCAN135_WITH_LIBUSB          "Build the libusb based USB transport"         ON)
option(SCAN135_WITH_TIFF            "Build the TIFF writer (needs zlib)"           ON)
option(SCAN135_BUILD_TOOLS          "Build command line tools (needs libusb)"      ${PROJECT_IS_TOP_LEVEL})
option(SCAN135_BUILD_EXAMPLES       "Build the example programs (needs libusb, zlib)" ${PROJECT_IS_TOP_LEVEL})
option(SCAN135_BUILD_TESTS          "Build unit tests (fetches GoogleTest)"    ${PROJECT_IS_TOP_LEVEL})
option(SCAN135_INSTALL              "Add the install rules (headers, libraries, CMake package)" ${PROJECT_IS_TOP_LEVEL})
option(SCAN135_BUILD_DOCS           "Add the 'scan135_docs' target (needs Doxygen)" ${PROJECT_IS_TOP_LEVEL})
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

if(SCAN135_BUILD_EXAMPLES)
    if(NOT SCAN135_WITH_LIBUSB OR NOT SCAN135_WITH_TIFF)
        message(FATAL_ERROR "SCAN135_BUILD_EXAMPLES requires SCAN135_WITH_LIBUSB and SCAN135_WITH_TIFF")
    endif()
    add_subdirectory(examples)
endif()

# API reference from the Doxygen comments of the public headers:
# cmake --build --preset debug --target scan135_docs -> build/debug/docs/html/index.html
if(SCAN135_BUILD_DOCS)
    find_package(Doxygen)
    if(DOXYGEN_FOUND)
        set(DOXYGEN_PROJECT_NAME scan135)
        set(DOXYGEN_PROJECT_BRIEF "Driver library for the Plustek OpticFilm 135i film scanner")
        set(DOXYGEN_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/docs)
        set(DOXYGEN_USE_MDFILE_AS_MAINPAGE ${PROJECT_SOURCE_DIR}/docs/library.md)
        set(DOXYGEN_STRIP_FROM_INC_PATH ${PROJECT_SOURCE_DIR}/include)
        set(DOXYGEN_STRIP_FROM_PATH ${PROJECT_SOURCE_DIR})
        set(DOXYGEN_GENERATE_TREEVIEW YES)
        set(DOXYGEN_MARKDOWN_ID_STYLE GITHUB)  # anchors as on GitHub (#image-data)
        set(DOXYGEN_WARN_IF_UNDOCUMENTED YES)
        set(DOXYGEN_WARN_NO_PARAMDOC YES)
        set(DOXYGEN_WARN_AS_ERROR FAIL_ON_WARNINGS)
        set(DOXYGEN_QUIET YES)
        doxygen_add_docs(scan135_docs ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/docs/library.md
            ${PROJECT_SOURCE_DIR}/README.md ${PROJECT_SOURCE_DIR}/NOTES.md ${PROJECT_SOURCE_DIR}/CHANGELOG.md
            COMMENT "API reference (Doxygen)")
    else()
        message(STATUS "Doxygen not found: no 'scan135_docs' target")
    endif()
endif()

if(SCAN135_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# ---------------------------------------------------------------------------
# Install
# ---------------------------------------------------------------------------
# Off by default as a subproject, so a parent's install (e.g. a Python wheel)
# does not ship scan135's development files. When on, every rule is in the
# component scan135_development; a parent can still leave it out with
# cmake --install --component <its own>.
if(SCAN135_INSTALL)
    install(DIRECTORY include/scan135 DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} COMPONENT scan135_development)
    install(FILES ${PROJECT_BINARY_DIR}/include/scan135/version.hpp DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/scan135
        COMPONENT scan135_development)

    # find_package(scan135) support: targets scan135::core, scan135::tiff, scan135::usb.
    include(CMakePackageConfigHelpers)
    set(SCAN135_CMAKE_DIR ${CMAKE_INSTALL_LIBDIR}/cmake/scan135)
    install(EXPORT scan135Targets NAMESPACE scan135:: DESTINATION ${SCAN135_CMAKE_DIR}
        COMPONENT scan135_development)
    configure_package_config_file(cmake/scan135Config.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/scan135Config.cmake
        INSTALL_DESTINATION ${SCAN135_CMAKE_DIR})
    write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/scan135ConfigVersion.cmake
        COMPATIBILITY SameMinorVersion)  # 0.x: minor versions may break the API
    install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/scan135Config.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/scan135ConfigVersion.cmake
        DESTINATION ${SCAN135_CMAKE_DIR}
        COMPONENT scan135_development)
endif()
