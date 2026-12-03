# GoogleTest is fetched from upstream and pinned to a release commit hash
# (a tag could be moved; a hash cannot). SYSTEM keeps our strict warning
# flags away from GoogleTest's headers.
include(FetchContent)
FetchContent_Declare(googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        063de7e9578f82b369302001269680b4b1553359  # v1.18.0
    SYSTEM)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
set(BUILD_GMOCK ON CACHE BOOL "" FORCE)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)  # MSVC: match our runtime
FetchContent_MakeAvailable(googletest)

include(GoogleTest)

add_executable(scan135_tests
    test_protocol.cpp
    test_line_aligner.cpp
    test_scan_geometry.cpp
    test_scan_plan.cpp
    test_image_processing.cpp
    test_register_set.cpp
    test_registry_ini.cpp
    test_device_config.cpp
    test_vendor_ini.cpp
    test_text.cpp
    test_power_on.cpp
    test_holder.cpp
    test_events.cpp
    test_calibration_math.cpp
    test_calibration.cpp
    test_calibration_recorded.cpp
    test_scan.cpp
    test_scanner.cpp
    test_dust.cpp
    test_frames.cpp
    test_version.cpp)

target_link_libraries(scan135_tests PRIVATE
    scan135::core
    GTest::gmock
    GTest::gmock_main)
if(SCAN135_WITH_TIFF)
    find_package(ZLIB REQUIRED) # the test reader inflates the strips
    target_sources(scan135_tests PRIVATE test_tiff_writer.cpp test_tiff_reader.cpp)
    target_link_libraries(scan135_tests PRIVATE scan135::tiff ZLIB::ZLIB)
endif()
target_include_directories(scan135_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
scan135_configure_target(scan135_tests)

# Optional integration test against the vendor model file. The file is
# proprietary and not part of the repository; the test is skipped if absent.
set(SCAN135_VENDOR_INI "${PROJECT_SOURCE_DIR}/Plustek/OpticFilm 135i/Scanapi_07b3_1436.ini"
    CACHE FILEPATH "Vendor model file used by the integration test")
if(EXISTS "${SCAN135_VENDOR_INI}")
    target_compile_definitions(scan135_tests PRIVATE SCAN135_VENDOR_INI_PATH="${SCAN135_VENDOR_INI}")
endif()

# PRE_TEST: discover at ctest time, not at build time (works with sanitizers
# and cross-compilation).
gtest_discover_tests(scan135_tests DISCOVERY_MODE PRE_TEST)
