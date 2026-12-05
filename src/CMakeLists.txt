# ---------------------------------------------------------------------------
# scan135_core: protocol, register model, configuration.
# No hardware/OS dependencies -> fully unit testable.
# ---------------------------------------------------------------------------
add_library(scan135_core
    config/registry_ini.cpp
    config/device_config.cpp
    util/text.cpp
    genesys/protocol.cpp
    genesys/register_set.cpp
    genesys/scan_geometry.cpp
    genesys/scan_plan.cpp
    image/resample.cpp
    image/toggle_assembler.cpp
    image/holder_code.cpp
    image/line_aligner.cpp
    image/mirror.cpp
    image/dust.cpp
    image/frames.cpp
    device/power_on.cpp
    device/holder.cpp
    device/events.cpp
    device/calibration_math.cpp
    device/calibration.cpp
    device/scan.cpp
    scanner.cpp)
add_library(scan135::core ALIAS scan135_core)

target_include_directories(scan135_core PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
scan135_configure_target(scan135_core)

set_target_properties(scan135_core PROPERTIES EXPORT_NAME core)
if(SCAN135_INSTALL)
    install(TARGETS scan135_core EXPORT scan135Targets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT scan135_development
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT scan135_development
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT scan135_development)
endif()

# ---------------------------------------------------------------------------
# scan135_tiff: 16-bit TIFF writer and reader (deflate via zlib).
# ---------------------------------------------------------------------------
if(SCAN135_WITH_TIFF)
    find_package(ZLIB REQUIRED)

    add_library(scan135_tiff image/tiff_writer.cpp image/tiff_reader.cpp)
    add_library(scan135::tiff ALIAS scan135_tiff)

    target_link_libraries(scan135_tiff
        PUBLIC  scan135_core
        PRIVATE ZLIB::ZLIB)
    scan135_configure_target(scan135_tiff)

    set_target_properties(scan135_tiff PROPERTIES EXPORT_NAME tiff)
    if(SCAN135_INSTALL)
        install(TARGETS scan135_tiff EXPORT scan135Targets
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT scan135_development
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT scan135_development
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT scan135_development)
    endif()
endif()

# ---------------------------------------------------------------------------
# scan135_usb: libusb-1.0 based transport (Linux, macOS, Windows+WinUSB).
# ---------------------------------------------------------------------------
if(SCAN135_WITH_LIBUSB)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)

    add_library(scan135_usb usb/libusb_transport.cpp usb/open_scanner.cpp)
    add_library(scan135::usb ALIAS scan135_usb)

    target_link_libraries(scan135_usb
        PUBLIC  scan135_core
        PRIVATE PkgConfig::LIBUSB)
    scan135_configure_target(scan135_usb)

    set_target_properties(scan135_usb PROPERTIES EXPORT_NAME usb)
    if(SCAN135_INSTALL)
        install(TARGETS scan135_usb EXPORT scan135Targets
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT scan135_development
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT scan135_development
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT scan135_development)
    endif()
endif()
