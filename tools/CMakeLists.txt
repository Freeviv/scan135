find_package(Threads REQUIRED)

add_executable(scan135ctl scan135ctl.cpp)
target_link_libraries(scan135ctl PRIVATE scan135::usb scan135::tiff Threads::Threads)
scan135_configure_target(scan135ctl)

if(SCAN135_INSTALL)
    install(TARGETS scan135ctl RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT scan135_tools)
endif()
