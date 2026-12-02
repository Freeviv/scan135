# Example programs for library users (docs/library.md). Built with the
# project so they keep compiling against the current API; not installed.
add_executable(scan135_example_scan_holder scan_holder.cpp)
target_link_libraries(scan135_example_scan_holder PRIVATE scan135::usb scan135::tiff)
set_target_properties(scan135_example_scan_holder PROPERTIES OUTPUT_NAME scan_holder)
scan135_configure_target(scan135_example_scan_holder)
