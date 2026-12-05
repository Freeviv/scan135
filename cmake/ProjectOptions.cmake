# Per-target build settings: warnings, hardening, sanitizers and clang-tidy.
#
# Use scan135_configure_target(<target>) on every first-party target so all
# of them are built with the same (strict) settings.

include(CheckCXXCompilerFlag)
include(CheckLinkerFlag)
include(CheckPIESupported)

check_pie_supported()

# ---------------------------------------------------------------------------
# Warnings
# ---------------------------------------------------------------------------
function(scan135_set_warnings target)
    if(MSVC)
        set(warnings /W4 /permissive- /w14265 /w14296 /w14826)
        if(SCAN135_WARNINGS_AS_ERRORS)
            list(APPEND warnings /WX)
        endif()
    else()
        set(warnings
            -Wall
            -Wextra
            -Wpedantic
            -Wshadow
            -Wconversion
            -Wsign-conversion
            -Wold-style-cast
            -Wnon-virtual-dtor
            -Woverloaded-virtual
            -Wcast-align
            -Wnull-dereference
            -Wdouble-promotion
            -Wformat=2
            -Wimplicit-fallthrough
            -Wmisleading-indentation)
        if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
            list(APPEND warnings
                -Wduplicated-cond
                -Wduplicated-branches
                -Wlogical-op)
        endif()
        if(SCAN135_WARNINGS_AS_ERRORS)
            list(APPEND warnings -Werror)
        endif()
    endif()
    target_compile_options(${target} PRIVATE ${warnings})
endfunction()

# ---------------------------------------------------------------------------
# Hardening (stack protector, fortify, RELRO, CET, ...)
# ---------------------------------------------------------------------------
function(scan135_enable_hardening target)
    if(NOT SCAN135_ENABLE_HARDENING)
        return()
    endif()

    if(MSVC)
        target_compile_options(${target} PRIVATE /sdl /guard:cf)
        target_link_options(${target} PRIVATE /guard:cf)
        return()
    endif()

    foreach(flag -fstack-protector-strong -fstack-clash-protection -fcf-protection)
        string(MAKE_C_IDENTIFIER "SCAN135_HAS${flag}" var)
        check_cxx_compiler_flag(${flag} ${var})
        if(${var})
            target_compile_options(${target} PRIVATE ${flag})
        endif()
    endforeach()

    # Bounds-checked standard library containers (cheap, catches UB early).
    target_compile_definitions(${target} PRIVATE _GLIBCXX_ASSERTIONS)

    # _FORTIFY_SOURCE needs optimisation. Some distributions predefine it,
    # so undefine first to avoid redefinition warnings.
    target_compile_options(${target} PRIVATE
        $<$<NOT:$<CONFIG:Debug>>:-U_FORTIFY_SOURCE>
        $<$<NOT:$<CONFIG:Debug>>:-D_FORTIFY_SOURCE=3>)

    if(NOT APPLE)
        foreach(flag -Wl,-z,relro -Wl,-z,now -Wl,-z,noexecstack)
            string(MAKE_C_IDENTIFIER "SCAN135_HAS_LINK${flag}" var)
            check_linker_flag(CXX ${flag} ${var})
            if(${var})
                target_link_options(${target} PRIVATE ${flag})
            endif()
        endforeach()
    endif()
endfunction()

# ---------------------------------------------------------------------------
# Sanitizers
# ---------------------------------------------------------------------------
function(scan135_enable_sanitizers target)
    if(NOT SCAN135_ENABLE_SANITIZERS)
        return()
    endif()
    if(MSVC)
        target_compile_options(${target} PRIVATE /fsanitize=address)
        return()
    endif()
    set(flags -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
    target_compile_options(${target} PRIVATE ${flags})
    target_link_options(${target} PRIVATE ${flags})
endfunction()

# ---------------------------------------------------------------------------
# clang-tidy
# ---------------------------------------------------------------------------
if(SCAN135_ENABLE_CLANG_TIDY)
    find_program(SCAN135_CLANG_TIDY_EXE NAMES clang-tidy REQUIRED)
endif()

function(scan135_enable_clang_tidy target)
    if(SCAN135_ENABLE_CLANG_TIDY)
        # The compile commands carry GCC-only warning flags clang does not know.
        set_target_properties(${target} PROPERTIES
            CXX_CLANG_TIDY "${SCAN135_CLANG_TIDY_EXE};--extra-arg=-Wno-unknown-warning-option")
    endif()
endfunction()

# ---------------------------------------------------------------------------
# All of the above
# ---------------------------------------------------------------------------
function(scan135_configure_target target)
    target_compile_features(${target} PUBLIC cxx_std_17)
    # Always position-independent, also without hardening: the static libraries
    # must link into shared objects (Python extensions, plugins).
    set_target_properties(${target} PROPERTIES CXX_EXTENSIONS OFF POSITION_INDEPENDENT_CODE ON)
    scan135_set_warnings(${target})
    scan135_enable_hardening(${target})
    scan135_enable_sanitizers(${target})
    scan135_enable_clang_tidy(${target})
endfunction()
