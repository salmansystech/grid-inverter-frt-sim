cmake_minimum_required(VERSION 3.16)
project(inv_ctrl C)

# Host build (default): float and double controller libraries, C unit tests,
# and shared libraries for the Python test bench in ../bench.
# Target build: cmake -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake
# builds a Cortex-M4F firmware image to check that the controller compiles
# for the MCU and to report its flash and RAM footprint.

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

option(INV_CTRL_WERROR "Treat compiler warnings as errors" OFF)

# Strict warnings for the controller itself. -Wdouble-promotion and
# -Wfloat-conversion catch accidental double maths in the float build,
# which a single-precision FPU would run in slow software emulation.
set(INV_CTRL_WARNINGS
    -Wall -Wextra -Wpedantic -Wshadow -Wcast-qual -Wstrict-prototypes
    -Wmissing-prototypes -Wdouble-promotion -Wfloat-conversion -Wconversion)
if(INV_CTRL_WERROR)
    list(APPEND INV_CTRL_WARNINGS -Werror)
endif()

set(INV_CTRL_SOURCES src/inv_ctrl.c)

if(CMAKE_CROSSCOMPILING)
    add_executable(inv_ctrl_cortex_m4f.elf target/cortex_m4f_main.c ${INV_CTRL_SOURCES})
    target_include_directories(inv_ctrl_cortex_m4f.elf PRIVATE include)
    target_compile_options(inv_ctrl_cortex_m4f.elf PRIVATE ${INV_CTRL_WARNINGS})
    target_link_libraries(inv_ctrl_cortex_m4f.elf PRIVATE m)
    add_custom_command(TARGET inv_ctrl_cortex_m4f.elf POST_BUILD
        COMMAND ${CMAKE_SIZE} inv_ctrl_cortex_m4f.elf
        COMMENT "Firmware image size (text = flash, data + bss = RAM)")
    return()
endif()

enable_testing()

foreach(precision float double)
    # Static library for the C unit tests
    add_library(inv_ctrl_${precision} STATIC ${INV_CTRL_SOURCES})
    # Shared library loaded by the Python test bench through ctypes
    add_library(inv_ctrl_${precision}_shared SHARED ${INV_CTRL_SOURCES})

    foreach(lib inv_ctrl_${precision} inv_ctrl_${precision}_shared)
        target_include_directories(${lib} PUBLIC include)
        target_compile_options(${lib} PRIVATE ${INV_CTRL_WARNINGS})
        if(precision STREQUAL "double")
            target_compile_definitions(${lib} PUBLIC INV_CTRL_DOUBLE)
        endif()
        if(NOT WIN32)
            target_link_libraries(${lib} PUBLIC m)
        endif()
    endforeach()
    if(MINGW)
        # Python loads the DLL without MinGW on its search path
        target_link_options(inv_ctrl_${precision}_shared PRIVATE -static-libgcc)
    endif()

    add_executable(test_inv_ctrl_${precision} tests/test_inv_ctrl.c)
    target_link_libraries(test_inv_ctrl_${precision} PRIVATE inv_ctrl_${precision})
    target_compile_options(test_inv_ctrl_${precision} PRIVATE -Wall -Wextra)
    add_test(NAME unit_${precision} COMMAND test_inv_ctrl_${precision})
endforeach()
