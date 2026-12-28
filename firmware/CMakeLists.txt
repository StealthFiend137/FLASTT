# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(flastt_firmware C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
# SYSTEM marks its headers as third-party, so that GCC does not report warnings
# in them. It is switched off again so that it does not apply to our own code.
set_property(DIRECTORY PROPERTY SYSTEM ON)
pico_sdk_init()
set_property(DIRECTORY PROPERTY SYSTEM OFF)

# Add executable. Default name is the project name, version 0.1

# Our own source files. Add new ones here.
set(OWN_SOURCES
        main.c
)

add_executable(flastt_firmware ${OWN_SOURCES})

# Warnings are errors in our own code. They are set on our files, not on the
# target, because the SDK's source files are compiled as part of the same target.
set_source_files_properties(${OWN_SOURCES} PROPERTIES
        COMPILE_OPTIONS "-Wall;-Wextra;-Wconversion;-Werror"
)

pico_set_program_name(flastt_firmware "flastt_firmware")
pico_set_program_version(flastt_firmware "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(flastt_firmware 1)
pico_enable_stdio_usb(flastt_firmware 1)

# Add the standard library to the build
target_link_libraries(flastt_firmware
        pico_stdlib)

# Add the standard include files to the build
target_include_directories(flastt_firmware PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(flastt_firmware)

