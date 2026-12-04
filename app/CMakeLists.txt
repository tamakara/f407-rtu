cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME app)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# ==================== Stage 8A: Dual-Slot A/B XIP Configuration ====================
set(APP_SLOT "A" CACHE STRING "Target XIP Flash slot: A (0x08020000) or B (0x08080000)")
option(APP_SIM_BAD_FW "Build intentionally bad firmware that hangs before confirm" OFF)

if(APP_SLOT STREQUAL "B")
    set(APP_FLASH_ORIGIN "0x08080000")
    set(APP_VECT_OFFSET "0x00080000U")
    set(APP_SLOT_ID_VAL 1)
    if(APP_SIM_BAD_FW)
        set(APP_FW_VER_STR "v1.9-SlotB-BAD")
    else()
        set(APP_FW_VER_STR "v1.1-SlotB")
    endif()
elseif(APP_SLOT STREQUAL "A")
    set(APP_FLASH_ORIGIN "0x08020000")
    set(APP_VECT_OFFSET "0x00020000U")
    set(APP_SLOT_ID_VAL 0)
    if(APP_SIM_BAD_FW)
        set(APP_FW_VER_STR "v1.9-SlotA-BAD")
    else()
        set(APP_FW_VER_STR "v1.0-SlotA")
    endif()
else()
    message(FATAL_ERROR "Invalid APP_SLOT='${APP_SLOT}'. Must be 'A' or 'B'.")
endif()

# Dynamically generate slot-specific linker script from CubeMX master .ld (preserves .noinit)
file(READ "${CMAKE_SOURCE_DIR}/STM32F407XX_FLASH.ld" _APP_LD_CONTENT)
string(REGEX REPLACE
    "FLASH \\(rx\\)[ \t]*:[ \t]*ORIGIN = [^,\r\n]+,[ \t]*LENGTH = [^\r\n]+"
    "FLASH (rx)      : ORIGIN = ${APP_FLASH_ORIGIN}, LENGTH = 384K"
    _APP_LD_CONTENT
    "${_APP_LD_CONTENT}"
)
set(APP_GENERATED_LD "${CMAKE_BINARY_DIR}/app_slot_${APP_SLOT}.ld")
file(WRITE "${APP_GENERATED_LD}" "${_APP_LD_CONTENT}")
string(REGEX REPLACE
    "-T \"[^\"]*STM32F407[xX][xX]_FLASH\\.ld\""
    "-T \"${APP_GENERATED_LD}\""
    CMAKE_EXE_LINKER_FLAGS
    "${CMAKE_EXE_LINKER_FLAGS}"
)
message(STATUS "App XIP Slot=${APP_SLOT}, ORIGIN=${APP_FLASH_ORIGIN} (384K), VECT_TAB_OFFSET=${APP_VECT_OFFSET}, VER=${APP_FW_VER_STR}")

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

file(GLOB USER_BSP_SOURCES CONFIGURE_DEPENDS "User/BSP/Src/*.c")
file(GLOB USER_DRIVER_SOURCES CONFIGURE_DEPENDS "User/Drivers/Src/*.c")
file(GLOB USER_MIDDLEWARE_SOURCES CONFIGURE_DEPENDS "User/Middleware/Src/*.c")
file(GLOB USER_APP_SOURCES CONFIGURE_DEPENDS "User/App/Src/*.c")

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${USER_BSP_SOURCES}
    ${USER_DRIVER_SOURCES}
    ${USER_MIDDLEWARE_SOURCES}
    ${USER_APP_SOURCES}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    User/BSP/Inc
    User/Drivers/Inc
    User/Middleware/Inc
    User/App/Inc
)

# Add project symbols (macros)
# Propagate VTOR relocation macros to stm32cubemx INTERFACE so system_stm32f4xx.c sees them!
target_compile_definitions(stm32cubemx INTERFACE
    USER_VECT_TAB_ADDRESS
    VECT_TAB_OFFSET=${APP_VECT_OFFSET}
)

target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    APP_SLOT_ID=${APP_SLOT_ID_VAL}
    APP_FW_VER_STR=\"${APP_FW_VER_STR}\"
    $<$<BOOL:${APP_SIM_BAD_FW}>:APP_SIM_BAD_FW=1>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.bin (Slot ${APP_SLOT})"
)
