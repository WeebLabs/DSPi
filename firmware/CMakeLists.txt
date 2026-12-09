cmake_minimum_required(VERSION 3.12)

# Default SDK path to submodule location if not set via environment
if (NOT PICO_SDK_PATH AND NOT DEFINED ENV{PICO_SDK_PATH})
    set(PICO_SDK_PATH ${CMAKE_CURRENT_LIST_DIR}/pico-sdk)
endif()

# Always use local pico-extras (contains modified libraries)
set(PICO_EXTRAS_PATH ${CMAKE_CURRENT_LIST_DIR}/pico-extras CACHE PATH "" FORCE)

# Override the "pico"/"pico2" boards' PICO_FLASH_SPI_CLKDIV=2 default.  DSPi
# runs both platforms at 307.2 MHz, making div=2 yield a 153.6 MHz flash clock
# — above the W25Q080's 104-133 MHz rated max.  Reads survive (single-shot at
# boot) but erase/program can't be clocked reliably at that rate, and preset
# saves silently fail verification.  Divider 6 → 51.2 MHz, safely within spec.
# Must be set BEFORE pico_sdk_init() so it propagates to the boot2 build too.
add_compile_definitions(PICO_FLASH_SPI_CLKDIV=6)
# Note: PICO_FLASH_SPI_CLKDIV only reaches hardware on RP2040 (via boot2's SSI
# setup).  On RP2350, boot2 isn't executed at all by default, and the ROM's own
# XIP setup (CLKDIV≈3) stays in force.  The RP2350 override is done at runtime
# in DSPi/flash_clkdiv.c by writing QMI registers directly.

# The shipping image is the radio build, which detects at boot whether a radio is fitted.
# Its board must be a W one; pass -DPICO_BOARD=pico or pico2 with -DDSPI_RADIO=OFF for a plain image.
if (NOT DEFINED PICO_BOARD AND NOT DEFINED ENV{PICO_BOARD})
    if (PICO_PLATFORM MATCHES "^rp2350" OR "$ENV{PICO_PLATFORM}" MATCHES "^rp2350")
        set(PICO_BOARD pico2_w)
    else()
        set(PICO_BOARD pico_w)
    endif()
endif()

# Pull in PICO SDK (must be before project)
include(pico_sdk_import.cmake)

# We also need PICO EXTRAS
include(pico_extras_import.cmake)

project(pico_playground C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Initialize the Pico SDK
pico_sdk_init()

# Local multi-instance S/PDIF library (replaces system pico_audio_spdif)
add_subdirectory(pico-extras/src/rp2_common/pico_audio_spdif_multi)

# Multi-instance I2S library (same patterns as S/PDIF multi, independent)
add_subdirectory(pico-extras/src/rp2_common/pico_audio_i2s_multi)

# PWM output library (same instance contract as S/PDIF and I2S multi)
add_subdirectory(pico-extras/src/rp2_common/pico_audio_pwm_multi)

# S/PDIF receiver library (forked from elehobica/pico_spdif_rx, patched for DSPi)
add_subdirectory(pico-extras/src/rp2_common/pico_spdif_rx)

add_subdirectory(DSPi)
