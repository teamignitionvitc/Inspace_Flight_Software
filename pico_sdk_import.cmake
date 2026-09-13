# This is a copy of <PICO_SDK_PATH>/external/pico_sdk_import.cmake

if (DEFINED ENV{PICO_SDK_PATH} AND (NOT PICO_SDK_PATH))
    set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}")
    message("Using PICO_SDK_PATH from environment ('${PICO_SDK_PATH}')")
endif ()

if (NOT PICO_SDK_PATH)
    if (WIN32)
        set(PICO_SDK_PATH "C:/pico-sdk")
    else ()
        set(PICO_SDK_PATH "$ENV{HOME}/pico/pico-sdk")
    endif ()
    message("Using default PICO_SDK_PATH ('${PICO_SDK_PATH}')")
endif ()

set(PICO_SDK_PATH "${PICO_SDK_PATH}" CACHE PATH "Path to the Pico SDK")

# Get absolute path
get_filename_component(PICO_SDK_PATH "${PICO_SDK_PATH}" REALPATH BASE_DIR "${CMAKE_BINARY_DIR}")

if (NOT EXISTS "${PICO_SDK_PATH}/pico_sdk_init.cmake")
    message(FATAL_ERROR "Directory '${PICO_SDK_PATH}' not found or does not contain pico_sdk_init.cmake")
endif ()

set(PICO_SDK_PATH_HERITAGE "${PICO_SDK_PATH}")
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)
