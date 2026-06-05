# Pico SDK Import File
# Sets up PICO_SDK_PATH and provides pico_sdk_init() macro

if(PICO_SDK_PATH AND EXISTS "${PICO_SDK_PATH}/pico_sdk_init.cmake")
    # SDK already configured
    return()
endif()

# Use environment variable or default path
set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}" CACHE PATH "Path to the Pico SDK")

if(NOT PICO_SDK_PATH OR NOT EXISTS "${PICO_SDK_PATH}/pico_sdk_init.cmake")
    # Try common locations
    set(__sdk_paths
        "/home/daaz/work/pico/pico-sdk"
        "${CMAKE_CURRENT_SOURCE_DIR}/pico-sdk"
    )
    foreach(__path IN LISTS __sdk_paths)
        if(EXISTS "${__path}/pico_sdk_init.cmake")
            set(PICO_SDK_PATH "${__path}" CACHE PATH "Path to the Pico SDK" FORCE)
            break()
        endif()
    endforeach()
endif()

if(NOT PICO_SDK_PATH OR NOT EXISTS "${PICO_SDK_PATH}/pico_sdk_init.cmake")
    message(FATAL_ERROR "Pico SDK not found. Please set PICO_SDK_PATH environment variable.")
endif()

# Export pico_sdk_init macro from the SDK
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)
