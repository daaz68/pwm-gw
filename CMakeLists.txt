cmake_minimum_required(VERSION 3.13)

# Set board-specific variables before including SDK
set(PICO_PLATFORM rp2040)
set(PICO_BOARD waveshare_rp2040_zero)

# Set PICO_SDK_PATH if not already set
if(NOT DEFINED PICO_SDK_PATH)
    set(PICO_SDK_PATH "/home/daaz/work/pico/pico-sdk")
endif()

# Pull in Pico SDK (must be before project())
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)

project(pwm_duty_cycle_measurement C CXX ASM)

# Initialize Pico SDK
pico_sdk_init()

# Add executable
add_executable(pwm_measure
    pwm_measure.c
)

# Configure target
pico_enable_stdio_usb(pwm_measure 0)
pico_enable_stdio_uart(pwm_measure 1)
add_definitions(-DPICO_DEFAULT_UART_BAUD_RATE=115200)
pico_add_extra_outputs(pwm_measure)

# Link against Pico libraries
target_link_libraries(pwm_measure
    pico_stdlib
    hardware_pwm
    hardware_gpio
    hardware_irq
	hardware_uart
	pico_stdio_uart
)
