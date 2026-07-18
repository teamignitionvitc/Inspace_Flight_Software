cmake_minimum_required(VERSION 3.13)

# Initialize Pico SDK
include(pico_sdk_import.cmake)

project(inspace_flight_software C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Initialize SDK configuration
pico_sdk_init()

# List of source files
set(SOURCES
    app/main.c
    app/core_manager.c
    hal/hal_gpio.c
    hal/hal_timer.c
    hal/hal_i2c.c
    hal/hal_spi.c
    hal/hal_uart.c
    hal/hal_pwm.c
    drivers/sensors/bmp390.c
    drivers/sensors/bno055.c
    drivers/sensors/mpu6050.c
    drivers/sensors/ds3231.c
    drivers/sensors/sd_spi.c
    drivers/actuators/servo.c
    drivers/actuators/rgb_led.c
    protocols/gps_nmea.c
    middleware/scheduler.c
    middleware/ipc.c
    middleware/sensor_manager.c
    estimation/kalman_filter.c
    estimation/madgwick.c
    flight/state_machine.c
    flight/apogee_detect.c
    flight/recovery.c
    telemetry/telemetry.c
    logger/logger.c
)

# Add executable
add_executable(inspace_flight_software ${SOURCES})

# Generate PIO header
pico_generate_pio_header(inspace_flight_software ${CMAKE_CURRENT_LIST_DIR}/hal/ws2812.pio)

# Include directories
target_include_directories(inspace_flight_software PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/config
    ${CMAKE_CURRENT_LIST_DIR}/hal
    ${CMAKE_CURRENT_LIST_DIR}/drivers
    ${CMAKE_CURRENT_LIST_DIR}/middleware
    ${CMAKE_CURRENT_LIST_DIR}/estimation
    ${CMAKE_CURRENT_LIST_DIR}/flight
    ${CMAKE_CURRENT_LIST_DIR}/telemetry
    ${CMAKE_CURRENT_LIST_DIR}/protocols
    ${CMAKE_CURRENT_LIST_DIR}/logger
    ${CMAKE_CURRENT_LIST_DIR}/app
)

# Link hardware libraries and multicore
target_link_libraries(inspace_flight_software PRIVATE
    pico_stdlib
    pico_multicore
    pico_util
    hardware_i2c
    hardware_spi
    hardware_uart
    hardware_pwm
    hardware_watchdog
    hardware_pio
    m
)

# Enable USB serial output, disable default UART standard output
pico_enable_stdio_usb(inspace_flight_software 1)
pico_enable_stdio_uart(inspace_flight_software 0)

# Create map/bin/hex/uf2 files
# pico_add_extra_outputs(inspace_flight_software)
