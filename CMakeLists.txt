cmake_minimum_required(VERSION 3.13)

set(PICO_SDK_PATH ~/.pico/pico-sdk/)
set(PICO_BOARD pico2)
include(pico_sdk_import.cmake)

project(mixerboard C CXX ASM)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

add_executable(mixerboard
  main.c
  usb_descriptors.c
)

target_include_directories(mixerboard PUBLIC ${CMAKE_CURRENT_LIST_DIR}/incl)

#pico_enable_stdio_usb(mixerboard 1)
#pico_enable_stdio_uart(mixerboard 0)
pico_add_extra_outputs(mixerboard)

target_link_libraries(mixerboard PUBLIC pico_stdlib pico_multicore pico_sync hardware_adc hardware_pwm tinyusb_device tinyusb_board)


