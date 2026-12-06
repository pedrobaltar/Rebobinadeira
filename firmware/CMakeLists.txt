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

cmake_minimum_required(VERSION 3.13)

# FreeRTOS vem junto, na pasta FreeRTOS-Kernel do projeto
set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/FreeRTOS-Kernel)

include(pico_sdk_import.cmake)
include(FreeRTOS_Kernel_import.cmake)

project(rebobinadeira C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(rebobinadeira
    src/main.c
    src/pid.c
    src/malhas.c
)
target_include_directories(rebobinadeira PRIVATE src)

target_link_libraries(rebobinadeira
    pico_stdlib
    hardware_adc
    hardware_pwm
    hardware_clocks
    hardware_i2c
    FreeRTOS-Kernel
    FreeRTOS-Kernel-Heap4
)

# Serial pela USB (telemetria e mensagens de estado)
pico_enable_stdio_usb(rebobinadeira 1)
pico_enable_stdio_uart(rebobinadeira 0)

pico_add_extra_outputs(rebobinadeira)   # gera o .uf2
