cmake_minimum_required(VERSION 3.20)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

project(stm32_firmware C ASM)

set(STM32_SOURCES
    USER/main.c
    USER/stm32f10x_it.c
    USER/system_stm32f10x.c
    HARDWARE/LED/led.c
    HARDWARE/KEY/key.c
    HARDWARE/LCD/lcd.c
    SYSTEM/delay/delay.c
    SYSTEM/sys/sys.c
    SYSTEM/usart/usart.c
    CORE/core_cm3.c
    CORE/startup_stm32f10x_hd.s
    STM32F10x_FWLib/src/misc.c
    STM32F10x_FWLib/src/stm32f10x_fsmc.c
    STM32F10x_FWLib/src/stm32f10x_gpio.c
    STM32F10x_FWLib/src/stm32f10x_rcc.c
    STM32F10x_FWLib/src/stm32f10x_usart.c
    STM32F10x_FWLib/src/stm32f10x_dac.c
    STM32F10x_FWLib/src/stm32f10x_adc.c
    STM32F10x_FWLib/src/stm32f10x_exti.c
    STM32F10x_FWLib/src/stm32f10x_tim.c
)

add_executable(stm32_firmware.elf ${STM32_SOURCES})

target_include_directories(stm32_firmware.elf PRIVATE
    USER
    CORE
    STM32F10x_FWLib/inc
    SYSTEM/delay
    SYSTEM/sys
    SYSTEM/usart
    HARDWARE/LED
    HARDWARE/KEY
    HARDWARE/LCD
)

target_compile_definitions(stm32_firmware.elf PRIVATE
    STM32F10X_HD
    USE_STDPERIPH_DRIVER
)

target_compile_options(stm32_firmware.elf PRIVATE
    -mcpu=cortex-m3
    -mthumb
    -mfloat-abi=soft
    -ffunction-sections
    -fdata-sections
    -Wall
    $<$<COMPILE_LANGUAGE:C>:-std=gnu89>
    $<$<CONFIG:Release>:-O2>
    $<$<CONFIG:Debug>:-Og -g3>
)

target_link_options(stm32_firmware.elf PRIVATE
    -T${CMAKE_SOURCE_DIR}/STM32F103ZETX_FLASH.ld
    -mcpu=cortex-m3
    -mthumb
    -mfloat-abi=soft
    --specs=nano.specs
    --specs=nosys.specs
    -Wl,--gc-sections
    -u _printf_float
    -Wl,-Map=${CMAKE_BINARY_DIR}/stm32_firmware.map,--cref
)

target_link_libraries(stm32_firmware.elf PRIVATE m)

add_custom_command(TARGET stm32_firmware.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:stm32_firmware.elf> ${CMAKE_BINARY_DIR}/stm32_firmware.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:stm32_firmware.elf> ${CMAKE_BINARY_DIR}/stm32_firmware.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:stm32_firmware.elf>
    COMMENT "Generating stm32_firmware.hex and stm32_firmware.bin"
)
