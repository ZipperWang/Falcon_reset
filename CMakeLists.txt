cmake_minimum_required(VERSION 3.20)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
find_program(CMAKE_C_COMPILER arm-none-eabi-gcc REQUIRED)
set(CMAKE_ASM_COMPILER "${CMAKE_C_COMPILER}")
find_program(OBJCOPY arm-none-eabi-objcopy REQUIRED)
find_program(SIZE_TOOL arm-none-eabi-size REQUIRED)
project(mc02_merged LANGUAGES C ASM)

set(CUBE_H7 "$ENV{USERPROFILE}/STM32Cube/Repository/STM32Cube_FW_H7_V1.12.1" CACHE PATH "STM32CubeH7")
file(TO_CMAKE_PATH "${CUBE_H7}" CUBE_H7)
set(CMSIS "${CUBE_H7}/Drivers/CMSIS")
set(DEVICE "${CMSIS}/Device/ST/STM32H7xx")
set(STARTUP "${DEVICE}/Source/Templates/gcc/startup_stm32h723xx.s")
set(SYSTEM "${DEVICE}/Source/Templates/system_stm32h7xx.c")
set(ARCH -mcpu=cortex-m7 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard)
set(LDSCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/mc02_merged.ld")
set(OUT "${CMAKE_CURRENT_SOURCE_DIR}/artifacts" CACHE PATH "MC02 merged firmware output")
option(MC02_GIMBAL_TRIAL "云台三倍响应试车，机械臂保持失能" OFF)

add_executable(mc02_merged
    board.c
    arm.c
    arm_ik.c
    gimbal.c
    chassis.c
    "${STARTUP}"
    "${SYSTEM}"
)

if(MC02_GIMBAL_TRIAL)
    target_compile_definitions(mc02_merged PRIVATE MC02_GIMBAL_TRIAL=1)
    set(OUT "${OUT}/gimbal_trial")
endif()

set_target_properties(mc02_merged PROPERTIES
    C_STANDARD 11
    C_EXTENSIONS OFF
    SUFFIX ".elf"
    RUNTIME_OUTPUT_DIRECTORY "${OUT}"
    LINK_DEPENDS "${LDSCRIPT}"
)

target_include_directories(mc02_merged SYSTEM PRIVATE "${CMSIS}/Include" "${DEVICE}/Include")
target_compile_definitions(mc02_merged PRIVATE STM32H723xx USE_PWR_LDO_SUPPLY HSE_VALUE=24000000U)
target_compile_options(mc02_merged PRIVATE ${ARCH} -O2 -g3 -ffunction-sections -fdata-sections)
set_source_files_properties(board.c arm.c arm_ik.c gimbal.c chassis.c PROPERTIES COMPILE_OPTIONS
    "-Wall;-Wextra;-Werror;-Wshadow;-Wdouble-promotion;-Wformat=2")
target_link_options(mc02_merged PRIVATE ${ARCH} --specs=nano.specs -nostartfiles
    "-T${LDSCRIPT}" -Wl,--gc-sections,--fatal-warnings
    "-Wl,-Map=${OUT}/mc02_merged.map" -Wl,--print-memory-usage)
target_link_libraries(mc02_merged PRIVATE m)

add_custom_command(TARGET mc02_merged POST_BUILD
    COMMAND "${OBJCOPY}" -O binary "$<TARGET_FILE:mc02_merged>" "${OUT}/mc02_merged.bin"
    COMMAND "${SIZE_TOOL}" "$<TARGET_FILE:mc02_merged>"
    BYPRODUCTS "${OUT}/mc02_merged.bin" VERBATIM)
