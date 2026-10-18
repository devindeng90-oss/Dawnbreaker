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
set(CMAKE_PROJECT_NAME ROBOT-COMPETITION)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${CMAKE_SOURCE_DIR}/Core/Src/chassis.c
    ${CMAKE_SOURCE_DIR}/Core/Src/chassis_link.c
    ${CMAKE_SOURCE_DIR}/Core/Src/chassis_ps2.c
)

# ==============================================================================
# 点灯自检构建（-DLED_CHECK_BUILD=ON）
# ------------------------------------------------------------------------------
# 与底盘固件**同一个工程、同一个 CubeMX 生成的代码**，只换各自的 main：
#   底盘固件 : Core/Src/main.c               （默认）
#   点灯自检 : tools/led_check/main_led_check.c
#
# 为什么用参数切换而不是直接改 main.c：
#   main.c 是 CubeMX 生成物，手工改过的内容在重新生成时会被覆盖。
#   用参数隔离，两份 main 各占一个文件，互不干扰，生成的 main.c 也能保持原样。
#
# 用法：
#   cmake -S . -B build-led -G Ninja \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
#         -DLED_CHECK_BUILD=ON -DCMAKE_BUILD_TYPE=Debug
#   cmake --build build-led
# ==============================================================================
option(LED_CHECK_BUILD "构建点灯自检固件（用 tools/led_check 的 main）" OFF)
set(LED_TEST_MODE "" CACHE STRING "点灯自检的测试模式（1/2/3/4，空=用 led_config.h 的默认值）")

if(LED_CHECK_BUILD)
    # 把 CubeMX 生成的 main.c 标记成"只当头文件"，从而排除出编译
    # （比从 INTERFACE_SOURCES 里删更稳，CMake 各版本行为一致）
    set_source_files_properties(
        ${CMAKE_SOURCE_DIR}/Core/Src/main.c
        PROPERTIES HEADER_FILE_ONLY TRUE
    )

    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/tools/led_check/main_led_check.c
        ${CMAKE_SOURCE_DIR}/tools/led_check/led_check.c
        ${CMAKE_SOURCE_DIR}/tools/led_check/led_check_board.c
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/tools/led_check
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        LED_CHECK_BUILD=1
    )

    # 测试模式：只有真的传了值才定义。
    # 注意必须显式转成编译宏 —— CMake 的 -D 变量只进 CMakeCache，不会自动变成 C 宏，
    # 漏掉这一步会出现"四种模式编出来一模一样"的假象。
    if(NOT LED_TEST_MODE STREQUAL "")
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
            LED_TEST_MODE=${LED_TEST_MODE}
        )
        message(STATUS "LED_CHECK_BUILD=ON  -> 点灯自检固件，测试模式 = ${LED_TEST_MODE}")
    else()
        message(STATUS "LED_CHECK_BUILD=ON  -> 点灯自检固件，测试模式 = 默认(3)")
    endif()
endif()

# ==============================================================================
# 舵机自检构建（-DSERVO_CHECK_BUILD=ON）
# ------------------------------------------------------------------------------
# 与点灯自检同一套路：同一个工程、同一份 CubeMX 生成代码，只换各自的 main。
#   底盘固件 : Core/Src/main.c                 （默认）
#   点灯自检 : tools/led_check/main_led_check.c
#   舵机自检 : tools/servo_check/main_servo_check.c
#
# 用途：基础功能 ④（单舵机转动）/ ⑤（≥3 舵机转到非初始位并保持静止）。
#       舵机单独占 TIM4（50 Hz），不碰 TIM3 的电机 PWM（10 kHz）——
#       同一定时器的所有通道共用 ARR，频率是"定时器级"的，混用必然牺牲一个。
#
# 用法：
#   cmake -S . -B build-servo -G Ninja \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
#         -DSERVO_CHECK_BUILD=ON -DSERVO_TEST_MODE=3 -DCMAKE_BUILD_TYPE=Debug
#   cmake --build build-servo
#
# 舵机数量（默认 3，可到 4）：加 -DSERVO_COUNT=4
# ==============================================================================
option(SERVO_CHECK_BUILD "构建舵机自检固件（用 tools/servo_check 的 main）" OFF)
set(SERVO_TEST_MODE "" CACHE STRING "舵机自检的测试模式（1/2/3/4，空=用 servo_config.h 的默认值 3）")
set(SERVO_COUNT "" CACHE STRING "舵机数量（3~4，空=用 servo_config.h 的默认值 3）")

# ==============================================================================
# 机械臂构建（-DARM_CHECK_BUILD=ON）
# ------------------------------------------------------------------------------
# 与上面两套自检同一套路，但**复用已有的舵机驱动**：
#   机械臂 : tools/arm_check/main_arm_check.c（轨迹层 arm.c）+ tools/servo_check/servo_check.c（TIM4 输出层）
#
# 原因：机械臂的三个关节就是接在 TIM4 的 PB6/PB7/PB8 上的三路舵机，
#       底层不需要第二套 PWM 驱动，只在它上面叠一层"限位 + 轨迹规划"。
#
# 用法：
#   cmake -S . -B build-arm -G Ninja \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
#         -DARM_CHECK_BUILD=ON -DARM_TEST_MODE=3 -DCMAKE_BUILD_TYPE=Debug
#   cmake --build build-arm
#
# 关节数（默认 3 = 大臂 + 小臂升降 + 1 路展示）：加 -DARM_JOINT_COUNT=2 可退回纯升降调试
# ⚠ 关节数 < 3 时手册的 ⑤（舵机多项，要求 ≥3 个舵机）不成立，本轮提交少一项。
# ==============================================================================
option(ARM_CHECK_BUILD "构建机械臂固件（用 tools/arm_check 的 main）" OFF)
set(ARM_TEST_MODE "" CACHE STRING "机械臂测试模式（1/2/3/4/5，空=用 main_arm_check.c 的默认值 3）")
set(ARM_JOINT_COUNT "" CACHE STRING "机械臂关节数（2~3，空=用 arm_config.h 的默认值 3）")

# ==============================================================================
# 整车固件（-DVEHICLE_BUILD=ON）—— 装车后真正要跑的那一份
# ------------------------------------------------------------------------------
# 与上面三套自检的关键区别：**不换 main**。
#   自检固件是"演示一次就完"，各自带一份 main，所以要把 CubeMX 的 main.c 排除掉；
#   整车固件是"长期运行"的正经固件，底盘本来就是 main.c 的产物，
#   机械臂只是挂在同一个 while(1) 里的第二个 20 ms 任务 —— 没有第二份 main。
#
# 于是这里只做三件事：
#   ① 把机械臂的轨迹层（arm.c）和舵机输出层（servo_check.c）加进编译；
#   ② 定义 VEHICLE_BUILD，让 main.c 的 USER CODE 区把机械臂挂上去；
#   ③ 把机械臂的两个参数（关节数、TIM4 路数）落成编译宏。
#
# 为什么串口不用抢：底盘用中断逐字节收 8 字节帧，机械臂的指令从帧的
# status 扩展位取（见 chassis_input.h 的 AUX_*），所以全程只有底盘碰 USART1。
#
# 用法：
#   cmake -S . -B build-vehicle -G Ninja \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
#         -DVEHICLE_BUILD=ON -DCMAKE_BUILD_TYPE=Debug
#   cmake --build build-vehicle
# ==============================================================================
option(VEHICLE_BUILD "整车固件：底盘 + 机械臂（仍用 Core/Src/main.c）" OFF)
option(VEHICLE_PS2 "整车固件用手柄直读：PS2 接 PB10/PB11/PB13/PB14，不用 Nano 桥" OFF)
option(VEHICLE_PS2_SCAN "PS2 开机自检：遍历 CMD 极性 × 位时序四组参数，把回读 ID 打出来" OFF)
option(VEHICLE_WHEELTEST "上电逐轮点动自检：FL→FR→RL→RR 各正转 2 s、反转 2 s，排查某一路电机没转" OFF)
option(VEHICLE_PINPROBE "引脚直驱探针：把四路 PWM 脚改成 GPIO 软件方波，判定那根线通不通" OFF)
set(VEHICLE_ARM_PRINT "" CACHE STRING "整车固件调试打印：1=每 1 s 打一行机械臂状态（空=0，正式跑保持关）")

# 三套"换 main"的构建都要把 Core/Src/main.c 排除出编译，同时开必然符号冲突，
# 直接在配置阶段拦下（而不是等链接时报重复定义 main）。
# VEHICLE_BUILD 相反：它**就是**用 main.c，所以也不能跟它们同时开。
set(_main_swap_count 0)
foreach(_b LED_CHECK_BUILD SERVO_CHECK_BUILD ARM_CHECK_BUILD)
    if(${_b})
        math(EXPR _main_swap_count "${_main_swap_count} + 1")
    endif()
endforeach()
if(_main_swap_count GREATER 1)
    message(FATAL_ERROR
        "LED_CHECK_BUILD / SERVO_CHECK_BUILD / ARM_CHECK_BUILD 三者最多只能开一个："
        "它们都要把 Core/Src/main.c 排除出编译并各自提供一份 main()。请分多次配置。")
endif()
if(VEHICLE_BUILD AND _main_swap_count GREATER 0)
    message(FATAL_ERROR
        "VEHICLE_BUILD 不能与 LED_CHECK_BUILD / SERVO_CHECK_BUILD / ARM_CHECK_BUILD 同时开："
        "整车固件用的就是 Core/Src/main.c，自检固件会把它排除掉。请分多次配置。")
endif()

if(SERVO_CHECK_BUILD)
    set_source_files_properties(
        ${CMAKE_SOURCE_DIR}/Core/Src/main.c
        PROPERTIES HEADER_FILE_ONLY TRUE
    )

    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/tools/servo_check/main_servo_check.c
        ${CMAKE_SOURCE_DIR}/tools/servo_check/servo_check.c
        ${CMAKE_SOURCE_DIR}/tools/servo_check/servo_check_board.c
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/tools/servo_check
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        SERVO_CHECK_BUILD=1
    )

    # 与点灯一样：-D 变量只进 CMakeCache，必须显式转成编译宏，
    # 否则四种模式会编出完全相同的 ELF。
    if(NOT SERVO_TEST_MODE STREQUAL "")
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
            SERVO_TEST_MODE=${SERVO_TEST_MODE}
        )
        message(STATUS "SERVO_CHECK_BUILD=ON  -> 舵机自检固件，测试模式 = ${SERVO_TEST_MODE}")
    else()
        message(STATUS "SERVO_CHECK_BUILD=ON  -> 舵机自检固件，测试模式 = 默认(3)")
    endif()

    if(NOT SERVO_COUNT STREQUAL "")
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
            SERVO_COUNT=${SERVO_COUNT}
        )
        message(STATUS "                        舵机数量 = ${SERVO_COUNT}（servo_config.h 里为 3~4）")
    endif()
endif()

# ==============================================================================
# 机械臂构建（-DARM_CHECK_BUILD=ON）
# ------------------------------------------------------------------------------
# 复用 tools/servo_check 的舵机驱动作为输出层，只额外加轨迹层 arm.c。
if(ARM_CHECK_BUILD)
    set_source_files_properties(
        ${CMAKE_SOURCE_DIR}/Core/Src/main.c
        PROPERTIES HEADER_FILE_ONLY TRUE
    )

    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/tools/arm_check/main_arm_check.c
        ${CMAKE_SOURCE_DIR}/tools/arm_check/arm.c
        ${CMAKE_SOURCE_DIR}/tools/servo_check/servo_check.c
        ${CMAKE_SOURCE_DIR}/tools/servo_check/servo_check_board.c
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/tools/arm_check
        ${CMAKE_SOURCE_DIR}/tools/servo_check
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        ARM_CHECK_BUILD=1
    )

    # 机械臂关节数默认 3：大臂 + 小臂（升降组）+ 展示舵机。TIM4 起 3 路 50 Hz
    if(ARM_JOINT_COUNT STREQUAL "")
        set(_arm_joint_count 3)
    else()
        set(_arm_joint_count ${ARM_JOINT_COUNT})
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        ARM_JOINT_COUNT=${_arm_joint_count}
    )

    # TIM4 起用通道数：至少跟关节数一样多；固定给 3 是为了让补装第 3 只舵机时不用改配置
    # （servo_config.h 有一个 SERVO_COUNT ≥ 3 的断言，那是舵机自检固件的口径）
    if(SERVO_COUNT STREQUAL "")
        set(_arm_servo_count 3)
    else()
        set(_arm_servo_count ${SERVO_COUNT})
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        SERVO_COUNT=${_arm_servo_count}
    )

    # 同样：-D 变量只进 CMakeCache，必须显式转成编译宏，否则各模式会编出相同的 ELF
    if(NOT ARM_TEST_MODE STREQUAL "")
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
            ARM_TEST_MODE=${ARM_TEST_MODE}
        )
        message(STATUS "ARM_CHECK_BUILD=ON    -> 机械臂固件，测试模式 = ${ARM_TEST_MODE}")
    else()
        message(STATUS "ARM_CHECK_BUILD=ON    -> 机械臂固件，测试模式 = 默认(3)")
    endif()

    message(STATUS "                        关节数 = ${_arm_joint_count}（升降组 2 + 展示舵机）")
    message(STATUS "                        舵机路数 = ${_arm_servo_count}（TIM4 PB6~PB8）")
    if(_arm_joint_count LESS 3)
        message(STATUS "                        ⚠ 关节数 < 3：⑤（舵机多项）要求 ≥3 个舵机，本轮少一项")
    endif()
endif()

# ==============================================================================
# 整车固件（-DVEHICLE_BUILD=ON）：底盘 + 机械臂，共用 main.c
# ==============================================================================
if(VEHICLE_BUILD)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/Core/Src/vehicle_arm.c
        ${CMAKE_SOURCE_DIR}/tools/arm_check/arm.c
        ${CMAKE_SOURCE_DIR}/tools/servo_check/servo_check.c
    )
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/tools/arm_check
        ${CMAKE_SOURCE_DIR}/tools/servo_check
    )

    # 关节数与 TIM4 路数沿用机械臂那套参数，命令行可覆盖（-DARM_JOINT_COUNT=2）
    if(ARM_JOINT_COUNT STREQUAL "")
        set(_veh_joints 3)
    else()
        set(_veh_joints ${ARM_JOINT_COUNT})
    endif()
    if(SERVO_COUNT STREQUAL "")
        set(_veh_servo 3)
    else()
        set(_veh_servo ${SERVO_COUNT})
    endif()

    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        VEHICLE_BUILD=1
        ARM_JOINT_COUNT=${_veh_joints}
        SERVO_COUNT=${_veh_servo}
    )

    # 调试打印同样要显式转成宏：-D 变量只进 CMakeCache，不转就永远编不出打印
    if(NOT VEHICLE_ARM_PRINT STREQUAL "")
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
            VEHICLE_ARM_PRINT=${VEHICLE_ARM_PRINT}
        )
    endif()

    # 输入源二选一：默认收串口帧（CH340 或 Nano 桥），VEHICLE_PS2=ON 改成板载直读。
    # chassis_config.h 用 #ifndef 保护 CHASSIS_INPUT_MODE，所以这里 -D 能覆盖默认值。
    if(VEHICLE_PS2)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
            CHASSIS_INPUT_MODE=2
        )
        # 自检默认关。首次接线时打开，一次烧录就能看清哪组极性/时序可用
        if(VEHICLE_PS2_SCAN)
            target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
                PS2_AUTOSCAN=1
            )
        endif()
    endif()

    # 逐轮点动自检：上电后阻塞约 9 s，一次只让一只轮子转。用来区分
    # "固件输出了 706" 与 "电机真的转了" —— 线松/通道坏时串口照样打印 706。
    if(VEHICLE_WHEELTEST)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
            VEHICLE_WHEELTEST=1
        )
        message(STATUS "                        逐轮点动自检 = 开（上电先 FL→FR→RL→RR 各 2 s，仅调试用）")
    endif()

    if(VEHICLE_PINPROBE)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
            VEHICLE_PINPROBE=1
        )
        message(STATUS "                        引脚直驱探针 = 开（PWM 脚改 GPIO 软件方波 4 s，仅判定用）")
    endif()

    message(STATUS "VEHICLE_BUILD=ON      -> 整车固件：底盘 + 机械臂（用 Core/Src/main.c）")
    message(STATUS "                        关节数 = ${_veh_joints}（升降组 2 + 展示舵机）")
    message(STATUS "                        舵机路数 = ${_veh_servo}（TIM4 PB6~PB8）")
    if(VEHICLE_PS2)
        message(STATUS "                        输入 = 手柄直读（PS2 接 PB10/PB11/PB13/PB14）")
        message(STATUS "                        不再需要 Nano 桥，PA10 空出来")
        if(VEHICLE_PS2_SCAN)
            message(STATUS "                        PS2 开机自检 = 开（上电遍历 4 组参数并打印 ID）")
        endif()
    else()
        message(STATUS "                        输入 = 串口帧（CH340 或 Nano 桥 → PA10）")
        message(STATUS "                        机械臂指令：status bit1=UP bit2=DOWN bit3=DEMO")
    endif()
    if(VEHICLE_ARM_PRINT STREQUAL "1")
        message(STATUS "                        调试打印 = 开（每 1 s 一行 arm 状态，录制时请关掉）")
    endif()
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    #
    # ---- 底盘配置开关（这里的定义会覆盖 chassis_config.h 里的默认值）----
    #
    # 驱动芯片：比赛硬件为 DRV8833（每电机 1 PWM + 1 DIR，反向取互补占空比）。
    # 如需临时退回 L298N，把下面这行注释掉即可。
    CHASSIS_DRIVER=CHASSIS_DRV_DRV8833
    #
    # DRV8833 的 nSLEEP（SLP）必须为高才允许输出。这里默认交给 PB5 拉高，
    # 板上 SLP 已自带外部上拉时可删掉本行（引脚即释放）。
    CHASSIS_NSLEEP_ENABLE=1
    #
    # 轮数：CHASSIS_WHEELS_4（默认）/ CHASSIS_WHEELS_2
    # CHASSIS_WHEEL_COUNT=CHASSIS_WHEELS_4
    #
    # 输入方式：CHASSIS_INPUT_UART（默认，Nano 桥）/ CHASSIS_INPUT_PS2（板载直读）
    # CHASSIS_INPUT_MODE=CHASSIS_INPUT_UART
    #
    # 控制方式：CHASSIS_CTRL_KEY（默认，按键）/ CHASSIS_CTRL_STICK（摇杆）
    # CHASSIS_CTRL_MODE=CHASSIS_CTRL_KEY
    #
    # 横移（麦轮专属）：1 = 开（默认）／0 = 关，退化为"前后 + 速度差转向"。
    # 本车 60mm 麦轮是固定卡扣安装、无转向机构，车头朝向只由左右轮
    # 速度差决定；横移靠辊子 45° + 速度差。若上机发现若干卡扣把左右轮
    # 装成了同一朝向（横移变斜走/原地打转），在这里给 0 即可退回，
    # 不必改运动学。命令行也可覆盖：-DCHASSIS_STRAFE_ENABLE=0
    # CHASSIS_STRAFE_ENABLE=0
)

# ---- 横移开关从命令行覆盖（-DCHASSIS_STRAFE_ENABLE=0）----
# 与上面的 SERVO_TEST_MODE 同一个坑：-D 变量只进 CMakeCache，必须显式转成宏，
# 否则"命令行给了 0"和"没给"会编出完全相同的 ELF。
# 不传则用 chassis_config.h 里的默认值 1（麦轮全向）。
set(CHASSIS_STRAFE_ENABLE "" CACHE STRING "底盘横移：1=开（默认）0=关（退化为前后+差速转向）")
if(NOT CHASSIS_STRAFE_ENABLE STREQUAL "")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        CHASSIS_STRAFE_ENABLE=${CHASSIS_STRAFE_ENABLE}
    )
    if(CHASSIS_STRAFE_ENABLE EQUAL 0)
        message(STATUS "底盘横移 = 关（CHASSIS_STRAFE_ENABLE=0）→ 前后 + 纯速度差转向，L1/R1 无输出")
    else()
        message(STATUS "底盘横移 = 开（CHASSIS_STRAFE_ENABLE=${CHASSIS_STRAFE_ENABLE}）→ 麦轮全向")
    endif()
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
