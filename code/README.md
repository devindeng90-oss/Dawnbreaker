# 固件源码

参赛固件（STM32F103C8T6）的业务代码，按实际装机的那一份整理。

## 目录

| 路径 | 内容 |
| --- | --- |
| `firmware/Core/Inc/` | 底盘配置、输入层、整车粘合层与机械臂接口 |
| `firmware/Core/Src/chassis.c` | 运动学逆解、斜坡、限幅、状态机、串口帧、台架自检 |
| `firmware/Core/Src/chassis_ps2.c` | PS2 手柄 bit-bang 直读（CLK / CMD / CS / DAT） |
| `firmware/Core/Src/chassis_link.c` | 8 字节帧解析与链路超时 |
| `firmware/Core/Src/vehicle_arm.c` | 整车粘合层，把帧里的 `status` 高位翻译成机械臂动作 |
| `firmware/Core/Src/main.c` | CubeMX 生成的主框架，整车入口挂在 USER CODE 区 |
| `firmware/tools/arm_check/` | 机械臂点动层与 5 个演示模式 |
| `firmware/tools/servo_check/` | TIM4 三路 50 Hz 输出层 |
| `firmware/tools/led_check/` | 点灯自检 |
| `firmware/CMakeLists.txt` `firmware/cmake/` `firmware/STM32F103xx_FLASH.ld` | 构建脚本与链接脚本 |
| `legacy-l298n/` | 早期 L298N 版本，已被 DRV8833 版取代，仅供追溯，不参与编译 |

`Drivers/`（ST HAL 与 CMSIS）没有放进仓库，体积大且是官方原样代码，用 CubeMX 按 `.ioc` 重新生成即可。

## 编译

需要 arm-none-eabi-gcc、CMake ≥ 3.22、Ninja，推荐直接用 STM32CubeCLT。

```bash
cmake -S . -B build -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
  -DCMAKE_BUILD_TYPE=Debug \
  -DVEHICLE_BUILD=ON -DVEHICLE_PS2=ON
cmake --build build
```

产物是 `build/ROBOT-COMPETITION.elf`。正式版 Flash 21568 B / RAM 3404 B。

## 编译开关

| 开关 | 作用 |
| --- | --- |
| `VEHICLE_BUILD` | 整车固件（底盘 + 机械臂合一个二进制），比赛用 |
| `VEHICLE_PS2` | 手柄板载直读；不定义则从串口收现成的帧（电脑控车） |
| `VEHICLE_PS2_SCAN` | 手柄时序自动扫描，仅诊断用，不可比赛 |
| `VEHICLE_WHEELTEST` | 逐轮正反转自检，上电自动跑 |
| `VEHICLE_PINPROBE` | 引脚探针，绕过定时器直接打方波，仅诊断用 |
| `VEHICLE_ARM_PRINT` | 机械臂状态打印 |
| `CHASSIS_WHEELTEST_MOTORS` | 自检轮数（默认 4） |
| `CHASSIS_WHEELTEST_PHASE_MS` | 每段时长（默认 2000 ms） |
| `CHASSIS_WHEELTEST_ROUNDS` | 跑几轮（默认 2） |
| `CHASSIS_WHEELTEST_HOLD` | 定义后正转段结束即永久停在反转态，便于用万用表量电平 |

换模式必须换一个新的构建目录。CMake 会把上一次的缓存定义带进来，同名目录里改 `-D` 不会真正生效。

## 引脚

| 功能 | 引脚 | 参数 |
| --- | --- | --- |
| 电机 PWM | PA6 / PA7 / PB0 / PB1 | TIM3 CH1~4，PSC=0 / ARR=7199，10 kHz |
| 电机方向 | PA0 / PA2 / PA4 / PB12 | 推挽输出，每路接 DRV8833 的 IN1 |
| nSLEEP | PB5 | 上电拉高 |
| 舵机 | PB6 / PB7 / PB8 | TIM4 CH1~3，PSC=71 / ARR=19999，50 Hz，CCR 即微秒数 |
| PS2 直读 | CLK=PB10 / CMD=PB11 / CS=PB13 / DAT=PB14 | 软件模拟时序，`inv=0`、延时 8 µs |
| 调试串口 | PA9 / PA10 | USART1，38400 8N1 |

## 烧录

```bash
STM32_Programmer_CLI -c port=SWD freq=4000 -w build/ROBOT-COMPETITION.elf -v -rst
```

`freq=1000 mode=hotplug` 在部分克隆版 ST-Link 上会报擦除失败，换 4000 常规连接即可。车上已供电时，ST-Link 的 3.3 V 不要接，只能有一路电源。
