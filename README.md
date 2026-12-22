[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0-red.svg)](https://github.com/the-shop/mitnc/blob/main/LICENSE)
# Dawnbreaker · CRTC2026 参赛仓库

重庆大学 CRTC2026 机器人比赛参赛作品，实训战队 ConQU，队伍 Dawnbreaker，新生组。一台四轮麦克纳姆底盘、带两套机械臂和一路展示舵机的小车，用 PS2 手柄遥控。

## 一台什么样的车

主控是 STM32F103C8T6，底盘四个 TT 1:48 马达由两片 DRV8833 驱动，机械臂用三只 SG90，两只各驱动一套机械臂、第三只做展示摆动。整车由一块 2S 18650 电池供电，只有一个输出接口。

| 项目 | 参数 |
| --- | --- |
| 整机尺寸 | 初始 29 × 19 × 14 cm；机械臂展开后长 32 cm |
| 整机重量 | 760.4 g（限 2000 g） |
| 电源 | 2S 18650，7.4 V，单供电模块，一对 XT30 |
| 主控 | STM32F103C8T6，72 MHz，64 KB Flash / 20 KB RAM |
| 电机驱动 | DRV8833 ×2，1 路 PWM + 1 路 DIR，反向取互补占空比 |
| 执行器 | TT 1:48 ×4 + SG90 ×3 |
| 遥控 | PS2 2.4G 手柄，板载 bit-bang 直读，不经桥接板 |
| 固件 | 21568 B Flash / 3404 B RAM |

## 目录

```
docs/            参赛日志，按阶段编号 01~06
code/
  firmware/      参赛固件源码（底盘 + 机械臂 + 手柄直读）
  legacy-l298n/  早期 L298N 版本，仅供追溯
```

文档索引见 [`docs/README.md`](docs/README.md)，编译与烧录见 [`code/README.md`](code/README.md)。

## 能做什么

| 能力 | 怎么做的 |
| --- | --- |
| 前进 / 后退 / 原地转向 | 麦轮逆解，车头朝向只由左右两侧速度差决定，不需要任何转向机构 |
| 横向平移 | 辊子 45° 配合速度差，四轮速度代数和恒为 0 |
| 弧线行进 | 把操控意图拆成 vx / vy / w 三个分量叠加，再统一限幅 |
| 掉线保护 | 200 ms 收不到有效帧就走斜坡刹停，实测约 1.6 s 归零 |
| 急停 | R2 按下即停，松开后要重新给输入才恢复 |
| 机械臂升降 | 两套机械臂点动，松手停在原位，PWM 常供不断力 |
| 第三路展示舵机 | 独立摆动，升降时纹丝不动 |

四轮正反转、六个底盘动作、三路舵机与手柄链路都在实车上逐项验过，记录见 `docs/01` 与 `docs/06`。

## 固件怎么跑起来

```bash
cmake -S code/firmware -B build -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=code/firmware/cmake/gcc-arm-none-eabi.cmake \
  -DCMAKE_BUILD_TYPE=Debug \
  -DVEHICLE_BUILD=ON -DVEHICLE_PS2=ON
cmake --build build
```

烧录用 STM32CubeProgrammer 的命令行，`-c port=SWD freq=4000 -w build/ROBOT-COMPETITION.elf -v -rst`。`Drivers/` 目录需要先用 CubeMX 生成。

## 文档

| 编号 | 内容 |
| --- | --- |
| 01 | 底盘运动控制软件：运动学、状态机、调试工具链、技术亮点 |
| 02 | 机械结构设计与装配：尺寸、重量、180 mm 落体 |
| 03 | 机械臂控制软件：三舵机分工、点动模型、非初始位保持 |
| 04 | 线路集成与走线：单供电模块合规、三路拓扑、线束固定 |
| 05 | 选型与成本核算：采购单与成本分层 |
| 06 | 实机烧录与串口验证：缺陷定位、整车固件、手柄直读 |

## 开源组件

STM32Cube HAL（BSD-3-Clause）、CMSIS（Apache-2.0），均为原样引用。业务代码全部自行编写，参赛固件不含第三方手柄协议库，手柄时序由自己用 bit-bang 实现。完整声明见 `docs/01-底盘运动控制软件.md` 末尾。

## 已知边界

- 手册要求"10 m 内遥控切断底盘电源"，需要无线继电器。本轮没有采购该器件，这一项未实现，接线图只留了位置。
- 直行偏移、掉线滑行距离、堵转电流、温升四项没有做定量测量，文档里只有定性结论，不写成已通过。
- 三只 SG90 的负载力矩没有称重核算。实车能抬起并保持，余量未量化，属于机械侧的后续改进项。
## License

This project is licensed under the MIT + NO CLAUDE
License (MITNC-1.0).

No permission is granted to Anthropic, PBC or its
affiliates to use this work for model training,
evaluation, distillation, or other purposes.

See [LICENSE](LICENSE) for details.
