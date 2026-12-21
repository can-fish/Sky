# 凌空飞渡 · 工程仓库

第 22 届全国大学生智能汽车竞赛 · 凌空飞渡组。四轮阿克曼越野车 + 可变形/可拆装机翼，TC377 三核主控 + TC264 无刷驱动协处理器。

## 文档

| 文档 | 用途 |
|---|---|
| [项目总体架构](./项目总体架构.md) | **架构正本**：硬件、软件分层、协议、判定、验收门槛 |
| [项目计划](./项目计划.md) | **执行计划 v1.1**：目标口径、技术路线、决策门槛、里程碑、本周行动 |
| [Sky-3D/README.md](./Sky-3D/README.md) | **3D 项目总览**：赛道路线与成品车离线网页演示 |

> 仓库只维护《项目总体架构.md》一份架构文档。《细则》为赛事官方手册，不随仓库分发。

## 目录

```text
.
├─ 项目总体架构.md            架构正本
├─ 项目计划.md                执行计划 v1.1
├─ Car_TC377/                 TC377 任务主控 ADS 工程（工程名 Car_TC377）
│  ├─ user/                   cpu0_main.c / cpu1_main.c / cpu2_main.c / isr.c / isr.h / isr_config.h
│  ├─ code/                   业务代码，按层划分
│  │  ├─ common/              数据契约、共享区、SPSC 队列、时间戳（已实现）
│  │  ├─ services/            日志 sky_log.c/h（已实现）
│  │  ├─ app/ mission/ control/ safety/ actuator/ perception/ estimator/   分层目录，业务模块待落地
│  ├─ Configurations/         启动与芯片配置 Ifx_Cfg*
│  ├─ libraries/              逐飞 TC377 库 + iLLD（整份不动）
│  └─ Lcf_Tasking_Tricore_Tc.lsl
├─ Car_TC264/                 TC264 无刷驱动 ADS 工程（工程名 Car_TC264）
│  ├─ user/                   cpu0_main.c、cpu1_main.c、isr.c、isr.h、isr_config.h
│  ├─ code/                   bldc_config.h、bldc_motor_control、bldc_gtm_pwm、
│  │                          bldc_pwm_input、bldc_adc_control、bldc_gpio_control
│  ├─ libraries/              逐飞 TC264 库 + iLLD（独立，不与 TC377 共用）
│  ├─ .ads/ .cproject .project
│  ├─ Lcf_Tasking_Tricore_Tc.lsl
│  └─ 推荐IO分配.txt / 尽量不要使用的引脚.txt / 删除临时文件.bat
├─ Common/                    两板共用，纯 C，无芯片依赖
│  ├─ protocol/               COBS、CRC16、帧编解码、消息定义
│  └─ test/                   主机侧单元测试
├─ Sky-3D/                    3D 项目总览网页（离线 Three.js 演示）
└─ tools/                     PC 端回放、日志分析、标定与测试向量生成（目录骨架）
```

## ADS 工程与工作区

仓库根目录即 AURIX Development Studio 工作区（`.metadata/` 不入库）。两个工程均已注册在工作区中，工程名与目录名一致，可直接打开编辑：

| 工程 | 职责 | 要点 |
|---|---|---|
| `Car_TC377/` | TC377 三核任务主控 | 导航、赛程判断、整车控制与安全仲裁；`mission/`、`control/` 不引用逐飞库或 iLLD；`code/common/` 与 `code/services/` 已落地基础契约与日志 |
| `Car_TC264/` | TC264 无刷驱动协处理器 | 逐飞 TC264_GTM_BLDC_Project V1.1.0 完整工程：GTM 六步换相、PWM 占空比输入（用户 PWM / 板载电位器）、方向与使能、转速/方向反馈、ADC 采样与保护；配置集中在 `code/bldc_config.h` |

- 两工程各自独立 `libraries/`，禁止交叉引用；跨板共用代码放在 `Common/protocol/`（纯 C，无芯片依赖）。
- `Car_TC264/` 保留逐飞 GPL3.0 版权声明（见 `libraries/doc/GPL3_permission_statement.txt`）。
- 驱动分工：`Car_TC264/` 提供六步换相与本地保护，速度外环在 TC377 侧；FOC 电流环与 UART 协议 v1（`Common/protocol/`）属于阶段 2 扩展。

## 起步顺序（不可调换）

1. `Common/protocol` + 主机测试 —— **已完成**（56 项通过）。
2. 执行器链路（先让车动起来）：CPU0 单核板级 bring-up，打通 `app → safety → actuator`，经 P02.5 占空比与 P02.4 方向驱动 `Car_TC264/`；再接 P33.7 转速反馈做速度闭环、加转向舵机。
3. 三核"假数据端到端"：CPU0 假赛程 + CPU1 假观测 + CPU2 假姿态，跑通节拍、共享区、日志链路。
4. 传感器 → 视觉 → 整车。

## 三条铁律

1. **完赛优先**：任何单传感器失效必须降级继续跑，不得直接停车。
2. **接口先行**：跨板/跨核数据结构先定稿（带序号、带时间戳），再写业务。
3. **分层隔离**：`mission/`、`control/` 内不得出现逐飞库或 iLLD 头文件。

## 主机测试

```bash
cd Common/test
make            # 或：gcc -std=c99 -Wall -Wextra -Werror -I../protocol \
                #      -o test_protocol.exe test_protocol.c \
                #      ../protocol/crc16.c ../protocol/cobs.c ../protocol/frame.c
```

测试覆盖：CRC 校验值、协议样例逐字节比对、STATUS 往返、含零负载、流式分片/粘连/噪声重同步、CRC/版本/长度/短帧拒绝、u16 序号回绕。

## 提交约定

- 提交信息写清"改了什么层、为什么"，涉及协议变更必须同步 `Common/protocol` 的测试向量。
- 不提交构建产物（见 `.gitignore`）。
