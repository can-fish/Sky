# 凌空飞渡 · 工程仓库

第 22 届全国大学生智能汽车竞赛 · 凌空飞渡组。四轮阿克曼越野车 + 滑翔翼，TC377 负责整车，TC264 负责无刷驱动。

**当前阶段 W2（2026-12-24）**。开发主板的 S2（P20.6 低有效）触发 P02.5 台架 PWM。仅主控端输出已采样，驱动响应和失效关断见[本周验收记录](./项目计划.md#8-当前-w2-验收记录)。当前程序仅用于受控架空台架，暂不用于地面自动驾驶。

## 文档

| 文档 | 用途 |
|---|---|
| [项目总体架构](./项目总体架构.md) | **架构正本**：硬件、软件分层、协议、判定、验收门槛 |
| [项目计划](./项目计划.md) | **执行计划 v1.2**，含周计划、放行条件、故障处理和本周验收清单 |
| [Sky-3D/README.md](./Sky-3D/README.md) | **3D 项目总览**：赛道路线与成品车离线网页演示 |

> 竞赛文件链接见总体架构开头。Sky-3D 为本地离线演示，按约定不随仓库提交，演示数值不作为实车验收证据。

## 目录

```text
.
├─ 项目总体架构.md            架构正本
├─ 项目计划.md                执行计划 v1.2
├─ Car_TC377/                 TC377 任务主控 ADS 工程（工程名 Car_TC377）
│  ├─ user/                   cpu0_main.c / cpu1_main.c / cpu2_main.c / isr.c / isr.h / isr_config.h
│  ├─ code/                   业务代码，按层划分
│  │  ├─ common/              数据契约、三槽快照、SPSC、时间戳
│  │  ├─ services/            每核日志环和首故障记录，存储后端待接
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
└─ tools/test/                主机共享层测试，旧台架测试保留作参考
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

## 实施顺序

1. W2 核对 PWM、方向、驱动接收与轮速。先验证故障关断和重新授权，再进入低速地面测试。自制参赛主板与驱动板并行设计，换板后重新验收。
2. W3–W4 实现 CPU0 周期控制、转速反馈、转向、速度闭环和安全仲裁。三核先在关闭动力时验证共享地址、时序、快照与异常响应。
3. W5–W7 接入绝对定位、惯导、轮速、视觉和前向测障，先跑通地面路线 C。DL1B 只测前障，光流只在有效地面尺度下辅助测速。
4. M1.5 先验证气动、飞跃边界、独立起落证据和停车余量。未达标继续地面验证。通过后再做人工装翼 B 与自动变形 A。

## 软件约束

- 故障先检查授权、通路和控制能力。辅助观测失效可以降级，无法证明可控时停车。离地或着地不明时保留着陆控制、禁止收翼。
- 三核按来源检查序号、时间戳和有效位。最新快照限单写者和单读者，日志与队列不得阻塞控制。
- 正式运行时 `mission/`、`control/` 只发布请求。通过 `safety/` 和 `actuator/` 这一条路径执行。S2 测试入口独立于正式运行。

## 主机测试

在仓库根目录执行，要求 GCC、GNU Make 和 pthread。Windows MinGW 可用 `mingw32-make` 替代 `make`。

```bash
make -C tools/test -B test
```

该命令重建协议与共享层测试，覆盖帧处理、序号与时钟回绕、队列溢出、写入中途读取、并发快照和日志。单独运行协议测试可用 `make -C Common/test -B test`。旧 PI、仲裁和测试模式源码已移除，`legacy` 与 `sim` 不属于当前验收。主机测试不覆盖实板时序、驱动保护和电机响应。

## 提交约定

- 提交信息写清"改了什么层、为什么"，涉及协议变更必须同步 `Common/protocol` 的测试向量。
- 不提交构建产物（见 `.gitignore`）。
