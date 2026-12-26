# 凌空飞渡 · 工程仓库

第 22 届全国大学生智能汽车竞赛 · 凌空飞渡组。四轮阿克曼越野车 + 滑翔翼，TC377 负责整车，TC264 负责无刷驱动。

**默认构建为带 ST7789 菜单的台架固件。上电先显示相机，不直接发车。** 下文 V0.13 按键说明仅用于关闭 TFT 的旧台架模式。实板进度见[本周验收记录](./项目计划.md#8-当前-w2-验收记录)。

## ST7789 屏幕与四键操作

按 240×320 四线 SPI 模块横放配置，320×240、RGB565、英文菜单。首测隔离电机动力。以模块信号名为准，核对供电、逻辑电平、针序及背光电路。P15.4 只输出高有效使能，裸 LED 背光须另配驱动。共地，无需 MISO。安装方向、反色、偏移和时钟在 [sky_st7789.h](./Car_TC377/code/bsp/sky_st7789.h) 设置。

| 屏幕 | SCL/SCK | SDA/MOSI | RES | DC | CS | BLK |
|---|---|---|---|---|---|---|
| TC377 | P15.3 | P15.5 | P15.1 | P15.0 | P15.2 | P15.4 |

| 页面 | 操作 |
|---|---|
| CAMERA | 上电默认。居中显示 188×80 原始灰度图、完整帧序号、像素数、丢帧和前向距离。S2/S3 切到传感器，S5 菜单 |
| SENSORS | 相机、IMU 及标定状态、三轴角度、GPS 与卫星数、地速、DL1B、电机反馈、转向指令脉宽及故障码。S2/S3 返回相机。待机放平后 S4 请求 IMU 标定，S5 菜单 |
| MENU | S2 上移，S3 下移，S4 进入，S5 回相机 |
| DRIVE TEST | **仅在具备独立断动力条件的架空台架操作**。待页面刷新完成并松键，待机 S2 申请启动，故障或完成状态 S2 仅确认。普通台架待机按住 S3/S4 试左右转向。S5 返回。运行中松开发车键后任意键请求停车，不能代替硬件急停 |

CPU0 采样按键，CPU2 切换页面并发布显示数据。CPU1 通过 QSPI2 按行发送，跳过不变的文字行，预览上限约 15 次/秒，实际帧率待测。无有效帧或画面超龄时擦除旧图。先检查相机 ID 和 LV/HSY 接线，再核对 PIXELS=15040、FRAME 连续增长及明暗方向。检查 ADS 的 `g_sky_lcd_frames`、`g_sky_lcd_errors`，同时观察串口 miss 和相机 DROPPED。屏幕为单向写入，传输完成不能证明实物亮屏，黑屏时禁止盲按。地面自主模式仍需观测及标定，菜单无法绕过授权。

### 三核分工和负载检查

台架和无翼模式共用[跨核快照](./Car_TC377/code/app/sky_workers.h)。CPU0 每毫秒发布控制状态，保留 IMU、航向、按键采样、驾驶页启停与转向、标定许可、执行和安全仲裁。CPU1 采图和刷新 TFT，并向 CPU0 确认显示页。CPU2 接收和解析 GPS、处理菜单和标定请求、采集 DL1B、整理并发送调试串口。TOF 的长 I²C 传输在字节间服务串口。各回放模式继续使用独立的 CPU0 入口。

调试口使用 115200、8N1。在 `NAV` 行末查看 `cpu0_pm`、`cpu1_pm`、`cpu2_pm` 和对应的 `peak0_us`、`peak1_us`、`peak2_us`。每核约 1 秒更新一次，首个窗口未完成或样本超过 2.5 秒时显示 `NA`。例如 `cpu1_pm=325 peak1_us=410` 表示该窗口 CPU1 处理任务的时间约占 32.5%，单次最长工作循环为 410 µs。各核独立统计，不求和。统计包含执行任务时的同步外设等待，排除空轮询，不能当作硬件指令利用率。

首测隔离动力，分别记录静止、GPS 连续输入、相机预览和菜单切换下的负载、`miss`、`drop`、`gps_err` 和掉帧数。CPU0 超过 20 ms 未收到 CPU2 更新会将 GPS 置过期，菜单驾驶模式同时请求停车，恢复后需松键并重新授权。CPU0 停更时 CPU2 独立报告 `cpu0_link=STALE`，此提示不具备硬件断扭能力。可用 `mingw32-make -C tools/test -B bench display dl1b shared` 运行主机测试。

默认 `SKY_TFT_ENABLED=1`。若在 [sky_display.h](./Car_TC377/code/common/sky_display.h) 改为 0 并重编，将恢复下方旧按键语义。回放不启动屏幕。测试命令为 `mingw32-make -C tools/test -B display bench`。

### 关闭 TFT 后的旧台架操作

V0.13 台架上，主控板 S2 按一下启动电机，再按一下停止。按住 S3 左转、S4 右转，松开回中。[IMU660RA](#imu660ra-六轴采集与零偏标定) 上电静止自动校陀螺，待机放平后按 S5 可同时校准加速度。串口同步输出[地面姿态与路面振动](#地面姿态与路面振动)和 [TAU1201 GPS](#tau1201-gps) 的位置、地速、运动航向及 [GPS 与 IMU 航向融合](#gps-与-imu-航向融合)结果。[GPS 单航点导航](#gps-单航点导航)的目标方位角接入[地面航向闭环](#地面航向闭环)，两项默认关闭。[电机转速 PI 闭环](#电机转速-pi-闭环)默认目标 2000 rpm，运行需接入 SPDOUT、DIROUT。[mini-Z-129 转角反馈](#mini-z-129-转向角编码器)默认关闭。

## 文档

| 文档 | 用途 |
|---|---|
| [项目总体架构](./项目总体架构.md) | **架构正本**：硬件、软件分层、协议、判定、验收门槛 |
| [项目计划](./项目计划.md) | **执行计划 v1.3**，含周计划、放行条件、故障处理和本周验收清单 |
| [Sky-3D/README.md](./Sky-3D/README.md) | **3D 项目总览**：赛道路线与成品车离线网页演示 |

> 竞赛文件链接见总体架构开头。Sky-3D 为本地离线演示，按约定不随仓库提交，演示数值不作为实车验收证据。

## 无翼单车实车控制入口

保持 `SKY_COURSE_REPLAY=0`，在 [sky_ground_run_config.h](./Car_TC377/code/app/sky_ground_run_config.h) 选择 `SKY_GROUND_RUN=1`。上电后仍由 S2 授权。巡航转速、越野低速转速、轴距、转向角换算、最小可用间隙宽度及低速停车余量须按无翼车实测填写。配置默认值禁止无翼模式发车。S2 或 S3/S4 在运行中请求停车，失去观测或 IMU 时经原仲裁撤销动力并锁存。确认故障只回待机，须把车移回起点，再单独按 S2 开启新一趟。

无翼状态机不读取回放路线、预设项目排序或全局坐标。首次看到入口先请求低速，连续三帧确认类型后进入。坡道、草坪、颠簸共用一个区内速度，锥桶用当前间隙中心生成转向请求，确认有限间隙按序交替穿过后才接受出区。去程两项后走绕行通路，绕大桶时用 IMU 和返回通路共同确认掉头。返程绕行后再跑两项，确认终点后停车。ADS 观察 `g_bench.ground_run` 的 `phase`、`result`、`leg`、`completed` 和 `passed`，通用串口故障字段为 `GROUND_OBS`。

**相机接入状态**。CPU1 已加入下节的探测和原始帧采集，越野识别与标定待实拍。识别生产者通过 [sky_ground_observation_publish](./Car_TC377/code/common/sky_ground_observation.h) 发布观测，使用 STM0 打点，输出后轴坐标系内的可行通路、入口距离和间隙净宽。已穿过的间隙序号要保留到下一次确认，出区、绕行出口、返程对正及冲线事件要有各自的观测证据。未标定、缺帧、通路不明时发布无效观测。零配置或无观测时，实车入口不会给出驱动授权。

主机运行 `mingw32-make -C tools/test -B ground_run bench`，覆盖锥桶在去返四个可变位置、进出区调速、掉头、跳过间隙和视觉失效后撤销 PWM。实车标定与 §8 的实物验收仍需完成。

### DL1B 前向测距

默认台架和无翼入口启用 [DL1B](./Car_TC377/code/bsp/sky_dl1b.h)，回放不启用。设 `SKY_DL1B_ENABLED=0` 后重编可关闭。CPU2 用独立开漏软件 I²C 访问 7 位地址 0x29，仅对 ID 0xEACC 的 VL53L1X 初始化。长距模式，测量预算 50 ms，目标周期 60 ms，轮询就绪位。参考 [ST 数据手册](https://www.st.com/resource/en/datasheet/vl53l1x.pdf) 和 [寄存器表来源与许可](./Car_TC377/code/bsp/DL1B-NOTICE.txt)。

| DL1B | TC377 主板设计分配 |
|---|---|
| SCL | P33.4 |
| SDA | P33.5 |
| GND | 共地 |
| VCC | 按实物模块规格供电，核对上拉与两端逻辑电平。确认 XSHUT 已拉至使能态，无需接中断 |

隔离电机动力，核对核心板引出后上电，无需按 S2。调试串口 115200、8N1，主记录约 10 Hz。用平板正对传感器，在 0.3、0.6、1 m 处对比卷尺读数。正常示例 `tof=OK front_mm=600`。读数为光轴方向毫米数，未扣保险杠偏置。无效一律显示 `front_mm=NA`，不能视作前方畅通。

| tof | 含义 |
|---|---|
| WAIT / OFF | 等待首帧或编译关闭 |
| BUS / ID / BOOT | 总线无应答或传输失败、型号不匹配、芯片未就绪 |
| RANGE | 返回状态不合格、首帧或距离超出 40–4000 mm 筛选范围 |
| STALE / TIMEOUT | 结果超过 150 ms、等待新结果超过 200 ms |

通信、型号、启动或超时错误约 1 s 后重新探测。CPU2 发布 `g_sky_shared.front_latest`，由同核菜单与串口顺序读取。后续视觉融合可在 CPU2 检查序号、有效位及时间差，其他核心应使用单独的快照。时间戳为轮询发现结果的 STM0 时刻，尚未补偿测量延迟。quality 仅为二值合格标记。当前不触发减速或绕行。主机测试 `mingw32-make -C tools/test -B dl1b bench`。

### 总钻风 120° 无 MCU 版采图

无 MCU 版按丝印等号右侧的功能接线。V2.5 底板 P5-6（P02.3）接模块 TXD/SCL，P5-8（P02.2）接 RXD/SDA。SCL 和 SDA 开漏驱动，接前核对实物针号、共地、供电、逻辑电平和上拉。I²C 用于读写寄存器。灰度像素通过 DVP 的 D0–D7、PCLK、FV 和 LV 采集。参考接线见 `原理图/TC264&3xx主板V2.5原理图(1).pdf` 第 1–3 页。[逐飞总钻风产品资料](https://www.seekfree.com.cn/产品资料/传感器/图像传感器/总钻风/) · [MT9V034 数据手册](https://www.onsemi.com/pdf/datasheet/mt9v034-d.pdf)

在 [sky_mt9v03x.h](./Car_TC377/code/bsp/sky_mt9v03x.h) 选择 `SKY_CAMERA_MODE`，默认 2。台架和无翼模式上电后 CPU1 自动探测并采图，CPU2 同时运行 DL1B 测距，无需按 S2。回放模式跳过相机初始化和采图。设为 0 后重编可关闭相机。

- **1，只读探测。** 隔离电机动力，接好 P5 后烧录。在 ADS 查看 `g_sky_camera` 的 `status`、`chip_id` 和 `address_7bit`。探测使用芯片版本寄存器 0x00，地址按手册列出的四种绑带状态尝试。此模式不写相机寄存器。
- **2，原始帧联调。** 仅对读到 0x1324 的 MT9V034 配置采集。P5 的奇数脚 1–15 对应 D0–D7，P5-2 接 PCLK，P5-12 接 FV/VSY。V2.5 P5 没有接入行有效信号。将相机转接板的 LV/HSY 单独接到空闲的 TC377 P11.10，并与主板共地。若显示器等外设已占用 P11.10，先由硬件组确认复用。FV、LV 是高有效，PCLK 上升沿采样。ERU 用 FV 和 LV 门控 DMA5，捕获中央 188×80 灰度图，少像素、多像素或 DMA 丢请求的帧不会更新 `seq`。

序号递增后可在 ADS 查看 `g_sky_camera_pixels[g_sky_camera.latest_slot]`。每帧有效数据为前 15,040 字节，按行排列，最后 1 字节为多像素检测留位。先实测完整帧、朝向、亮度和掉帧数，再用摄像头装车姿态采集锥桶及其余三类项目的进入、通过和离开画面。当前采集层不向驱动仲裁发布路线或目标。

## 目录

```text
.
├─ 项目总体架构.md            架构正本
├─ 项目计划.md                执行计划 v1.3
├─ Car_TC377/                 TC377 任务主控 ADS 工程（工程名 Car_TC377）
│  ├─ user/                   cpu0_main.c / cpu1_main.c / cpu2_main.c / isr.c / isr.h / isr_config.h
│  ├─ code/                   业务代码，按层划分
│  │  ├─ common/              数据契约、三槽快照、SPSC、时间戳
│  │  ├─ services/            STM0 时基、周期调度、串口诊断、日志和首故障记录
│  │  ├─ bsp/                 S2–S5、PWM、方向、TIM、IMU660RA、TAU1201、可选 mini-Z-129、串口
│  │  ├─ app/                 应用状态机、台架调度、启停与转向请求、赛程与地面闭环回放入口
│  │  ├─ control/             目标转速、参考斜坡、起步交接、速度 PI、航向 PD、路线跟踪、机翼调角和限幅
│  │  ├─ safety/              台架授权、停止优先、限幅和故障锁存
│  │  ├─ actuator/            六步电机、转速反馈、BDS200 脉宽映射、转角换算和中位标定
│  │  ├─ estimator/           IMU 换算和零偏标定、四元数姿态、车体加速度、GPS 定位、航向和地面位置融合、局部投影与方位角计算
│  │  ├─ mission/             单航点导航、多航点沿程估算、赛程调度、锥桶穿绕与越野调速
│  │  ├─ perception/          后续感知模块
│  ├─ Configurations/         启动与芯片配置 Ifx_Cfg*
│  ├─ libraries/              逐飞 TC377 库 + iLLD（整份不动）
│  └─ Lcf_Tasking_Tricore_Tc.lsl
├─ Car_TC264/                 TC264 无刷驱动 ADS 工程（工程名 Car_TC264）
│  ├─ user/                   cpu0_main.c、cpu1_main.c、isr.c、isr.h、isr_config.h
│  ├─ code/                   bldc_config.h、bldc_motor_control、bldc_gtm_pwm、
│  │                          bldc_pwm_input、bldc_pwm_guard、bldc_adc_control、bldc_gpio_control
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
| `Car_TC264/` | TC264 无刷驱动协处理器 | 基于逐飞 TC264_GTM_BLDC_Project V1.1.0，含 GTM 六步换相、W2 用户 PWM 接收保护、方向与使能、转速/方向反馈、ADC 采样与保护。配置见 `code/bldc_config.h` |

- 两工程各自独立 `libraries/`，禁止交叉引用；跨板共用代码放在 `Common/protocol/`（纯 C，无芯片依赖）。
- `Car_TC264/` 保留逐飞 GPL3.0 版权声明（见 `libraries/doc/GPL3_permission_statement.txt`）。
- 驱动分工：`Car_TC264/` 提供六步换相与本地保护，速度外环在 TC377 侧；FOC 电流环与 UART 协议 v1（`Common/protocol/`）属于阶段 2 扩展。

## V0.21 机翼姿态管理与舵机策略仿真

22 届 377 主板的[预留引脚定义](./Car_TC377/code/bsp/sky_22_377_reserved_pins.h)仅记录接线，默认启动流程保持原样。

| 预留功能 | 主板接口 | 供电 |
|---|---|---|
| 左翼舵机（暂定） | P13-1 → P02.7 | P13-2 为 `VCCSTEER`，P13-3 为 `GND` |
| 右翼舵机（暂定） | P7-1 → P02.6 | P7-2 为主板 `VCC5V`，P7-3 为 `GND` |
| A/B 或脉冲/方向编码器 | 3 脚 A → P02.8，4 脚 B/DIR → P00.9 | 1 脚 `GND`，2 脚 `VCC3V3`，Z 相未接 |

P10 和 P18 共用转向信号 P33.9。P7 目前作为右翼信号预留，接舵机前按堵转电流核对板上 5 V 电源余量。

[机翼控制](./Car_TC377/code/control/sky_wing.h)与[隔离回放](./Car_TC377/code/app/sky_wing_replay.c)复用 V0.20 全赛程，主机回归覆盖四类项目的 24 种顺序。每 5 ms 更新一次角度指令及反馈。翼面安装角以机械中位为参考，默认三点标定为翼面 −12° / 0° / +16° 对应舵机轴 −15° / 0° / +20°，支持反向安装。

四个工作档加中性档均可配置。默认翼面角为地面下压力 −4°、助跑减阻 0°、起飞升力 +8°、滑翔 +4°、中性 0°。这些角度为仿真演示值，实际迎角随车身俯仰和来流变化。

舵机轴角指令按加减速曲线跟踪目标，限速 100°/s。轴角反馈换算为翼面角后，连续 25 ms 落在翼面目标 ±0.2° 内才确认到位，等待上限为 500 ms。反馈失效或到位超时会锁存故障。助跑和离地均检查相应档位到位，触地尚未稳定时保持滑翔档，稳定后回地面档，冲线后平滑回中。

**换用实测标定**。复制 [sky_wing_demo](./Car_TC377/code/control/sky_wing.c) 为独立的 `sky_wing_config_t`。将三组实测值按翼面安装角递增填入 `wing_mdeg` 和 `servo_mdeg`，轴角必须严格递增或递减。将各档安装角填入 `target_mdeg`，角度单位均为毫度。停止回放后将新配置传给 `sky_wing_replay_init`。初始化会校验范围并复制配置，运行期间不更换标定表。

**联锁与仿真边界**。每拍先用轴角反馈确认上拍请求，再推进赛程。V0.21 默认两次起飞档均在 175 ms 后确认，稳定触地后等待地面档到位才恢复牵引。起飞窗口从距边界 1 m 开始，在距边界 0.2 m 处关闭。错过窗口、反馈超过 20 ms 未刷新或控制异常将终止回放，撤销牵引、转向和舵机使能，不自动回中或重试。窗口仅用于软件判定，未验证实车制动距离。正常冲线后停止推进车模，单独验证回中。

**在 PC 上运行**。从仓库根目录执行 `mingw32-make -C tools/test -B wing`。安装 Node.js 后执行 `mingw32-make -C tools/test -B wing_report`，生成 `tools/test/out/V0.21_wing.csv` 和 `tools/test/out/V0.21_wing.html`，可交互查看翼面角度、舵机响应与阶段切换。

**在 ADS 中构建 CPU0 隔离回放**。在 [sky_course_replay.h](./Car_TC377/code/app/sky_course_replay.h) 将 `SKY_COURSE_REPLAY` 设为 `7` 后重新编译，默认 `0` 仍为 V0.13 S2 台架。隔离固件对应 `firmware/Car_TC377_V0.21_wing_replay.hex` 和 `firmware/Car_TC377_V0.21_wing_replay.elf`。P14.0 串口使用 115200 8N1，终态输出 `WING V0.21 REPLAY FINISH` 或 `WING V0.21 REPLAY FAIL`。角度指令只接入仿真模型，回放不输出 PWM。CPU1 保留灰度采集与回放方案，TC264 暂缓上机。

## V0.20 全赛程联合仿真与调度

`mission/sky_dispatch` 负责赛程阶段调度，`app/sky_race_replay` 在 CPU0 隔离回放中串联 V0.14–V0.19 的赛程判定、沿程投影、地面融合、路线跟踪、锥桶穿绕和越野调速。主机回归覆盖四类越野项目的 24 种顺序，去返各两项。

去程完成两项 → 核对余量并助跑 → 离地、越过远侧边界、触地并稳定 → 恢复地面行驶并提速 → 入弯前减速，由 V0.17 跟踪绕大桶掉头路线 → 出弯对正，按返程方向重新核对助跑余量 → 第二次无动力滑翔并稳定落地 → 完成剩余两项并冲线。

地面各段使用同一场地坐标系。空中撤销牵引和转向并停用地面融合。触地后至少等待 300 ms，取得新定位并确认对正后才恢复地面跟踪。[调度接口](./Car_TC377/code/mission/sky_dispatch.h) 分离机翼档位意图、翼面到位反馈、起飞许可、离地、越界、触地和转向跟踪请求。参考与观测只接入仿真模型，CPU1 保留灰度方案。

**默认仿真假设**。场地飞跃区东西方向宽 6 m，去返路线相距 5 m，掉头半径 2.5 m。两次助跑分别按当前方向检查 11 m 的直线需求。回放用模拟地速和姿态代替实车起飞许可，翼面响应延时 100 ms。每段滑翔设为 3 s，水平速度从 4.0 降至 1.6 m/s，示意峰高 0.5 m。跨区单独按模型位置越过远侧边界 0.4 m 判定。上述参数仅用于验证调度，未验证真实空速、升力、翼面角度或落地冲击。

**复核记录**。默认顺序为坡道、颠簸路段、人工草坪、锥桶。地图和时间线共用游标，点击飞跃事件表的时间可检查翼面请求及牵引状态。主机测试另覆盖助跑不足、提前触地、落地弹跳、证据超时、地面定位丢失和串口拥塞。调度异常时撤销输出并锁止本次回放。

**在 PC 上运行**。从仓库根目录执行 `mingw32-make -C tools/test -B race`。安装 Node.js 后执行 `mingw32-make -C tools/test -B race_report`，生成 `tools/test/out/V0.20_race.csv` 和 `tools/test/out/V0.20_race.html`。

**在 ADS 中构建 CPU0 隔离回放**。在 [sky_course_replay.h](./Car_TC377/code/app/sky_course_replay.h) 将 `SKY_COURSE_REPLAY` 设为 `6` 后重新编译。隔离固件对应 `firmware/Car_TC377_V0.20_race_replay.hex` 和 `firmware/Car_TC377_V0.20_race_replay.elf`。P14.0 串口使用 115200 8N1，终态输出 `RACE V0.20 REPLAY FINISH` 或 `RACE V0.20 REPLAY FAIL`。

## V0.19 越野识别观测接入与动态调速仿真

CPU0 通过 [越野回放](./Car_TC377/code/app/sky_pace_replay.c) 复用 V0.14–V0.18 赛程、沿程投影、地面融合、路线跟踪和穿隙检查。坡道、颠簸、人工草坪和锥桶可换序，去返各通过两项。连接段用双向 `BYPASS` 和掉头标注推进赛程，重置车模进入返程，未模拟滑翔和掉头运动。CPU1 保留灰度方案，观测由车模回放提供。

`mission/sky_pace` 接收 50 Hz 模拟 `sky_vision_obs_t`。同类观测连续 3 帧质量在 70–100 且年龄不超过 80 ms 后确认。调速读取同一融合状态的速度及其投影位置。巡航、坡道、颠簸、草坪和锥桶参考速度分别为 2000、2600、1300、2200 和 1600 mm/s。调速起始距离为 `abs(v² − target²) / (2 × 750) + max(v, target) × 0.2 + 400` mm，速度参考每 20 ms 最多变化 15 mm/s。近区类别未知时谨慎限速，距离不足时放弃提速。独立的 `ENTER` 标注锁定区内参考，`EXIT` 恢复巡航。继续独立校验锥桶间隙、净空和出区。

**在 PC 上运行**。从仓库根目录执行 `mingw32-make -C tools/test -B pace_report`，验证四类项目的 24 种排列并生成 `tools/test/out/V0.19_pace.csv` 和 `tools/test/out/V0.19_pace.html`。报告展示默认顺序，点击项目名称可放大速度曲线。坡道、颠簸、人工草坪和锥桶分别在距入口 2734、2349、1336 和 1776 mm 处开始调速。触发值随融合地速和采样时刻变化。

**仿真边界**。入口前 7 m 开始注入模拟识别，车模真值单独提供进出区证据。越过入口超过 300 mm 仍未确认进区、融合状态失效或路线快照不匹配时，[调速策略](./Car_TC377/code/mission/sky_pace.c) 输出停车参考。另一次扰动测试中，模型按 1 m/s² 的响应设定在 150 ms 内消除 0.15 m/s 的速度偏差。尚未建模坡度、草坪阻力或颠簸冲击，目标速度和响应时间均待实车标定。

**在 ADS 中构建 CPU0 隔离回放**。在 [sky_course_replay.h](./Car_TC377/code/app/sky_course_replay.h) 将 `SKY_COURSE_REPLAY` 设为 `5` 后重新编译。隔离回放产物为 `firmware/Car_TC377_V0.19_pace_replay.hex` 和 `firmware/Car_TC377_V0.19_pace_replay.elf`。P14.0 串口使用 115200 8N1，终态输出 `PACE V0.19 REPLAY FINISH` 或 `PACE V0.19 REPLAY FAIL`。本版本用于软件仿真。

## V0.18 锥桶穿绕闭环仿真

样例按示意图布置 5 个锥桶和 4 个间隙，相邻桶心沿行驶方向间隔 4.2 m，横向错开，入口与出口相距 28.8 m。[穿绕接口](./Car_TC377/code/mission/sky_slalom.h)接收按行驶顺序排列的 3–6 个模拟桶心和出入口，坐标为同一场地原点下的东、北毫米值。可在 [sky_slalom_demo](./Car_TC377/code/app/sky_slalom_replay.c) 替换样例坐标与尺寸。

规划优先选择入口横移较小的一侧，净空预检未通过再试另一侧。侧向绕行点之间用三次平滑插值生成交替的 S 形路径。V0.17 地面闭环驱动车辆模型。检查器用后轴中心的模型真值核对每次穿过相邻桶心有限连线的方向与顺序。只触线后退回、穿过延长线均不得分。V0.14 赛程只在穿隙和净空检查通过后记 `GAP`，车身与整翼均出区且已回正后才确认 `EXIT`。

仿真尺寸以毫米计。车身为 480 × 480，后轴向前 350、向后 130。翼展为 1800，翼面包络从后轴向前 250、向后 50。桶半径为 120，额外净空余量为 100，绕桶侧向偏移为 1500。坐标、尺寸和余量均为仿真假设。锥桶识别、翼面离地高度和实车通过需单独验证，TC264 暂缓上机。

**在 PC 上运行**。从仓库根目录执行 `mingw32-make -C tools/test -B slalom`。安装 Node.js 后，执行 `mingw32-make -C tools/test -B slalom_report` 生成 `tools/test/out/V0.18_slalom.html`。

默认场景以 1.6 m/s 行驶，包含 2 s 航向对准。首桶左绕，四隙依次在 7.390、10.485、13.605、16.720 s 向右、向左、向右、向左穿过。报告中的最小采样净空已扣除桶半径，车身 1019.9 mm、整翼 359.9 mm、左翼尖 363.7 mm、右翼尖 359.9 mm。点击间隙可跳到穿越时刻，点击最小净空可定位最接近桶的时刻。采样间仍按平移与转动上界检查，不能用这些仿真数值推断实车通过性。

**在 ADS 中构建 CPU0 隔离回放**。在 [sky_course_replay.h](./Car_TC377/code/app/sky_course_replay.h) 中将 `SKY_COURSE_REPLAY` 设为 `4` 后重新编译。在 CPU0 查看 `g_slalom_replay`，P14.0 串口使用 115200 8N1，查看 `SLALOM V0.18 REPLAY FINISH` 或 `SLALOM V0.18 REPLAY FAIL`。

## V0.17 地面路线跟踪仿真

[路线跟踪控制器](./Car_TC377/code/control/sky_track.h) 使用纯追踪（Pure Pursuit）。每 10 ms 读取 V0.16 融合的地面位置、航向和速度，在 V0.15 路线的当前沿程上加前视距离，再沿折线插值得到目标点。车速越高，前视越远。遇到弯道或横向偏差增大时缩短前视。常规范围为 600–2000 mm，接近路线末端时截短到终点。

[闭环回放](./Car_TC377/code/app/sky_track_replay.c)将等效前轮角输入后轴中心单轨模型，并由模型生成下一步模拟观测。仿真初值为轴距 215 mm、前轮角右正左负、幅值 ±450 mrad、每 10 ms 最多变化 30 mrad。本阶段只跟踪预设折线，锥桶识别、避障与实车舵机输出留待后续联调，TC264 暂缓上机。

**在 PC 上运行**。从仓库根目录执行 `mingw32-make -C tools/test -B track`，检查直线纠偏、弯道与连续反向弯。安装 Node.js 后，可执行 `mingw32-make -C tools/test track_report`，打开生成的 `tools/test/out/V0.17_track.html`。拖动时间轴可查看模型真值、融合位置、前视点连线和转角曲线。同目录的 CSV 保存右偏起步组每 10 ms 的有效控制样本，`tx_mm` 和 `ty_mm` 为本帧前视点坐标。

车模先直行 2 s 完成航向对准，再从路线右侧或左侧 400 mm 开始纠偏。预设路线长 22.74 m，包含半径约 2 m 的右弯和左、右、左连续反向弯。速度由独立脚本在 1.6–2.8 m/s 间变化，转向按 50 ms 一阶滞后模拟。模型以 200 Hz 生成 IMU 样本，轮速按 50 Hz 采样并故意高估 0.5%，GPS 为 1 Hz。回放没有模拟轮胎侧滑和真实场地定位噪声。

横向误差按后轴模型真值到参考折线的最短距离独立统计。两组仿真在沿程 3–4.8 m 的直线段内最大误差为 17.7 mm，从沿程 3 m 到跟踪结束的最大误差为 83.6 mm。图中的有符号横向偏差来自融合位置，右正左负。仿真到达末点邻域后撤销转角请求，未验证停车制动或锥桶净空。

**在 ADS 中构建 CPU0 隔离回放**。在 [sky_course_replay.h](./Car_TC377/code/app/sky_course_replay.h) 中将 `SKY_COURSE_REPLAY` 设为 `3` 后重新编译。查看 `g_track_replay.track` 中的前视点和仿真转角，以及 `g_track_replay.route.fix` 中的投影与横向偏差。P14.0 串口使用 115200 8N1，查看 `TRACK V0.17 REPLAY FINISH` 或 `TRACK V0.17 REPLAY FAIL`。

## V0.16 地面位置融合与沿程推算

[地面位置估计](./Car_TC377/code/estimator/sky_ground.h)复用 `sky_heading_update` 由 GPS 航迹与 IMU Yaw 得到的真北航向。每 5 ms 用新航向和最近有效的前向轮速，按相邻航向时间差和最短弧中点推算向东、向北的位移。随后交给 V0.15 `sky_route_update` 计算沿程、横向偏差和到入口的剩余沿程。

GPS 投影和去返路线共用同一个固定场地原点。首次定位初始化位置，之后每个新定位序号最多吸收一次 GPS 残差的 1/4，超过 3 m 的残差拒收。确认接地且航向与轮速持续有效时，从最近一次接受的 GPS 样本起最多推算 2.5 s。接地失去确认、航向失效、轮速失效或打滑时清除位置有效性。恢复须重新取得新定位。下向光流 `sky_flow_obs_t` 已预留输入，当前推算使用 GPS、航向和模拟轮速。

[10 秒模拟片段](./Car_TC377/code/app/sky_ground_replay.c)使用 200 Hz 六轴样本、50 Hz 模拟轮速和 1 Hz GPS。车辆以 2 m/s 向北行驶，第 2 秒完成航向对准，在第 4–5 秒右转 90° 后向东行驶。模拟轮速故意偏高 1%，第 7 秒加入约 12 m 的 GPS 跳点。`s_mm` 表示从路线起点开始的累计沿程，`left_mm` 表示距首个入口的剩余沿程。在 PC 回放中，8 次定位被采纳（含初始化），1 次跳点被拒收，1593 帧由轮速和航向推算。结束时估计距入口 948 mm，样例参考值为 1000 mm。该差值只用于本段回归测试，实车精度待测。

在 [sky_course_replay.h](./Car_TC377/code/app/sky_course_replay.h) 设置 CPU0 编译开关后重新编译。

| `SKY_COURSE_REPLAY` | 构建入口 |
|---|---|
| `0` | 默认 V0.13 S2 台架，具备动力输出能力 |
| `1` | V0.15 路线与赛程隔离回放 |
| `2` | V0.16 地面传感器模拟隔离回放 |
| `3` | V0.17 地面路线跟踪闭环仿真 |
| `4` | V0.18 锥桶穿绕闭环仿真 |
| `5` | V0.19 越野识别观测接入与动态调速仿真 |
| `6` | V0.20 全赛程联合仿真与调度 |
| `7` | V0.21 机翼姿态管理与舵机策略仿真 |

在仓库根目录运行 `mingw32-make -C tools/test -B ground` 执行主机测试。TC377 隔离回放使用 P14.0 串口，115200 8N1。查看末尾的 `GROUND V0.16 REPLAY FINISH` 或 `GROUND V0.16 REPLAY FAIL`。在 ADS 的 CPU0 上查看 `g_ground_replay.ground.fused` 的融合位置与有效性，以及 `g_ground_replay.route.fix` 的沿程结果。回放只作估计与路线诊断，实车接地、轮速标定和路线控制仍待联调。

## V0.15 路线与赛程回放

[V0.14 赛程状态机](./Car_TC377/code/mission/sky_course.h)用已确认的标注事件核对去程两个项目、返程剩余两个项目，以及坡道、颠簸、草坪、锥桶的换序。锥桶间隙须连续且左右交替穿过。回放覆盖双飞、双绕、去飞返绕、去绕返飞和掉头，返程助跑余量须按返程方向重新计算。事件须为 `confirmed=1` 且时间戳距当前时刻不超过 80 ms。`RUNUP` 需满足本方向 `available_mm >= required_mm > 0`，所需距离含中止余量。回放只检查赛程推进，真实识别、飞行控制和转向控制仍待联调。

[V0.15 多航点](./Car_TC377/code/mission/sky_route.h)为去程和返程分别装载场地折线，读取同一原点下 x 向东、y 向北的毫米坐标。回放输入为模拟 `sky_fused_state_t`，有效期为 20 ms。先投影到第一段，随后检查当前段及相邻下一段。到线段最大偏离 1500 mm、单次沿程变化上限 5000 mm，均为回放初值。航点标记为普通途经点 `VIA`、项目入口 `ENTRY` 或跨区入口 `FLIGHT`。项目类型由赛程标注确定，剩余沿程为负表示当前位置已越过入口而赛程尚未确认。赛程继续由标注事件推进，距离仅用于观测。

每个方向可配置 4–32 个航点，首点为 `VIA`。去程依次放两个 `ENTRY` 和一个 `FLIGHT`，返程依次放一个 `FLIGHT` 和两个 `ENTRY`，按需插入 `VIA` 描述弯道。相邻点不能重合。第一帧应在起点附近，后续每帧最多切到下一段。拒收位置时 `fix.valid=0`，保留上次通过检查的跟踪进度。严重丢帧或偏航后不自动在整条路线上重新选段。

在 [sky_course_replay.h](./Car_TC377/code/app/sky_course_replay.h) 中将 CPU0 编译开关 `SKY_COURSE_REPLAY` 设为 `1` 后重新编译，只运行内置双飞示例。隔离回放只初始化回放所需的时基和诊断串口。各构建入口见 [V0.16 地面位置融合与沿程推算](#v016-地面位置融合与沿程推算)。

**在 PC 上查看**。从仓库根目录执行 `mingw32-make -C tools/test -B route` 可独立检查路线几何，执行 `mingw32-make -C tools/test -B course` 可检查 96 种赛程组合并打印与固件相同的联合回放示例。替换样例时，修改 [sky_course_replay.c](./Car_TC377/code/app/sky_course_replay.c) 中的路径、位置样本和标注。20 ms 播放间隔和示例距离只用于回放。

**在隔离回放版上查看**。P14.0 串口采用 115200 8N1。上电后依次播放草坪、锥桶、去程滑翔、落地弹跳、重新触地、减速掉头、返程滑翔、颠簸和坡道。终态每秒重发 `COURSE V0.15 REPLAY FINISH elements=4 flights=2` 或 `COURSE V0.15 REPLAY FAIL`。ADS 查看 `g_course_replay.route.fix` 中的投影结果、沿程、横向偏差和到入口的剩余沿程，结合 `g_course_replay` 中的 `index`、`event`、`course.result` 和 `dropped` 判断回放进度，成功时 `done=1`、`failed=0`。串口拥塞时可以丢弃中间行，回放不等待串口。

位置帧的串口示例为 `ROUTE leg=0 seg=0 s_mm=3000 lat_mm=100 entry=2 left_mm=11000`。去程第 0 段已前进 3 m，向右偏 0.1 m，还要直行 1 m 再转弯行驶 10 m 才到下标 2 的入口。横向偏差右正左负。仅当 `fix.has_entry=1` 时输出 `entry` 和 `left_mm`。收到确认进入项目的标注后预告下一入口，收到出口标注后才计为完成。掉头后沿程从返程起点重新计算。跨区入口的剩余沿程不能替代助跑可用直线的独立测量。

## V0.13 台架验证

以下按键流程针对 `SKY_TFT_ENABLED=0`。默认屏幕固件请按文首菜单表操作。

[CPU0 入口](./Car_TC377/user/cpu0_main.c) 初始化后轮询 [sky_bench_poll](./Car_TC377/code/app/sky_bench.c)。每 1 ms 读取转速、检查指令和反馈、采样按键并执行输出。主循环在节拍间推进 IMU 通信，每 500 µs 检查 GPS 接收 FIFO，1 ms 任务消费新的 IMU 样本，并在姿态和 GPS 更新后计算融合航向。每 1 ms 更新航点状态、检查自动转向资格，每 10 ms 更新应用状态、速度 PI、航向 PD 和转向仲裁。调度迟到时按原节拍继续，漏采计数增加，不补做历史消抖或 PI 积分。新增周期任务可用 [sky_periodic_take](./Car_TC377/code/services/sky_periodic.h)，各任务独立保存时间基准。

### 主控板按键核对

先隔离电机动力，检查 P02.5 波形和 ADS 中的 `g_bench`。P02.4 固定低。[按键驱动](./Car_TC377/code/bsp/sky_key.c) 采用当前主控板的 S2–S5，未使用底板 P22 按键。四路按内部上拉、低电平按下配置，S3–S5 的实际极性待核对。

| 主控板 | 引脚 | 单键按下时的串口字段 | 功能 |
|---|---|---|---|
| S2 | P20.6 | `keys=1000` | 启动或停车。导航到达或失效后，待机按一次只确认。故障时按下文处理 |
| S3 | P20.7 | `keys=0100` | 按住左转 |
| S4 | P11.2 | `keys=0010` | 按住右转 |
| S5 | P11.3 | `keys=0001` | 默认用于 IMU 单面标定，成功后重新建立航向零点。启用转角编码器后用于转角中位标定 |

串口 `keys` 从左到右对应 S2、S3、S4、S5，1 表示采样时按下。ADS 中 `g_bench.keys` 的位 0 到位 3 依次对应四键。先检查松开时为 `0000`，将模块放平后，在待机逐一按住 S3、S4、S5 约 0.2 秒，核对键值和 `steer`。S3 和 S4 同按应为 `0110` 并回中。按键字段显示消抖前的采样快照，短按可能落在两行串口输出之间。单独验证 S2 时会发出驱动请求。

[应用状态机](./Car_TC377/code/app/sky_app.c) 从 `BOOT` 进入 `SELF_TEST`，检查时基、两路 PWM 及测速捕获初始化，正常后转入 `STANDBY`。只有 `RUN` 可申请驱动力。`FINISHED` 预留给赛程完成事件，S2 正常停车回到 `STANDBY`。[安全仲裁](./Car_TC377/code/safety/sky_gate.c) 先检查上一份指令，再根据状态、反馈、停止请求、80‰ 电机上限和舵机行程发布 `gate.cmd`。只有 [电机适配器](./Car_TC377/code/actuator/sky_bldc.c) 和 [舵机适配器](./Car_TC377/code/actuator/sky_servo.c) 更新各自的 PWM。

### S2 电机启停

| 操作 | 预期结果 |
|---|---|
| 上电按住、松开 | 保持 `IDLE`。连续 20 次松开采样后，`key_armed` 置 1。PWM 初始化失败时保持 `DISABLED` |
| 按下并保持 | 连续 20 次按下采样产生一次事件。目标转速大于零且允许发车时，1 kHz PWM 从 1‰ 开始，等待测速时最多升到 60‰。有效反馈到来后由 PI 调节。长按不重复触发 |
| 松开后再次按下 | 缓升和保持期间均可停止。`STOPPING` 先输出约 10 ms 的 1‰，随后归零并回到 `IDLE`。长按不重启 |
| 不按键 | `control_cycles` 持续递增。检查 `missed_samples` 是否增长。`gate.cmd.drive_value` 是批准的目标千分比，`motor.duty_pm` 是写给 PWM 的千分比 |
| 运行、停车过渡或待机转向期间指令超龄 | 旧指令超过 20 ms 时，CPU0 恢复执行的首次检查进入 `FAULT`，跳过停车脉冲、请求电机 PWM 归零并下发舵机中位。查看 `gate.fault` 和 `gate.fault_us` |

发生 `TIMEOUT`、`START_TIMEOUT`、`FB_LOST` 或 `DIRECTION` 后，先排查原因。调度恢复、电机指令归零且舵机指令回中时，松开再按一次 S2 确认故障，仅回到待机。再次松开并按下才启动。反馈恢复本身不会重新启动。`CLOCK`、`PWM_INIT`、`SERVO_INIT`、`FB_INIT` 或 `APP` 需排查并重新启动自检。首故障另存于 `g_sky_log_hub`，CPU0 原因码为 `0x0100 + sky_fault_t`。

### TC264 配对接收保护

TC377 沿用 V0.13 的 1 kHz PWM、80‰ 上限和固定低电平 DIR。旧版 TC264 可能把常高误作满油门。[配对版](./Car_TC264/code/bldc_pwm_input.c) 用 TIM 捕获，CCU61 每 1 ms 读取 STM 时间并检查超时，无新边沿也能撤销请求。仅允许 `USER_INPUT` 模式。DIR 高、驱动保护或 KEY1 切到电位器模式都会锁止，电位器不会接管。

[接收保护](./Car_TC264/code/bldc_pwm_guard.c) 的台架初值按 TIM 100 MHz 设置，周期窗口为 95,000–105,000 个计数。首个边沿只同步，之后须连续收到至少两个合格的 1‰ 周期，再收到 2‰ 才进入 `PWM_ACTIVE`。正常停止发送约 10 ms 的 1‰，接收端确认至少五个这样的周期且随后静默低电平，才允许返回 `PWM_READY`。其他运行中断流满 3 ms 会锁止。3 ms 是软件判定阈值，实际响应时间待测。

1. 先隔离电机动力，确认驱动板固件版本，再接线核对两端波形。已烧录的 TC264 可能仍运行旧固件。
2. 上电或排除故障后，保持 `USER_INPUT`、DIR 低、无驱动保护、PWM 静默为低及 EN 关闭（高），至少连续满足 20 次 1 ms 采样，再将板载 EN 启用（低）。确认 `PWM_READY` 后才用 S2 测试。只按 S2 无法解除驱动锁止。`PWM_FAULT_CLOCK` 需要排障并重新初始化。正常停车后可直接用 S2 再次起步。
3. 仅在动力隔离时注入断线、常高、常低和非法波形。用 ADS 观察 `pwm_in_guard` 的 `phase`、`fault` 和 `fault_time`。波形读数 `period` 和 `high` 保留最近一次有效值，需同时检查 `accepted` 是否递增。对比 `pwm_in_duty`、`spe_g.speed.duty`、`motor_control.brake_flag` 与实测波形，不能把接收请求当作实际输出。

**验证边界**　配对固件限台架待验。持续合法波形可能来自主控卡死后继续输出的 GTM，接收保护无法识别这一情形。撤销输入进入驱动原有制动策略，独立断扭、实际驱动响应和机械停稳仍需按项目计划 §8 实测。

### 电机转速 PI 闭环

在 [sky_speed_config.h](./Car_TC377/code/control/sky_speed_config.h) 修改 `SKY_SPEED_TARGET_RPM` 后重新编译即可设置上电目标。CPU0 应用也可以在运行中调用 `sky_speed_set_target_rpm(&bench->speed, 1800)`，函数返回实际接受的设定值。超过 3000 rpm 的请求按 3000 rpm 处理。非正值请求在下一控制周期停车，改回正值后仍需按 S2。正常停车保留设定值，清除参考、请求和积分。串口仍为只发模式。

| 参数 | 默认值 | 含义 |
|---|---|---|
| `SKY_SPEED_TARGET_RPM` / `SKY_SPEED_MAX_RPM` | 2000 / 3000 rpm | 电机轴转速设定及设定值上限。实际转速可能偏离目标 |
| `SKY_SPEED_RAMP_RPM` | 50 rpm / 10 ms | 每次向目标靠近最多 50 rpm，默认目标需 40 次更新。停车优先 |
| `SKY_SPEED_START_MAX_PM` / `SKY_SPEED_START_TIMEOUT_MS` | 60‰ / 600 ms | 起步等反馈的输出上限和等待时限 |
| `SKY_SPEED_MAX_PM` / `SKY_SPEED_RISE_PM` | 80‰ / 2‰ | 闭环上限 8%，每 10 ms 最多增加 2‰，允许立即减小 |
| `SKY_SPEED_KP` / `SKY_SPEED_KI` | 0.01 / 0.08 | 单位分别为 ‰/rpm 和 ‰/(rpm·s)，仅为台架初值 |
| `SKY_SPEED_EXPECT_REVERSE` | 1 | P02.4 固定低，对应当前 TC264 的 `REVERSE=0`，期望 DIROUT 低、串口 `REV`。实物方向需核对 |

1. **起步**。静止时可能没有脉冲。[转速控制](./Car_TC377/code/control/sky_speed.c) 在 `START` 阶段只发限幅起步请求，积分保持为零。等待期间执行器沿用原来的 5 ms、1‰ 缓升。到 600 ms 仍无有效反馈则报 `START_TIMEOUT`。
2. **闭环**。方向符合预期且两次合格捕获后，控制节拍进入 `PI`。用已施加的占空比初始化积分，按缓升参考减实测转速计算误差。[PI 控制器](./Car_TC377/code/control/sky_speed_pi.c) 在输出或上升速率饱和时阻止同向积分累积。运行时下限保留 1‰ 载波，停车或故障可归零。`motor=HOLD` 时占空比仍可随 PI 变化。
3. **故障**。测速捕获初始化失败报 `FB_INIT`。起步或运行中确认方向相反报 `DIRECTION`。闭环中波形异常、漏采、换向导致重新同步或超过 20 ms 没有新周期，均会使反馈失效并报 `FB_LOST`。CPU0 在发现故障的本次轮询撤销电机输出、清积分并下发回中，不自动重试起步。

先隔离动力检查两路反馈、P02.5 波形、故障撤销与重新授权。在受控架空台架用独立测速核对方向、极对数、换算比例和低速盲区，再记录目标、实际转速、输出与负载，整定 PI。若长期限幅或起步超时，优先排查输入模式、驱动保护、接线和反馈质量。低于可测范围的目标可能无法闭环。主机仿真无法证明实车参数或失效关断有效。

### BDS200 转向舵机

按 V2.5 主板图第 2、3 页选用 P18。P18 的 1 脚接 P33.9 信号，2 脚为可调电源 VCCSteer，3 脚为 GND。[舵机 PWM](./Car_TC377/code/bsp/sky_servo_pwm.c) 复用已开启的 GTM，使用 TOM1_CH1 / TOUT31 / FXCLK2。电机仍用 TOM0_CH13，测速仍用 TIM0_CH3。

**先隔离动力，暂不接舵机。** 核对实板针序、舵机允许电压和信号规格，实测 VCCSteer。下表采用[通用舵机 PWM](https://www.pololu.com/blog/16/electrical-characteristics-of-servos-and-introduction-to-the-servo-control-interface) 的台架试调初值，BDS200 的实际中位、方向及行程待标定。

| 待机或运行时的操作 | 默认转向指令 | P18-1 预期高电平宽度 |
|---|---|---|
| 上电、松手或双键同时按下 | CENTER | 1500 µs |
| 按住 S3（P20.7，低有效） | LEFT | 1400 µs |
| 按住 S4（P11.2，低有效） | RIGHT | 1600 µs |
| 运行时用 S2 停车 | CENTER | 1500 µs |

上电、双键冲突、S2 停车、漏采或故障恢复后，先让两个方向键连续松开 20 次采样。单键连续按下 20 次采样后，在控制节拍生效。松手即撤销请求，下个控制节拍下发中位，PWM 在帧边界更新。待机转向不会启动电机。

1. 保持待机，用示波器检查 P18-1 周期约 20 ms，按表核对脉宽和串口字段。确认 P02.5 仍为低电平。
2. 确认供电和波形匹配后，断电接入未装连杆的舵机。用 [sky_servo_config.h](./Car_TC377/code/actuator/sky_servo_config.h) 调整 `SKY_SERVO_HZ`、`SKY_SERVO_CENTER_US`。若装车方向相反，将 `SKY_SERVO_REVERSED` 改为 1。参数修改后重新编译、烧录。
3. 断电装连杆，分别标定 `SKY_SERVO_MIN_US` 和 `SKY_SERVO_MAX_US`，两侧行程允许不对称，给机械止挡留出余量。在受控架空条件下复查转向同时按 S2 的启停和转速输出。

控制层可提交 −1000 到 +1000 的行程千分比，负数左转，零回中，正数右转。超范围请求截到端点，执行层遇到无效脉宽或过期指令回中。ADS 可查看 `g_bench.steer_keys.request_pm`、`g_bench.gate.cmd.steer_us` 和 `g_bench.servo.pulse_us`。舵机 PWM 初始化失败会锁存 `SERVO_INIT` 并禁止启动电机。该检查无法检测舵机断线、缺电或机械卡滞。

### 地面航向闭环

[航向控制器](./Car_TC377/code/control/sky_heading_ctrl.c) 根据融合航向调整 BDS200。默认固件关闭自动转向，按键和速度 PI 可单独测试。自动转向仅供受控地面试验，当前没有离地识别，滑翔试验使用关闭自动转向的版本。

#### 选择目标

在 [sky_heading_ctrl_config.h](./Car_TC377/code/control/sky_heading_ctrl_config.h) 配置，修改后重新编译。同一工程使用两种模式。

| 参数 | 取值与行为 |
|---|---|
| `SKY_HCTRL_ENABLED` | 独立控制初值。0 关闭，1 开启。启用航点时由导航接管，仍需 S2 发车 |
| `SKY_HCTRL_MODE` | `SKY_HCTRL_HOLD_CURRENT` 首次满足条件时锁定当前航向。手动接管后重新锁定 |
| `SKY_HCTRL_MODE` | `SKY_HCTRL_FIXED` 跟踪 `SKY_HCTRL_TARGET_CDEG`。手动接管及正常停车均保留设定 |
| `SKY_HCTRL_TARGET_CDEG` | 初值 0。单位 0.01°，北 0、东 9000、南 18000、西 27000 |

上层可在 CPU0 调用 `sky_heading_ctrl_set_target(&bench->heading_ctrl, 9000)` 切换到 FIXED 并设为正东。接口接受有符号角度并归一化，自动使能与 S2 授权独立。调试串口维持只发。

#### 控制及接管条件

- 每 10 ms 计算最短角差，范围 [−180°, 180°)，正值向右。P 项为角差（°）乘 15，绝对偏差不超过 1° 时 P 项归零。D 项为车体横摆角速度（°/s）乘 −1.5，取去偏、安装轴映射后经 40 ms 一阶低通的陀螺读数。两项分别四舍五入后相加。
- 自动请求限于 ±300‰，每个有效控制周期最多变化 15‰。按默认舵机中位和行程，对应 1470–1530 µs。手动端点仍为 1400、1600 µs。所有转向都通过原有仲裁和舵机映射。
- 首次及重新接管需要 RUN、无故障、前进方向反馈有效、速度 PI 工作、方向键已解锁、姿态与融合样本一致且在 20 ms 内，当前 GPS 运动航向已被 FUSED 采纳，地速至少 1.2 m/s。起步时可能先有速度闭环、后有航向闭环。
- 已接管时允许短时 COAST，按上次接受 GPS 航向起算最多 **2.5 s**。已知地速低于门限、IMU 失效、融合超龄等情况会在 1 ms 检查中撤销自动请求并回中。撤销转向不会刷新电机指令时间戳。融合显示可继续推算至 15 s，不能据此判定舵机还在自动控制。
- 按下任一方向键先撤销自动请求，完成消抖后手动生效。双键冲突回中。全部松开后保持中位至少 500 ms，条件满足才恢复。S2 停车及故障回中优先，绕过自动变化率限制。待机 S5 成功后融合需要重新对准。
- 偏差超过 45° 时锁存 `LARGE_ERROR`，禁止自动大角度掉头。停车后重新启动可复位。HOLD 也可手动调整后松开重新锁定，FIXED 可下发不同目标。导航关闭时，航向退出只撤销自动转向，**电机仍可能处于 RUN**，停车使用 S2。导航行驶中遇到大偏差则请求停车并锁存失效。

#### 读数及验收

自动定向达到请求值时的串口示例

```text
hdg=FUSED heading_deg=87.50 heading_valid=1 hdg_age_ms=40 hdg_n=5 hctrl=AUTO hmode=FIXED target_heading_deg=90.00 heading_err_deg=2.50 yaw_rate_dps=3.20 heading_p_pm=38 heading_d_pm=-5 auto_steer_pm=33 steer_src=AUTO heading_clip=0 hreason=NONE
```

`hctrl` 指示 OFF、WAIT、AUTO、MANUAL 或 INVALID。`steer_src` 指示实际请求来源 CENTER、MANUAL 或 AUTO。`heading_clip=1` 表示自动请求受幅值或变化率限制。`hreason` 可定位 DRIVE、MANUAL、RELEASE、IMU_LOST、NO_HEADING、LOW_SPEED、COAST_TIMEOUT、LARGE_ERROR 等原因。ADS 查看 `g_bench.heading_ctrl`。

1. 隔离动力，先用默认版检查 S3/S4、回中和 S5。确认车头向右转时 `yaw_rate_dps` 为正，正转向请求对应前轮向右。核对当前 `dir=REV` 与实车前进方向。
2. 在架空台架检查 S2 启停和转速 PI。静止、缺定位或缺少有效速度时，自动版也应保持等待。单靠架空车轮转动无法满足 GPS 地速条件。
3. 仅在具备受控低速地面测试条件时使用 HOLD 版。前进对准后，核对 `target_heading_deg` 首次锁定于 `heading_deg`，车头向右偏离时应出现向左修正。检查手动优先、松手重锁、撤销自动转向和 S2 停车。先验证小偏差，再按实测响应整定。

#### 后续路线控制建议

先用量角器记录中位、左右小角和左右端点的脉宽与前轮角度，检查从两侧回中是否一致。后续由 GNSS 选择全局路径段，视觉估计相对路线的横向偏差和航向误差，IMU 提供短时横摆角速度。结合车速生成转向请求，经现有仲裁、限幅后输出。电机转速换算车速需标定传动比和有效轮径，并考虑打滑。台架使用单航点导航，多航点路线、地面位置融合和路线跟踪在隔离回放中联动。

若需要观测回差或转向不到位，可在舵机保护器之后的转向摇臂支点测角，编码器壳体固定在车架上，转轴与摇臂同轴联接。空间不足时可用短连杆带动旁置编码器。安装后检查整个行程无干涉，再实测编码器读数与前轮角的关系。仅在舵盘上测量会遗漏后级连杆间隙。

### IMU660RA 六轴采集与零偏标定

#### P4 接线与采集

先断电并隔离电机动力，核对板号、电源和针序。P4 按 V2.5 主板图及工程随附的[逐飞 IMU660RA 定义](./Car_TC264/libraries/zf_device/zf_device_imu660ra.h) 使用四线 SPI。按信号名对接，避免凭插头方向判断针序。

| P4 脚号 | TC377 | IMU660RA |
|---|---|---|
| 1 | 3.3 V | VCC（核对模块供电规格） |
| 2 | GND | GND |
| 3 | P20.11 | SCL / SPC，时钟 |
| 4 | P20.14 | SDA / SDI，主控发出 |
| 5 | P20.12 | SA0 / SDO，主控接收 |
| 6 | P20.13 | CS，低有效 |

- [板级访问](./Car_TC377/code/bsp/sky_imu660ra_port.c) 使用 QSPI0、模式 0、最高 4 MHz、GPIO 片选。CPU0 在主循环中每次推进至多一个字节。单帧超时 2 ms，不等外设完成。当前台架轮询就绪标志，无需连接中断脚。
- [采集驱动](./Car_TC377/code/bsp/sky_imu660ra.c) 按工程内 ID 为 `0x24` 的版本实现，参考[逐飞驱动](./Car_TC264/libraries/zf_device/zf_device_imu660ra.c)与 [Bosch BMI270 数据手册，第 25 页及第 5、6 节](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi270-ds000.PDF)。核对 ID 后复位并分 256 块写入[初始化数据](./Car_TC377/code/bsp/sky_imu660ra_init.inc)，检查内部状态、电源和量程回读。8192 字节来自本仓库逐飞 `zf_device_config.a` 的 `imu660ra_config_file`，TC377 工程独立编译。
- 加速度 ±8 g，角速度 ±2000 °/s，芯片两路 ODR 配置为 800 Hz。台架目标每 5 ms 取最新一组，只有两路均就绪才更新序号。ADS 观察 `g_bench.imu.device.raw[0..5]`，依次为加速度 XYZ 和角速度 XYZ。`g_bench.imu.t_sample_us` 记录本机读完时间。串口只抽取最新状态，未保存全部 800 Hz 样本。
- [配置](./Car_TC377/code/bsp/sky_imu660ra_config.h) 中可将 `SKY_IMU_ENABLED` 设为 0 关闭 IMU。选择 SPI 转角编码器时默认让出 P4，强制同时启用会编译报错。AB、DIR 转角版使用 P8，可与 IMU 共存，此时 S5 留给转角，陀螺仍能自动校零。

#### 台架检查顺序

1. 连接串口，设为 **115200、8N1**。松开按键，模块保持静止约 2 秒。正常进入 `app=STANDBY`，`imu=OK imu_valid=1` 表示六轴样本新鲜。先看 `imu_seq` 是否持续递增，稳定采样时每 100 ms 约增加 20。
2. [零偏标定](./Car_TC377/code/estimator/sky_imu.c) 在静止待机时自动收集 200 组新样本。看到 `imu_cal=DONE gyro_zero=1 acc_zero=0` 表示已扣除陀螺零偏。上电无需指定朝向。自动窗口内检测到运动会重新等待。缓慢匀速转动可能被当作偏置，标定期间应固定车体。
3. 需要单面校准时先看未校准的 `acc_mg`。默认要求模块水平静止、X/Y 接近 0、Z 接近 +1000。若实际为 −Z 朝上，在配置里将 `SKY_IMU_GRAVITY_AXIS` 改为 `-3` 后重新编译。±1、±2、±3 分别对应预期读到 ±1 g 的 X、Y、Z 轴。保持车轮停止、舵机回中，松开 S2/S3/S4，短按并松开 S5。出现 `imu_cal=BUSY` 后等待约 250 ms 消振，再采 200 组，约 1.25 秒后检查 `imu_cal=DONE gyro_zero=1 acc_zero=1`。
4. 单面校准保留 1 g，不能校正比例误差和安装偏角。标定写入 RAM，复位后重新标定。姿态不符、采样中晃动、数据中断、操作启停或转向会使手动标定显示 `REJECT`，原偏置仍有效。静止后可松开再按 S5 重试。
5. 隔离动力后缓慢改变模块朝向，检查重力分量随之变化，分轴往返转动检查角速度正负号。恢复固定安装后再在受控架空台架复测 S3/S4、S2 和 `ctrl=PI`。IMU 故障只影响本版观测，不参与驱动授权、路线跟踪或姿态控制。

| 串口字段 | 读法 |
|---|---|
| `acc_mg`、`gyro_mdps` | 模块坐标系 X,Y,Z。1000 mg = 1 g，1000 mdps = 1 °/s。各自校零后输出扣除对应偏置的读数 |
| `acc_bias_mg`、`gyro_bias_mdps` | 已采用的偏置，未完成对应标定时为 `NA` |
| `imu=BOOT / WAIT / OK` | 初始化、等待首样本、采集正常。`imu_valid` 表示样本是否有效，标定另看 `gyro_zero` 和 `acc_zero` |
| `imu=STALE` | 超过 20 ms 未取得完整新样本。六轴输出 `NA`，恢复新样本后自动恢复 |
| `imu=OFF / ID / CONFIG / IO` | 关闭、器件 ID 错误、初始化或配置回读失败、总线或运行期器件异常。检查配置和接线后复位重试 |
| `imu_cal=WAIT / AUTO / BUSY / DONE / REJECT` | 等待静止、自动校陀螺、手动标定、完成、手动标定被拒绝或中断。独立的 `cal` 字段仅属于可选转角编码器 |

### 地面姿态与路面振动

V0.13 用于观察地面转弯、颠簸、坡度变化和被动滑翔期间的车身运动。开启地面自动转向时，融合航向和车体横摆角速度参与舵机控制。固件未判断离地、触地或路面类型。

#### 安装与正方向

默认按模块 **+X 指车头、+Z 指车顶** 安装。用 [sky_attitude_config.h](./Car_TC377/code/estimator/sky_attitude_config.h) 的 `SKY_ATT_FORWARD_AXIS` 指定车头方向，用 [sky_imu660ra_config.h](./Car_TC377/code/bsp/sky_imu660ra_config.h) 的 `SKY_IMU_GRAVITY_AXIS` 指定车顶方向。正负 1、2、3 表示模块正负 X、Y、Z 轴，两者必须正交。若模块 +Y 朝前、+Z 朝上，分别填 2 和 3。任意斜装需先调整安装或另做旋转标定。修改后重新编译。

| 串口字段 | 车体坐标系与用途 |
|---|---|
| `roll_deg` | 横滚角，右侧降低为正，可观察横坡与侧倾 |
| `pitch_deg` | 俯仰角，车头抬高为正，可观察上下坡和起伏 |
| `yaw_deg` | 相对航向角，俯视右转为正，区间 [−180°, 180°)。跨界时按最短角差比较 |
| `yaw_ref` | 相对航向基准编号，每次成功对准递增。编号改变时不能与上一段直接作差 |
| `att_valid` | 1 表示已对准且采样连续。0 时角度和动态加速度显示 `NA` |
| `acc_w_pct` | 重力方向修正的相对权重 0–100。0 表示本次仅用陀螺传播，不能据此判定离地 |
| `lat_mg` | 去重力后的车体侧向加速度，向右为正，低通时间常数约 60 ms |
| `bump_mg` | 两次组装串口记录之间，去重力后的车体竖向加速度绝对峰值。发报拥塞时窗口变长 |

[姿态解算](./Car_TC377/code/estimator/sky_attitude.c) 按车头、车右、车底的右手系计算。每组新样本按实测时间间隔传播四元数，使用加速度方向修正倾角，最后输出 Z-Y-X 欧拉角。转弯或加速时即使模长接近 1 g，方向仍可能偏离重力。因此同时检查模长误差、与预测重力的方向差和绕竖直轴的角速度。扰动出现时立即减权，稳定后逐步恢复，最快约 0.25 秒恢复满权重。思路可参考 [Fusion 的加速度拒绝机制](https://github.com/xioTechnologies/Fusion#acceleration-rejection)。工程独立实现，阈值为试调初值。

上电静止校零或 S5 成功后，使用该静止窗口的均值初始化倾角，当前位置的朝向记为 0°。S2 启停、方向按键及 S5 标定失败均保留原基准。六轴 IMU 没有绝对航向参考，长时间积分会漂移。持续缓慢加速也可能与倾斜混淆。Roll、Pitch 表示车身姿态，悬架动作时可能与路面角度不同。

数据失效、相邻样本间隔超过 20 ms、陀螺接近满量程或车身接近竖直时，姿态置无效。恢复通信后，先停车并在待机保持静止，连续 40 组稳定新样本可重新对准。行驶中不会用中断后的数据直接续算。若出现锁存的 `imu=IO`，检查接线后复位。ADS 中查看 `g_bench.attitude` 的 `q`、`roll_cdeg`、`pitch_cdeg`、`yaw_cdeg`、`yaw_ref` 和 `vertical_mg`，角度整数单位为 0.01°。

#### 隔离动力后的检查

1. 固定模块并水平静置，等到 `gyro_zero=1 att_valid=1`。按 S5 完成校准，检查 `yaw_ref` 增加，三个角度都接近 0°。不要在坡面按 S5 校准加速度。
2. 单独抬起车头、压低右侧、水平向右转约 90°，分别检查 Pitch、Roll、Yaw 的正方向。保持右转后的方向不动，观察 Yaw 的短时漂移。
3. 轻微起伏时观察 `bump_mg` 和 `acc_w_pct`，静止后确认修正权重恢复。恢复受控架空条件后复测 S2 启停、S3/S4 和 PI，检查串口 `miss` 是否增加。标定和测试均以实车轴向、振动及波形为准。

### mini-Z-129 转向角编码器

默认 `SKY_Z129_MODE = SKY_Z129_OFF`，P4 供 IMU 使用，P8 空闲。此时 `enc=OFF angle_valid=0` 属于正常状态。以下步骤仅用于装有编码器的配置。

**先确认实物丝印和接口电平，再接线。** [竞赛器件表](https://gitcode.csdn.net/6aa0e1521a35784c84209be1.html) 中该型号包含角度、带方向和正交输出。根据实物在 [sky_mini_z129_config.h](./Car_TC377/code/bsp/sky_mini_z129_config.h) 选择一种 `SKY_Z129_MODE` 后重新编译。接口不会自动识别。V2.5 主板图第 3 页对应关系如下。

| 编码器信号 | 编译选项 | 主板信号和资源 |
|---|---|---|
| SCLK、MOSI、MISO、CS | `SKY_Z129_SPI` | P4 的 3、4、5、6 脚依次为 P20.11、P20.14、P20.12、P20.13，使用 QSPI0 |
| A、B | `SKY_Z129_AB` | P8 的 3、4 脚分别为 P02.8、P00.9，GPT12 T4 双相四倍频 |
| PULSE、DIR | `SKY_Z129_DIR` | P8 的 3、4 脚分别为 P02.8、P00.9，GPT12 T4 按上升沿计数，外部方向 |

P4 的 1 脚为 3.3 V、2 脚为 GND，P8 的 1 脚为 GND、2 脚为 3.3 V。两者电源针序不同，主板针号也可能与编码器线束不同。启用 `SKY_Z129_SPI` 后上电即发送 SPI 读帧，使用前确认 P4 未连接 IMU 或其他设备。P6 与电机测速共用 P33.7、P33.6，保留给电机。

- **SPI 绝对角度**。按仓库内的[逐飞驱动协议](./Car_TC264/libraries/zf_device/zf_device_absolute_encoder.c)独立实现 TC377 [板级访问](./Car_TC377/code/bsp/sky_mini_z129_port.c)和[分帧读取](./Car_TC377/code/bsp/sky_mini_z129.c)，不引用 TC264 库。Mode 0，MSB 在前，时钟不超过 1 MHz。读取 16 位帧的高 12 位，每圈 4096 计数。每次额外只读寄存器 6，默认要求返回 0x1C。该判据来自随附驱动，需核对实物协议。未向传感器写设置、零点或非易失存储。
- **增量、带方向**。按实测将 `SKY_Z129_PULSES_PER_REV` 填为每圈 A 相完整周期数或每圈脉冲数。AB 模式固件会乘 4。未填写时仍显示计数，标定后报告 `SCALE`，角度保持无效。计数器每次上电重新起算。静止与拔线都可能使计数不变，仅凭计数无法判定断线。

#### 中位标定与检查

1. 隔离动力，确认舵机中位已调到车轮机械直行。进入 `STANDBY`，松开所有按键，观察 `raw` 是否随机构转动。S5 标定只改变测量零点，舵机中位脉宽需在 [sky_servo_config.h](./Car_TC377/code/actuator/sky_servo_config.h) 单独调整。
2. 在车轮回正、S2/S3/S4 松开的情况下按一次主控板 S5（P11.3，低有效），按下和松开均需连续 20 次采样。看到 `cal=BUSY` 后保持静止。固件先等 100 ms，再收集 32 个新样本，每约 5 ms 一个。相对首样本的偏差不得超过 4 计数，跨零点按最短距离平均。完成后显示 `cal=DONE` 和 `zero`，转角应接近 0°。
3. 标定中转向、操作 S2、漏采、读数异常或明显移动时显示 `cal=REJECT`，保留原零点。重新松开再按 S5 可重试。运行时拒绝标定。标定只保存在 RAM，默认复位后需重做。SPI 版可把实测 `zero` 填入 `SKY_Z129_ZERO_RAW` 并重新编译。
4. 按 S3、S4 分别验证角度。约定左负右正，方向反了修改 `SKY_Z129_REVERSED`。默认按编码器轴与转向机构 1∶1 换算。通过已知角度标定 `SKY_Z129_RATIO_NUM / SKY_Z129_RATIO_DEN`（转向角 / 编码器轴角）。未标定时只把数值当作相对轴角，非线性连杆需另行实测。SPI 按相对中位的单圈最短距离换算。

[转角反馈](./Car_TC377/code/actuator/sky_steer_angle.c) 每 1 ms 推进一次采集，不等待外设置位。ADS 可查看 `g_bench.angle` 下的 `seq`、`t_sample_us`、`raw`、`zero`、`angle_cdeg`（0.01°）和 `device.reg6`。串口只在 `angle_valid=1` 时给出角度，失效显示 `angle_deg=NA`。

| angle | 检查内容 |
|---|---|
| OFF / WAIT | 关闭或初始化失败 / 等待首组样本 |
| CHECK / IO / STALE | SPI 寄存器回读不符、外设错误、SPI 事务超时或样本超龄。检查接口模式和针序 |
| NO_ZERO / SCALE | 还没有标定中位，或增量版缺少每圈脉冲数 |
| RANGE | 角度超出配置范围，默认 ±90°。检查中位和传动比 |
| OK | 已有零点、比例和通过检查的新鲜角度 |

### 电机转速反馈

按 V2.5 主板图第 3 页与 V3.1 驱动板图第 3、4 页整理。断电核对实物针号及线束，两个接头编号顺序不同。主板 P1 与编码器等接口复用，测速期间避免其他模块占用 P33.7 和 P33.6。

| 信号 | TC264 驱动板 SIGIN | TC377 主板 P1 |
|---|---|---|
| SPDOUT 速度输出 | 6 脚，P21.4 | 1 脚，P33.7，TIM0_CH3 |
| DIROUT 方向输出 | 2 脚，P21.5 | 5 脚，P33.6，GPIO 输入 |
| GND | 3、4 脚 | 3、4 脚 |
| PWMIN 油门输入 | 5 脚，P20.14 | 2 脚，P02.5，1 kHz，指令上限 80‰ |
| DIRIN 方向输入 | 1 脚，P20.13，仅允许低电平 | 6 脚，P02.4，固定低 |

[硬件采集](./Car_TC377/code/bsp/sky_speed_capture.c) 使用已参与编译的 iLLD `Gtm/Std` 接口，TIM0_CH3 的 TPWM 模式测量周期和高电平宽度。CPU0 每 1 ms 读取最新完整周期，高频时允许跳过旧周期。使用实际 CMU_CLK0 频率，保留电机输出 TOM0_CH13 的 FXCLK 配置。无需新增中断。

[反馈换算](./Car_TC377/code/actuator/sky_bldc_feedback.c) 依据 [TC264 输出实现](./Car_TC264/code/bldc_motor_control.c) 估算 `rpm ≈ hz × 20 / 19`。这是电机转速模长，未换算成车速。[TC264 配置](./Car_TC264/code/bldc_motor_control.h) 当前极对数为 1，DIROUT 高表示 FWD，低表示 REV。须用独立测速核对极对数、比例和装车方向。仅靠电平无法识别方向线单独断开。

台架初值为 50–100000 Hz、占空比 40%–60%，连续两次新捕获合格且方向相同后才有效。超过 20 ms 没有新周期、换向、漏采或波形异常时撤销有效标志。ADS 中可查看 `g_bench.feedback`，其中 `seq` 只随合格捕获递增，`t_sample_us` 为读取该样本的 CPU0 时间。无效时 `rpm=0 dir=UNK fb_valid=0`，零仅是占位值。TC264 换相间隔超过 10 ms 会清零转速，因此停转、低速盲区和缺失转速信号都可能没有脉冲。

### TAU1201 GPS

#### 接线与配置

先断电核对实板丝印、线束和模块供电规格。V0.13 默认使用 V2.5 底板图纸第 3 页的无线串口插座 **P15 的 3 脚**。插座编号 P15 与 MCU 的端口号 P15.x 是两套编号。

| TAU1201 端 | 默认接法 |
|---|---|
| TX / TXD | P15 第 3 脚，主控 P10.6，ASCLIN2 RXD。此时拔下同口无线模块，避免两个 TX 同时驱动 |
| GND | P15 第 5 或 6 脚，与主控共地 |
| RX / RXD | 留空。固件不发配置命令，不改变模块波特率、输出语句或更新率 |
| VCC | 按实物模块允许电压供电。图纸中 P15 第 7 脚是 5 V，不能据此推断 GPS 允许 5 V。单独确认串口逻辑电平兼容性 |

如果已按工程随附[逐飞示例](./Car_TC264/libraries/zf_device/zf_device_gps_tau1201.h)把 GPS TX 接到核心板 P15.7，在 [sky_tau1201_config.h](./Car_TC377/code/bsp/sky_tau1201_config.h) 将 `SKY_GPS_RX` 改为 `SKY_GPS_P15_7` 并重新编译，使用 ASCLIN3 RXA。默认 `SKY_GPS_BAUD=115200`，8N1，匹配 [TAU1201 数据手册第 16 页](https://docs.datagnss.com/rtk-board/files/T-5-2210-TAU1201%20Datasheet-V1.7.pdf#page=16) 的默认 UART 输出。模块经过改配时以当前实际输出为准。调试串口保持 ASCLIN0 TX，两个口独立。

#### 数据处理与读数

[接收驱动](./Car_TC377/code/bsp/sky_tau1201_port.c) 每 500 µs 检查一次 FIFO，单次最多取 16 字节，无数据立即返回。[NMEA 解析](./Car_TC377/code/bsp/sky_tau1201.c)逐字节组帧，核对异或校验值、字段格式、度分范围和半球，支持 GN、GP 等前缀。参考 [RMC 字段定义](https://help.fieldsystems.trimble.com/mps566/nmea0183-messages-rmc.htm) 和 [GGA 字段定义](https://help.fieldsystems.trimble.com/mps566/nmea0183-messages-gga.htm)。

- [定位处理](./Car_TC377/code/estimator/sky_gps.c)按 UTC 毫秒关联同一时刻的两种语句。有效 RMC 或 GGA 均可提供位置。RMC 要求状态 A，若带有模式则接受 A/D。GGA 接受质量 1/2。明确失效会清除读数，同一 UTC 的另一条语句不能覆盖失效。
- GGA 提供卫星数和定位质量，RMC 提供地速和真北运动航向。同一时刻优先使用 RMC 的位置。新时刻若只有 GGA，地速和航向暂时显示 `NA`，避免沿用旧速度。校验失败和重复时间不会延长有效期。
- `gps_valid=1` 表示位置有效。纬度 `lat_deg` 北正南负，经度 `lon_deg` 东正西负。保留七位小数仅代表输出格式。地速 `sog_mps` 以 m/s 表示，0.000 表示有零速读数，`NA` 表示无有效读数。
- `cog_deg` 为相对真北顺时针的地面运动方向，北 0°、东 90°。默认地速低于 0.5 m/s 或缺字段时 `cog_valid=0 cog_deg=NA`，门限由 `SKY_GPS_MIN_COG_MM_S` 设置。IMU 的 `yaw_deg` 为车头相对航向，倒车或侧滑时与运动方向可不同。串口保留这两路原始观测，并另行输出融合航向。
- `gps_sat` 为同一时刻 GGA 的卫星数，未收到配对 GGA 时显示 `NA`。`gps_age_ms` 从本机收到本次定位第一条有效语句起算，不包括接收机内部解算延时。`gps_err` 为解析错误与串口错误总计。ADS 可查看 `g_bench.gps` 的 `rx_bytes`、`bad_frames`、`io_errors`、`seq`、`t_sample_us` 和 `fix`。

| gps | 状态与排查 |
|---|---|
| WAIT | 等待首条可识别的 GGA/RMC。若 `rx_bytes` 始终为 0，检查 GPS TX、共地和引脚选择 |
| NOFIX | 收到未定位语句或不接受的定位模式。检查天线、天空遮挡，等待搜星 |
| OK | 位置有效。速度和运动航向还需查看对应字段 |
| STALE | 超过 `SKY_GPS_TIMEOUT_MS` 未收到新的定位时刻，默认 1800 ms，兼容 1 Hz。旧位置、地速和航向已清除 |
| BAD / IO / OFF | 首次解析失败、串口错误或接收口初始化失败。核对波特率、线束和 FIFO 溢出计数。IO 错误后可由新定位恢复 |

#### 隔离动力后的检查

1. 保持 S2 松开，在室外开阔处观察 `gps=OK gps_valid=1`，核对实际位置、卫星数和 `gps_age_ms` 周期变化。串口按约 10 Hz 打印，同一定位可能出现多行。
2. 保持电机动力断开，沿直线手推小车。地速明显超过门限时检查 `sog_mps` 和 `cog_deg`，停车后检查低速航向是否无效。GPS 解算与车轮停转可能存在时间差。
3. 中断 GPS 数据流，确认超时后读数清空。恢复数据后核对新定位。再在受控架空台架验证 S2、S3/S4、S5、姿态和 PI。自动版另需核对 GPS 断流对转向的影响，见[地面航向闭环](#地面航向闭环)。

### GPS 与 IMU 航向融合

[航向估计](./Car_TC377/code/estimator/sky_heading.c) 在 CPU0 读取姿态和 GPS 快照。按车头朝前、沿地面行驶的工况估计真北航向。查看串口的 `heading_deg` 或 ADS 的 `g_bench.heading`。原始 `yaw_deg` 仍以当前静止对准方向为零，`cog_deg` 仍表示地面运动方向。启用地面航向闭环时，融合结果也作为转向反馈。

| 串口字段 | 含义 |
|---|---|
| `hdg=OFF` | 姿态无效、超过 20 ms 或 IMU 已关闭 |
| `hdg=WAIT` / `ALIGN` | 等待可用航向 / 收到第一组候选偏移，等待下一组确认 |
| `hdg=FUSED` | 已用 GPS 建立或更新真北基准，按 IMU 相对航向连续推算 |
| `hdg=COAST` | 暂停 GPS 修正，短时沿用原基准和实时 IMU，误差会累积 |
| `heading_deg` / `heading_valid` | 真北 0°，顺时针增加，范围 [0°, 360°)。FUSED 和 COAST 时有效，其余显示 `NA` 和 0 |
| `hdg_age_ms` | 距离最近一次采纳的 GPS 定位首句的时间。融合无效时为 `NA` |
| `hdg_n` | 本次姿态基准下，成功建立真北基准和后续修正的累计次数。重复打印不会增加 |

#### 对准与修正

- 上电或 S5 成功后，先等待姿态有效和车身稳定。仅使用新定位。两次相邻合格观测的“运动航向减同步 Yaw”相差不超过 10° 时，取短弧中点建立北向偏移。S5 成功或姿态失效后重建基准，旧偏移随之清除。S5 被拒绝时保留已有基准。
- 每个 GPS 定位序号只修正一次。记录同一 UTC 首句到达时的 Yaw，GGA 先到则最多等 250 ms 配对 RMC，RMC 单独到达则等待 30 ms 给同组 GGA 留出校验时间。接收机内部解算延时仍需实测。
- 后续按最短角差修正偏移，增益为 `dt / (3 s + dt)`，其中 `dt` 为两次采纳定位间隔，上限 1 s。每秒最多修正 3°，差异超过 35° 时拒绝本次修正。跨越 359° 和 0° 时沿短弧修正。
- [融合参数](./Car_TC377/code/estimator/sky_heading_config.h) 是台架初值。地速达到 1.2 m/s 才使用 GPS 修正，原始运动航向显示门限仍为 0.5 m/s。横摆角速度绝对值超过 12°/s、横向加速度超过 150 mg、竖向冲击超过 250 mg、确认反向或正在标定时暂停修正，恢复平稳约 250 ms 后再等新观测。
- 原始 GPS 超时默认为 1.8 s。距最近一次采纳的定位超过 15 s 后撤销融合有效性，重新等待两次合格定位。IMU 失效则立即撤销。
- 当前将 `SKY_SPEED_EXPECT_REVERSE` 对应的电机方向视为整车前进，默认是 `dir=REV`，装车后须核对。缺少有效电机方向反馈时，按向前手推处理。向后推行、侧滑或有侧风的滑翔中，运动方向可能偏离车头朝向。首次对准须选地面直行路段。

#### 断开动力后的验收

1. 室外开阔处静置完成校零。检查 `att_valid=1` 和 `gps_valid=1`。静止时允许 `heading_deg=NA`。
2. 车头朝前沿直线手推，持续超过 1.2 m/s，观察 `WAIT → ALIGN → FUSED`。对比 `cog_deg`、`yaw_deg`、`heading_deg`，核对 `hdg_n` 仅随新观测增加。
3. 转弯或短暂遮断 GPS 数据，观察 `COAST` 期间融合角跟随 Yaw 变化。保持断流超过 15 s，检查 `heading_valid=0`。恢复直行后重新对准。
4. 停稳并放平，在待机时按 S5。成功后 `yaw_ref` 递增，`hdg_n` 清零，下一次向前直行后重新建立基准。

### GPS 单航点导航

**两份 V0.13 固件均默认关闭导航和独立航向闭环，也没有预设航点。** 先按 TAU1201 的 TX 接线选择固件。两版调试输出都使用 P14.0，编译产物保留在本机，按仓库约定不提交。

| GPS 接收引脚 | 接收通道 | 烧录文件 |
|---|---|---|
| P10.6 | ASCLIN2 RXD | `Car_TC377/Debug/V0.13/Car_TC377.hex` |
| P15.7 | ASCLIN3 RXA | `Car_TC377/Debug/V0.13/P15_7/Car_TC377.hex` |

#### 设定一个地面目标

1. 在 [sky_waypoint_config.h](./Car_TC377/code/mission/sky_waypoint_config.h) 填写场地实测的 `SKY_WP_TARGET_LAT_E7`、`SKY_WP_TARGET_LON_E7`，将 `SKY_WP_TARGET_VALID` 和 `SKY_WP_ENABLED` 设为 1 后重新编译。坐标与 GPS 输出使用同一基准，纬度在 ±90° 内，经度在 ±180° 内，北、东为正。十进制度乘 10⁷ 并四舍五入为有符号整数，例如 31.2353909° 对应 `312353909`。零坐标也可以有效。
2. CPU0 也可在待机时调用 [`sky_waypoint_set_target(&bench->waypoint, lat_e7, lon_e7)`](./Car_TC377/code/mission/sky_waypoint.h)，成功返回 1，越界返回 0 并保留原目标。调用 `sky_waypoint_clear_target(&bench->waypoint)` 清除目标。调试串口只发数据。
3. 运行期以 `g_bench.waypoint.enabled` 为准，初值取自 `SKY_WP_ENABLED`。开导航时自动使用航向控制器，关导航时恢复原使能、模式和固定目标。行驶中切换使能会请求正常停车。设置坐标、打开导航、恢复定位都不会自行发车。

#### 发车、接管与停车

| 串口 `nav` | 操作和判断 |
|---|---|
| `OFF` | 导航放行原有 S2 启停。S3/S4 手动转向和 S5 静止标定照常工作 |
| `WAIT_TARGET` / `WAIT_GPS` | 无目标、目标超过 500 m 或定位无效时禁止发车。检查 `nav_reason` 和 `gps_valid` |
| `READY` | 已取得有效位置和可用目标。S2 按一次发车，行驶中再按一次正常停车 |
| `WAIT_HEADING` | 起步先回中直行，满足速度 PI 和融合航向接管条件后再自动转向。等待满 10 s 或离起步点直线距离超过 15 m，任一条件触发即请求停车 |
| `NAVIGATING` | 每个新定位最多解算一次，间隔至少 100 ms。将当前位置到目标的方位角交给 FIXED 航向 PD。S3/S4 优先，保留目标。松开后至少等 500 ms，重新接管需要可用的 FUSED 航向。松开后 2.5 s 仍未接管则停车 |
| `ARRIVE_CHECK` | 首次解算到距离 ≤3 m 就请求停车。连续 3 个独立定位在圈内才确认到达。距离变成 (3, 5] m 时保持停车并清零计数，超过 5 m 转为 `INVALID` |
| `ARRIVED` / `INVALID` | 停车锁存。待机时第一次 S2 只确认，松开并等 `READY` 后再按一次才发车。仍在 3 m 内会重新进入到达确认。处于应用 `FAULT` 时要先按故障流程处理 |

- 起步、导航或到达确认期间定位无效或超龄（默认 1800 ms）会锁存 `GPS_LOST`。自动控制退出时检查 `IMU_LOST`、`COAST_TIMEOUT`、`LOW_SPEED`、`LARGE_ERROR` 等原因。航向偏差超过 45° 时禁止自动掉头。新的 GPS 方位不能解除锁存。
- 行驶中换目标或清除目标会触发 `TARGET_CLEARED`，连续修改也不能代替 S2 确认。重复提交相同坐标不会打断行驶。清除后仍须设置有效目标。所有导航停车请求都交给应用状态机和安全仲裁，正常停车沿用 `STOPPING`，硬件故障优先。
- 先隔离动力核对左右、GPS 接线、坐标、方位和状态变化，再在受控地面低速验证。实测定位散布、接收延迟和车辆滑行距离后再调整半径。3 m 是触发停车的解算距离，实际停稳位置还受定位误差、速度和停车响应影响。当前只支持一个地面航点，尚无避障、路线规划或离地识别。

### 串口调试

按 V2.5 图纸第 3 页，P16 的 4 脚为 P14.0（ASCLIN0 TX），2 脚为 GND。确认实物针序与电平后连接匹配的 USB 转串口模块 RX 和 GND。P16 的 1 脚为 5 V，3 脚为 P14.1，本次均不用。终端设为 **115200、8N1、无流控**。调试口只发送，不接收启动指令。GPS 从独立串口接收。

[调试服务](./Car_TC377/code/services/sky_debug.c) 在状态变化时请求一行输出，平时每 100 ms 更新。第一行示例为默认 IMU 配置，第二行为改用 SPI 转角编码器并完成中位标定后的配置。

```text
V0.13 t_us=2510000 app=RUN motor=HOLD en=1 target_pm=40 duty_pm=40 fault=NONE ctrl=PI target_rpm=2000 ref_rpm=2000 speed_clip=0 rpm=2000 dir=REV fb_valid=1 hz=1900 fb=OK steer=LEFT steer_us=1400 steer_clip=0 miss=0 drop=0 keys=0100 enc=OFF raw=NA zero=NA angle_deg=NA angle_valid=0 angle=OFF cal=IDLE imu=OK imu_valid=1 imu_cal=DONE gyro_zero=1 acc_zero=0 imu_seq=407 acc_mg=10,-20,1010 gyro_mdps=0,-10000,20000 acc_bias_mg=NA gyro_bias_mdps=976,-488,0 att_valid=1 yaw_ref=1 roll_deg=-1.13 pitch_deg=0.57 yaw_deg=-2.00 acc_w_pct=0 lat_mg=0 bump_mg=10 gps=OK gps_valid=1 lat_deg=31.2353909 lon_deg=121.4942387 sog_mps=2.572 cog_deg=82.45 cog_valid=1 gps_sat=12 gps_age_ms=30 gps_err=0 hdg=FUSED heading_deg=82.35 heading_valid=1 hdg_age_ms=30 hdg_n=2 hctrl=OFF hmode=HOLD target_heading_deg=NA heading_err_deg=NA yaw_rate_dps=20.00 heading_p_pm=0 heading_d_pm=0 auto_steer_pm=0 steer_src=MANUAL heading_clip=0 hreason=NONE
V0.13 t_us=2910000 app=STANDBY motor=IDLE en=0 target_pm=0 duty_pm=0 fault=NONE ctrl=OFF target_rpm=2000 ref_rpm=0 speed_clip=0 rpm=0 dir=UNK fb_valid=0 hz=0 fb=STALE steer=CENTER steer_us=1500 steer_clip=0 miss=0 drop=0 keys=0000 enc=SPI raw=2048 zero=2048 angle_deg=0.00 angle_valid=1 angle=OK cal=DONE imu=OFF imu_valid=0 imu_cal=WAIT gyro_zero=0 acc_zero=0 imu_seq=0 acc_mg=NA gyro_mdps=NA acc_bias_mg=NA gyro_bias_mdps=NA att_valid=0 yaw_ref=0 roll_deg=NA pitch_deg=NA yaw_deg=NA acc_w_pct=0 lat_mg=NA bump_mg=NA gps=NOFIX gps_valid=0 lat_deg=NA lon_deg=NA sog_mps=NA cog_deg=NA cog_valid=0 gps_sat=NA gps_age_ms=NA gps_err=0 hdg=OFF heading_deg=NA heading_valid=0 hdg_age_ms=NA hdg_n=0 hctrl=OFF hmode=HOLD target_heading_deg=NA heading_err_deg=NA yaw_rate_dps=NA heading_p_pm=0 heading_d_pm=0 auto_steer_pm=0 steer_src=CENTER heading_clip=0 hreason=NONE
```

另有独立的 `NAV` 行，每 500 ms 请求一次，新解算、状态或原因变化也会请求更新。主记录优先，串口拥塞时导航记录会合并或延后。短暂的控制器退出原因可能在发出前已复位，停车后以 `nav_reason` 和应用故障字段为准。

```text
NAV t_us=2500000 nav=OFF nav_en=0 nav_valid=0 wp_lat=NA wp_lon=NA dist_m=NA bearing_deg=NA heading_deg=NA target_heading_deg=NA heading_err_deg=NA auto_steer_pm=0 arrive_count=0 arrived=0 nav_reason=DISABLED gps_rx=P10.6
```

`nav_en` 表示运行期开关，`nav_valid` 表示目标与当前位置可解算且距离在允许范围内。是否允许发车还要看 `nav` 和应用状态。`wp_lat/wp_lon` 是目标十进制度，`dist_m` 是水平距离，`bearing_deg` 从真北顺时针计角，重合时显示 `NA`。对照 `heading_deg`、`target_heading_deg`、`heading_err_deg` 和 `auto_steer_pm` 检查修正方向。`arrive_count` 数独立定位，`arrived=1` 表示到达锁存。用 `gps_rx` 核对所刷固件的接收引脚。

`ctrl` 表示调速阶段，`target_rpm` 是设定值，`ref_rpm` 是缓升参考，`rpm` 是当前测量值。`speed_clip=1` 表示占空比受到幅值或上升速率限制。可在 ADS 查看 `g_bench.speed.pi.integ` 和 `g_bench.speed.request_pm`，对照仲裁后的 `target_pm` 和实际写入的 `duty_pm`。

`steer` 为逻辑转向，`OFF` 表示未启用舵机 PWM。`steer_us` 是最近下发的脉宽指令，`angle_deg` 是根据编码器读数和零点换算的转角。只有请求超出行程范围时才有 `steer_clip=1`，S3 和 S4 恰好请求合法端点，显示 0。

`en` 表示软件授权，不是驱动板硬件 EN 回读。正常停车短脉冲期间可看到 `en=0 duty_pm=1`。`miss` 是累计漏采数，`drop` 是待发送状态被合并的次数。每次只写 [UART](./Car_TC377/code/bsp/sky_uart.c) FIFO 的可用空间。串口忙时保留已发出部分字节的行，尚未发出首字节的行可由最新状态替换，初始化失败只关闭诊断，可在 ADS 查看 `g_bench.debug.ready`。

先看 `fb_valid`，再读 `rpm`、`dir` 和 SPDOUT 频率 `hz`。按 S2 停车后仍会测量滑行转速。`fb` 含义如下。

| fb | 含义 |
|---|---|
| OFF | 捕获初始化未完成或不可用 |
| WAIT / SYNC | 等待首个合格周期或等待第二次同向确认 |
| OK | 波形和时效检查通过，方向取自 DIROUT |
| STALE | 超过 20 ms 未读到新周期，不能据此认定停稳 |
| BAD | 捕获不一致、计数溢出或频率、占空比超出范围 |
| GAP | 调度漏采，本次丢弃寄存器中的旧数据，等待重新确认 |

## 实施顺序

1. W2 核对 PWM、方向、驱动接收与轮速。先验证故障关断和重新授权，再进入低速地面测试。自制参赛主板与驱动板并行设计，换板后重新验收。
2. W3–W4 验证 CPU0 台架的周期控制、转速反馈、转向、速度闭环和安全仲裁。三核先在关闭动力时验证共享地址、时序、快照与异常响应。
3. W5–W7 接入绝对定位、惯导、轮速、视觉和前向测障，先跑通地面路线 C。DL1B 只测前障，光流只在有效地面尺度下辅助测速。
4. M1.5 先验证气动、飞跃边界、独立起落证据和停车余量。未达标继续地面验证。通过后再做人工装翼 B 与自动变形 A。

## 软件约束

- 故障先检查授权、通路和控制能力。辅助观测失效可以降级，无法证明地面可控时停车。离地或着地不明时保持滑翔构型、继续观测、禁止收翼。
- 三核按来源检查序号、时间戳和有效位。最新快照限单写者和单读者，日志与队列不得阻塞控制。
- 正式运行时 `mission/`、`control/` 只发布请求。通过 `safety/` 和 `actuator/` 这一条路径执行。S2 测试入口独立于正式运行。

## 主机测试

在仓库根目录执行，要求 GCC、GNU Make 和 pthread。Windows MinGW 可用 `mingw32-make` 替代 `make`。

```bash
make -C tools/test -B test
```

该命令重建协议、共享层、速度 PI、姿态解算、GPS、航向融合、航向 PD、局部投影、航点状态机、S2–S5 台架、TC264 PWM 接收保护、路线几何、赛程回放、地面位置融合、路线跟踪、锥桶穿隙、越野调速与全赛程联合仿真测试。

- `mingw32-make -C tools/test -B route` 独立检查多航点投影与入口沿程估算。
- `mingw32-make -C tools/test -B ground` 检查地面定位与推算、观测失效和恢复，以及到路线沿程的模拟回放。
- `mingw32-make -C tools/test -B track` 检查不同路线几何下的前视点选择和闭环路线跟踪。
- `mingw32-make -C tools/test -B slalom` 检查锥桶规划、连续穿隙与车翼净空。
- `mingw32-make -C tools/test -B pace` 检查观测确认、提前调速、区内稳速与出区恢复，不依赖 Node.js。
- `mingw32-make -C tools/test -B race` 检查 24 种项目顺序、两次模拟滑翔、落地定位恢复、绕大桶与冲线。
- `mingw32-make -C tools/test -B course` 覆盖四类项目的 24 种排列与去返飞跃、绕行的四种组合，共 96 种完整赛程，以及事件拒绝和路线与赛程联合回放的结束条件。
- `mingw32-make -C tools/test -B pwm_guard` 测试 TC264 接收保护、异常锁止和手动恢复，并把 V0.13 电机适配器的输出量化为模拟捕获，验证启动、停车、再启动及故障丢波。
- `make -C tools/test -B geo waypoint` 检查坐标范围、跨经度边界、距离与方位、起步限制、到达滞回和二维车辆仿真。测试中的模拟时间以秒输出。
- `make -C tools/test -B bench` 在运行期打开导航，覆盖手动接管和恢复、S5 重标定、连续换点、清点、停车确认、串口拥塞与 IMU 失效。用 `make -C tools/test -B bench CFLAGS="-std=c99 -Wall -Wextra -Werror -O1 -g -DSKY_GPS_RX=SKY_GPS_P15_7"` 验证另一接收引脚的串口标识。切回默认配置时加 `-B` 重建。

- `mingw32-make -C tools/test -B heading_ctrl` 检查角差跨界、限幅、接管、超时和简化横摆仿真。`bench` 用模拟传感器验证融合到舵机的完整链路，并检查串口行长。自动转向期间舵机脉宽变化随 10 Hz 常规记录发送，控制状态变化仍触发即时上报。

- 协议与共享层覆盖帧处理、序号与时钟回绕、队列溢出、写入中途读取、并发快照和日志。单独运行协议测试可用 `make -C Common/test -B test`。
- `mingw32-make -C tools/test -B gps` 单测 TAU1201 分帧、校验、南西半球、低速、同一 UTC 的 GGA/RMC 配对、跨午夜、断线及恢复。台架测试另验证 GPS 与 S5、姿态、转向、启停、PI 和串口拥塞同时工作。
- `mingw32-make -C tools/test -B heading` 单测真北与相对 Yaw 跨界、持续漂移、不同 GPS 周期、延迟配对、低速、转弯与冲击抑制、反向拒绝、超时和重对准。台架测试将模拟 SPI、NMEA 字节流、按键、转速反馈和串口输出串联验证。
- `mingw32-make -C tools/test -B pi` 单测比例、积分、限幅与复位。台架套件还用一阶假电机模拟起步死区、低速无脉冲、加载和卸载，检查 2000 rpm 目标下的跟踪、调速与故障撤销。假数据只在 PC 测试中生成。
- 单独运行台架测试可用 `mingw32-make -C tools/test -B bench`。模拟时间、GPIO、PWM、TIM 和 UART，使用真实按键驱动核对四路引脚和串口键值，覆盖启停、缓升、仲裁、故障恢复、串口拥塞，以及转速换算、换向、波形异常、过期、断线恢复、时钟回绕和停车滑行。
- 转向用例覆盖待机独立转向、上电按住、消抖、双键冲突、松手回中、极值限幅、指令超龄、初始化失败，以及转向、S2 和转速串口输出同时工作的情况。
- IMU 模拟测试覆盖配置分块和回读、六轴换算、采样时钟回绕、S5 标定、姿态和振动拒绝、数据超龄、SPI 超时、断线及与 PI/舵机同时工作。模拟测试不证明实板 SPI 波形或安装方向。
- 单测姿态可用 `mingw32-make -C tools/test -B attitude`。模拟上坡、倾斜转弯、纵横向加速、冲击、低比力、角度跨界、时钟回绕、失效重对准和陀螺饱和。台架用例另核对 S5 成功和失败时的航向基准、串口符号以及短时颠簸峰值。
- 运行 `mingw32-make -C tools/test -B bench CFLAGS="-std=c99 -Wall -Wextra -Werror -DSKY_Z129_MODE=SKY_Z129_SPI"` 可测试 SPI 读帧和回读校验、S5 消抖、中位跨零、角度正负与越界、标定失败保留原值、丢帧恢复及故障隔离。增量版可运行 `mingw32-make -C tools/test -B bench CFLAGS="-std=c99 -Wall -Wextra -Werror -DSKY_Z129_MODE=SKY_Z129_AB -DSKY_Z129_PULSES_PER_REV=1024u"`，将 AB 改为 DIR 可测带方向版。1024 仅为模拟测试输入。

旧仲裁接口和旧测试模式已移除，`legacy` 与 `sim` 不属于当前验收。主机测试不覆盖实板时序、串口电气信号、驱动保护和电机响应。

## 提交约定

- 提交信息写清"改了什么层、为什么"，涉及协议变更必须同步 `Common/protocol` 的测试向量。
- 不提交构建产物（见 `.gitignore`）。
