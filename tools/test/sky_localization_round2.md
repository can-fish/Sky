# Sky P0–P4 第二轮定位审查修正（主机验证）

## 修复结果

1. **1/2/5/10 Hz GPS：**恢复候选期从 500 ms 扩展为 1800 ms。新到达观测的年龄独立保留 350 ms 上限、质量/速度/航向门限。FUSED 保持窗口依据最近实际接受的 GNSS 周期、350 ms 抖动余量计算，限制于 350–1800 ms 及驱动超时内。拒收的观测不延长窗口；已跳变/无效定位仍明确进入预测或降级。此项没有替换 GNSS 驱动或改变硬件频率。
2. **同周期超限：**先检查本次预测累计距离（3 m）及距最后合格定位的 2.5 s，再尝试纠偏。当前周期越界时，在该时间点封锁；同一周期到达的定位不能擦掉超限，需要此后两次独立、有效和位置一致的定位才能恢复 FUSED。保留历史位姿/里程用于诊断，不因此授权控制。
3. **采点：**待机仅允许地图管理，不证明静止。正式采点必须观测到动力空闲、无有效非零转速、校准且更新及时的 IMU（各轴角速度不超过 2°/s、加速度模长 0.9–1.1g、去重力后横纵波动 80mg 门限）与两组不同的新鲜 RMC 定位地速不超过 150 mm/s；这些条件连续保持至少 1s。任一证据失效即中断正在进行的 10 帧采样，不入库。门限暂未实车标定；静止不等于可靠接地。旧命令 15 和 v2 串口格式不变，删除/清空等非采点操作仍可在待机时进行。
4. **类型：**组合定位内部状态改为 `sky_pose_estimator_t`，保留已有绕锥几何 `sky_pose_t`，两个头文件实际同一翻译单元联编。
5. **运动状态：**新 `sky_motion.h` 统一 UNKNOWN、GROUNDED、STATIONARY、SLIP、AIRBORNE。未确认的接地状态默认 UNKNOWN；未来可输入新鲜的两项以上独立、已标定的证据（目前无真实生产者，`SKY_VERIFIED_CONTACT_INPUT=0`），没有用单个未经验证的传感器判定接地/打滑/离地。已确认静止保留旧位置但不虚算运动；打滑/离地/未知状态不产生米制轮位移。原明确监督的纯地面试验开关默认关闭。绕行影子状态机支持原有 BYPASS/BYPASS_EXIT/PATH/RETURN_PATH 观测，仍需不同的新鲜相机帧确认入口、内部、出口、回到通路；无效、重复、缺失/不支持的观测不给予已通过状态。已确认打滑/离地的影子策略 HOLD。真实控制策略、旧 `sky_ground_run` 与既有回放不修改。
6. **参数保留：**确认当前 BDS3650 `POLEPAIRS=1`、名义减速比 110/27、轮径 72mm、轴距 220mm；没有修改这些文件。实车标定许可 `SKY_POSE_RATIO_CALIBRATED=0`、`SKY_POSE_GROUND_TEST=0` 保持禁用，不虚构有效滚动周长。

## 主机结果

`mingw32-make -C tools/test -B -j4 test pose_report`：全量主机测试通过。11 条场景报告包括原七条和四档带抖动的 GNSS 场景。四档仿真每轮使用不同的20/70/100/40ms延迟及 10% 周期抖动，初始对准后每个更新周期都断言持续 FUSED：

| 名义更新率 | 不同定位帧 | 接受（第一次候选不计） | FUSED 样本 / 1001 |
|---|---:|---:|---:|
| 1 Hz | 10 | 9 | 891 |
| 2 Hz | 20 | 19 | 936 |
| 5 Hz | 50 | 49 | 963 |
| 10 Hz | 99 | 98 | 972 |

附 [HTML 轨迹对比](out/sky_pose_sim.html) 和 [CSV](out/sky_pose_sim.csv)。合成数据只证明软件路径，不代表实车精度或工作频率。

其他断言：距离/时间超限同周期 GPS 无法绕过恢复、候选重复不算新帧、静止转弯及失速撤销采样、坏/过期 GPS、坏/过期 IMU、单一/过期接地证据、滑移和离地、两种 pose 联编、绕行证据与重复帧。额外 C 串口桥（无 COM 设备）验证 v2 待机未静止拒收、失去静止取消采点、恢复可采集、v1 读兼容、待机清空及运行锁。

可复跑串口桥（Windows）：

```powershell
gcc -std=c99 -Wall -Wextra -Werror -shared -ICar_TC377 tools/test/vision_bridge.c Car_TC377/code/app/sky_menu.c Car_TC377/code/app/sky_survey.c Car_TC377/code/estimator/sky_geo.c Car_TC377/code/app/sky_display.c Car_TC377/code/common/sky_shared.c -o .skybuild/bridge-r2.dll
python -B tools/test/test_pose_bridge_r2.py
```

## 修改范围与尚待验证

- `sky_pose.{c,h}`、`sky_motion.h`、`sky_bench.{c,h}`：组合定位及运动证据旁路；
- `sky_survey.{c,h}`、`sky_menu.c`、`sky_workers.{c,h}`：采点许可和状态传递；
- `sky_project_run.{c,h}`：绕行诊断证据；
- `tools/test/test_pose_plan.c`、`vision_bridge.c`、`test_pose_bridge_r2.py`：新增异常回归及串口验证；
- 上一份定位交付说明、README、SkyVision 操作说明与两个轨迹文件。

未改变 SkyVision 应用源码或唯一 EXE，不重新打包；未改变两板协议、DL1B 及动力/转向授权；未编译/烧录 MCU。真正接地、滑移和静止阈值、GNSS 间隔/延迟、编码器换算、实际轮周、视觉阶段、ADS 编译与实车传感器仍需另行验证，不能据主机结果开启未验证的定位闭环。
