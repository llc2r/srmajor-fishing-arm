# Panthera-HT 首次展开失败 · 离线复现与诊断报告

**目标.** 在不打开串口、不发送实机指令、不修改保护与已验证夹爪快照的前提下，完成 `Panthera-Handoff.zip` 的离线复现，并从 Windows C++ SDK、通信协议、URDF 动力学/几何与历史日志四个维度定位 J3 首次抬升未到位（`+0.0000 → +0.0057 rad`，目标 `+0.0400 rad`）的可能根因与下一步最小风险排查方案。

---

## 1. 离线复现结果（已实测验证）

解压工作区：`D:\HT\Panthera-Handoff`（短英文路径，规避中文路径下的原生 URDF 解析问题）。

| 复现项目 | 命令 / 依据 | 结果 |
|---|---|---|
| 压缩包完整性校验 | `.\verify.cmd` 与逐文件 SHA-256 核对 | 122 项中 **120 项完全匹配**（含全部 `vendor/`、`project/`、`records/` 与 `verified-grip-v1/`）；仅 [README.md](file:///D:/HT/Panthera-Handoff/README.md) 与 [交接提示词.txt](file:///D:/HT/Panthera-Handoff/交接提示词.txt) 的哈希与 [SHA256SUMS.txt](file:///D:/HT/Panthera-Handoff/SHA256SUMS.txt) 不一致（应为生成清单后修改了文档）。 |
| `verified-grip-v1` 快照校验 | 核对 [SHA256SUMS.txt](file:///D:/HT/Panthera-Handoff/project/verified-grip-v1/SHA256SUMS.txt) | 4/4 文件（`arm.py`、`grip.cmd`、`grip.py`、`test_grip.py`）全部匹配，保持原样未改动。 |
| 离线环境安装与自检 | `.\setup-team.cmd` | 30 s 完成，`runtime\py310`（Python 3.10.22、NumPy 1.26.4、Pinocchio 3.2.0、SciPy 1.15.2、OSQP 1.1.3、`hightorque_robot 1.0.0`、`panthera-ht 1.0.0`）；SDK doctor 输出 `PASS: environment ready; no hardware connection was opened.`。 |
| 基线 24 项离线测试 | `.\offline-test.cmd` | `checks` (6) + `test_grip` (10) + `test_lift` (8) = **24 tests OK**；`lift.py` 离线预览复现 `J3 +0.0000 → +0.0400 rad`，夹爪中心升高 `19.6 mm`，水平偏移 `2.7 mm`。 |
| 六轴 30° 离线模拟 | 临时备份原 CSV 后运行 [check30.py](file:///D:/HT/Panthera-Handoff/project/check30.py) | 366 行（6×61）输出与原 [关节30度离线检查.csv](file:///D:/HT/Panthera-Handoff/project/关节30度离线检查.csv) **SHA-256 完全一致**（`57a8441194dc34a6...`），原文件已恢复未覆盖。 |
| 新增离线诊断测试 | [test_diagnosis.py](file:///D:/HT/Panthera-Handoff/project/test_diagnosis.py) | 与原 24 项联合运行共 **28 tests OK**（无串口访问）。 |

---

## 2. 证据分层：事实、仿真结论与推测

### 2.1 用户实测与日志事实

1. **夹爪链路通畅（用户实测）.** 7 号夹爪（`3536_32`）按 `grip.py` 完成 `READY → OPEN (0.80) → GRIP (0.04) → RELEASE (0.80)`，速度 `0.25 rad/s`，力矩上限参数 `0.20 N·m`。
2. **J3 确实发生了微小正向位移并随后回落（日志事实）.**
   - 抬升前两段静态记录（[records](file:///D:/HT/Panthera-Handoff/project/records)）：`J3 = +0.00000 rad`。
   - [lift.log](file:///D:/HT/Panthera-Handoff/project/lift.log) 20:28:23 提交 `Joint_Pos_Vel` 请求 `J3: +0.0000 → +0.0400 rad`（速度 `0.04 rad/s`）；20:28:26（约 3 s 后）反馈 `J3 = +0.0057 rad`（约 0.33°，对应 9 个编码器计数），未触发通信超时或故障码，程序因未确认到位退出。
   - 26 分钟后的 [motor_check_20261218_205448.jsonl](file:///D:/HT/Panthera-Handoff/project/motor_check_20261218_205448.jsonl)（50 组，5.26 s）：7 路全部 `mode = 15`、`fault = 0`，`J3 = +0.00126 rad`（已几乎回落至 0），静态力矩反馈接近零（`J2: [-0.027, +0.007] Nm`、`J3: [-0.102, -0.007] Nm`、`J4: [-0.020, +0.010] Nm`）。
3. **静止速度毛刺为整数倍量化步长（日志 + C++ 源码事实）.** [grip_diagnostic.log](file:///D:/HT/Panthera-Handoff/project/grip_diagnostic.log) 与 [lift.log](file:///D:/HT/Panthera-Handoff/project/lift.log) 中 J3/J5 出现的 `0.0330 / 0.0361 / 0.0393 / 0.0408 / 0.0424 / 0.0440 rad/s` 均为 `motor.cpp` 速度分辨率 `2π / 4000 ≈ 0.0015708 rad/s` 的精确整数倍（21–28 LSB）。

### 2.2 Windows C++ SDK 与协议核查（源码事实）

通过解包 `vendor/Panthera-Windows.zip` 中对应的 Windows C++ 底层源码（`motor_cpp/include/serial_struct.hpp`、`src/hardware/{motor,canport,robot}.cpp`、`src/serial_driver.cpp`）及 [Panthera.py](file:///D:/HT/Panthera-Handoff/runtime/Panthera-HT_SDK-Windows/panthera_python/scripts/Panthera_lib/Panthera.py)，核实以下结论：

1. **指令量化归零已排除.**
   - `motor.cpp` 中 `pos_float2int(0.04) = int(0.04 / 2π × 10000) = 63`（`0.03958 rad`），`vel_float2int(0.04) = int(0.04 / 2π × 4000) = 25`（`0.03927 rad/s`），`tqe_float2int(36.0)` 为 `5317`（若 `tqe_adjust_flag == 1` 切为 `mNone` 则为 `3600`），均非零且未触发 `±32700` 饱和。
2. **`Joint_Pos_Vel` (`0x90`) 与 `send_get_motor_state_cmd()` (`0x0A`) 的交互机制.**
   - `Panthera.Joint_Pos_Vel(..., iswait=False)` 将 `MODE_POS_VEL_TQE (0x90)` 写入共享发送缓冲 `canport::cdc_tr_message`（1–6 轴填目标，7 轴保持 `INT16_MIN` 忽略），调用 `motor_send_cmd()` **单次下发**。
   - 随后 `lift.py` 在 3 s 内循环调用 `arm.read()` → `robot::send_get_motor_state_cmd()`。在电机固件 `4.14.1`（`>= 4.4.6`）下，`robot.cpp` 将 `fun_v` 设为 `fun_v5`，调用 `canport::send_get_motor_state_cmd2()`，覆写发送缓冲为 `MODE_MOTOR_STATE2 (0x0A)` 并下发查询。
   - 该“单次 `0x90` + 循环 `0x0A` 轮询”的交互模式与 `Panthera.wait_for_position()` 及已跑通的 `grip.py`（7 号夹爪）一致，因此**不能直接归因于 `0x0A` 会立即打断 `0x90`**。但需注意：`motor_example/07_pos_vel_maxtorque_control.py` 与插值例程均以 100 Hz–1 kHz 持续重发 `0x90`，且 `6dof_Panthera_params_follower.yaml` 设 `motor_timeout_ms: 0`（跳过 `set_timeout`）；若 `6056_36` 固件内部存在非零默认看门狗，则单次 `0x90` 可能提前退出保持。
3. **`mode = 15` (`0x0F`) 与 CDC 查询码 `0x0F` 完全不同.**
   - `serial_struct.hpp` 中 `0x0F`（`MODE_FDCAN_MOTOR_STATE`）是通信板 USB CDC 帧头 `SOF.cmd`；而 `motor_state.mode` 来自 `serial_driver.cpp` 解析 `MODE_MOTOR_STATE2 (0x0A)` / `MODE_FDCAN_MOTOR_STATE2 (0x11)` 载荷内的 `cdc_rx_motor_state2_s.mode` 字节。
   - Windows/Ubuntu SDK 源码均未定义固件 `4.14.1` 的电机运行模式枚举表，且 S2 模式表未列 15。禁止套用 S2 协议或将 CDC 查询码 `0x0F` 解释为电机运行模式。
4. **退出行为与 `lift.py` 可观测性缺口.**
   - [6dof_Panthera_params_follower.yaml](file:///D:/HT/Panthera-Handoff/runtime/Panthera-HT_SDK-Windows/panthera_python/robot_param/motor_param/6dof_Panthera_params_follower.yaml) 配置 `exit_motor_brake_flag: true`，`robot::~robot()` 析构时调用 3 次 `set_brake()`（阻尼模式而非刚性位置锁定），与 J3 退出后由 `+0.0057` 回落至 `+0.00126 rad` 一致。
   - 当前新版 [lift.py](file:///D:/HT/Panthera-Handoff/project/lift.py) 的 `LiftArm.read()` 仅记录 J3 单轴的 `torque/mode/fault`，未记录 J1–J7 全轴力矩/模式/故障码。

### 2.3 离线仿真与几何结论（URDF + Pinocchio）

1. **折叠零位与静态重力力矩.**
   - 在官方 URDF（[Panthera-HT_description_V1.1.0_follower.urdf](file:///D:/HT/Panthera-Handoff/runtime/Panthera-HT_SDK-Windows/panthera_python/Panthera-HT_description_V1.1.0/urdf/Panthera-HT_description_V1.1.0_follower.urdf)）中，`q = [*, 0, 0, 0, 0, 0]` 本身即为折叠收纳姿态（`J2`、`J3` 均位于 URDF 下限 `0.0 rad`），此时 `link2` 与 `link5` 模型间隙为 `0.000 mm`。
   - Pinocchio 逆动力学（`computeGeneralizedGravity`）在实测折叠姿态下的重力矩为：**J3 = `+4.262 Nm`**、**J2 = `+2.023 Nm`**、**J4 = `+0.935 Nm`**。
   - 对比 `motor_check` 实测静态力矩（全轴 `< 0.11 Nm`），证明静态通电未下沉是由**机械接触/限位支撑**而非电机主动输出重力补偿力矩。
2. **展开方向与限位差异.**
   - `clearance.py` 与 `check30.py` 仿真表明：仅 **J3 正向**（`0 → +0.04 rad` 时 `link2/link5` 间隙由 `0.000` 增至 `7.709 mm`，末端升高 `19.6 mm`；`+30°` 时增至 `122.1 mm`）与 **J4 正向**能拉开 `link2/link5` 接触；而折叠态单独正向转动 **J2** 会保持 `0.000 mm` 接触并使夹爪最低点降至 `29.8 mm`（逼近桌面）。
   - 手册标注 J2 `0–200°`、J3 `0–230°`，URDF 为 J2 `0–180°`、J3 `0–240.6°`，`Follower.yaml` 为 J2 `[-0.1, 3.14]`、J3 `[-0.1, 4.2]`，存在定义差异。
   - 新版 `clearance.screen()` 设定的 `1 mm` 预留会在当前折叠起点（`0.000 mm`）直接拦截，这是后加的本地保护，不解释 20:28:23 的超时。

### 2.4 未到位根因的优先级推测（待实机/厂家证据区分）

| 优先级 | 推测机制 | 支持线索 | 仍缺的判别证据 |
|---|---|---|---|
| **高** | **重载静摩擦/小误差稳态滞后**：J3 需克服 `4.26 Nm` 重力矩 + 36:1 减速器静摩擦 + 折叠接触预压，而本次仅给 `0.04 rad`（2.29°，小于 SDK 默认容差 `0.1 rad`）且速度极低（`0.04 rad/s`），电机仅拉紧背隙/弹性偏转 `0.0057 rad` 即停滞。 | J3 确有 `+0.0057 rad` 正向偏转且无故障；退出后回落至 `+0.00126 rad`。 | 运动过程中的 J3 实时力矩、模式与位置-时间曲线。 |
| **中** | **供电裕量或控制盒接线/拨码限制**：`Joint_Pos_Vel` 同时驱动 6 轴（夹爪测试仅驱动 7 号单轴），若 24 V 电源无法提供 `>= 10 A` 瞬态电流，或控制盒侧接线与两路 `OFF`（内部控制）拨码影响带载输出，可能出现限流/欠压软降额。 | 说明书要求 `24 V / >= 10 A`，控制盒端走线与电源铭牌尚未核实。 | 电源规格、带载 24 V 电压跌落测量、控制盒侧接线照片。 |
| **中** | **机械干涉 / 运输限位 / 零位偏差**：腕部与下臂接触可能存在线束拉扯、出厂支撑件/卡扣或零位偏置。 | 腕部外壳实测贴下臂，尚未确认是否为出厂支撑点。 | 厂家对折叠收纳与首启流程的官方确认及现场检查。 |
| **低-中** | **固件 4.14.1 单次 `0x90` + `0x0A` 交互或内置看门狗**：6056_36 固件在单次 `0x90` 后是否提前切回 `mode=15`。 | 仅能由运动期 `mode` 序列直接证伪（7 号电机同模式已成功动作）。 | 运动期间每秒多次采样的全轴 `mode` 变化记录。 |

---

## 3. 本轮修改与验证

- **新增文件**：[test_diagnosis.py](file:///D:/HT/Panthera-Handoff/project/test_diagnosis.py)（4 项纯离线诊断测试：C++ int16 量化验证、Pinocchio 重力矩 vs 静态零力矩对比、折叠间隙保护与 J3 正向拉开校验、`lift.stage` 单次下发与轮询交互验证）。
- **未改动**：`verified-grip-v1/`、`records/`、`lift.py`、`arm.py`、`grip.py`、`clearance.py`、`关节30度离线检查.csv` 及任何保护阈值。
- **验证命令与结果**：
  - `.\offline-test.cmd` → `Ran 24 tests — OK`，离线预览正常。
  - `python -B -m unittest checks test_grip test_lift test_diagnosis` → `Ran 28 tests in 5.191s — OK`。

---

## 4. 下一步最小风险排查方案（未获现场授权前不执行任何实机动作）

1. **零通电核查（最高优先级，零风险）**
   - 核对电源适配器/稳压电源铭牌（确认 `24 V`、输出能力 `>= 10 A`，不超过 `26 V`），补拍**控制盒端**接线与拨码开关状态，核对是否与手册一致。
   - 向高擎厂家/技术支持提供电机固件 `4.14.1`、通信板版本及当前折叠照片，书面确认三件事：(a) 固件 `4.14.1` 的 `state.mode` 定义表（明确 `mode=15` 含义）；(b) 腕部贴下臂是否为正常出厂收纳位、是否存在运输固定件或前置解锁；(c) 折叠态首次展开的官方推荐关节顺序、速度与最小步幅。
2. **仅读状态遥测补全（获授权后、不发运动指令）**
   - 使用已修正浮点时间戳的 [motor_check.py](file:///D:/HT/Panthera-Handoff/project/motor_check.py) 记录一次完整初始化日志（含终端打印的通信板版本、各电机固件版本、`fun_v`、`tqe_adjust_flag`）与 5 s 静态遥测，确认 `stamps_inc` 接近 49/49 且无总线报错。
3. **带全轴遥测的最小风险复测准备（须先获厂家确认与现场操作者明确授权）**
   - 在空载、底座刚性固定、防坠软支撑就位、人员撤离且硬件急停可用前提下，**先离线扩展诊断日志记录 1–7 全轴的 `pos/vel/torque/mode/fault/stamp`**（不移除任何保护，不改 `verified-grip-v1`）。
   - 依据厂家回复的首次展开规程与 `clearance` 起点判定方案，再决定是否进行受控小幅测试，第一时间观测 J3 `mode` 是否由 `15` 切换至位置模式以及 `torque` 是否爬升至 `~4.26 Nm` 以上，从而一次性区分“控制/静摩擦”、“供电限流”、“机械干涉”或“固件模式切换”四类根因。
